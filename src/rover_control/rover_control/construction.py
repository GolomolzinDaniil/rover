"""Lidar localisation and path tracking for three alternating construction boxes."""

from collections import deque
import math

import numpy as np


def rotation(angle):
    """Rotate column vectors from local coordinates to the parent frame."""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


def scan_points(scan, params):
    """Return valid beam endpoints in drive-axle coordinates, ordered right to left."""
    ranges = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + params['laser_yaw'] + np.arange(len(ranges)) * scan.angle_increment
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    r, a = ranges[valid], angles[valid]
    points = np.column_stack((r * np.cos(a) + params['laser_x'], r * np.sin(a)))
    # Forward is at the seam of the backwards-facing lidar scan.
    return points[np.argsort(np.arctan2(np.sin(a), np.cos(a)))]


def locate(points, params):
    """Fit the first two visible box faces and return the local corridor pose and side."""
    ahead = points[(points[:, 0] > .12) & (points[:, 0] < 1.65)]
    gaps = np.linalg.norm(np.diff(ahead, axis=0), axis=1) > .055
    groups = [g for g in np.split(ahead, np.flatnonzero(gaps) + 1)
              if len(g) >= 8 and .135 < np.linalg.norm(g[-1] - g[0]) < .235]
    pitch, offset = params['block_pitch'], params['block_offset']
    length, width = params['block_length'], params['block_width']
    for first in groups:
        for second in groups:
            delta = second.mean(axis=0) - first.mean(axis=0)
            if abs(np.linalg.norm(delta) - math.hypot(pitch, 2 * offset)) > .065:
                continue
            # Positive side means the first box is on the robot's left.
            side = 1 if delta[1] < 0 else -1
            bearing = math.atan2(-2 * side * offset, pitch)
            yaw = math.atan2(delta[1], delta[0]) - bearing
            if abs(yaw) > .55:
                continue
            # Ignore returns on the short side when estimating front-face depth.
            for iteration in range(3):
                axes = rotation(yaw)
                a, b = first @ axes, second @ axes
                centres = np.array([[np.median(g[:, 0]) + length / 2,
                                     (g[:, 1].max() + g[:, 1].min()) / 2] for g in (a, b)])
                dx, dy = centres[1] - centres[0]
                if iteration < 2:
                    yaw += math.atan2(dy, dx) - bearing
            if abs(dx - pitch) > .032 or abs(dy + 2 * side * offset) > .032:
                continue
            if any(abs(np.ptp(g[:, 1]) - width) > .028
                   or np.median(abs(g[:, 0] - np.median(g[:, 0]))) > .015 for g in (a, b)):
                continue
            centre = centres.mean(axis=0) - [pitch / 2, 0.]
            if .26 < centre[0] < .58 and abs(centre[1]) < .12 and abs(yaw) < .42:
                return axes @ centre, yaw, side
    return None


def transition(x, start, end, y0, slope, y1):
    """Cubic matching the entry tangent and arriving parallel to the lane."""
    length = end - start
    t = (x - start) / length
    a = 2 * (y0 - y1) + slope * length
    b = 3 * (y1 - y0) - 2 * slope * length
    return (y0 + slope * length * t + b*t**2 + a*t**3,
            slope + (2*b*t + 3*a*t**2) / length, (2*b + 6*a*t) / length**2)


class Slalom:
    """Track the alternating gaps using odometry corrected by visible box faces."""

    def __init__(self, params):
        self.p = params
        self.pitch = params['block_pitch']
        self.yaw_limit = min(params['max_yaw_rate'], params['slalom_max_yaw_rate'])
        self.samples = deque(maxlen=5)
        self.origin = None
        self.hazard = None
        self.done = False
        if not (0 < params['slalom_speed'] <= .08 and self.yaw_limit > 0
                and self.pitch > params['block_length'] > 0
                and 0 < params['block_width'] < 2 * params['block_offset']
                and 0 < params['slalom_offset'] < params['half_lane_m']
                and min(params[key] for key in ('body_margin', 'body_front', 'body_rear',
                                                'body_half_width')) > 0):
            raise ValueError('Invalid construction geometry or speed')

    @property
    def active(self):
        return self.origin is not None and not self.done

    def local(self, pose):
        """Express the wheel axle in the construction frame."""
        x, y = (pose[:2] - self.origin) @ self.axes
        angle = pose[2] - self.yaw
        return x, y, math.atan2(math.sin(angle), math.cos(angle))

    def acquire(self, points, pose):
        fit = locate(points, self.p)
        if fit is None:
            self.samples.clear()
            return
        centre, angle, side = fit
        origin = pose[:2] + rotation(pose[2]) @ centre
        heading = pose[2] + angle
        if self.samples:
            prev, yaw, sign = self.samples[-1]
            if (sign != side or np.linalg.norm(prev - origin) > .045
                    or math.cos(heading - yaw) < .997):
                self.samples.clear()
        self.samples.append((origin, heading, side))
        if len(self.samples) < 3:
            return
        origins, angles, _ = zip(*self.samples)
        self.yaw = float(np.median(np.unwrap(angles)))
        self.axes = rotation(self.yaw)
        self.origin = np.median(origins, axis=0)
        self.entry = self.local(pose)
        if self.entry[0] < -.405:
            self.origin = None
            return
        self.side = side
        self.boxes = np.array([[i * self.pitch, side * (-1)**i * self.p['block_offset']]
                               for i in range(3)])

    def correct_pose(self, pose, local, half):
        """Correct slow odometry drift with point-to-plane errors in the scan."""
        # Use one median per visible face to avoid overweighting the nearest box.
        # Linearise rotation about the axle, not the first box.
        x, y, angle = self.local(pose)
        axle = np.array([x, y])
        laser = axle + self.p['laser_x'] * rotation(angle)[:, 0]
        # Penalise rotation when only a single face is observable.
        rows = [[0., 0., .4]]
        errors = [0.]
        for box in self.boxes:
            rel = local - box
            for axis in (0, 1):
                other = 1 - axis
                view = laser[axis] - box[axis]
                if abs(view) <= half[axis] + .01:
                    continue
                delta = math.copysign(half[axis], view) - rel[:, axis]
                # Exclude the corners where the face normal is ambiguous.
                hits = (abs(delta) < .032) & (abs(rel[:, other]) < half[other] - .006)
                if hits.sum() < 5:
                    continue
                arm = np.median(local[hits, other]) - axle[other]
                rows.append([1., 0., -arm] if axis == 0 else [0., 1., arm])
                errors.append(np.median(delta[hits]))
        if len(rows) == 1:
            return
        # Bounded increments: a single scan cannot move the reference by
        # more than 3 mm per axis or rotate it by more than 0.005 rad.
        correction = np.linalg.lstsq(rows, errors, rcond=None)[0]
        shift = np.clip(.30 * correction[:2], -.003, .003)
        self.yaw -= float(np.clip(.25 * correction[2], -.005, .005))
        self.axes = rotation(self.yaw)
        self.origin = pose[:2] - self.axes @ (axle + shift)

    def path(self, x):
        """Return lateral offset, slope and second derivative at longitudinal x."""
        peak = -self.side * self.p['slalom_offset']
        # Shift the peak just past each box to let the long rear clear it.
        first = .015
        last = first + 2 * self.pitch
        if x < first:
            x0, y0, heading = self.entry
            return transition(x, x0, first, y0, math.tan(heading), peak)
        if x >= last + .38:
            return 0., 0., 0.
        if x > last:
            return transition(x, last, last + .38, peak, 0., 0.)
        k = math.pi / self.pitch
        phase = (x - first) * k
        y = peak * math.cos(phase)
        return y, -peak * k * math.sin(phase), -k**2 * y

    def curvature(self, x, y, heading):
        """Apply curvature feed-forward and closed-loop heading/lateral correction."""
        target, slope, second = self.path(x)
        curvature = second / (1 + slope**2)**1.5
        return curvature + 14 * (math.atan(slope) - heading) + 88 * (target - y)

    def command(self, pose):
        x, y, heading = self.local(pose)
        curvature = self.curvature(x, y, heading)
        speed = min(self.p['speed'], self.p['slalom_speed'],
                    self.yaw_limit / max(abs(curvature), .001))
        index = min(2, max(0, round(x / self.pitch)))
        direction = 'right' if self.boxes[index, 1] > 0 else 'left'
        return speed, speed * curvature, f'block_{index + 1}_{direction}'

    def update(self, scan, pose, distance):
        """Update the obstacle watchdog. Only known boxes may pass beside the rover."""
        self.hazard = None
        if self.done:
            return distance
        if distance is None or distance <= 0:
            self.samples.clear()
            return distance
        points = scan_points(scan, self.p)
        if not self.active:
            self.acquire(points, pose)
        if not self.active:
            return distance
        x, y, angle = self.local(pose)
        # Match the measured surface to the expected box outlines. Unrelated
        # obstacles retain the normal forward-sector stopping distance.
        local = points @ rotation(angle).T + [x, y]
        half = np.array([self.p['block_length'], self.p['block_width']]) / 2
        residual = np.abs(local[:, None, :] - self.boxes) - half
        matches = np.abs(residual.max(axis=2)) < .032
        nearest = np.argmin(np.abs(self.boxes[:, 0] - x))
        if np.count_nonzero(matches[:, nearest]) < 4:
            return None
        self.correct_pose(pose, local, half)
        x, y, angle = self.local(pose)
        if self.footprint_blocked(points, x, y, angle):
            return 0.
        if x >= 2 * self.pitch + .395:
            self.done = True
            return distance
        known = matches.any(axis=1)
        forward = points[~known] - [self.p['laser_x'], 0.]
        sector = abs(np.arctan2(forward[:, 1], forward[:, 0])) <= self.p['front_half_angle']
        return float(np.linalg.norm(forward[sector], axis=1).min(initial=np.inf))

    def footprint_blocked(self, points, x, y, heading):
        """Sweep the body from the measured pose along the commanded turn."""
        # Keep sensor returns in the current axle frame. Jumping straight to
        # the reference curve would move the rear corner sideways instantly.
        margin = self.p['body_margin']
        offset = np.zeros(2)
        turn = 0.
        for i in range(7):
            check = (points - offset) @ rotation(turn)
            gap = np.maximum.reduce([
                -self.p['body_rear'] - check[:, 0],
                check[:, 0] - self.p['body_front'],
                abs(check[:, 1]) - self.p['body_half_width'],
            ])
            if np.any(gap <= margin):
                j = gap.argmin()
                self.hazard = (f'footprint ahead={i * .0125:.3f}m gap={gap[j]:.3f}m '
                               f'point=({points[j, 0]:.3f},{points[j, 1]:.3f})m')
                return True
            # Integrate the same steering law as command() over 75 mm.
            delta = .0125 * self.curvature(x, y, heading)
            offset += .0125 * rotation(turn + delta / 2)[:, 0]
            x += .0125 * math.cos(heading + delta / 2)
            y += .0125 * math.sin(heading + delta / 2)
            turn += delta
            heading += delta
        return False
