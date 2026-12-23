"""Forward parking with a lidar occupancy check and a camera-relative bay frame."""

from collections import deque
import math

import cv2
import numpy as np

from .construction import rotation, scan_points
from .control import front_range


def divider(road, detector):
    """Locate the short white divider tick and estimate road yaw from the right tape."""
    p, scale = detector.p, detector.SCALE
    cx, cy = detector.origin
    hsv = cv2.cvtColor(road, cv2.COLOR_BGR2HSV)
    blue = cv2.inRange(hsv, (96, 90, 50), (132, 255, 255))
    if cv2.countNonZero(blue[:, :cx]) < .015 * scale**2:
        return None
    white = cv2.inRange(hsv, tuple(p['white_low']), tuple(p['white_high']))
    rows, cols = np.nonzero(white)
    right = (cols > cx + .15*scale) & (cols < cx + .48*scale)
    if right.sum() < 60 or np.ptp(rows[right]) < .30*scale:
        return None
    slope = np.polyfit(rows[right], cols[right], 1)[0]
    if abs(slope) > .24:
        return None
    # The yellow dashes often touch the white tick, and perspective can
    # split it into two pieces near the far edge of the camera image.
    mask = cv2.morphologyEx(white, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    _, _, stats, centres = cv2.connectedComponentsWithStats(mask)
    for (_, _, w, h, area), (u, v) in zip(stats[1:], centres[1:]):
        forward, left = (cy - v) / scale, (cx - u) / scale
        if (.075 <= w/scale <= .15 and .01 <= h/scale <= .06 and area >= 45
                and .18 < left < .45 and .32 < forward < .75):
            return np.array([forward, left]), math.atan(slope)
    return None


def occupied(points, centres):
    """Return a bay index only for a distinct marker in exactly one bay."""
    hits = (np.abs(points[:, None, :] - centres) < [.21, .24]).all(axis=2).sum(axis=0)
    if hits.max() >= 5 and hits.min() == 0:
        return int(hits.argmax())
    return None


class Parking:
    """Find the bay after the hairpin, park, reverse and reacquire the lane."""

    def __init__(self, params):
        self.p = p = params
        self.half = p['parking_pitch'] / 2
        self.middle = p['parking_entry'] + p['parking_depth'] / 2
        self.target = self.middle + (p['body_rear'] - p['body_front']) / 2
        if not (0 < p['parking_speed'] <= .15 and p['parking_hold'] >= 2.
                and self.half > p['body_half_width'] + .04
                and p['parking_depth'] > p['body_front'] + p['body_rear'] + .08
                and p['parking_entry'] > p['half_lane_m']):
            raise ValueError('Invalid parking parameters')
        self.phase = 'search'
        self.frames = deque(maxlen=3)
        self.scans = deque(maxlen=3)
        self.prediction = self.free = None
        self.still_since = None
        self.origin = None

    @property
    def maneuvering(self):
        return self.phase in ('turn_in', 'enter', 'hold', 'reverse', 'turn_out')

    def local(self, pose):
        """Use lane axes at the divider, X along the road and Y into the bays."""
        x, y = (pose[:2] - self.origin) @ self.axes
        return x, y, math.remainder(pose[2] - self.yaw, math.tau)

    def observe_image(self, road, detector, pose, slalom):
        if self.phase != 'search':
            return
        _, lateral, heading = slalom.local(pose)
        if lateral < 1.2 or math.cos(heading) > -.8:
            return
        tick = divider(road, detector)
        if tick is None:
            return
        point, angle = tick
        yaw = pose[2] + angle
        # The white tick is 27.5 cm left of the lane centre.
        origin = pose[:2] + rotation(pose[2]) @ point - rotation(yaw)[:, 1] * .275
        if self.frames:
            previous, last = self.frames[-1]
            if math.dist(previous, origin) > .055 or math.cos(yaw - last) < .997:
                self.frames.clear()
        self.frames.append((origin, yaw))
        if len(self.frames) == self.frames.maxlen:
            origins, angles = zip(*self.frames)
            self.origin = np.median(origins, axis=0)
            self.yaw = float(np.median(np.unwrap(angles)))
            self.axes = rotation(self.yaw)
            self.scans.clear()
            self.phase = 'approach'

    def observe_scan(self, scan, pose, slalom, distance):
        """Predict from block three, then recheck both bays in the visual frame."""
        p = self.p
        if pose is None or distance is None:
            self.scans.clear()
            self.free = None
            return None
        if self.phase == 'search':
            x, y, angle = slalom.local(pose)
            if self.prediction is not None or y > .35:
                return distance
            points = scan_points(scan, p)
            # After the U-turn the first bay is 5 cm beyond the third block
            # in the construction frame. The second is one pitch back.
            first = 2 * slalom.pitch + .05
            centres = np.array([[first, .85], [first - 2*self.half, .85]])
        else:
            # Check the rear before the first pivot and throughout the manoeuvre.
            # The long tail sweeps around the axle during both pivots.
            points = scan_points(scan, p)
            rear = front_range(scan, p['laser_yaw'] + math.pi, p['front_half_angle'])
            if rear is None:
                return None
            radius = math.hypot(p['body_rear'], p['body_half_width']) + p['body_margin']
            if np.any(np.linalg.norm(points, axis=1) < radius):
                return 0.
            distance = min(distance, rear)
            if self.phase != 'approach':
                return distance
            x, y, angle = self.local(pose)
            centres = np.array([[-self.half, self.middle], [self.half, self.middle]])

        marker = occupied(points @ rotation(angle).T + [x, y], centres)
        self.scans.append(marker)
        confirmed = (marker is not None and len(self.scans) == self.scans.maxlen
                     and all(index == marker for index in self.scans))
        if self.phase == 'search' and confirmed:
            self.prediction = 1 - marker
        elif self.phase == 'approach':
            self.free = 1 - marker if confirmed else None
            if self.prediction is not None and self.free != self.prediction:
                self.free = None
        return distance

    def inside(self, dx, y, heading):
        """Require all four corners inside the blue paint, allowing for white tape."""
        p = self.p
        corners = np.array([[x, w] for x in (-p['body_rear'], p['body_front'])
                            for w in (-p['body_half_width'], p['body_half_width'])])
        offsets = corners @ rotation(heading).T + [dx, y - self.middle]
        limit = np.array([self.half, p['parking_depth']/2]) - .025
        return bool(np.all(np.abs(offsets) <= limit))

    def odometry(self, stamp, pose, velocity, angular):
        """Count only uninterrupted stationary odometry inside the chosen bay."""
        if self.phase != 'hold' or pose is None or abs(velocity) > .005 or abs(angular) > .01:
            self.still_since = None
            return
        x, y, heading = self.local(pose)
        if not self.inside(x - self.pivot, y, heading):
            self.still_since = None
        elif self.still_since is None:
            self.still_since = stamp

    def command(self, pose, slalom, velocity, angular, stamp):
        """Return speed, optional yaw override and status. None yaw uses lane steering."""
        p = self.p
        if self.phase == 'search':
            x, y, angle = slalom.local(pose)
            if y > 1.25 and math.cos(angle) < -.85 and x < 2*slalom.pitch + .18:
                return 0., None, 'parking_missing_divider'
            return p['speed'], None, 'lap'

        x, y, heading = self.local(pose)
        stopped = abs(velocity) <= .005 and abs(angular) <= .01
        if self.phase == 'approach':
            if self.free is None:
                return 0., None, 'parking_check'
            self.pivot = self.half if self.free else -self.half
            remaining = self.pivot - x
            if remaining < -.05 or abs(y) > .075:
                return 0., None, 'parking_misaligned'
            if remaining > .008:
                side = 'right' if self.free else 'left'
                return min(p['speed'], 1.8*remaining), None, 'parking_approach_' + side
            if stopped:
                self.phase = 'turn_in'
            return 0., None, 'parking_stopping'

        limit = p['max_yaw_rate']
        if self.phase in ('turn_in', 'turn_out'):
            inward = self.phase == 'turn_in'
            error = math.remainder((math.pi/2 if inward else 0.) - heading, math.tau)
            if abs(error) > .012:
                return 0., float(np.clip(2.*error, -limit, limit)), 'parking_' + self.phase
            if stopped:
                self.phase = 'enter' if inward else 'rejoin'
            return 0., 0., 'parking_' + self.phase

        dx = x - self.pivot
        if self.phase in ('enter', 'reverse'):
            forward = self.phase == 'enter'
            remaining = self.target - y if forward else y
            if abs(dx) > self.half - p['body_half_width'] - .04 or remaining < -.05:
                return 0., 0., 'parking_misaligned'
            if remaining <= .008:
                if stopped:
                    self.phase = 'hold' if forward else 'turn_out'
                return 0., 0., 'parking_' + self.phase
            sign = 1 if forward else -1
            speed = sign * min(p['speed'], p['parking_speed'], 1.8*remaining)
            error = math.remainder(math.pi/2 - heading, math.tau)
            rate = np.clip(2.*error + sign*3.*dx, -limit, limit)
            return speed, float(rate), 'parking_' + self.phase

        if self.phase == 'hold':
            if not self.inside(dx, y, heading):
                return 0., 0., 'parking_misaligned'
            if self.still_since is not None and stamp - self.still_since >= p['parking_hold']:
                self.phase = 'reverse'
            return 0., 0., 'parking_' + self.phase

        # Rejoin is called only with a fresh lane target after turning back.
        self.phase = 'done'
        return p['speed'], None, 'lap'
