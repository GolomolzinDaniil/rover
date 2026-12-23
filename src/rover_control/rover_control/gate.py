"""Stop-line measurement, positive boom recognition and gate crossing."""

from collections import deque
import math
from statistics import median

import cv2
import numpy as np


def gate_clearance(scan, distance, params):
    """Check the lane through the boom, including the flag above the low arm."""
    ranges = np.asarray(scan.ranges, dtype=float)
    step = scan.angle_increment
    if not ranges.size or not math.isfinite(step) or not step:
        return 'unknown'
    angles = scan.angle_min + params['laser_yaw'] + np.arange(ranges.size) * step
    forward, left = np.cos(angles), np.sin(angles)
    width = params['body_half_width'] + params['body_margin']
    depth = distance - params['laser_x']
    # Require coverage across the car at the gate. +inf is a clear ray,
    # whereas a hole in the scan must not be mistaken for a raised flag.
    half_angle = math.atan2(width, depth)
    centre = forward >= math.cos(half_angle)
    valid = (ranges >= scan.range_min) & (ranges <= scan.range_max)
    if (scan.range_max < depth + .10 or centre.sum() < max(4, 2*half_angle/abs(step) - 2)
            or not (valid | np.isposinf(ranges))[centre].all()):
        return 'unknown'
    x = ranges[valid] * forward[valid] + params['laser_x']
    y = ranges[valid] * left[valid]
    # The 50 mm wide flag can be slightly outside the wheel tracks if the
    # robot stopped at an angle. The upright 12 mm shaft is off to the side.
    flag = y[(abs(x - distance) < .06) & (abs(y) < .20)]
    if flag.size >= 3 and np.ptp(flag) >= .025:
        return 'flag'
    if np.any((x > 0) & (x <= distance + .08) & (abs(y) <= width)):
        return 'blocked'
    return 'clear'


class GateDetector:
    """Inspect the road plane for paint and a separate vertical plane for the arm."""

    def __init__(self, detector, k, distortion, params):
        self.p = params
        self.cx, self.cy = detector.origin
        self.scale = detector.SCALE
        self.k = np.asarray(k, float).reshape(3, 3)
        self.distortion = np.asarray(distortion, float)
        # Sample the barrier every 5 mm, left to right and bottom to top.
        self.y, self.z = np.meshgrid(np.arange(90, -91, -1) / 200, np.arange(88) / 200)

    def stop_line(self, road):
        """Measure a transverse white stripe crossing the central 24 cm of the lane."""
        r = round(.12 * self.scale)
        hsv = cv2.cvtColor(road[:, self.cx-r:self.cx+r], cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, tuple(self.p['white_low']), tuple(self.p['white_high']))
        count, labels, stats, centroids = cv2.connectedComponentsWithStats(mask)
        for i in range(1, count):
            _, top, width, height, area = stats[i]
            if width < 1.9*r or height > .13*self.scale or top + height >= len(mask):
                continue
            depth = (self.cy - centroids[i, 1]) / self.scale
            if not .15 < depth < .70:
                continue
            # Reject side tapes on bends, chequered cells and large white patches.
            thickness = area / (width * self.scale)
            if abs(thickness - self.p['gate_line_width']) > .019:
                continue
            rows, cols = np.nonzero(labels == i)
            slope, intercept = np.polyfit(cols, rows, 1)
            if abs(slope) < .32 and np.std(rows - slope*cols) < .018*self.scale:
                return float((self.cy - intercept - slope*r) / self.scale)
        return None

    def _bands(self, bgr, distance):
        cx, cy, height = self.p['camera_xyz']
        pitch = self.p['camera_pitch']
        c, s = math.cos(pitch), math.sin(pitch)
        x = distance - cx
        dz = height - self.z
        if self.distortion.any():
            optical = np.stack((cy - self.y, dz*c - x*s, x*c + dz*s), axis=-1)
            uv, _ = cv2.projectPoints(optical.reshape(-1, 3), np.zeros(3), np.zeros(3),
                                      self.k, self.distortion)
            mapping = uv.reshape(*self.z.shape, 2).astype(np.float32)
            plane = cv2.remap(bgr, mapping, None, cv2.INTER_NEAREST)
        else:
            # Gazebo pinhole camera. Avoid building a full projection Jacobian
            # on each frame, especially when the simulation is falling behind.
            depth = np.maximum(x*c + dz*s, .001)
            u = self.k[0, 2] + self.k[0, 0] * (cy - self.y) / depth
            v = self.k[1, 2] + self.k[1, 1] * (dz*c - x*s) / depth
            plane = cv2.remap(bgr, u.astype(np.float32), v.astype(np.float32),
                              cv2.INTER_NEAREST)
        hue, sat, value = cv2.split(cv2.cvtColor(plane, cv2.COLOR_BGR2HSV))
        red = ((hue <= 12) | (hue >= 168)) & (sat >= 85) & (value >= 90)
        # In the shade the Gazebo shaft is grey (V ~131). Require low
        # saturation for these darker pixels to distinguish them from sky.
        white = ((sat < 80) & (value > 160)) | ((sat < 30) & (value >= 105))
        return red, white

    def flag_line(self, bgr, front_range):
        """Back up faded paint with a lidar return confirmed by a striped flag."""
        if front_range is None:
            return None
        # Only the flag reaches the scan plane. Near the centre of the lane
        # the slant range to it exceeds the longitudinal depth by about 1 cm.
        distance = front_range + self.p['laser_x']
        if not .50 < distance < .90:
            return None
        red, white = self._bands(bgr, distance)
        central = abs(self.y[0]) < .20
        stripes = red[10:35, central]
        runs = (stripes[1:] & ~stripes[:-1]).sum(axis=0)
        if np.count_nonzero((runs >= 3) & (white[10:35, central].sum(axis=0) >= 5)) >= 4:
            return distance - self.p['gate_line_to_arm']
        return None

    def arm(self, bgr, distance):
        """Classify the arm at the expected depth using its red and white bands."""
        if distance <= self.p['camera_xyz'][0] + .02:
            return 'unknown'
        red, white = self._bands(bgr, distance)
        # A lowered boom crosses the driving corridor at Z=50 mm. The striped
        # flag at its tip can also be visible when the thin arm is hard to see.
        corridor = abs(self.y[0]) <= self.p['body_half_width'] + self.p['body_margin']
        if np.count_nonzero(red[4:34, corridor]) >= 5:
            return 'closed'
        # A raised boom has two red bands at roughly 95 and 185 mm above
        # ground, on the same vertical white shaft beside the lane.
        lower = red[14:25].sum(axis=0)
        upper = red[31:44].sum(axis=0)
        shaft = white[24:32].sum(axis=0)
        aligned = (lower >= 2) & (upper >= 2) & (shaft >= 3)
        if np.count_nonzero(aligned & (abs(self.y[0]) > .14)) >= 2:
            return 'open'
        # At full lift the flag rotates 90 degrees. Its five stripes now run
        # across the image at Z ~383 mm, extending outwards from the shaft.
        # Use this larger target when a narrow shaft band is lost in shadow.
        for sign in (-1, 1):
            lateral = sign * self.y[0]
            base = lateral[(lower >= 2) & (lateral > .14)]
            if not base.size:
                continue
            outside = lateral >= np.median(base) - .01
            stripes = red[69:85, outside]
            runs = (stripes[:, 1:] & ~stripes[:, :-1]).sum(axis=1)
            gaps = white[69:85, outside].sum(axis=1)
            if np.count_nonzero((runs >= 4) & (gaps >= 5)) >= 3:
                return 'open'
        return 'unknown'


class Gate:
    """Brake before the line and resume only on fresh evidence of a raised arm."""

    def __init__(self, params):
        self.p = params
        if not (.05 <= params['gate_stop_gap'] <= .35 and params['gate_open_frames'] >= 2
                and params['gate_line_width'] > 0 and params['gate_line_to_arm'] > 0):
            raise ValueError('Invalid gate parameters')
        self.stop_offset = (params['body_front'] + params['gate_line_width']/2
                            + params['gate_stop_gap'])
        self.lines = deque(maxlen=5)
        self.phase = 'search'
        self.arm = 'unknown'
        self.clearance = 'unknown'
        self.clear_count = 0
        self.last_scan = None
        self.open_count = 0
        self.last_frame = None
        self.stop_stamp = None

    def distance(self, travel):
        """Distance from the drive axle to the boom along the lane."""
        return median(self.lines) - travel + self.p['gate_line_to_arm']

    def reset_confirmation(self):
        """Require new confirmation before release, preserving the last scan result."""
        self.open_count = self.clear_count = 0

    def observe_scan(self, stamp, travel, scan):
        """Count independent scans only after the stop has been confirmed."""
        if self.phase in ('search', 'done'):
            return
        if self.last_scan is not None:
            if stamp <= self.last_scan:
                return
            if stamp - self.last_scan > self.p['scan_timeout']:
                self.clear_count = 0
        self.last_scan = stamp
        self.clearance = gate_clearance(scan, self.distance(travel), self.p)
        if self.phase == 'waiting' and stamp > self.stop_stamp and self.clearance == 'clear':
            self.clear_count += 1
        else:
            self.clear_count = 0

    def observe_image(self, detector, stamp, travel, bgr, road, front_range):
        """Locate the gate in the road image, then inspect the arm in the raw frame."""
        line = detector.stop_line(road) if self.phase in ('search', 'approach') else None
        if line is None and self.phase == 'search':
            line = detector.flag_line(bgr, front_range)
        arm = 'unknown'
        if self.lines:
            arm = detector.arm(bgr, self.distance(travel))
        self.observe(stamp, travel, line, arm)

    def observe(self, stamp, travel, line, arm):
        """Record one image, with travelled distance at its acquisition time."""
        if self.phase == 'done':
            return
        if self.last_frame is None or not 0 < stamp - self.last_frame <= self.p['camera_timeout']:
            self.open_count = 0
            if self.phase == 'search':
                self.lines.clear()
        self.last_frame = stamp
        if self.phase in ('search', 'approach'):
            if line is not None:
                target = travel + line
                if self.lines and abs(target - median(self.lines)) > .06:
                    if self.phase == 'search':
                        self.lines.clear()
                    else:
                        target = None
                if target is not None:
                    self.lines.append(target)
            elif self.phase == 'search':
                self.lines.clear()
            if len(self.lines) >= 3:
                self.phase = 'approach'
        self.arm = arm
        if self.phase == 'waiting' and arm == 'open' and stamp > self.stop_stamp:
            self.open_count += 1
        else:
            self.open_count = 0

    def command(self, speed, travel, velocity, odom_stamp):
        """Limit the normal lap command. The judge's delay is not a drive timer."""
        if self.phase in ('search', 'done'):
            return speed, 'lap'
        distance = self.distance(travel)
        if self.phase == 'approach':
            remaining = median(self.lines) - travel - self.stop_offset
            if remaining > .012:
                decel = self.p['brake_decel']
                delay = decel * self.p['reaction_time']
                limit = math.sqrt(delay**2 + 2 * decel * remaining) - delay
                return min(speed, limit), 'gate_approach'
            self.phase = 'stopping'
            self.stop_stamp = odom_stamp
        if self.phase == 'stopping':
            if abs(velocity) > .01 or odom_stamp <= self.stop_stamp:
                return 0., 'gate_stopping'
            self.stop_stamp = odom_stamp
            self.phase = 'waiting'
        if self.phase == 'waiting':
            if self.open_count < self.p['gate_open_frames'] or self.clear_count < 2:
                closed = self.arm == 'closed' or (
                    self.arm == 'unknown' and self.clearance == 'flag')
                return 0., 'gate_waiting' if closed else 'gate_verifying'
            self.phase = 'passing'
        if distance < -self.p['body_rear'] - .04:
            self.phase = 'done'
            return speed, 'lap'
        # The raised shaft leaves the camera's field of view at close range.
        if ((distance > .32 and self.arm != 'open')
                or (distance > .10 and (self.arm == 'closed' or self.clearance != 'clear'))):
            self.phase = 'stopping'
            self.stop_stamp = odom_stamp
            self.reset_confirmation()
            return 0., 'gate_stopping'
        return speed, 'gate_passing'
