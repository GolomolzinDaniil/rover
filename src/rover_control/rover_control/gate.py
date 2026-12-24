"""Measure the white stop line and watch the lowered flag in the camera."""

from collections import deque
import math
from statistics import median

import cv2
import numpy as np


class GateDetector:
    """Measure paint on the ground and inspect a crop of the original camera frame."""

    def __init__(self, detector, params):
        self.p = params
        self.cx, self.cy = detector.origin
        self.scale = detector.SCALE
        self.roi = np.asarray(params['gate_flag_roi'], float)
        left, top, right, bottom = self.roi
        if not (0 <= left < right <= 1 and 0 <= top < bottom <= 1):
            raise ValueError('Invalid gate_flag_roi')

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

    def flag_box(self, width, height):
        """Return the lowered flag's search rectangle at camera or debug resolution."""
        return np.rint(self.roi * [width, height, width, height]).astype(int)

    def arm(self, bgr):
        """Track the striped flag, ignoring the roadside post outside the crop."""
        h, w = bgr.shape[:2]
        left, top, right, bottom = self.flag_box(w, h)
        # Include space above the crop to veto a flag still swinging across
        # the lane. The standing pole and raised flag are farther to the right.
        end = min(w, right + round(.04*w))
        hue, sat, value = cv2.split(cv2.cvtColor(bgr[:bottom, left:end], cv2.COLOR_BGR2HSV))
        red = ((hue <= 12) | (hue >= 168)) & (sat >= 85) & (value >= 85)
        flag = red[top:, :right-left]
        runs = (flag[1:] & ~flag[:-1]).sum(axis=0)
        if np.count_nonzero(runs >= 3) >= max(3, round(.008*w)):
            return 'closed'
        # Residual red, including a partially lifted flag, is inconclusive.
        # A black or washed-out crop is not evidence of an empty lane.
        patch = value[top:, :right-left]
        if (np.count_nonzero(flag) >= max(3, flag.size * .001)
                or np.count_nonzero(red[:top]) >= max(5, red[:top].size * .002)
                or patch.std() < 10 or np.mean(patch < 15) > .25):
            return 'unknown'
        return 'open'


class Gate:
    """Stop at the painted line and wait for the previously seen flag to leave."""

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
        self.seen_closed = False
        self.open_count = 0
        self.last_frame = None
        self.stop_stamp = None

    def distance(self, travel):
        """Distance from the drive axle to the boom along the lane."""
        return median(self.lines) - travel + self.p['gate_line_to_arm']

    def reset_confirmation(self):
        """Require consecutive fresh images again after an interruption."""
        self.open_count = 0

    def observe_image(self, detector, stamp, travel, bgr, road):
        """Only the paint determines stopping distance. A side object can be closer."""
        line = detector.stop_line(road) if self.phase in ('search', 'approach') else None
        arm = detector.arm(bgr) if self.lines or line is not None else 'unknown'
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
        if self.phase in ('approach', 'stopping', 'waiting') and arm == 'closed':
            self.seen_closed = True
        if (self.phase == 'waiting' and self.seen_closed and arm == 'open'
                and stamp > self.stop_stamp):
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
            if self.open_count < self.p['gate_open_frames']:
                return 0., 'gate_waiting' if self.arm == 'closed' else 'gate_verifying'
            self.phase = 'passing'
        if distance < -self.p['body_rear'] - .04:
            self.phase = 'done'
            return speed, 'lap'
        # The flag crop moves out of view during passage. A returning
        # striped flag ahead still cancels the crossing.
        if distance > .10 and self.arm == 'closed':
            self.phase = 'stopping'
            self.stop_stamp = odom_stamp
            self.reset_confirmation()
            return 0., 'gate_stopping'
        return speed, 'gate_passing'
