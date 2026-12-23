"""Estimate path curvature from coloured tape in a calibrated RGB image."""

from math import cos, sin, tan

import cv2
import numpy as np


class LaneDetector:
    """Sample ground arcs ahead of the wheel axle in the camera image."""

    def __init__(self, model):
        """Project ground points once using the dimensions of robocar.urdf.xacro."""
        self.width = model['camera_width']
        self.height = model['camera_height']
        f = self.width / (2 * tan(model['camera_hfov_rad'] / 2))
        cx, cy, cz = map(float, model['camera_xyz'].split())
        cz += model['wheel_radius']
        _, pitch, _ = map(float, model['camera_rpy'].split())
        c, s = cos(pitch), sin(pitch)

        def project(x, y):
            depth = c * (x - cx) + s * cz
            u = (self.width - 1) / 2 - f * (y - cy) / depth
            v = (self.height - 1) / 2 + f * (c * cz - s * (x - cx)) / depth
            return u.astype(np.float32), v.astype(np.float32)

        # X forward, Y left. Each row samples one radius, right to left.
        self.radius = np.linspace(0.45, 0.62, 18)[:, None]
        angle = np.linspace(-0.94, 0.94, 321)
        self.y = self.radius * np.sin(angle)
        self.arcs = project(self.radius * np.cos(angle), self.y)
        self.finish_patch = project(*np.meshgrid(np.linspace(0.18, 0.28, 16),
                                                 np.linspace(-0.10, 0.10, 21)))

    def _curvatures(self, mask, offset):
        # The boundary at signed offset d from a circular trajectory of radius
        # R satisfies x² + (y-R)² = (R-d)². Solve for curvature 1/R.
        hits = (mask > 0) & (self.y * np.sign(offset) > -0.07)
        rows = np.count_nonzero(hits, axis=1)
        good = (rows >= 3) & (rows <= 45)
        y = (hits * self.y).sum(axis=1)[good] / rows[good]
        return 2 * (y - offset) / (self.radius[good, 0] ** 2 - offset ** 2)

    def detect(self, frame):
        """Return curvature in 1/m, finish-zone flag and diagnostic tape image."""
        if frame.shape[:2] != (self.height, self.width):
            raise ValueError('Camera resolution differs from robocar_params.yaml')
        samples = cv2.remap(frame, *self.arcs, cv2.INTER_LINEAR)
        hsv = cv2.cvtColor(samples, cv2.COLOR_BGR2HSV)
        white = cv2.inRange(hsv, (0, 0, 200), (179, 65, 255))
        yellow = cv2.inRange(hsv, (14, 115, 145), (40, 255, 255))
        estimates = np.concatenate((self._curvatures(white, -0.34),
                                    self._curvatures(yellow, 0.34)))
        curvature = None
        if estimates.size >= 6:
            curvature = float(np.clip(np.median(estimates), -3.2, 3.2))

        patch = cv2.remap(frame, *self.finish_patch, cv2.INTER_LINEAR)
        green = cv2.inRange(cv2.cvtColor(patch, cv2.COLOR_BGR2HSV),
                            (65, 90, 60), (98, 255, 255))
        on_green = np.count_nonzero(green) > 0.60 * green.size
        debug = cv2.bitwise_and(samples, samples, mask=white | yellow)
        return curvature, on_green, cv2.flip(debug, -1)
