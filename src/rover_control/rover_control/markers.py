"""Read the start light in the camera and transverse markers on the ground."""

import cv2
import numpy as np


def traffic_light(bgr, roi):
    """Find small bright lamps in a dark housing, above the road."""
    h, w = bgr.shape[:2]
    x0, y0, x1, y1 = np.rint(np.array(roi) * [w, h, w, h]).astype(int)
    hsv = cv2.cvtColor(bgr[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    hue, sat, value = cv2.split(hsv)
    bright = (value >= 160) & (sat >= 75)
    # An unlit lens still has colour. Require an illuminated core and a dark
    # surround. At the Gazebo start a lamp is only about 4 pixels across.
    for color, pixels in (
        ('red', (hue < 11) | (hue > 169)),
        ('yellow', (hue >= 11) & (hue <= 36)),
        ('green', (hue >= 40) & (hue <= 92)),
    ):
        mask = (bright & pixels).astype(np.uint8)
        stats = cv2.connectedComponentsWithStats(mask)[2]
        for x, y, width, height, area in stats[1:]:
            size = max(width, height)
            if area < 3 or size > w * .06 or min(width, height) < size * .4:
                continue
            pad = max(2, size // 2)
            patch = value[max(y-pad, 0):y+height+pad, max(x-pad, 0):x+width+pad]
            if np.mean(patch < 100) > .48:
                return color
    return 'unknown'


class Markers:
    """Measure distances in the existing lane detector's top-down image."""

    def __init__(self, detector, params):
        self.p = params
        self.cx, self.cy = detector.origin
        self.scale = detector.SCALE
        # Sample both rows of the chequered strip at many possible angles.
        # Its cells are 36 mm along the road and 53 mm across.
        slopes = np.arange(-.65, .66, .05)[:, None, None, None]
        centres = np.arange(.18, .56, .005)[None, :, None, None]
        side = np.arange(-.12, .121, .005)
        self.cols = self.cx + np.rint(side * self.scale).astype(int)
        depth = centres + slopes * side + np.array([-.018, .018])[None, None, :, None]
        self.rows = self.cy - np.rint(depth * self.scale).astype(int)
        self.centres = centres.ravel()

    def green_profile(self, hsv):
        """Fraction of the central 20 cm covered by green at each depth."""
        green = cv2.inRange(hsv, tuple(self.p['green_low']), tuple(self.p['green_high']))
        return (green[:, self.cx-20:self.cx+20] > 0).mean(axis=1)

    def acceleration(self, road):
        """Return presence of green ahead and distance to the striped zone centre."""
        hsv = cv2.cvtColor(road, cv2.COLOR_BGR2HSV)
        green = self.green_profile(hsv)
        # Look far enough ahead for a robot starting just behind the line.
        near = green[self.cy-76:self.cy-34].mean() > .5
        yellow = cv2.inRange(hsv, tuple(self.p['yellow_low']), tuple(self.p['yellow_high']))
        bars = (yellow[:, self.cx-25:self.cx+25] > 0).mean(axis=1) > .45
        # Use the green-to-brown boundary, confirmed by transverse yellow
        # stripes. Ignore the longitudinal lane tapes and isolated yellow signs.
        edges = np.flatnonzero((green[:-1] < .5) & (green[1:] >= .5))
        for row in edges:
            if row < 30 or row + 8 >= len(green) or green[row+1:row+9].mean() < .75:
                continue
            # Stripe centres at 46 and 109 mm, sampled at 5 mm per pixel.
            strip = bars[row-29:row+1][::-1]
            if strip[6:14].any() and strip[18:27].any() and not strip[14:18].all():
                return near, (self.cy - row) / self.scale + .18
        return near, None

    def finish(self, road):
        """Find alternating white checks across the lane, followed by green."""
        hsv = cv2.cvtColor(road, cv2.COLOR_BGR2HSV)
        green = self.green_profile(hsv)
        if np.count_nonzero(green > .55) < 8:
            return None
        white = cv2.inRange(hsv, tuple(self.p['white_low']), tuple(self.p['white_high']))
        values = white[self.rows.clip(0, len(road)-1), self.cols] > 0
        a, b = values[:, :, 0], values[:, :, 1]
        # Opposite colours along the track and every ~53 mm across it.
        score = (a != b).mean(axis=-1) + (a[:, :, 10:] != a[:, :, :-10]).mean(axis=-1)
        i, j = np.unravel_index(score.argmax(), score.shape)
        if score[i, j] > 1.48:
            return float(self.centres[j])
        return None
