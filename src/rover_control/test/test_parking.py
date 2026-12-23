"""Parking geometry, lidar confirmation, manoeuvre and stop interlocks."""

import math
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from rover_control.construction import rotation, Slalom
from rover_control.parking import divider, Parking
from rover_control.vision import LaneDetector
import yaml


ROOT = Path(__file__).resolve().parent.parent
P = yaml.safe_load((ROOT / 'config/lane.yaml').read_text())['drive_course']['ros__parameters']
K = [203.86246, 0, 320, 0, 203.86248, 240, 0, 0, 1]
LANE = LaneDetector(K, [0.] * 5, P)
ROAD = LANE.detect(cv2.imread(str(ROOT / 'test/frames/parking.png'))).road


def scan(pose, objects):
    """Sample lidar returns from 12 cm markers, including the rear scan seam."""
    ranges = np.full(720, np.inf)
    for obj in objects:
        x, y = (np.array(obj) - pose[:2]) @ rotation(pose[2]) - [P['laser_x'], 0.]
        bearing = math.atan2(y, x)
        distance = math.hypot(x, y)
        hits = np.cos(np.linspace(0., math.tau, 720) - bearing) > math.cos(.06 / distance)
        ranges[hits] = np.minimum(ranges[hits], distance - .06)
    return SimpleNamespace(angle_min=-math.pi, angle_increment=math.tau/719,
                           range_min=.05, range_max=12., ranges=ranges)


def approach(objects):
    slalom = Slalom(P)
    slalom.origin = np.array([-.19, 1.72])
    slalom.yaw = math.pi
    slalom.axes = rotation(slalom.yaw)
    slalom.done = True
    parking = Parking(P)
    start = (-1.57, 1.72, math.pi)
    pose = (-1.47, .026, -.06)
    for _ in range(3):
        parking.observe_scan(scan(start, objects), start, slalom, math.inf)
    for _ in range(3):
        parking.observe_image(ROAD, LANE, pose, slalom)
    assert parking.origin == pytest.approx([-.95, .04], abs=.025)
    assert parking.yaw == pytest.approx(0., abs=.03)
    return parking, pose, slalom


@pytest.mark.parametrize('occupied', [0, 1])
@pytest.mark.parametrize('side', [-1, 1])
def test_park_and_return(occupied, side):
    centres = [-1.22, -.68]
    objects = [(centres[occupied], .87), (-1.17, 1.72 + side*.188)]
    parking, pose, slalom = approach(objects)
    assert parking.prediction == 1 - occupied
    velocity = rate = 0.
    held = []
    phases = set()
    for i in range(800):
        stamp = i*.05
        parking.odometry(stamp, pose, velocity, rate)
        distance = parking.observe_scan(scan(pose, objects), pose, slalom, math.inf)
        assert distance > P['stop_range']
        velocity, override, state = parking.command(pose, slalom, velocity, rate, stamp)
        phases.add(state)
        if parking.phase == 'done':
            break
        x, y, yaw = pose
        if state == 'parking_hold':
            assert velocity == override == 0.
            assert abs(x - centres[1 - occupied]) < .04
            assert .71 < y < 1.04 and abs(yaw - math.pi/2) < .04
            held.append(stamp)
        if velocity < 0:
            assert held and stamp - held[0] >= 2.
        rate = -2*yaw if override is None else override
        pose = x + .05*velocity*math.cos(yaw), y + .05*velocity*math.sin(yaw), yaw + .05*rate
    assert parking.phase == 'done' and abs(pose[1] - .04) < .04 and abs(pose[2]) < .05
    assert {'parking_enter', 'parking_reverse', 'parking_rejoin'} <= phases
    assert held[-1] - held[0] >= 2.


@pytest.mark.parametrize('objects', [[], [(-1.22, .87), (-.68, .87)], [(-.68, .87)]])
def test_missing_ambiguous_or_changed_marker_stops(objects):
    parking, pose, slalom = approach([(-1.22, .87)])
    for _ in range(4):
        parking.observe_scan(scan(pose, objects), pose, slalom, math.inf)
        assert parking.command(pose, slalom, 0., 0., 1.) == (0., None, 'parking_check')


def test_require_blue_and_white_marking():
    assert divider(np.zeros_like(ROAD), LANE) is None
    mono = cv2.cvtColor(cv2.cvtColor(ROAD, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
    assert divider(mono, LANE) is None


def test_hold_resets_on_motion_or_corner_outside_and_reverse_requires_clear_rear():
    parking, _, slalom = approach([(-1.22, .87)])
    parking.phase = 'hold'
    parking.pivot = .27
    pose = (-.68, .9, math.pi/2)
    parking.odometry(1., pose, 0., 0.)
    assert parking.still_since == 1.
    parking.odometry(3., pose, 0., .05)
    assert parking.still_since is None
    parking.odometry(4., (-.68, .65, math.pi/2), 0., 0.)
    assert parking.still_since is None
    parking.odometry(5., pose, 0., 0.)
    assert parking.command(pose, slalom, 0., 0., 6.9)[2] == 'parking_hold'
    parking.phase = 'reverse'
    blocked = scan(pose, [(-.68, .5)])
    assert parking.observe_scan(blocked, pose, slalom, math.inf) < P['stop_range']
    blocked.ranges[270:450] = np.nan
    assert parking.observe_scan(blocked, pose, slalom, math.inf) is None
