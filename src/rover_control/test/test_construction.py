"""Closed-loop checks with ray-cast LaserScan data, no Gazebo or ROS graph."""

import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from rover_control.construction import Slalom
from rover_control.control import front_range
import yaml


PARAMS = yaml.safe_load(
    (Path(__file__).resolve().parents[1] / 'config' / 'lane.yaml').read_text()
)['drive_course']['ros__parameters']


def boxes(side):
    return np.array([[0., side*.188], [.49, -side*.188], [.98, side*.188]])


def scan_at(pose, centres, rng):
    """Intersect 720 rays with the three rectangles, including occlusion and noise."""
    x, y, yaw = pose
    origin = np.array([x - .13*math.cos(yaw), y - .13*math.sin(yaw)])
    angles = yaw + np.linspace(0, math.tau, 720)
    rays = np.column_stack([np.cos(angles), np.sin(angles)])
    rays[abs(rays) < 1e-9] = 1e-9
    a = (centres - [.0425, .09] - origin)[:, None, :] / rays
    b = (centres + [.0425, .09] - origin)[:, None, :] / rays
    near = np.minimum(a, b).max(axis=2)
    far = np.maximum(a, b).min(axis=2)
    ranges = np.where((near > 0) & (near < far), near, np.inf).min(axis=0)
    ranges += rng.normal(0, .008, len(angles))
    return SimpleNamespace(angle_min=-math.pi, angle_increment=math.tau / 719,
                           range_min=.05, range_max=12., ranges=ranges)


def check_clearance(pose, centres):
    """Test the whole body against the tape and boxes on four separating axes."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx = x - .0735*c - centres[:, 0]
    dy = y - .0735*s - centres[:, 1]
    half_length = .1395*abs(c) + .11025*abs(s)
    half_width = .1395*abs(s) + .11025*abs(c)
    assert abs(y - .0735*s) + half_width < .325
    separation = np.maximum.reduce([
        abs(dx) - .0425 - half_length,
        abs(dy) - .09 - half_width,
        abs(dx*c + dy*s) - .1395 - .0425*abs(c) - .09*abs(s),
        abs(-dx*s + dy*c) - .11025 - .0425*abs(s) - .09*abs(c),
    ])
    assert separation.min() > .03


@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('drift', [0., .04])
def test_alternating_blocks(side, drift):
    rng = np.random.default_rng(42)
    slalom = Slalom(PARAMS)
    pose = np.array([-.41, .035, -.2])
    centres = boxes(side)
    # The simulated scan and clearance use the true pose. The controller sees
    # only odometry, which can overestimate progress by 4 cm per metre.
    odom = pose.copy()
    states = set()
    for i in range(1500):
        if i % 4 == 0:  # 10 Hz lidar, 40 Hz controller
            scan = scan_at(pose, centres, rng)
            distance = slalom.update(scan, odom, front_range(scan, math.pi, .52))
            assert distance is not None and distance >= .35
            if slalom.done:
                break
        check_clearance(pose, centres)
        speed, rate = PARAMS['speed'], 0.
        if slalom.active:
            speed, rate, state = slalom.command(odom)
            states.add(state)
            assert 0 < speed <= .065 and abs(rate) <= .300001
        pose[2] += rate / 40
        step = speed / 40 * np.array([math.cos(pose[2]), math.sin(pose[2])])
        pose[:2] += step
        odom[2] = pose[2]
        odom[:2] += (1 + drift) * step
    assert slalom.done and not slalom.active
    assert pose[0] > 1.25 and abs(pose[1]) < .035
    outer, middle = ('right', 'left') if side == 1 else ('left', 'right')
    assert states == {f'block_1_{outer}', f'block_2_{middle}', f'block_3_{outer}'}


def test_unexpected_obstacle_and_missing_scan():
    slalom = Slalom(PARAMS)
    pose = np.array([-.39, 0., 0.])
    rng = np.random.default_rng(5)
    for _ in range(4):
        scan = scan_at(pose, boxes(1)[:1], rng)
        slalom.update(scan, pose, front_range(scan, math.pi, .52))
    assert not slalom.active
    for _ in range(3):
        scan = scan_at(pose, boxes(1), rng)
        slalom.update(scan, pose, front_range(scan, math.pi, .52))
    assert slalom.active
    scan.ranges[0] = .31
    assert slalom.update(scan, pose, .31) == pytest.approx(.31)
    scan.ranges[0] = .21
    assert slalom.update(scan, pose, .21) == 0.
    assert 'footprint' in slalom.hazard
    # A point behind the axle, at the left rear corner, must also stop us.
    scan = scan_at(pose, boxes(1), rng)
    scan.ranges[240] = .135
    assert slalom.update(scan, pose, front_range(scan, math.pi, .52)) == 0.
    assert 'footprint' in slalom.hazard
    scan.ranges[:] = np.inf
    assert slalom.update(scan, pose, math.inf) is None
    assert slalom.update(scan, pose, None) is None
