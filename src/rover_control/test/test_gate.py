"""Stop-line geometry, boom recognition and interlocks at the crossing."""

from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from rover_control.gate import Gate, gate_clearance, GateDetector
from rover_control.vision import LaneDetector
import yaml


ROOT = Path(__file__).resolve().parent.parent
PARAMS = yaml.safe_load((ROOT / 'config/lane.yaml').read_text())['drive_course']['ros__parameters']
K = [203.86246, 0, 320, 0, 203.86248, 240, 0, 0, 1]
LANE = LaneDetector(K, [0.] * 5, PARAMS)
DETECTOR = GateDetector(LANE, K, [0.] * 5, PARAMS)
RED = (38, 38, 220)


def gate_scan(angle):
    # Forward returns from Gazebo GpuRays, 630 mm from the axle to the boom.
    ranges = np.full(720, np.inf)
    if angle == 0:
        ranges[12:20] = [.7635, .7642, .7649, .7656, .7672, .7681, .7690, .7699]
    elif angle == 60:
        ranges[693:696] = [.7738, .7725, .7774]
    elif angle == 90:
        ranges[685:687] = [.7891, .7967]
    return SimpleNamespace(ranges=ranges, angle_min=-np.pi, angle_increment=2*np.pi/719,
                           range_min=.05, range_max=12.)


@pytest.mark.parametrize('angle, arm, clearance', [
    (0, 'closed', 'flag'), (60, 'unknown', 'clear'), (90, 'open', 'clear')])
def test_gazebo_gate_at_stop(angle, arm, clearance):
    # OGRE2 renders of autorace_2026.sdf. The shaded white shaft is V=131.
    bgr = cv2.imread(str(ROOT / 'test' / 'frames' / f'gate_{angle}.png'))
    assert DETECTOR.arm(bgr, .63) == arm
    assert gate_clearance(gate_scan(angle), .63, PARAMS) == clearance
    assert DETECTOR.stop_line(LANE.detect(bgr).road) == pytest.approx(.25, abs=.005)


def test_lidar_rejects_missing_beams_and_objects_beyond_normal_stop_range():
    scan = gate_scan(90)
    scan.ranges[2] = np.nan
    assert gate_clearance(scan, .63, PARAMS) == 'unknown'
    scan.ranges[2] = .58
    assert gate_clearance(scan, .63, PARAMS) == 'blocked'


def test_raised_flag_confirms_lift_if_upper_band_is_obscured():
    bgr = cv2.imread(str(ROOT / 'test' / 'frames' / 'gate_90.png'))
    bgr[150:180] = 0
    assert DETECTOR.arm(bgr, .63) == 'open'
    bgr[:150] = 0
    assert DETECTOR.arm(bgr, .63) == 'unknown'


def test_transverse_line_distance():
    road = np.zeros((*LANE.map.shape[:2], 3), np.uint8)
    cx, cy = LANE.origin
    row = cy - round(.45 * LANE.SCALE)
    cv2.line(road, (cx-32, row-4), (cx+32, row+4), (245, 245, 245), 6)
    assert DETECTOR.stop_line(road) == pytest.approx(.45, abs=.005)
    road[:, cx+8:] = 0
    assert DETECTOR.stop_line(road) is None


@pytest.mark.parametrize('name', ['start', 'brake', 'bumps', 'bend', 'zig', 'offset'])
def test_no_gate_in_other_camera_frames(name):
    bgr = cv2.imread(str(ROOT / 'test' / 'frames' / (name + '.png')))
    assert DETECTOR.stop_line(LANE.detect(bgr).road) is None
    assert DETECTOR.flag_line(bgr, .77) is None


@pytest.mark.parametrize('shift', [-20, 0, 20])
def test_positive_evidence_of_open_arm(shift):
    # Camera view of the shaft at 63 cm, with a small lateral displacement.
    bgr = np.zeros((480, 640, 3), np.uint8)
    assert DETECTOR.arm(bgr, .63) == 'unknown'
    x = 403 + shift
    cv2.line(bgr, (x-1, 219), (x+3, 155), (240, 240, 240), 4)
    bgr[196:208, x-2:x+3] = RED
    assert DETECTOR.arm(bgr, .63) == 'unknown'
    bgr[161:173, x-15:x-10] = RED
    assert DETECTOR.arm(bgr, .63) == 'unknown'
    bgr[161:173, x+1:x+6] = RED
    assert DETECTOR.arm(bgr, .63) == 'open'
    # A horizontal arm in the lane takes precedence over a striped pole.
    bgr[216:222, 347:359] = RED
    assert DETECTOR.arm(bgr, .63) == 'closed'


def test_flag_needs_both_lidar_and_stripes():
    bgr = np.zeros((480, 640, 3), np.uint8)
    bgr[174:219, 271:290] = 240
    assert DETECTOR.flag_line(bgr, .77) is None
    for row in range(175, 218, 9):
        bgr[row:row+4, 271:290] = RED
    assert DETECTOR.arm(bgr, .63) == 'closed'
    assert DETECTOR.flag_line(bgr, None) is None
    assert DETECTOR.flag_line(bgr, .77) == pytest.approx(.25, abs=.015)


def stopped_gate():
    gate = Gate(PARAMS)
    for i in range(3):
        gate.observe(i * .1, 14. + .01*i, .5 - .01*i, 'closed')
    assert gate.command(.1, 14.1, .1, 1.) == (.1, 'gate_approach')
    # The stripe drops out. Track the same stop using the axle displacement.
    gate.observe(2., 14.25, None, 'closed')
    assert gate.command(.1, 14.25, .08, 2.) == (0., 'gate_stopping')
    assert gate.command(.1, 14.25, 0., 2.) == (0., 'gate_stopping')
    assert gate.command(.1, 14.25, 0., 2.1) == (0., 'gate_waiting')
    gap = .25 - PARAMS['body_front'] - PARAMS['gate_line_width']/2
    assert gap == pytest.approx(PARAMS['gate_stop_gap'], abs=.012)
    return gate


def test_no_release_by_timer_missing_arm_or_stale_images():
    gate = stopped_gate()
    for t, arm in [(12., 'closed'), (20., 'unknown'), (20.1, 'open'), (20.2, 'open'),
                   (20.3, 'open'), (21., 'open'), (21.1, 'unknown'), (21.2, 'open')]:
        gate.observe_scan(t, 14.25, gate_scan(90))
        gate.observe(t, 14.25, None, arm)
        for _ in range(5):
            assert gate.command(.1, 14.25, 0., t)[0] == 0.


def test_both_sensors_must_confirm_and_lidar_can_stop_crossing():
    gate = stopped_gate()
    for i in range(6):
        t = 3. + .1*i
        gate.observe(t, 14.25, None, 'open')
        gate.observe_scan(t, 14.25, gate_scan(0))
        assert gate.command(.1, 14.25, 0., t)[0] == 0.
    gate.observe_scan(3.6, 14.25, gate_scan(90))
    gate.observe_scan(3.6, 14.25, gate_scan(90))
    assert gate.command(.1, 14.25, 0., 3.6)[0] == 0.
    gate.observe_scan(3.7, 14.25, gate_scan(90))
    assert gate.command(.1, 14.25, 0., 3.7) == (.1, 'gate_passing')
    gate.observe_scan(3.8, 14.26, gate_scan(0))
    assert gate.command(.1, 14.26, .1, 3.8) == (0., 'gate_stopping')


def test_reclose_and_resume_then_clear_rear():
    gate = stopped_gate()
    for start, travel in [(3., 14.25), (5., 14.35)]:
        for i in range(PARAMS['gate_open_frames']):
            t = start + i*.1
            gate.observe_scan(t, travel, gate_scan(90))
            gate.observe(t, travel, None, 'open')
            speed, status = gate.command(.1, travel, 0., t)
            if i < PARAMS['gate_open_frames'] - 1:
                assert speed == 0.
        assert (speed, status) == (.1, 'gate_passing')
        if start == 3.:
            gate.observe(4., 14.35, None, 'closed')
            assert gate.command(.1, 14.35, .1, 4.) == (0., 'gate_stopping')
            assert gate.command(.1, 14.35, 0., 4.1) == (0., 'gate_waiting')
    gate.observe(11., 14.8, None, 'unknown')
    assert gate.command(.1, 14.8, .1, 11.) == (.1, 'gate_passing')
    assert gate.command(.1, 15.15, .1, 15.) == (.1, 'lap')
    assert gate.phase == 'done'
