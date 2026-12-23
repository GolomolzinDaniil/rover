"""Stop-line geometry, boom recognition and interlocks at the crossing."""

from pathlib import Path

import cv2
import numpy as np
import pytest
from rover_control.gate import Gate, GateDetector
from rover_control.vision import LaneDetector
import yaml


ROOT = Path(__file__).resolve().parent.parent
PARAMS = yaml.safe_load((ROOT / 'config/lane.yaml').read_text())['drive_course']['ros__parameters']
K = [203.86246, 0, 320, 0, 203.86248, 240, 0, 0, 1]
LANE = LaneDetector(K, [0.] * 5, PARAMS)
DETECTOR = GateDetector(LANE, PARAMS)


def frame(angle):
    return cv2.imread(str(ROOT / 'test' / 'frames' / f'gate_{angle}.png'))


@pytest.mark.parametrize('angle, arm', [(0, 'closed'), (60, 'unknown'), (90, 'open')])
def test_gazebo_gate_at_stop(angle, arm):
    bgr = frame(angle)
    assert DETECTOR.arm(bgr) == arm
    assert DETECTOR.stop_line(LANE.detect(bgr).road) == pytest.approx(.25, abs=.005)


def test_visible_flag_before_the_line_is_in_range_does_not_start_braking():
    # At 1.23 m the closest forward laser return is the traffic light on
    # the adjoining lane. Its range used to give a fictitious stop line.
    gate = Gate(PARAMS)
    bgr = frame('far')
    road = LANE.detect(bgr).road
    assert DETECTOR.arm(bgr) == 'closed'
    assert DETECTOR.stop_line(road) is None
    for i in range(6):
        gate.observe_image(DETECTOR, i*.1, 14. + i*.01, bgr, road)
        assert gate.command(.1, 14. + i*.01, .1, i*.1) == (.1, 'lap')
    assert not gate.lines


def test_ignore_pole_and_require_an_intact_clear_crop():
    bgr = frame(90)
    x0, y0, x1, y1 = DETECTOR.flag_box(640, 480)
    bgr[:, 390:] = 0  # No visible pole or raised flag.
    assert DETECTOR.arm(bgr) == 'open'
    bgr[y0:y1, x0:x1] = 0
    assert DETECTOR.arm(bgr) == 'unknown'
    bgr[y0:y1, x0:x1] = 255
    assert DETECTOR.arm(bgr) == 'unknown'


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


@pytest.mark.parametrize('shift', [-22, 0, 22])
def test_flag_shift_and_image_resolution(shift):
    image = np.roll(frame(0), shift, axis=1)
    assert DETECTOR.arm(image) == 'closed'
    assert DETECTOR.arm(cv2.resize(image, (320, 240))) == 'closed'


def stopped_gate(arm='closed'):
    gate = Gate(PARAMS)
    for i in range(3):
        gate.observe(i * .1, 14. + .01*i, .5 - .01*i, arm)
    assert gate.command(.1, 14.1, .1, 1.) == (.1, 'gate_approach')
    # Losing sight of the line near the bumper must not lose the stop.
    gate.observe(2., 14.25, None, arm)
    assert gate.command(.1, 14.25, .1, 2.) == (.1, 'gate_approach')
    assert gate.command(.1, 14.31, .08, 2.6) == (0., 'gate_stopping')
    assert gate.command(.1, 14.31, 0., 2.6) == (0., 'gate_stopping')
    status = 'gate_waiting' if arm == 'closed' else 'gate_verifying'
    assert gate.command(.1, 14.31, 0., 2.7) == (0., status)
    gap = .19 - PARAMS['body_front'] - PARAMS['gate_line_width']/2
    assert gap == pytest.approx(PARAMS['gate_stop_gap'], abs=.012)
    return gate


def test_no_release_by_timer_missing_arm_or_stale_images():
    gate = stopped_gate()
    for t, arm in [(12., 'closed'), (20., 'unknown'), (20.1, 'open'), (20.2, 'open'),
                   (20.3, 'open'), (21., 'open'), (21.1, 'unknown'), (21.2, 'open')]:
        gate.observe(t, 14.31, None, arm)
        for _ in range(5):
            assert gate.command(.1, 14.31, 0., t)[0] == 0.


def test_clear_crop_alone_does_not_prove_flag_disappeared():
    gate = stopped_gate('unknown')
    for i in range(10):
        gate.observe(3. + .1*i, 14.31, None, 'open')
        assert gate.command(.1, 14.31, 0., 3. + .1*i)[0] == 0.


def test_reclose_and_resume_then_clear_rear():
    gate = stopped_gate()
    for start, travel in [(3., 14.31), (5., 14.35)]:
        for i in range(PARAMS['gate_open_frames']):
            t = start + i*.1
            bgr = frame(90)
            gate.observe_image(DETECTOR, t, travel, bgr, LANE.detect(bgr).road)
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
