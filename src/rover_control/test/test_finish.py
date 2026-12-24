"""Finish detection, drive-axle crossing and latched standstill after one lap."""

from pathlib import Path

import cv2
import pytest
from rover_control.markers import Markers
from rover_control.race import Race
from rover_control.vision import LaneDetector
import yaml


ROOT = Path(__file__).resolve().parent.parent
PARAMS = yaml.safe_load((ROOT / 'config/lane.yaml').read_text())['drive_course']['ros__parameters']


def test_finish_on_exit_from_hairpin():
    # Camera render from the final bend, about 35 cm before the strip centre.
    frame = cv2.imread(str(ROOT / 'test' / 'frames' / 'finish.png'))
    k = [203.86246, 0, 320, 0, 203.86248, 240, 0, 0, 1]
    detector = LaneDetector(k, [0.] * 5, PARAMS)
    lane = detector.detect(frame)
    assert lane.error is not None
    assert Markers(detector, PARAMS).finish(lane.road) == pytest.approx(.35, abs=.035)


def approach():
    race = Race(PARAMS)
    race.phase = 'lap'
    race.travel = 17.
    for i in range(2):
        stamp = 1. + i*.1
        race.odometry(stamp, .01*i, 0., .1)
        race.observe(stamp, distance=.35 - .01*i)
        assert race.command(stamp, None)[1] == ('lap' if i == 0 else 'finishing')
    return race


def test_cross_before_stopping_and_ignore_next_green():
    race = approach()
    # No new marker observations once it passes below the camera.
    for i in range(2, 64):
        t = 1. + i*.1
        race.odometry(t, i*.01, 0., .1)
        speed, state = race.command(t, None)
        assert 0. < speed <= PARAMS['speed']
        if i < 35:
            assert state == 'finishing'
        elif i > 35:
            assert state == 'finish_crossed'

    race.odometry(7.4, .64, 0., .08)
    assert race.command(7.4, None) == (0., 'finish_stopping')
    assert race.command(7.41, None) == (0., 'finish_stopping')
    race.odometry(7.5, .646, 0., .04)
    assert race.command(7.5, None) == (0., 'finish_stopping')
    race.odometry(7.6, .648, 0., 0.)
    assert race.command(7.6, None) == (0., 'finished')
    for i in range(5):
        t = 8. + i*.1
        race.odometry(t, .648, 0., 0.)
        race.observe(t, light='green', on_green=True, distance=.5)
        assert race.command(t, None) == (0., 'finished')


def test_finish_keeps_sensor_stops_and_does_not_time_out_into_motion():
    race = approach()
    race.odometry(4.7, .37, 0., .1)
    assert race.command(4.7, None)[1] == 'finish_crossed'
    assert race.command(4.71, 'obstacle') == (0., 'obstacle')
    assert race.command(5., None) == (0., 'stale_odom')
    race.odometry(6., .38, 0., 0.)
    assert race.command(6., 'lost_lane') == (0., 'lost_lane')
    assert race.command(6., None) == (PARAMS['speed'], 'finish_crossed')
