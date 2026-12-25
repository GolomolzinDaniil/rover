"""Record both Pixhawk wheel distances over USB during a manual bench check."""
import argparse
import csv
import math
from pathlib import Path
import time

from pixhawk_read import mav, usb_device


def watch(port, duration, out):
    link = mav.MAVLink(port, srcSystem=254, srcComponent=190)
    link.robust_parsing = True
    target = None
    start = time.monotonic()
    last_hb = last_status = last_sample = start
    next_status = next_sample = next_print = 0
    baseline = None
    prev_stamp = None
    safety = False
    writer = csv.writer(out)
    writer.writerow(['elapsed_s', 'ap_us', 'wenc_m', 'wenc2_m'])
    while time.monotonic() - start < duration:
        now = time.monotonic()
        if now - min(last_hb, last_status, last_sample) > 4:
            raise SystemExit('Stopped: missing heartbeat, safety or wheel data')
        for msg in link.parse_buffer(port.read(port.in_waiting or 1)) or []:
            if msg.get_srcComponent() != 1:
                continue
            src = msg.get_srcSystem()
            if target is not None and src != target:
                continue
            kind = msg.get_type()
            if kind == 'HEARTBEAT':
                if (msg.type != mav.MAV_TYPE_GROUND_ROVER or
                        msg.autopilot != mav.MAV_AUTOPILOT_ARDUPILOTMEGA or
                        msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED or msg.custom_mode != 4):
                    raise SystemExit('Stopped: expected Disarmed Rover in Hold')
                target = src
                last_hb = now
            elif target is not None and kind == 'SYS_STATUS':
                bit = mav.MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS
                if not msg.onboard_control_sensors_present & bit or msg.onboard_control_sensors_enabled & bit:
                    raise SystemExit('Stopped: hardware safety not confirmed')
                last_status = now
                safety = True
            elif safety and kind == 'WHEEL_DISTANCE':
                pair = tuple(msg.distance[:2])
                if msg.count != 2 or not all(map(math.isfinite, pair)):
                    raise SystemExit('Expected two valid encoders')
                if prev_stamp is not None and msg.time_usec < prev_stamp:
                    raise SystemExit('Pixhawk time reset')
                if msg.time_usec == prev_stamp:
                    continue
                prev_stamp = msg.time_usec
                last_sample = now
                writer.writerow([round(now-start, 4), msg.time_usec, *pair])
                out.flush()
                if baseline is None:
                    baseline = pair
                if now >= next_print:
                    print(f'{now-start:.1f}s WENC={pair[0]-baseline[0]:+.5f} m '
                          f'WENC2={pair[1]-baseline[1]:+.5f} m', flush=True)
                    next_print = now + 3
        if target is None:
            continue
        if now >= next_status:
            link.command_long_send(target, 1, mav.MAV_CMD_REQUEST_MESSAGE, 0,
                                   mav.MAVLINK_MSG_ID_SYS_STATUS, 0, 0, 0, 0, 0, 0)
            next_status = now + 1
        if safety and now >= next_sample:
            link.command_long_send(target, 1, mav.MAV_CMD_REQUEST_MESSAGE, 0,
                                   mav.MAVLINK_MSG_ID_WHEEL_DISTANCE, 0, 0, 0, 0, 0, 0)
            next_sample = now + .15
    if baseline is None:
        raise SystemExit('No wheel data')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=int, default=180)
    args = parser.parse_args()
    path = Path(time.strftime('wheels-%Y%m%d-%H%M%S.csv'))
    with usb_device() as device, path.open('x') as output:
        print(path.resolve(), flush=True)
        watch(device, args.seconds, output)
