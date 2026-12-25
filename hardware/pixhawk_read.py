"""Read-only Pixhawk1 USB diagnostics. Requires pymavlink and pyserial."""
import subprocess
import sys
import time
from pathlib import Path

import serial
from serial.tools.list_ports import comports
from pymavlink.dialects.v20 import ardupilotmega as mav


def inspect(port):
    link = mav.MAVLink(port, srcSystem=254, srcComponent=190)
    link.robust_parsing = True
    latest = {}
    params = {}
    indexed = {}

    def listen(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            for msg in link.parse_buffer(port.read(port.in_waiting or 1)) or []:
                if msg.get_srcComponent() != mav.MAV_COMP_ID_AUTOPILOT1:
                    continue
                kind = msg.get_type()
                if kind == 'PARAM_VALUE':
                    params[msg.param_id] = msg.param_value
                    if msg.param_index < msg.param_count:
                        indexed[msg.param_index] = msg
                elif kind == 'STATUSTEXT':
                    print(msg.text)
                elif kind != 'BAD_DATA':
                    latest[kind] = msg

    listen(3)
    hb = latest.get('HEARTBEAT')
    if not hb or hb.type != mav.MAV_TYPE_GROUND_ROVER or hb.autopilot != mav.MAV_AUTOPILOT_ARDUPILOTMEGA:
        raise SystemExit(f'No ArduPilot Rover heartbeat: {hb}')
    target = hb.get_srcSystem(), hb.get_srcComponent()
    print(hb, 'armed:', bool(hb.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED))
    for mid in (mav.MAVLINK_MSG_ID_AUTOPILOT_VERSION, mav.MAVLINK_MSG_ID_EKF_STATUS_REPORT,
                mav.MAVLINK_MSG_ID_WHEEL_DISTANCE, mav.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,
                mav.MAVLINK_MSG_ID_SYS_STATUS):
        link.command_long_send(*target, mav.MAV_CMD_REQUEST_MESSAGE, 0, mid, 0, 0, 0, 0, 0, 0)
        listen(.15)
    names = '''ARMING_REQUIRE ARMING_CHECK ARMING_OPTIONS ARMING_SKIPCHK DISARM_DELAY
        INITIAL_MODE BRD_TYPE BRD_SAFETY_DEFLT BRD_SAFETY_MASK DDS_ENABLE DDS_DOMAIN_ID
        SERIAL1_PROTOCOL SERIAL1_BAUD BRD_SER1_RTSCTS MOT_PWM_TYPE MOT_THR_MIN MOT_THR_MAX
        AHRS_EKF_TYPE EK3_ENABLE EK3_SRC1_VELXY EK3_SRC1_POSXY EK3_SRC1_YAW'''.split()
    names += [f'SERVO{i}_FUNCTION' for i in range(1, 17)]
    names += [f'{prefix}_{key}' for prefix in ('WENC', 'WENC2')
              for key in ('TYPE', 'CPR', 'RADIUS', 'POS_Y', 'PINA', 'PINB')]
    for _ in range(2):
        for name in names.copy():
            if name not in params:
                link.param_request_read_send(*target, name.encode(), -1)
                listen(.05)
        listen(.4)
        for i in range(1, 17):
            if params.get(f'SERVO{i}_FUNCTION') in (73, 74, 70, 26):
                for key in ('MIN', 'MAX', 'TRIM', 'REVERSED'):
                    name = f'SERVO{i}_{key}'
                    if name not in names:
                        names.append(name)
    for key in ('HEARTBEAT', 'AUTOPILOT_VERSION', 'EKF_STATUS_REPORT', 'WHEEL_DISTANCE',
                'SERVO_OUTPUT_RAW', 'SYS_STATUS'):
        print(latest.get(key, key + ' unavailable'))
    for name in names:
        print(name, params.get(name, 'unavailable'))
    if sys.argv[1:] == ['--backup']:
        indexed.clear()
        link.param_request_list_send(*target)
        for _ in range(60):
            listen(.5)
            if indexed and len(indexed) == next(iter(indexed.values())).param_count:
                break
        if not indexed:
            raise SystemExit('No parameters received')
        count = next(iter(indexed.values())).param_count
        missing = set(range(count)) - indexed.keys()
        if missing:
            raise SystemExit(f'Incomplete backup: {len(indexed)}/{count}')
        path = Path.home() / 'Study/ROVER' / time.strftime('pixhawk-%Y%m%d-%H%M%S.param')
        with path.open('x') as out:
            for i in range(count):
                msg = indexed[i]
                print(msg.param_id, format(msg.param_value, '.9g'), sep=',', file=out)
        print(path, count)
        print(latest['HEARTBEAT'], latest.get('SYS_STATUS'))


def usb_device():
    ports = [p.device for p in comports() if (p.vid, p.pid) == (0x1209, 0x5741)
             and p.product == 'Pixhawk1' and p.manufacturer == 'ArduPilot']
    if len(ports) != 1 or not Path(ports[0]).name.startswith('ttyACM'):
        raise SystemExit('Expected one ArduPilot Pixhawk1 USB device')
    if subprocess.run(['fuser', ports[0]]).returncode != 1:
        raise SystemExit('USB port busy')
    port = serial.Serial(ports[0], 115200, timeout=.03, exclusive=True)
    port.reset_input_buffer()
    return port


if __name__ == '__main__':
    with usb_device() as device:
        inspect(device)
