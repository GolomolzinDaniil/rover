"""Laptop side. Passive Pixhawk telemetry only. Never writes to USB."""
import os
import secrets
import select
import socket
import subprocess
import sys
import tempfile
import threading
import time

from pixhawk_read import mav, usb_device
from wheel_guard import PACKET


def identify(port):
    link = mav.MAVLink(port, srcSystem=254, srcComponent=190)
    link.robust_parsing = True
    hb = None
    end = time.monotonic() + 4
    while time.monotonic() < end and hb is None:
        for msg in link.parse_buffer(port.read(port.in_waiting or 1)) or []:
            if msg.get_type() == 'HEARTBEAT' and msg.get_srcComponent() == 1:
                hb = msg
    if (not hb or hb.type != mav.MAV_TYPE_GROUND_ROVER
            or hb.autopilot != mav.MAV_AUTOPILOT_ARDUPILOTMEGA or hb.custom_mode != 4
            or hb.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED):
        raise RuntimeError('USB — требуется Pixhawk Rover, Disarmed и Hold')
    return link, hb.get_srcSystem()


def serve(listener, port, link, target):
    listener.settimeout(30)
    conn, _ = listener.accept()
    with conn:
        conn.settimeout(.2)
        generation = 0
        while True:
            # Flush after every operator prompt. No polling delays in the ROS loop.
            ready, _, _ = select.select([conn, port], [], [], 2.)
            if conn in ready:
                if conn.recv(1) != b'!':
                    return
                port.reset_input_buffer()
                generation += 1
                continue
            if port not in ready:
                return
            for msg in link.parse_buffer(port.read(port.in_waiting or 1)) or []:
                if msg.get_srcSystem() != target or msg.get_srcComponent() != 1:
                    continue
                if generation and msg.get_type() == 'WHEEL_DISTANCE':
                    if msg.count != 2 or not msg.time_usec:
                        return
                    conn.sendall(PACKET.pack(generation, msg.time_usec, *msg.distance[:2]))


def main(mode, domain, host_ip='192.168.31.44'):
    if mode not in ('real-wheel-test', 'real-wheel-check') or not domain.isdecimal():
        raise SystemExit('Неверный режим или домен')
    if mode == 'real-wheel-test' and not sys.stdin.isatty():
        raise SystemExit('Нужен интерактивный терминал')
    ssh = ['ssh', '-S', os.path.expanduser('~/.ssh/rover-%C'), '-o', 'BatchMode=yes',
           '-o', 'ConnectTimeout=6']
    if not host_ip or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-' for c in host_ip):
        raise SystemExit('Invalid robot IP/host')
    host = 'orangepi@' + host_ip
    token = secrets.token_hex(12)
    remote = '/home/orangepi/rover_docker/hardware/.w-' + token
    with usb_device() as port, tempfile.TemporaryDirectory(dir='/tmp') as tmp, \
            socket.socket(socket.AF_UNIX) as listener:
        path = tmp + '/wheel'
        listener.bind(path)
        listener.listen(1)
        link, target = identify(port)
        route = ['-R', remote + ':' + path, host]
        subprocess.run(ssh + ['-O', 'forward'] + route, check=True)
        try:
            threading.Thread(target=serve, args=(listener, port, link, target), daemon=True).start()
            cmd = f'cd ~/rover_docker && bash hardware/board.bash {mode} {domain} {token}'
            return subprocess.call(ssh + (['-t'] if sys.stdin.isatty() else []) + [host, cmd])
        finally:
            subprocess.run(ssh + ['-O', 'cancel'] + route, timeout=6)


if __name__ == '__main__':
    if len(sys.argv) not in (3, 4):
        raise SystemExit('usage: wheel_usb.py MODE DOMAIN [ROBOT_IP]')
    raise SystemExit(main(*sys.argv[1:]))
