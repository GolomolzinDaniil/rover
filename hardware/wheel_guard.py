"""Per-wheel protection for the 10 s forward bench run. No ROS or USB access."""
import math
import socket
import struct
import time
from pathlib import Path

PACKET = struct.Struct('!IQdd')  # Generation, Pixhawk timestamp in us and two distances in m


class WheelLink:
    def __init__(self, token):
        self.sock = socket.socket(socket.AF_UNIX)
        self.sock.settimeout(0.16)
        self.sock.connect(str(Path(__file__).parent / ('.w-' + token)))
        self.sock.setblocking(False)
        self.last = None
        self.generation = 0
        self.buffer = bytearray()

    def poll(self):
        while True:
            try:
                data = self.sock.recv(PACKET.size - len(self.buffer))
            except BlockingIOError:
                return None
            if not data:
                raise RuntimeError('Отсоединён USB-мост энкодеров')
            self.buffer.extend(data)
            if len(self.buffer) < PACKET.size:
                continue
            generation, stamp, a, b = PACKET.unpack(self.buffer)
            self.buffer.clear()
            if generation == self.generation:
                break
        if (not stamp or self.last is not None and stamp <= self.last
                or not math.isfinite(a) or not math.isfinite(b)):
            raise RuntimeError('Ошибка времени или данных энкодеров')
        self.last = stamp
        return stamp, (a, b)

    def fresh(self, spin):
        end = time.monotonic() + 1.3
        self.generation += 1
        self.sock.sendall(b'!')
        while time.monotonic() < end:
            spin(.04)
            sample = self.poll()
            if sample is not None:
                return sample
        raise RuntimeError('Нет свежей пары WHEEL_DISTANCE за 1,3 с')


class WheelGuard:
    """For a 1 Hz stream. Stop on missing, stalled or reverse wheel data."""

    def __init__(self, now, stamp, pair):
        self.last_time, self.stamp = now, stamp
        self.origin = self.previous = pair

    def update(self, now, sample):
        if not 0 <= now - self.last_time <= 1.2:
            raise RuntimeError('Нет свежей пары WHEEL_DISTANCE за 1,2 с')
        if sample is None:
            return None
        stamp, pair = sample
        if not 750_000 <= stamp - self.stamp <= 1_200_000:
            raise RuntimeError('Нарушен период WHEEL_DISTANCE')
        for i, (distance, previous) in enumerate(zip(pair, self.previous), 1):
            delta = distance - previous
            if not math.isfinite(delta) or delta < .005:
                raise RuntimeError(f'WENC{i} — за период {delta:+.5f} м, нет подтверждения хода')
        self.last_time, self.stamp, self.previous = now, stamp, pair
        return tuple(x-y for x, y in zip(pair, self.origin))
