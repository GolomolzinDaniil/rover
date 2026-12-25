"""Fetch the latest completed ArduPilot log via USB while disarmed."""
import time
from bisect import bisect_left, bisect_right
from itertools import groupby
from pathlib import Path
from pymavlink import DFReader
from pixhawk_read import usb_device, mav


def output_windows(outputs, encoders):
    """Robocar brushed outputs, idle 1000. Keep encoder indices independent of wiring."""
    times = [m.TimeUS for m in encoders]
    if not outputs or not times or times != sorted(times):
        return
    origin = outputs[0].TimeUS
    for active, rows in groupby(outputs, lambda m: (m.C1 > 1000, m.C3 > 1000)):
        if not any(active):
            continue
        block = list(rows)
        first, last = block[0].TimeUS, block[-1].TimeUS
        # RCOU and WENC share a scheduler tick, but can differ by a few ms.
        samples = encoders[bisect_left(times, first-20_000):bisect_right(times, last+20_000)]
        print(f'RCOU +{(first-origin)/1e6:.2f}…{(last-origin)/1e6:.2f} с '
              f'n={len(block)}, пики C1={max(m.C1 for m in block)} '
              f'C3={max(m.C3 for m in block)}')
        if (len(samples) < 2 or abs(samples[0].TimeUS-first) > 100_000
                or abs(samples[-1].TimeUS-last) > 100_000
                or any(not 0 < b.TimeUS-a.TimeUS <= 350_000
                       for seq in (block, samples) for a, b in zip(seq, seq[1:]))):
            print('  Недостаточно синхронных отсчётов для оценки отклика.')
            continue
        for field in ('Dist0', 'Dist1'):
            values = [getattr(m, field) for m in samples]
            print(f'  WENC.{field} n={len(values)}, Δ={(values[-1]-values[0])*100:+.2f} см, '
                  f'размах={(max(values)-min(values))*100:.2f} см')


def summarize(path):
    reader = DFReader.DFReader_binary(str(path))
    records = {name: [] for name in ('GUIP', 'THR', 'RCOU', 'WENC', 'ARM', 'MODE')}
    while (msg := reader.recv_msg()) is not None:
        if msg.get_type() in records:
            records[msg.get_type()].append(msg)
    for name, attrs in [('GUIP', ('vX',)), ('THR', ('DesSpeed', 'ThrOut')),
                        ('RCOU', ('C1', 'C3')), ('WENC', ('Dist0', 'Dist1'))]:
        rows = records[name]
        if not rows:
            print(name, 'no samples')
            continue
        for attr in attrs:
            values = [getattr(row, attr) for row in rows]
            print(f'{name}.{attr} n={len(rows)} min={min(values):.6f} max={max(values):.6f} '
                  f'delta={values[-1]-values[0]:+.6f}')
    for kind in ('MODE', 'ARM'):
        for msg in records[kind]:
            print(msg)
    output_windows(records['RCOU'], records['WENC'])
    # Compare at the same elapsed time even if the watchdog cut a run short.
    commands = [m for m in records['GUIP'] if abs(m.vX) > 0.001]
    if not commands or not records['WENC'] or not records['RCOU']:
        print('Недостаточно записей GUIP/WENC/RCOU для сравнения старта.')
        return
    start = commands[0].TimeUS
    end = start + 1_500_000
    for stop in records['MODE']:
        if stop.ModeNum == 4 and start < stop.TimeUS < end:
            end = stop.TimeUS
    before = [m for m in records['WENC'] if start-300_000 <= m.TimeUS <= start]
    after = [m for m in records['WENC'] if start < m.TimeUS <= end]
    outputs = [m for m in records['RCOU'] if start <= m.TimeUS <= end]
    if not before or not after or not outputs or end-after[-1].TimeUS > 300_000:
        print('Недостаточно близких отсчётов для сравнения старта.')
        return
    print(f'От первого записанного задания до {(after[-1].TimeUS-start)/1e6:.2f} с:')
    for channel in ('C1', 'C3'):
        print(f'Максимум RCOU.{channel}={max(getattr(m, channel) for m in outputs)}')
    for field in ('Dist0', 'Dist1'):
        distance = getattr(after[-1], field)-getattr(before[-1], field)
        print(f'WENC.{field} {distance*100:+.2f} см')


def read(port):
    link = mav.MAVLink(port, srcSystem=254, srcComponent=190)
    link.robust_parsing = True
    target = None
    last = time.monotonic()

    def receive(seconds):
        nonlocal last
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if time.monotonic()-last > 4:
                raise RuntimeError('Heartbeat timeout')
            for msg in link.parse_buffer(port.read(port.in_waiting or 1)) or []:
                if msg.get_srcComponent()!=1 or (target and msg.get_srcSystem()!=target[0]):
                    continue
                if msg.get_type()=='HEARTBEAT':
                    if (msg.type!=10 or msg.autopilot!=3 or msg.base_mode & 128 or msg.custom_mode!=4):
                        raise RuntimeError('Expected Disarmed Rover in Hold')
                    last=time.monotonic()
                yield msg

    hb=next(m for m in receive(3) if m.get_type()=='HEARTBEAT')
    target=hb.get_srcSystem(),1
    for mid in (1,9000,36):
        link.command_long_send(*target,512,0,mid,0,0,0,0,0,0)
        for msg in receive(.35):
            if msg.get_type()=='SYS_STATUS':
                print('Safety inhibits outputs:',not bool(msg.onboard_control_sensors_enabled & 32768))
            elif msg.get_type()=='WHEEL_DISTANCE':
                print('Wheels:',msg.distance[:2])
            elif msg.get_type()=='SERVO_OUTPUT_RAW':
                print('Outputs:',msg.servo1_raw,msg.servo3_raw)
    try:
        link.log_request_list_send(*target,0,65535)
        entries={}
        for msg in receive(6):
            if msg.get_type()=='LOG_ENTRY':
                entries[msg.id]=msg
                if msg.id==msg.last_log_num:
                    break
        if not entries:
            raise RuntimeError('No log directory response')
        for k in sorted(entries)[-4:]:
            print(entries[k],flush=True)
        entry=entries[max(entries)]
        if entry.id!=entry.last_log_num or not 0<entry.size<=3000000 or not entry.num_logs:
            raise RuntimeError('No suitable recent log')
        path=Path(f'pixhawk-log-{entry.id}-{entry.time_utc}.BIN')
        if path.exists():
            raise RuntimeError('Log already exists. Check the log ID before downloading again.')
        data=bytearray()
        failures=0
        while len(data)<entry.size and failures<4:
            offset=len(data)
            # Avoid starving heartbeat traffic on a full-rate USB log transfer.
            end = min(entry.size, offset + 90 * 512)
            link.log_request_data_send(*target,entry.id,offset,end-offset)
            for msg in receive(2):
                if msg.get_type()=='LOG_DATA' and msg.id==entry.id:
                    if msg.ofs < len(data):
                        continue
                    if msg.ofs!=len(data) or not msg.count or msg.count > end-len(data):
                        break
                    data.extend(msg.data[:msg.count])
                    if len(data)>=end: break
            if time.monotonic()-last > 1.5:
                for msg in receive(2):
                    if msg.get_type() == 'HEARTBEAT':
                        break
            failures=failures+1 if offset==len(data) else 0
            print(len(data),'/',entry.size,flush=True)
        if len(data)!=entry.size: raise RuntimeError('Incomplete')
        with path.open('xb') as out: out.write(data)
        return path
    finally:
        link.log_request_end_send(*target)


if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('log', type=Path, nargs='?')
    path = parser.parse_args().log
    if path is None:
        with usb_device() as device:
            path = read(device)
    print(path)
    summarize(path)
