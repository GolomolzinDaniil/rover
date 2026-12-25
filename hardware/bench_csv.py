"""Offline analysis only. One row per measured steady interval, SI units."""
import csv
import math
import sys


def analyze(row):
    v = {k: float(value) for k, value in row.items() if value}
    if not all(math.isfinite(value) for value in v.values()) or v['seconds'] <= 0:
        raise ValueError('Check measured values and interval')
    result = {'command_m_s': v['command']}
    for side in ('left', 'right'):
        turns = v[side + '_turns']
        ticks = v[side + '_ticks']
        radius = v[side + '_radius']
        if radius <= 0:
            raise ValueError('Invalid radius')
        result[side + '_m_s'] = 2 * math.pi * radius * turns / v['seconds']
        result[side + '_rpm'] = 60 * turns / v['seconds']
        result[side + '_direction_ok'] = turns * v['command'] > 0 if turns else None
        result[side + '_cpr'] = abs(ticks / turns) if turns else None
        result[side + '_encoder_matches'] = ticks * turns > 0 if turns else ticks == 0
    left, right = result['left_m_s'], result['right_m_s']
    result['right_minus_left_m_s'] = right - left
    result['mean_minus_command_m_s'] = (left + right) / 2 - v['command']
    if 'track' in v:
        if v['track'] <= 0:
            raise ValueError('Invalid track')
        result['yaw_rad_s'] = (right - left) / v['track']
    if 'distance' in v:
        result['ground_minus_command_m_s'] = v['distance']/v['seconds'] - v['command']
    for key in ('lateral', 'braking'):
        if key in v:
            result[key + '_m'] = v[key]
    return result


if __name__ == '__main__':
    with open(sys.argv[1]) as stream:
        rows = [analyze(row) for row in csv.DictReader(stream)]
    for row in rows:
        print(row)
    for side in ('left', 'right'):
        for sign in (-1, 1):
            moving = [abs(row['command_m_s']) for row in rows
                      if sign*row['command_m_s'] > 0 and sign*row[side+'_m_s'] > 0]
            if moving:
                print(side, 'minimum observed moving command', sign*min(moving))
            points = [(row['command_m_s'], row[side + '_m_s']) for row in rows
                      if sign*row['command_m_s'] > 0 and sign*row[side + '_m_s'] > 0]
            if len(set(x for x, _ in points)) >= 3:
                import statistics
                slope, intercept = statistics.linear_regression(*zip(*points))
                errors = [y - slope*x - intercept for x, y in points]
                print(side, 'direction', sign, 'slope', slope, 'intercept m/s', intercept,
                      'RMS residual m/s', math.sqrt(statistics.mean(e*e for e in errors)))
