#!/usr/bin/env python3
"""Сравнить Q-таблицу и движение прямо на одних проверочных эпизодах."""

import argparse
import json
from math import isfinite
from pathlib import Path
from statistics import fmean, pstdev

from lane_env import ACTIONS, EVAL_SEEDS, LANE_LIMIT, ROUTE_LENGTH, LaneEnv


REQUIRED_FINISHES = 8


def load_table(path):
    spec = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(spec, dict) or type(spec.get('schema_version')) is not int or spec['schema_version'] != 1:
        raise ValueError('ожидается JSON-объект с schema_version = 1')
    table = spec.get('q')
    if not isinstance(table, list) or len(table) != ROUTE_LENGTH:
        raise ValueError(f'q должна содержать {ROUTE_LENGTH} срезов оставшейся дистанции')
    for distance_slice in table:
        if not isinstance(distance_slice, list) or len(distance_slice) != 2 * LANE_LIMIT + 1:
            raise ValueError(f'в каждом срезе q должно быть {2 * LANE_LIMIT + 1} строк смещения')
        for scores in distance_slice:
            if not isinstance(scores, list) or len(scores) != len(ACTIONS):
                raise ValueError(f'в строке q нужны оценки для {ACTIONS}')
            if any(type(score) not in (int, float) or not isfinite(score) for score in scores):
                raise ValueError('оценки Q должны быть конечными числами')
    return table


def greedy(table, observation):
    offset, remaining = observation
    scores = table[remaining - 1][offset + LANE_LIMIT]
    return ACTIONS[max(range(len(ACTIONS)), key=scores.__getitem__)]


def rollout(policy, seed):
    env = LaneEnv()
    observation, _ = env.reset(seed=seed)
    initial = observation
    trace = []
    while True:
        action = policy(observation)
        observation, reward, terminated, truncated, info = env.step(action)
        trace.append({'action': action, 'observation': observation, 'reward': reward})
        if terminated or truncated:
            return {
                'seed': seed,
                'initial_observation': initial,
                'return': sum(step['reward'] for step in trace),
                'finish': info['finish'],
                'off_lane': info['off_lane'],
                'terminated': terminated,
                'truncated': truncated,
                'trace': trace,
            }


def summarize(runs):
    returns = [run['return'] for run in runs]
    return {
        'episodes': len(runs),
        'finishes': sum(run['finish'] for run in runs),
        'off_lane': sum(run['off_lane'] for run in runs),
        'truncated': sum(run['truncated'] for run in runs),
        'mean_return': fmean(returns),
        'std_return': pstdev(returns),
        'runs': runs,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--policy', type=Path, required=True, help='Путь к JSON с Q-таблицей')
    parser.add_argument('--output', type=Path, required=True, help='Путь к JSON с результатами')
    args = parser.parse_args()
    try:
        table = load_table(args.policy)
    except (OSError, ValueError, OverflowError) as error:
        parser.error(str(error))

    policies = {
        'straight': lambda _: 'straight',
        'q_learning': lambda observation: greedy(table, observation),
    }
    result = {
        name: summarize([rollout(policy, seed) for seed in EVAL_SEEDS])
        for name, policy in policies.items()
    }
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    for name, summary in result.items():
        print(f"{name}: финиши {summary['finishes']}/{summary['episodes']}, "
              f"сходы {summary['off_lane']}, лимит {summary['truncated']}, "
              f"return {summary['mean_return']:.2f} ± {summary['std_return']:.2f}")
    if result['q_learning']['finishes'] < REQUIRED_FINISHES:
        print(f'Для ПР11 нужны как минимум {REQUIRED_FINISHES} финишей Q-политики.')
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
