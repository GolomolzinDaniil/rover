"""Обучение PPO и оценка на CarRacing-v2."""

import argparse
from contextlib import closing
from hashlib import file_digest
from importlib.metadata import version
import json
from pathlib import Path
from statistics import mean, pstdev
import time

import gymnasium as gym
import numpy as np
from stable_baselines3 import PPO
import torch

from protocol import ENV_ID, EVAL_SEEDS

ALGORITHM = 'PPO'
ROLLOUT_STEPS = 512


def make_env():
    return gym.make(ENV_ID, continuous=True)


def library_versions():
    libraries = ('gymnasium', 'box2d', 'numpy', 'pygame', 'stable-baselines3', 'torch')
    return {name: version(name) for name in libraries}


def write_json(data, output=None):
    payload = json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n'
    if output is not None:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(payload, encoding='utf-8')
    print(payload, end='')


def check():
    with closing(make_env()) as env:
        observation, _ = env.reset(seed=17)
        action = np.zeros(3, dtype=np.float32)
        if env.spec.id != ENV_ID or observation.shape != (96, 96, 3):
            raise RuntimeError('Ожидается CarRacing-v2 с RGB-кадрами 96 × 96')
        if not env.action_space.contains(action):
            raise RuntimeError('Ожидается непрерывный вектор из трёх команд')
        env.step(action)
        write_json({
            'environment': env.spec.id,
            'observation_shape': list(env.observation_space.shape),
            'observation_dtype': str(observation.dtype),
            'action_shape': list(env.action_space.shape),
            'action_low': env.action_space.low.tolist(),
            'action_high': env.action_space.high.tolist(),
            'max_episode_steps': env.spec.max_episode_steps,
            'versions': library_versions(),
        })


def train(steps, seed, output):
    output.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    with closing(make_env()) as env:
        model = PPO(
            'CnnPolicy',
            env,
            device='cpu',
            seed=seed,
            n_steps=ROLLOUT_STEPS,
            batch_size=64,
            n_epochs=4,
            verbose=1,
        )
        model.learn(total_timesteps=steps)
        model.save(output / 'policy.zip')
    write_json({
        'environment': ENV_ID,
        'algorithm': ALGORITHM,
        'policy': 'CnnPolicy',
        'continuous': True,
        'seed': seed,
        'requested_steps': steps,
        'total_steps': model.num_timesteps,
        'rollout_steps': model.n_steps,
        'batch_size': model.batch_size,
        'optimization_epochs': model.n_epochs,
        'duration_seconds': round(time.monotonic() - started, 2),
        'versions': library_versions(),
    }, output / 'training.json')


def evaluate(checkpoint, output):
    with checkpoint.open('rb') as stream:
        checkpoint_sha256 = file_digest(stream, 'sha256').hexdigest()
        stream.seek(0)
        model = PPO.load(stream, device='cpu')

    episodes = []
    with closing(make_env()) as env:
        for seed in EVAL_SEEDS:
            observation, _ = env.reset(seed=seed)
            episode_return = 0.0
            steps = 0
            terminated = truncated = False
            while not (terminated or truncated):
                action, _ = model.predict(observation, deterministic=True)
                observation, reward, terminated, truncated, _ = env.step(action)
                episode_return += reward
                steps += 1
            episodes.append({
                'seed': seed,
                'return': float(episode_return),
                'steps': steps,
                'terminated': bool(terminated),
                'truncated': bool(truncated),
            })

    returns = [episode['return'] for episode in episodes]
    write_json({
        'environment': ENV_ID,
        'algorithm': ALGORITHM,
        'continuous': True,
        'deterministic': True,
        'checkpoint_sha256': checkpoint_sha256,
        'episodes': episodes,
        'mean_return': mean(returns),
        'std_return': pstdev(returns),
        'versions': library_versions(),
    }, output)


def positive_int(value):
    value = int(value)
    if value < 1:
        raise argparse.ArgumentTypeError('Укажите положительное число')
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('check', help='проверить версию среды и выполнить один шаг')
    training = commands.add_parser('train', help='обучить PPO на CPU')
    training.add_argument('--steps', type=positive_int, default=4096)
    training.add_argument('--seed', type=int, default=17)
    training.add_argument('--output', type=Path, required=True)
    evaluation = commands.add_parser('evaluate', help='оценить сохранённую политику')
    evaluation.add_argument('--model', type=Path, required=True)
    evaluation.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()

    torch.set_num_threads(1)
    if args.command == 'check':
        check()
    elif args.command == 'train':
        if not 0 <= args.seed < 2**32:
            parser.error('--seed должен быть целым числом от 0 до 2**32 − 1')
        if args.seed in EVAL_SEEDS:
            parser.error('--seed должен отличаться от отложенных seed оценки')
        train(args.steps, args.seed, args.output)
    else:
        evaluate(args.model, args.output)


if __name__ == '__main__':
    main()
