"""Подготовить локальный каталог модели и результатов ПР12 для Hugging Face Hub."""

import argparse
import hashlib
import json
import math
import shutil
from pathlib import Path
from statistics import mean, pstdev

from protocol import ENV_ID, EVAL_SEEDS


def model_digest(path):
    with path.open('rb') as checkpoint:
        return hashlib.file_digest(checkpoint, 'sha256').hexdigest()


def evaluate_metadata(path, checkpoint_sha):
    evaluation = json.loads(path.read_text(encoding='utf-8'))
    if (
        evaluation['environment'] != ENV_ID
        or evaluation['algorithm'] != 'PPO'
        or evaluation['continuous'] is not True
        or evaluation['deterministic'] is not True
    ):
        raise ValueError(f'нужна детерминированная оценка PPO в {ENV_ID} с непрерывными действиями')
    if evaluation['checkpoint_sha256'] != checkpoint_sha:
        raise ValueError('оценка относится к другому checkpoint')
    episodes = evaluation['episodes']
    if tuple(episode['seed'] for episode in episodes) != EVAL_SEEDS:
        raise ValueError('оценка должна содержать все тестовые seed в установленном порядке')
    returns = []
    for episode in episodes:
        episode_return = episode['return']
        if type(episode_return) not in (int, float) or not math.isfinite(episode_return):
            raise ValueError('return должен быть конечным числом')
        flags = (episode['terminated'], episode['truncated'])
        if any(type(flag) is not bool for flag in flags) or not any(flags):
            raise ValueError('для каждого эпизода требуется условие завершения')
        returns.append(episode_return)

    average = mean(returns)
    deviation = pstdev(returns)
    if not (
        math.isclose(evaluation['mean_return'], average, rel_tol=1e-10, abs_tol=1e-10)
        and math.isclose(evaluation['std_return'], deviation, rel_tol=1e-10, abs_tol=1e-10)
    ):
        raise ValueError('среднее или стандартное отклонение не совпадает с исходными прогонами')
    return average, deviation


def model_card(checkpoint_sha, average, deviation):
    test_seeds = ', '.join(str(seed) for seed in EVAL_SEEDS)
    return f"""---
library_name: stable-baselines3
tags:
- {ENV_ID}
- reinforcement-learning
- stable-baselines3
model-index:
- name: PPO
  results:
  - task:
      type: reinforcement-learning
      name: Reinforcement learning
    dataset:
      name: {ENV_ID}
      type: {ENV_ID}
    metrics:
    - type: mean_reward
      name: mean_reward
      value: "{average:.6f} +/- {deviation:.6f}"
      verified: false
---

# PPO в {ENV_ID}

Политика с непрерывным управлением. Результаты получены при детерминированном
выборе действия на десяти заездах с seed {test_seeds}.
Стандартное отклонение рассчитано по всем десяти заездам.

- `ppo-{ENV_ID}.zip` содержит веса оценивавшейся политики. SHA-256: `{checkpoint_sha}`.
- `training.json` содержит параметры обучения.
- `evaluation.json` содержит результаты каждого заезда и сводные метрики.
- `requirements.txt` фиксирует версии библиотек.
"""


def prepare(run_dir, output):
    checkpoint = run_dir / 'policy.zip'
    training = run_dir / 'training.json'
    evaluation = run_dir / 'evaluation.json'
    checkpoint_sha = model_digest(checkpoint)
    average, deviation = evaluate_metadata(evaluation, checkpoint_sha)
    json.loads(training.read_text(encoding='utf-8'))
    output.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(checkpoint, output / f'ppo-{ENV_ID}.zip')
    for path in (training, evaluation, Path(__file__).with_name('requirements.txt')):
        shutil.copyfile(path, output / path.name)
    (output / 'README.md').write_text(
        model_card(checkpoint_sha, average, deviation), encoding='utf-8'
    )
    print(f'{ENV_ID}: {average:.6f} +/- {deviation:.6f}')
    print(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        prepare(args.run_dir, args.output)
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    main()
