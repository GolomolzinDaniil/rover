# CarRacing-v2 для ПР12

Среда из Gymnasium 0.29.1 строит случайную трассу. Политика получает RGB-кадр
`96 × 96 × 3` и задаёт три непрерывные команды — поворот руля, газ и тормоз.
Награда учитывает новые участки трассы и время в пути. [CarRacing-v2](https://gymnasium.farama.org/v0.29.0/environments/box2d/car_racing/)

Для установки нужен Linux x86-64 и Python 3.12. Выполняйте команды из корня
репозитория.

```bash
uv venv --python 3.12 .venv-pr12
source .venv-pr12/bin/activate
pr12_kit=.course-kit/v1/rl_carracing
uv pip install -r "$pr12_kit/requirements.txt"

pr12_run="$(mktemp -d)/run"
python -B "$pr12_kit/racing.py" check
python -B "$pr12_kit/racing.py" train --steps 4096 --seed 17 --output "$pr12_run"
python -B "$pr12_kit/racing.py" evaluate --model "$pr12_run/policy.zip" \
  --output "$pr12_run/evaluation.json"
```

`check` делает первый переход и печатает версию среды и границы команд.
PPO обучается на CPU. Сеть `CnnPolicy` получает только RGB-наблюдение. PPO собирает по 512
переходов перед обновлением параметров, поэтому запрошенное число шагов
округляется вверх до кратного 512.
`training.json` содержит фактическое число шагов, seed и версии библиотек.
[Документация PPO](https://stable-baselines3.readthedocs.io/en/v2.7.1/modules/ppo.html)

`evaluate` загружает собственный `policy.zip`, выбирает действия
детерминированно и использует десять фиксированных seed, отложенных для оценки.
`evaluation.json` связывает результаты с SHA-256 файла весов и содержит возврат,
длину и причину окончания каждого эпизода, среднее и стандартное отклонение.
