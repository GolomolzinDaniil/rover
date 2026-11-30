"""Дискретная модель движения по полосе для ПР11."""

from random import Random


ACTIONS = ('straight', 'left', 'right', 'stop')
LANE_LIMIT = 3
ROUTE_LENGTH = 8
MAX_STEPS = 14
EVAL_SEEDS = (10101, 10202, 10303, 10404, 10505, 10606, 10707, 10808, 10909, 101010)


class LaneEnv:
    """Наблюдение состоит из поперечного смещения и оставшейся дистанции."""

    def __init__(self):
        self.done = True

    def reset(self, *, seed):
        self.rng = Random(seed)
        self.offset = self.rng.randint(-2, 2)
        self.remaining = ROUTE_LENGTH
        self.steps = 0
        self.done = False
        return (self.offset, self.remaining), {}

    def step(self, action):
        if self.done:
            raise RuntimeError('Перед новым эпизодом вызовите reset(seed=...)')
        if action not in ACTIONS:
            raise ValueError(f'Неизвестное действие: {action!r}')

        advance = int(action != 'stop')
        if advance:
            correction = {'straight': 0, 'left': -2, 'right': 2}[action]
            self.offset += correction + self.rng.choice((0, 0, 1))
        self.remaining -= advance
        self.steps += 1

        off_lane = abs(self.offset) > LANE_LIMIT
        finish = self.remaining == 0 and not off_lane
        terminated = finish or off_lane
        truncated = self.steps == MAX_STEPS and not terminated
        self.done = terminated or truncated

        reward = advance - 0.15 * abs(self.offset) + 8 * finish - 8 * off_lane
        info = {'finish': finish, 'off_lane': off_lane}
        return (self.offset, self.remaining), reward, terminated, truncated, info
