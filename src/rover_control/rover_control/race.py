"""One-lap controller using relative odometry, visual cues and ROS time."""

from collections import deque
import math
from statistics import median


class Race:
    """Latch the start, braking stop and finish once per run."""

    def __init__(self, params):
        self.p = params
        if not (0 < params['speed'] <= params['sprint_speed'] <= .4
                and 0 < params['brake_decel'] <= .5 and params['reaction_time'] >= 0
                and 0 < params['odom_timeout'] <= .5 and params['green_frames'] >= 2
                and params['hold_seconds'] > 0 and params['min_lap_m'] > 0
                and .13 <= params['finish_margin_m'] <= .30):
            raise ValueError('Invalid race parameters')
        left, top, right, bottom = params['light_roi']
        if not (0 <= left < right <= 1 and 0 <= top < bottom <= 1):
            raise ValueError('Invalid light_roi')
        self.phase = 'waiting'
        self.light = 'unknown'
        self.green_count = 0
        self.last_frame = None
        self.odom_stamp = None
        self.position = None
        self.travel = 0.
        self.velocity = 0.
        self.targets = deque(maxlen=5)
        self.still_since = None
        self.on_green = False

    def odometry(self, stamp, x, y, velocity):
        """Integrate local increments only, independent of the odometry origin."""
        if not all(map(math.isfinite, (stamp, x, y, velocity))):
            self.odom_stamp = None
            self.still_since = None
            return
        if self.odom_stamp is not None:
            if stamp <= self.odom_stamp:
                return
            if stamp - self.odom_stamp > self.p['odom_timeout']:
                self.still_since = None
        if self.position is not None and self.phase != 'waiting':
            self.travel += math.dist(self.position, (x, y))
        self.position = (x, y)
        self.odom_stamp = stamp
        self.velocity = velocity
        if abs(velocity) > .01:
            self.still_since = None
        elif self.phase == 'holding' and self.still_since is None:
            self.still_since = stamp

    def observe(self, stamp, light='unknown', on_green=False, distance=None):
        """Consume each frame once, even though the command timer is faster."""
        if self.phase == 'waiting':
            if (self.last_frame is None
                    or not 0 < stamp - self.last_frame <= self.p['camera_timeout']):
                self.green_count = 0
            self.last_frame = stamp
            self.light = light
            self.green_count = self.green_count + 1 if light == 'green' and on_green else 0
        self.on_green = on_green
        if distance is None or self.odom_stamp is None:
            return
        if abs(stamp - self.odom_stamp) > self.p['odom_timeout']:
            return
        # Express successive observations in travelled metres. This also
        # retains the target when it passes under the camera's near edge.
        target = self.travel + self.velocity * (stamp - self.odom_stamp) + distance
        if self.targets and abs(target - median(self.targets)) > .08:
            if len(self.targets) > 1:
                return
            self.targets.clear()
        self.targets.append(target)

    def command(self, now, blocked):
        """Return target speed and status. A safety stop never advances the start."""
        if self.phase == 'finished':
            return 0., 'finished'
        if self.odom_stamp is None or not 0 <= now - self.odom_stamp <= self.p['odom_timeout']:
            self.still_since = None
            self.green_count = 0
            return 0., blocked or 'stale_odom'
        if blocked:
            self.green_count = 0
            return 0., blocked
        if self.phase == 'waiting':
            if self.light == 'green' and not self.on_green:
                return 0., 'missing_green_zone'
            if self.green_count < self.p['green_frames']:
                return 0., 'waiting_' + self.light
            self.phase = 'sprint'
        if self.phase == 'holding':
            if self.travel > median(self.targets) + .08:
                return 0., 'brake_zone_overrun'
            if (self.still_since is None
                    or self.odom_stamp - self.still_since < self.p['hold_seconds']):
                return 0., 'holding'
            self.phase = 'lap'
            self.targets.clear()
        if self.phase == 'lap' and len(self.targets) < 2:
            return self.p['speed'], 'lap'
        if self.phase == 'sprint' and len(self.targets) < 2:
            if not self.on_green:
                return 0., 'missing_brake_zone'
            return self.p['sprint_speed'], 'sprint'

        finishing = self.phase == 'lap'
        remaining = median(self.targets) - self.travel
        if finishing:
            remaining -= self.p['finish_margin_m']
        if remaining <= .015:
            if not finishing and remaining < -.08:
                return 0., 'brake_zone_overrun'
            self.phase = 'finished' if finishing else 'holding'
            return 0., self.phase

        # Solve v²/(2a) + v*t_latency = remaining. The drive limits acceleration.
        decel = self.p['brake_decel']
        delay = decel * self.p['reaction_time']
        limit = math.sqrt(delay**2 + 2 * decel * remaining) - delay
        speed = self.p['speed' if finishing else 'sprint_speed']
        status = 'finishing' if finishing else ('braking' if limit < speed else 'sprint')
        return min(speed, limit), status
