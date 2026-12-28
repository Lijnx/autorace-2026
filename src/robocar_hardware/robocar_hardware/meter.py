"""Feedback for individual legs of the supervised floor trials."""
import math

from robocar_runtime.core import planar_pose, wrap


TARGETS = {'test-short': 0.15, 'test-meter': 1.0}
SEGMENTS = {'half': .50, 'entry': .30}
TURNS = {'left': 1, 'right': -1}
TRIALS = {
    'test-resume': ('half', 'half'),
    'test-left': ('left',),
    'test-right': ('right',),
    'test-corner': ('entry', 'left', 'entry'),
}


def legs(cfg, action):
    return [Turn(cfg, TURNS[name]) if name in TURNS else StraightRun(cfg, name)
            for name in TRIALS.get(action, (action,))]


def stationary(row):
    return math.hypot(row.vx_m_s, row.vy_m_s) < 0.02 and abs(row.wz_rad_s) < 0.04


class RestCheck:
    """Require a continuous, stationary odometry interval before floor motion."""

    def __init__(self, cfg, *, resume_lap=False):
        p = cfg['meter']
        self.duration = p['rest_s']
        self.drift = p['rest_drift_m']
        self.yaw = p['rest_yaw_rad']
        if not (3 <= self.duration <= 10 and 0 < self.drift <= .005 and 0 < self.yaw <= .01):
            raise ValueError('Недопустимые ограничения проверки покоя')
        if resume_lap:
            self.duration = .25
        self.resume_lap = resume_lap
        self.first = self.last = None
        self.origin = None
        self.waiting_light = False
        self.count = 0

    def update(self, row):
        if not stationary(row):
            raise RuntimeError('not_stationary')
        if self.last is not None:
            gap = row.stamp_ns - self.last.stamp_ns
            if self.resume_lap and gap > 350_000_000:
                # Require a new stationary interval after an odometry dropout.
                self.first = self.origin = None
                self.count = 0
            elif not 0 < gap <= (350_000_000 if self.resume_lap else 250_000_000):
                raise RuntimeError('odom_time_gap')
        if self.first is None:
            self.first = row
        if self.origin is None or self.waiting_light:
            self.origin = row
        elif (not math.hypot(row.x_m-self.origin.x_m, row.y_m-self.origin.y_m) <= self.drift
              or not abs(wrap(row.yaw_rad-self.origin.yaw_rad)) <= self.yaw):
            raise RuntimeError('stationary_odom_drift')
        if self.resume_lap:
            # In Hold use incremental motion, not the integrated gyro bias
            # since the stop. Velocity and AP status are monitored continuously.
            self.origin = row
        self.last = row
        self.count += 1

    def ready(self):
        return (self.count >= 8 * self.duration
                and (self.last.stamp_ns-self.first.stamp_ns)*1e-9 >= self.duration)


class StraightRun:
    direction = 0

    def __init__(self, cfg, action):
        p = cfg['meter']
        self.speed = cfg['speed_m_s']
        if not (0 < p['approach_speed_m_s'] <= self.speed <= 0.10
                and 0 < p['camera_timeout_s'] <= 0.35 and 0 < p['approach_m'] <= 0.20
                and 0 < p['max_left_m'] <= 0.05 and 0 < p['max_yaw_rad'] <= 0.09
                and self.speed <= p['max_speed_m_s'] <= 0.15
                and self.speed <= p['odom_step_rate_m_s'] <= 0.12
                and 0 < p['max_side_speed_m_s'] <= 0.04
                and 0 < p['max_odom_error_m'] <= 0.04
                and 0 < p['feedback_timeout_s'] <= 0.35
                and 0 < p['max_yaw_rate_rad_s'] <= 0.30
                and 0 < p['timeout_s'] <= 15 and 0 < p['short_timeout_s'] <= 4
                and 0 < p['segment_timeout_s'] <= 9
                and 0 < p['distance_tolerance_m'] <= 0.03):
            raise ValueError('Недопустимые ограничения проезда')
        self.p = p
        self.target = {**TARGETS, **SEGMENTS}[action]
        self.timeout = p['short_timeout_s'] if action == 'test-short' else p['timeout_s']
        if action in SEGMENTS:
            self.timeout = p['segment_timeout_s']
        self.label = f'{self.target:.2f} м'
        self.origin = self.last = None
        self.forward = self.left = self.yaw = self.best = self.integral = 0.0
        self.finished = False
        self.peak_speed = 0.
        self.at_zero = None

    def update(self, row):
        """Consume every new odometry sample, including the coast after zero."""
        p = self.p
        if self.last is None:
            if not stationary(row):
                raise RuntimeError('not_stationary')
            self.origin = row.x_m, row.y_m, row.yaw_rad
        else:
            prev = self.last
            dt = (row.stamp_ns - prev.stamp_ns) * 1e-9
            if not 0 < dt <= 0.35:
                raise RuntimeError('odom_time_gap')
            step = math.hypot(row.x_m - prev.x_m, row.y_m - prev.y_m)
            if (step > p['odom_step_rate_m_s'] * dt + 0.005
                    or abs(wrap(row.yaw_rad - prev.yaw_rad)) > p['max_yaw_rate_rad_s'] * dt + 0.01):
                raise RuntimeError('odom_jump')
            self.integral += (prev.vx_m_s + row.vx_m_s) * 0.5 * dt
        self.last = row
        self.peak_speed = max(self.peak_speed, abs(row.vx_m_s))
        self.forward, self.left, self.yaw = planar_pose(
            self.origin, row.x_m, row.y_m, row.yaw_rad)
        if (math.hypot(row.vx_m_s, row.vy_m_s) > p['max_speed_m_s']
                or abs(row.vy_m_s) > p['max_side_speed_m_s']
                or abs(row.wz_rad_s) > p['max_yaw_rate_rad_s']):
            raise RuntimeError('abnormal_velocity')
        if row.vx_m_s < -0.02 or self.forward < self.best - 0.01:
            raise RuntimeError('reverse_motion')
        if abs(self.left) > p['max_left_m'] or abs(self.yaw) > p['max_yaw_rad']:
            raise RuntimeError('off_course')
        if abs(self.integral - self.forward) > p['max_odom_error_m']:
            raise RuntimeError('inconsistent_odom')
        if self.forward > self.target + p['distance_tolerance_m']:
            raise RuntimeError('overshoot')
        # Track the peak only to detect rollback, including during coast.
        self.best = max(self.best, self.forward)
        if not self.finished and self.forward >= self.target:
            self.at_zero = self.forward
            self.finished = True

    def command(self):
        if self.last is None or self.finished:
            return 0.0
        if self.target - self.forward <= self.p['approach_m']:
            return self.p['approach_speed_m_s']
        return self.speed

    def check_target(self):
        if abs(self.forward - self.target) > self.p['distance_tolerance_m']:
            raise RuntimeError('distance_error')

    def result(self):
        coast = (f', после достижения цели {self.forward-self.at_zero:+.3f} м'
                 if self.at_zero is not None else '')
        return (f'вперёд {self.forward:.3f} м, влево {self.left:.3f} м, '
                f'курс {math.degrees(self.yaw):+.2f}°, пик |vx| {self.peak_speed:.3f} м/с{coast}')


class Turn:
    """Signed 90° pivot with unwrapped yaw and a separate gyro integral."""

    def __init__(self, cfg, direction):
        p = cfg['turn']
        if not (direction in (-1, 1) and 0 < p['rate_rad_s'] <= .30
                and p['rate_rad_s'] <= p['max_rate_rad_s'] <= .60
                and 0 <= p['lead_rad'] < p['tolerance_rad'] <= .105
                and 0 < p['max_speed_m_s'] <= .07 and 0 < p['max_drift_m'] <= .07
                and 0 < p['max_gyro_error_rad'] <= .12 and 0 < p['timeout_s'] <= 9
                and .30 <= p['sweep_radius_m'] <= .50 and p['laser_x_m'] == -.130
                and 0 < cfg['meter']['feedback_timeout_s'] <= .35
                and 0 < cfg['meter']['camera_timeout_s'] <= .35):
            raise ValueError('Недопустимые ограничения поворота')
        self.p = p
        self.direction = direction
        self.label = f'{90*direction:+d}°'
        self.timeout = p['timeout_s']
        self.origin = self.last = None
        self.yaw = self.gyro = self.drift = self.peak = self.best = 0.
        self.finished = False

    def update(self, row):
        p = self.p
        if self.last is None:
            if not stationary(row):
                raise RuntimeError('not_stationary')
            self.origin = row
        else:
            prev = self.last
            dt = (row.stamp_ns-prev.stamp_ns)*1e-9
            if not 0 < dt <= .35:
                raise RuntimeError('odom_time_gap')
            angle = wrap(row.yaw_rad-prev.yaw_rad)
            if abs(angle) > p['max_rate_rad_s']*dt+.01:
                raise RuntimeError('odom_jump')
            self.yaw += angle
            self.gyro += .5*(row.wz_rad_s+prev.wz_rad_s)*dt
        self.last = row
        self.peak = max(self.peak, abs(row.wz_rad_s))
        self.drift = max(self.drift, math.hypot(row.x_m-self.origin.x_m, row.y_m-self.origin.y_m))
        if self.peak > p['max_rate_rad_s'] or math.hypot(row.vx_m_s, row.vy_m_s) > p['max_speed_m_s']:
            raise RuntimeError('abnormal_velocity')
        if self.drift > p['max_drift_m']:
            raise RuntimeError('turn_drift')
        if abs(self.yaw-self.gyro) > p['max_gyro_error_rad']:
            raise RuntimeError('inconsistent_yaw')
        progress = self.direction*self.yaw
        if progress < self.best-.05:
            raise RuntimeError('wrong_turn')
        self.best = max(self.best, progress)
        if progress > math.pi/2+p['tolerance_rad']:
            raise RuntimeError('overshoot')
        if progress >= math.pi/2-p['lead_rad']:
            self.finished = True

    def command(self):
        return 0. if self.finished or self.last is None else self.direction*self.p['rate_rad_s']

    def check_target(self):
        if abs(self.yaw-self.direction*math.pi/2) > self.p['tolerance_rad']:
            raise RuntimeError('turn_error')

    def result(self):
        return (f'курс {math.degrees(self.yaw):+.2f}°, гироскоп {math.degrees(self.gyro):+.2f}°, '
                f'смещение до {self.drift:.3f} м, пик |w| {self.peak:.3f} рад/с')
