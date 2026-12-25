"""One straight run from rest. No steering, reversing or automatic restart."""
import math

from robocar_runtime.core import planar_pose, wrap


TARGETS = {'test-short': 0.15, 'test-meter': 1.0}


def stationary(row):
    return math.hypot(row.vx_m_s, row.vy_m_s) < 0.02 and abs(row.wz_rad_s) < 0.04


class StraightRun:
    def __init__(self, cfg, action):
        p = cfg['meter']
        self.speed = cfg['speed_m_s']
        if not (0 < p['approach_speed_m_s'] <= self.speed <= 0.10
                and 0 < p['camera_timeout_s'] <= 0.35 and 0 < p['approach_m'] <= 0.20
                and 0 < p['max_left_m'] <= 0.05 and 0 < p['max_yaw_rad'] <= 0.09
                and self.speed <= p['max_speed_m_s'] <= 0.15
                and 0 < p['max_side_speed_m_s'] <= 0.04
                and 0 < p['max_odom_error_m'] <= 0.04
                and 0 < p['feedback_timeout_s'] <= 0.35
                and 0 < p['max_yaw_rate_rad_s'] <= 0.30
                and 0 < p['progress_m'] <= 0.02 and 0 < p['stall_s'] <= 2
                and 0 < p['timeout_s'] <= 15 and 0 < p['short_timeout_s'] <= 4
                and 0 < p['distance_tolerance_m'] <= 0.03):
            raise ValueError('Недопустимые ограничения проезда')
        self.p = p
        self.target = TARGETS[action]
        self.timeout = p['short_timeout_s'] if action == 'test-short' else p['timeout_s']
        self.origin = self.last = None
        self.forward = self.left = self.yaw = self.best = self.integral = 0.0
        self.finished = False

    def update(self, row):
        """Consume every new odometry sample, including the coast after zero."""
        p = self.p
        if self.last is None:
            if not stationary(row):
                raise RuntimeError('not_stationary')
            self.origin = row.x_m, row.y_m, row.yaw_rad
            self.progress_stamp = row.stamp_ns
        else:
            prev = self.last
            dt = (row.stamp_ns - prev.stamp_ns) * 1e-9
            if not 0 < dt <= 0.35:
                raise RuntimeError('odom_time_gap')
            step = math.hypot(row.x_m - prev.x_m, row.y_m - prev.y_m)
            if (step > p['max_speed_m_s'] * dt + 0.005
                    or abs(wrap(row.yaw_rad - prev.yaw_rad)) > p['max_yaw_rate_rad_s'] * dt + 0.01):
                raise RuntimeError('odom_jump')
            self.integral += (prev.vx_m_s + row.vx_m_s) * 0.5 * dt
        self.last = row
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
        if self.forward >= self.best + p['progress_m']:
            self.best, self.progress_stamp = self.forward, row.stamp_ns
        if not self.finished and (row.stamp_ns - self.progress_stamp) * 1e-9 > p['stall_s']:
            raise RuntimeError('no_progress')
        self.finished |= self.forward >= self.target

    def command(self):
        if self.last is None or self.finished:
            return 0.0
        if self.target - self.forward <= self.p['approach_m']:
            return self.p['approach_speed_m_s']
        return self.speed

    def result(self):
        return (f'вперёд {self.forward:.3f} м, влево {self.left:.3f} м, '
                f'курс {math.degrees(self.yaw):+.2f}°')
