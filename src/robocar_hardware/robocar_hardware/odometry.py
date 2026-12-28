"""Planar measurements from Rover DDS (ENU) or runtime odometry (odom)."""
from dataclasses import dataclass
import math

from robocar_runtime.core import body_velocity, planar_pose, wrap, yaw_from_quaternion


def ekf_failure(poses, speed):
    """Explain a missing /odom or failed rest check using the upstream AP stream.

    Two consecutive violations of runtime's 0.5 m step, with matching
    implausible velocity. A single jump while carrying is not enough.
    """
    if len(poses) < 3 or not math.isfinite(speed) or speed <= 2.:
        return ''
    a, b, c = poses
    for (t, x, y), (u, v, w) in ((a, b), (b, c)):
        if not (0 < u-t <= 250_000_000 and math.hypot(v-x, w-y) > .5):
            return ''
    return (f'ekf_diverged: Pixhawk сообщает {speed:.2f} м/с, два скачка позы >0,5 м. '
            'После остановки проверьте Hold/Disarmed и заблокируйте Safety. '
            'Выполните robot shutdown, затем sudo poweroff. После выключения платы '
            'перезапустите общее питание с неподвижным роботом и повторите robot prepare-race.')


@dataclass(frozen=True)
class Sample:
    stamp_ns: int
    twist_ns: int
    x_m: float
    y_m: float
    yaw_rad: float
    vx_m_s: float
    vy_m_s: float
    wz_rad_s: float
    age_s: float


def heading(q):
    return yaw_from_quaternion(q.x, q.y, q.z, q.w)


def sample(stamp, twist_stamp, pose, twist, age, *, enu):
    yaw = heading(pose.orientation)
    x, y = pose.position.x, pose.position.y
    vx, vy, wz = twist.linear.x, twist.linear.y, twist.angular.z
    if not all(math.isfinite(v) for v in (x, y, vx, vy, wz, age)):
        raise ValueError('Некорректная поза, скорость или время')
    if enu:
        # AP labels both messages base_link, but horizontal velocity is ENU.
        vx, vy = body_velocity(vx, vy, yaw)
    return Sample(stamp, twist_stamp, x, y, yaw, vx, vy, wz, age)


def summarize(samples, distance_m=None, turn_deg=None):
    """Signed errors use the first pose as origin. Angles include full turns."""
    if len(samples) < 2:
        raise ValueError('Недостаточно данных')
    first, last = samples[0], samples[-1]
    origin = first.x_m, first.y_m, first.yaw_rad
    yaw = gyro = peak_yaw = peak_residual = max_gap = max_displacement = 0.0
    for i, (a, b) in enumerate(zip(samples, samples[1:]), start=1):
        dt = (b.stamp_ns - a.stamp_ns) * 1e-9
        gyro_dt = (b.twist_ns - a.twist_ns) * 1e-9
        if not (0 < dt <= 0.5 and 0 < gyro_dt <= 0.5):
            raise ValueError('Разрыв или обратный ход меток времени')
        max_gap = max(max_gap, dt, gyro_dt)
        delta = wrap(b.yaw_rad - a.yaw_rad)
        step = math.hypot(b.x_m - a.x_m, b.y_m - a.y_m)
        if step > 0.5 or abs(delta) > 1.0:
            raise ValueError(f'Скачок позы за пределами допуска runtime, шаг {i}: '
                             f'{step:.3f} м, {math.degrees(delta):.3f}° за {dt:.3f} с')
        yaw += delta
        # Body Z gyro is a short-term yaw reference on a level floor.
        gyro += (a.wz_rad_s + b.wz_rad_s) * 0.5 * gyro_dt
        peak_yaw = max(peak_yaw, abs(yaw))
        peak_residual = max(peak_residual, abs(yaw - gyro))
        max_displacement = max(max_displacement, math.hypot(b.x_m-first.x_m, b.y_m-first.y_m))
    x, y, _ = planar_pose(origin, last.x_m, last.y_m, last.yaw_rad)
    seconds = (last.stamp_ns - first.stamp_ns) * 1e-9
    result = dict(count=len(samples), duration_s=seconds, hz=(len(samples)-1)/seconds,
                  max_gap_s=max_gap, max_age_s=max(s.age_s for s in samples),
                  forward_m=x, left_m=y, max_displacement_m=max_displacement,
                  initial_yaw_deg=math.degrees(first.yaw_rad), yaw_deg=math.degrees(yaw),
                  peak_abs_yaw_deg=math.degrees(peak_yaw), gyro_deg=math.degrees(gyro),
                  yaw_minus_gyro_deg=math.degrees(yaw - gyro),
                  peak_abs_yaw_minus_gyro_deg=math.degrees(peak_residual))
    if distance_m is not None:
        result.update(distance_error_m=x-distance_m,
                      distance_error_pct=100*(x-distance_m)/abs(distance_m))
    elif turn_deg is not None:
        result['turn_error_deg'] = result['yaw_deg'] - turn_deg
    else:
        result['drift_deg_per_min'] = result['yaw_deg'] * 60 / seconds
    return result
