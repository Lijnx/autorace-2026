from dataclasses import dataclass
import math
from typing import Optional, Tuple


def normalize_angle(angle: float) -> float:
    """Приводит угол к диапазону [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def ramp_value(current: float, target: float, max_delta: float) -> float:
    """Плавное изменение величины без блокирующих пауз."""
    diff = target - current
    if abs(diff) <= max_delta:
        return target
    return current + math.copysign(max_delta, diff)


def compute_pure_pursuit(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    target_x: float,
    target_y: float,
    lookahead_distance: float,
    max_speed: float,
    max_angular_speed: float,
    stop_radius: float = 0.1,
    max_target_distance: float = 5.0,
) -> Tuple[float, float]:
    """Возвращает (v, omega) для дифференциального привода."""
    dx = target_x - robot_x
    dy = target_y - robot_y
    dist = math.hypot(dx, dy)

    if dist < stop_radius or dist > max_target_distance:
        return 0.0, 0.0

    alpha = normalize_angle(math.atan2(dy, dx) - robot_yaw)
    eff_lookahead = max(lookahead_distance, 0.15)
    v = max_speed * max(0.0, math.cos(alpha))
    omega = (2.0 * v * math.sin(alpha)) / eff_lookahead

    v = clamp(v, 0.0, max_speed)
    omega = clamp(omega, -max_angular_speed, max_angular_speed)
    return v, omega


@dataclass
class WatchdogConfig:
    cmd_raw_timeout_sec: float = 0.15
    target_pose_timeout_sec: float = 0.20
    odom_jump_threshold_m: float = 1.0


@dataclass
class ControlDecision:
    v: float
    omega: float
    reason: str


def evaluate_watchdog_and_mode(
    now_sec: float,
    emergency_stop: bool,
    mode: str,
    last_cmd_raw_sec: Optional[float],
    raw_v: float,
    raw_omega: float,
    last_target_sec: Optional[float],
    target_xy: Optional[Tuple[float, float]],
    robot_xy_yaw: Tuple[float, float, float],
    cfg: WatchdogConfig,
    max_speed: float,
    max_angular_speed: float,
    lookahead: float,
    zone_target_xy: Optional[Tuple[float, float]] = None,
    zone_stop_radius: float = 0.10,
    zone_brake_radius: float = 0.50,
    mode_max_speed: Optional[float] = None,
) -> ControlDecision:
    if emergency_stop:
        return ControlDecision(0.0, 0.0, 'emergency_stop')
    if mode == 'HOLD':
        return ControlDecision(0.0, 0.0, 'hold')

    speed_cap = max_speed if mode_max_speed is None else min(max_speed, mode_max_speed)
    rx, ry, ryaw = robot_xy_yaw

    if mode == 'RAW_CMD':
        if last_cmd_raw_sec is None or (now_sec - last_cmd_raw_sec) > cfg.cmd_raw_timeout_sec:
            return ControlDecision(0.0, 0.0, 'stale_cmd_raw')
        return ControlDecision(
            clamp(raw_v, -speed_cap, speed_cap),
            clamp(raw_omega, -max_angular_speed, max_angular_speed),
            'raw_cmd',
        )

    if mode in ('BRAKE_ZONE', 'PARK', 'BARRIER'):
        if zone_target_xy is None:
            return ControlDecision(0.0, 0.0, 'missing_zone_target')
        dist = math.hypot(zone_target_xy[0] - rx, zone_target_xy[1] - ry)
        if dist < zone_stop_radius:
            return ControlDecision(0.0, 0.0, 'hold_zone')
        if dist < zone_brake_radius:
            v = speed_cap * (dist / zone_brake_radius)
        else:
            v = speed_cap
        v = clamp(v, 0.0, speed_cap)
        return ControlDecision(v, 0.0, f'approach_{mode.lower()}')

    if target_xy is None or last_target_sec is None:
        return ControlDecision(0.0, 0.0, 'no_target')
    if (now_sec - last_target_sec) > cfg.target_pose_timeout_sec:
        return ControlDecision(0.0, 0.0, 'stale_target')

    v, omega = compute_pure_pursuit(
        rx,
        ry,
        ryaw,
        target_xy[0],
        target_xy[1],
        lookahead_distance=lookahead,
        max_speed=speed_cap,
        max_angular_speed=max_angular_speed,
    )
    return ControlDecision(v, omega, 'pure_pursuit')
