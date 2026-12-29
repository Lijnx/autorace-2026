import math

from motion_control.kinematics import (
    compute_pure_pursuit,
    evaluate_watchdog_and_mode,
    normalize_angle,
    ramp_value,
    WatchdogConfig,
)


def test_normalize_angle_wrap():
    assert math.isclose(abs(normalize_angle(3 * math.pi)), math.pi, abs_tol=1e-6)
    assert math.isclose(abs(normalize_angle(-3 * math.pi)), math.pi, abs_tol=1e-6)
    assert math.isclose(
        normalize_angle(math.pi + 0.1), -(math.pi - 0.1), abs_tol=1e-6
    )


def test_ramp_no_overshoot():
    assert ramp_value(0.0, 0.8, 0.1) == 0.1
    assert ramp_value(0.75, 0.8, 0.1) == 0.8


def test_pure_pursuit_straight():
    v, omega = compute_pure_pursuit(0.0, 0.0, 0.0, 1.0, 0.0, 0.5, 0.8, 1.5)
    assert v > 0.0
    assert math.isclose(omega, 0.0, abs_tol=1e-6)


def test_watchdog_emergency_and_stale():
    cfg = WatchdogConfig()
    res = evaluate_watchdog_and_mode(
        now_sec=10.0,
        emergency_stop=True,
        mode='FOLLOW_TARGET',
        last_cmd_raw_sec=9.95,
        raw_v=0.5,
        raw_omega=0.0,
        last_target_sec=9.95,
        target_xy=(1.0, 0.0),
        robot_xy_yaw=(0.0, 0.0, 0.0),
        cfg=cfg,
        max_speed=0.8,
        max_angular_speed=1.5,
        lookahead=0.5,
    )
    assert res.v == 0.0 and res.reason == 'emergency_stop'

    stale = evaluate_watchdog_and_mode(
        now_sec=10.0,
        emergency_stop=False,
        mode='RAW_CMD',
        last_cmd_raw_sec=9.70,
        raw_v=0.5,
        raw_omega=0.0,
        last_target_sec=9.95,
        target_xy=(1.0, 0.0),
        robot_xy_yaw=(0.0, 0.0, 0.0),
        cfg=cfg,
        max_speed=0.8,
        max_angular_speed=1.5,
        lookahead=0.5,
    )
    assert stale.v == 0.0 and stale.reason == 'stale_cmd_raw'
