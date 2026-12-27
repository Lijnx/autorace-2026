"""Reproduce the acceleration override and loss of the upstream controller."""
import math

from motion_control.motion_control_node import CommandGuard
import pytest


def test_fresh_stop_during_acceleration():
    guard = CommandGuard(.15, .025)
    guard.update(1., .1, .2, 1.)
    assert guard.output(1.) == (.1, .2, 'RAW_CMD')
    guard.update(1.025, 0., 0., 1.025)
    assert guard.output(1.025) == (0., 0., 'HOLD')
    guard.update(1.05, .06, 0., 1.05)
    assert guard.output(1.05)[0] == .06


@pytest.mark.parametrize('stamp,v,w', [
    (1.2, .10, 0.), (.9, .1, .1), (1.05, math.nan, 0.),
    (1.05, .101, 0.), (1.05, 0., .31), (1.05, -.01, 0.)])
def test_bad_command_latches(stamp, v, w):
    guard = CommandGuard(.15, .025)
    guard.update(1., .10, 0., 1.)
    guard.output(1.)
    guard.update(stamp, v, w, 1.05)
    assert guard.output(1.05)[:2] == (0., 0.)
    guard.update(1.1, .10, 0., 1.1)
    assert guard.output(1.1)[:2] == (0., 0.)


def test_watchdog_does_not_resume():
    guard = CommandGuard(.15, .025)
    guard.update(1., .1, .1, 1.)
    guard.output(1.)
    assert guard.output(1.16) == (0., 0., 'stale_cmd_raw')
    guard.update(1.17, .1, .1, 1.17)
    assert guard.output(1.17)[:2] == (0., 0.)


def test_lap_limits():
    guard = CommandGuard(.25, .04, .30)
    guard.update(1., .30, -.30, 1.)
    assert guard.output(1.25) == (.30, -.30, 'RAW_CMD')
    guard.update(1.251, .15, 0., 1.251)
    assert guard.output(1.251) == (0., 0., 'command_gap')
    guard = CommandGuard(.25, .04, .30)
    guard.update(1., .301, 0., 1.)
    assert guard.output(1.) == (0., 0., 'command_limit')


def test_parking_reverse_requires_opt_in_and_keeps_watchdog():
    guard = CommandGuard(.25, .025, .30, parking=True)
    guard.update(1., -.10, 0., 1.)
    assert guard.output(1.) == (-.10, 0., 'RAW_CMD')
    assert guard.output(1.26) == (0., 0., 'stale_cmd_raw')
    guard = CommandGuard(.25, .025, .30, parking=True)
    guard.update(1., -.101, 0., 1.)
    assert guard.output(1.) == (0., 0., 'command_limit')


def test_gazebo_idle_sample_before_clock():
    guard = CommandGuard(.25, .025, .30)
    guard.update(453.196, 0., 0., 0.)
    assert guard.output(0.) == (0., 0., 'WAITING')
    guard.update(453.225, 0., 0., 453.225)
    assert guard.output(453.225) == (0., 0., 'HOLD')
    guard.update(453.25, .01, 0., 453.25)
    assert guard.output(453.25)[0] == .01
    guard.update(453.28, 0., 0., 0.)
    assert guard.output(453.28) == (0., 0., 'invalid_stamp')


def test_delayed_zero_while_discovering_running_world():
    guard = CommandGuard(.25, .025, .30, parking=True)
    guard.update(208.74, 0., 0., 208.74)
    guard.update(208.79, 0., 0., 209.11)
    assert guard.output(209.11) == (0., 0., 'WAITING')
    guard.update(209.12, .10, 0., 209.12)
    assert guard.output(209.12) == (.10, 0., 'RAW_CMD')
    guard.update(209.13, 0., 0., 209.5)
    assert guard.output(209.5) == (0., 0., 'invalid_stamp')
