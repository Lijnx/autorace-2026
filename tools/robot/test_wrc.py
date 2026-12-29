import csv
import io
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from usb import mav
from wheel_watch import PulseGuard, check_imus, check_outputs, check_pulse, record, summarize
from wrc import change, different, CONFIG, FACTORY, PREVIOUS, WHEEL, throttle


class Fake:
    target = (1, 1)

    def __init__(self):
        self.values = FACTORY.copy()
        self.writes = []
        self.mav = self
        self.armed = False
        self.blocked = True

    def state(self):
        return dict(armed=self.armed, mode=4, safety_blocks=self.blocked)

    def param(self, key):
        return SimpleNamespace(param_value=self.values[key], param_type=9, param_id=key)

    def param_set_send(self, sysid, component, name, value, kind):
        self.writes.append(name.decode())
        self.values[name.decode()] = value

    def wait(self, name, timeout, test=None):
        if name in ('HEARTBEAT', 'SYS_STATUS'):
            return
        assert test(self.param(self.writes[-1]))


def test_enable_last_disable_first():
    link = Fake()
    current = link.values.copy()
    change(link, current, WHEEL)
    assert link.values == WHEEL and link.writes[-1] == 'WRC_ENABLE'
    link.writes.clear()
    change(link, current, FACTORY)
    assert link.values == FACTORY and link.writes[0] == 'WRC_ENABLE'


def test_lap_limit_only_with_safety_and_known_profile():
    link = Fake()
    link.values = dict(PREVIOUS, STAT_BOOTCNT=100, MOT_THR_MAX=40)
    for blocked, armed in ((False, False), (True, True)):
        link.blocked, link.armed = blocked, armed
        with pytest.raises(RuntimeError):
            throttle(link, link.values.copy(), True)
    link.armed = False
    for bad in (dict(WRC_RATE_I=0.), dict(STAT_BOOTCNT=99), dict(MOT_THR_MAX=42)):
        with pytest.raises(RuntimeError):
            throttle(link, {**link.values, **bad}, True)
    assert not link.writes
    assert throttle(link, link.values.copy(), True) == {'MOT_THR_MAX': 65}
    assert throttle(link, link.values.copy(), False) == {'MOT_THR_MAX': 40}
    assert link.writes == ['MOT_THR_MAX']*2


def test_dds_profile_matches_usb_restore():
    assert CONFIG['wheel_profile'] == PREVIOUS
    assert set(different(WHEEL, PREVIOUS)) == {'WRC_RATE_I', 'WRC2_RATE_I', 'CRUISE_THROTTLE'}


def test_retune_and_rollback():
    link = Fake()
    link.values = PREVIOUS.copy()
    current = link.values.copy()
    link.blocked = False
    with pytest.raises(RuntimeError, match='Safety'):
        change(link, current, WHEEL)
    assert not link.writes
    link.blocked = True
    change(link, current, WHEEL)
    assert link.writes == ['WRC_RATE_I', 'WRC2_RATE_I', 'CRUISE_THROTTLE']
    assert link.values == WHEEL
    link.writes.clear()
    change(link, current, PREVIOUS)
    assert link.writes[0] == 'CRUISE_THROTTLE' and link.values == PREVIOUS


def test_fail_closed():
    link = Fake()
    link.armed = True
    with pytest.raises(RuntimeError):
        change(link, FACTORY.copy(), WHEEL)
    link.armed = False
    with pytest.raises(ValueError):
        change(link, FACTORY.copy(), {**WHEEL, 'MOT_THR_MAX': 65})
    assert not link.writes
    assert different({'p': float('nan')}, {'p': 1.}) == ['p']


def test_failed_readback_keeps_disabled():
    link = Fake()
    link.wait = lambda *a: link.writes and link.values.update({link.writes[-1]: -1})
    with pytest.raises(RuntimeError, match='не подтверждён'):
        change(link, FACTORY.copy(), WHEEL)
    assert link.values['WRC_ENABLE'] == 0


def test_encoders(capsys):
    summarize([(0., 0., 0.), (.1, .01, 0.), (.2, .02, 0.)])
    out = capsys.readouterr().out
    assert '+0.0200' in out and '+0.0000' in out
    with pytest.raises(ValueError):
        summarize([(0., 0., 0.), (.1, .01, 0.), (1., .02, 0.)])


def test_real_pulse_and_stuck_wheel(capsys):
    path = Path(__file__).parent / 'testdata/wrc-20261225.csv'
    with path.open() as stream:
        samples = [(int(r['time_us'])*1e-6, int(r['left_um'])*1e-6, int(r['right_um'])*1e-6)
                   for r in csv.DictReader(stream)]
    check_pulse(samples)
    summarize(samples)
    out = capsys.readouterr().out
    assert '+0.0696' in out and '+0.0901' in out
    assert '+0.114' in out and '+0.139' in out
    with pytest.raises(ValueError, match='Правое: нет продвижения'):
        check_pulse([(t, left, 0.) for t, left, right in samples])
    with pytest.raises(ValueError, match='остановка'):
        check_pulse(samples[:-1] + [(samples[-1][0], .08, .090099)])


def test_one_sided_output_on_second_arm():
    def outputs(name):
        with (Path(__file__).parent / 'testdata' / name).open() as stream:
            return [(int(r['time_us'])*1e-6, int(r['servo1']), int(r['servo3']))
                    for r in csv.DictReader(stream)]

    check_outputs(outputs('wrc-20261225.csv'))
    check_outputs(outputs('wrc-reboot-20261225.csv'))
    with pytest.raises(ValueError, match='1000/1138'):
        check_outputs(outputs('wrc-repeat-20261225.csv'))


def replay(name, stuck=False, *, steady=False):
    samples, outputs = [], []
    guard = PulseGuard(steady=steady)
    with (Path(__file__).parent / 'testdata' / name).open() as stream:
        for r in csv.DictReader(stream):
            t = int(r['time_us'])*1e-6
            samples.append((t, int(r['left_um'])*1e-6,
                            0. if stuck else int(r['right_um'])*1e-6))
            outputs.append((t, int(r['servo1']), int(r['servo3'])))
            guard.check(samples, outputs)
    assert guard.finished


def test_guard_real_pulses():
    replay('wrc-20261225.csv')
    replay('wrc-reboot-20261225.csv')
    replay('wrc-disarm-20261225.csv')
    with pytest.raises(ValueError, match='долгий выход'):
        replay('wrc-hold-20261225.csv', steady=True)
    with pytest.raises(ValueError, match='1000/1138'):
        replay('wrc-repeat-20261225.csv')
    with pytest.raises(ValueError, match='1 мм'):
        replay('wrc-reboot-20261225.csv', stuck=True)


def test_planned_disarm():
    commands = []
    link = SimpleNamespace(target=(1, 1),
                           mav=SimpleNamespace(command_long_send=lambda *a: commands.append(a)))
    g = PulseGuard(test_disarm=True)
    g.start = (17., .1, .2)
    g.cut_if_ready(link, (17.4, .115, .209))
    assert not commands
    g.cut_if_ready(link, (17.5, .12, .211))
    g.cut_if_ready(link, (17.6, .13, .221))
    assert commands == [(1, 1, 400, 0, 0, 0, 0, 0, 0, 0, 0)]
    off = SimpleNamespace(get_type=lambda: 'HEARTBEAT', base_mode=0)
    g.observe(off)
    assert g.disarmed_at is None
    g.observe(SimpleNamespace(get_type=lambda: 'COMMAND_ACK', command=400, result=0))
    g.observe(SimpleNamespace(get_type=lambda: 'HEARTBEAT', base_mode=mav.MAV_MODE_FLAG_SAFETY_ARMED))
    assert g.disarmed_at is None
    g.observe(off)
    assert g.disarmed_at >= g.ack_at >= g.sent_at


def test_imu_clipping_boot88():
    def imu(x, y, z):
        return time.monotonic(), SimpleNamespace(xacc=x, yacc=y, zacc=z)

    vibration = SimpleNamespace(clipping_0=0, clipping_1=0)
    link = SimpleNamespace(latest={'RAW_IMU': imu(74, -18, -994),
                                   'SCALED_IMU2': imu(62, -21, -1008),
                                   'VIBRATION': (time.monotonic(), vibration)})
    check_imus(link, stationary=True)
    vibration.clipping_1 = 1070810
    with pytest.raises(RuntimeError, match='Насыщение'):
        check_imus(link, stationary=False)
    link.latest['SCALED_IMU2'] = imu(17593, 18080, 17686)
    with pytest.raises(RuntimeError, match='SCALED_IMU2'):
        check_imus(link, stationary=True)
    del link.latest['RAW_IMU']
    with pytest.raises(RuntimeError, match='Нет свежего RAW_IMU'):
        check_imus(link, stationary=True)


@pytest.mark.parametrize('left,right,reason', [
    (.04, .01, 'MAIN1'), (.01, .04, 'MAIN3'), (.01, -.01, 'MAIN3'),
])
def test_wheel_speed_limits(left, right, reason):
    with pytest.raises(ValueError, match=reason):
        PulseGuard().check([(0., 0., 0.), (.1, 0., 0.), (.2, left, right)],
                           [(.2, 1300, 1300)])


def test_guard_stale_repeated_and_long_output():
    def run(pairs):
        guard, samples = PulseGuard(), []
        for i, pair in enumerate(pairs):
            samples.append((i*.1, i*.01, i*.01))
            guard.check(samples, [(i*.1, *pair)])

    active, idle = (1350, 1350), (1000, 1000)
    with pytest.raises(ValueError, match='свежих выходов'):
        run([active, (None, None)])
    with pytest.raises(ValueError, match='Повторная'):
        run([active, idle, active])
    with pytest.raises(ValueError, match='долгий выход'):
        run([active]*16)


def test_steady_guard():
    def run(count, stall=False):
        guard, samples = PulseGuard(steady=True), []
        for i in range(count):
            samples.append((i*.1, i*.01, min(i, 15 if stall else count)*.01))
            guard.check(samples, [(i*.1, 1350, 1350)])
        samples.append((count*.1, samples[-1][1], samples[-1][2]))
        guard.check(samples, [(count*.1, 1000, 1000)])
        assert guard.finished

    run(31)
    with pytest.raises(ValueError, match='1 мм'):
        run(31, stall=True)
    with pytest.raises(ValueError, match='долгий выход'):
        run(36)


@pytest.mark.parametrize('guarded', [False, True])
def test_usb_disarm_only_when_enabled(monkeypatch, guarded):
    class Port:
        target = (1, 1)
        latest = {}

        def __init__(self):
            self.mav = self
            self.commands = []
            self.rates = []

        def param(self, key):
            assert key == 'MAV1_EXTRA1'
            return SimpleNamespace(param_value=1)

        def request_data_stream_send(self, *args):
            self.rates.append(args[-2])

        def command_long_send(self, *args):
            self.commands.append(args)

        def wait(self, name, timeout, test):
            if name == 'HEARTBEAT':
                assert not test(SimpleNamespace(base_mode=mav.MAV_MODE_FLAG_SAFETY_ARMED))
                assert test(SimpleNamespace(base_mode=0))
                return
            assert name == 'COMMAND_ACK'
            assert test(SimpleNamespace(command=self.commands[-1][2]))
            return SimpleNamespace(result=mav.MAV_RESULT_ACCEPTED)

    def broken(*args):
        raise RuntimeError('Потерян поток WHEEL_DISTANCE')

    monkeypatch.setattr('wheel_watch.wheels', broken)
    link = Port()
    with pytest.raises(RuntimeError, match='Потерян поток'):
        record(link, 5, io.StringIO(), PulseGuard() if guarded else None)
    assert link.rates == [10, 1]
    cuts = [cmd for cmd in link.commands if cmd[2] == mav.MAV_CMD_COMPONENT_ARM_DISARM]
    assert cuts == ([(1, 1, 400, 0, 0, 0, 0, 0, 0, 0, 0)] if guarded else [])
