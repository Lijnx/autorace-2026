"""Record both encoders via USB (independent of the rover's ROS odometry).

Based on wheel_watch.py and per_wheel.py in Eugen2255/autorace-team b039cb1,
evidence/2026-12-24-bench. No arm, mode or motion commands. Only --guard
may request a normal Disarm on a fault or during a planned --test-disarm.
"""
import argparse
import csv
from datetime import datetime, timezone
import math
from pathlib import Path
import sys
import time

from usb import Link, mav


def check_imus(link, *, stationary):
    """Additional USB check for the dual-IMU Pixhawk; keep Rover PreArm mandatory."""
    now = time.monotonic()
    for kind in ('RAW_IMU', 'SCALED_IMU2', 'VIBRATION'):
        received, msg = link.latest.get(kind, (0., None))
        if msg is None or now-received > 2.5:
            raise RuntimeError(f'Нет свежего {kind}')
        if kind == 'VIBRATION':
            if msg.clipping_0 or msg.clipping_1:
                raise RuntimeError(f'Насыщение IMU: {msg.clipping_0}/{msg.clipping_1}')
        else:
            g = math.hypot(msg.xacc, msg.yacc, msg.zacc)/1000
            if g > 2. or (stationary and not .9 <= g <= 1.1):
                raise RuntimeError(f'{kind}: ускорение {g:.3f} g')


def check_timing(samples, minimum=3):
    if len(samples) < minimum:
        raise ValueError('Недостаточно WHEEL_DISTANCE')
    gaps = [b[0]-a[0] for a, b in zip(samples, samples[1:])]
    if min(gaps) <= 0 or max(gaps) > .35:
        raise ValueError('Нарушена последовательность WHEEL_DISTANCE')


def summarize(samples):
    check_timing(samples)
    print(f'WHEEL_DISTANCE: {(len(samples)-1)/(samples[-1][0]-samples[0][0]):.2f} Гц')
    for k, label in ((1, 'Левое'), (2, 'Правое')):
        speeds = [(b[k]-a[k])/(b[0]-a[0]) for a, b in zip(samples, samples[2:])]
        print(f'{label}: путь {samples[-1][k]-samples[0][k]:+.4f} м, '
              f'скорость {min(speeds):+.3f}…{max(speeds):+.3f} м/с')


def check_pulse(samples):
    """Assess one raised-wheel test. No inference about ground travel."""
    check_timing(samples)
    if samples[-1][0] - samples[0][0] < 1.5:
        raise ValueError('Короткая запись импульса')
    tail = [row for row in samples if row[0] >= samples[-1][0] - 1.]
    for k, label in ((1, 'Левое'), (2, 'Правое')):
        if samples[-1][k] - samples[0][k] < .01:
            raise ValueError(f'{label}: нет продвижения на 1 см')
        if max(row[k] for row in tail) - min(row[k] for row in tail) > .0005:
            raise ValueError(f'{label}: остановка не подтверждена')
    print('Оба канала: продвижение от 1 см, в последнюю секунду разброс не более 0,5 мм.')


def check_outputs(outputs):
    """Detect one-sided drive before or during a straight pulse, using MAIN trims."""
    since = None
    active = False
    for stamp, left, right in outputs:
        if left is None or right is None:
            if active:
                raise ValueError('Пропуск SERVO_OUTPUT_RAW во время импульса')
            continue
        active |= left != 1000 or right != 1000
        if (left == 1000) != (right == 1000):
            if since is None:
                since = stamp
            if stamp - since >= .3:
                raise ValueError(f'Односторонний выход MAIN1/MAIN3 {left}/{right} от 0,3 с. '
                                 'Не повторять Arm до проверки регуляторов.')
        else:
            since = None
    if not active or outputs[-1][1:] != (1000, 1000):
        raise ValueError('Не подтверждены импульс и возврат MAIN1/MAIN3 к 1000')


class PulseGuard:
    """One straight stand pulse. Times are Pixhawk seconds."""
    steady_limit_s = 3.4

    def __init__(self, test_disarm=False, *, steady=False):
        self.start = None
        self.single = None
        self.finished = False
        self.test_disarm = test_disarm
        self.steady = steady
        self.progress = None
        self.sent_at = None
        self.ack_at = None
        self.disarmed_at = None

    def observe(self, msg):
        if self.sent_at is None:
            return
        if (msg.get_type() == 'COMMAND_ACK' and msg.command == mav.MAV_CMD_COMPONENT_ARM_DISARM
                and self.ack_at is None):
            if msg.result != mav.MAV_RESULT_ACCEPTED:
                raise RuntimeError(f'Disarm отклонён: ACK {msg.result}')
            self.ack_at = time.monotonic()
            print(f'USB: ACK Disarm через {self.ack_at-self.sent_at:.3f} с', flush=True)
        if (self.ack_at is not None and self.disarmed_at is None and msg.get_type() == 'HEARTBEAT'
                and not msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED):
            self.disarmed_at = time.monotonic()
            print(f'USB: Disarmed через {self.disarmed_at-self.sent_at:.3f} с', flush=True)
        if self.ack_at is None and time.monotonic()-self.sent_at > 1:
            raise RuntimeError('Нет ACK Disarm')
        if self.disarmed_at is None and time.monotonic()-self.sent_at > 2:
            raise RuntimeError('Disarm не подтверждён')

    def cut_if_ready(self, link, sample):
        if not self.test_disarm or self.sent_at is not None or not self.start or self.finished:
            return
        t, left, right = sample
        if min(left-self.start[1], right-self.start[2]) >= .01:
            self.sent_at = time.monotonic()
            send_disarm(link)
            print(f'USB: тест Disarm при WHEEL_DISTANCE t={t:.6f} с', flush=True)

    def check(self, samples, outputs):
        now, left, right = samples[-1]
        if len(samples) >= 2:
            check_timing(samples[-2:], minimum=2)
        if len(samples) >= 3:
            t, a, b = samples[-3]
            for name, delta in [('MAIN1', left-a), ('MAIN3', right-b)]:
                speed = delta / (now-t)
                if not -.02 <= speed <= .18:
                    raise ValueError(f'{name}: скорость {speed:+.3f} м/с')
        _, a, b = outputs[-1]
        if a is None or b is None:
            if self.start is not None or now-samples[0][0] >= .35:
                raise ValueError('Нет свежих выходов MAIN1/MAIN3')
            return
        if a == b == 1000:
            self.finished = self.start is not None
            return
        if self.finished:
            raise ValueError('Повторная подача тяги')
        if self.start is None:
            self.start = samples[-1]
            self.progress = self.start
        if (a == 1000) != (b == 1000):
            if self.single is None:
                self.single = now
            if now - self.single >= .3:
                raise ValueError(f'Односторонний выход MAIN1/MAIN3 {a}/{b}')
        else:
            self.single = None
        t, x, y = self.progress
        if min(left-x, right-y) >= .001:
            self.progress = samples[-1]
        elif now-t >= .6:
            raise ValueError('Хотя бы одно колесо не прошло 1 мм за 0,6 с')
        if now-self.start[0] > (self.steady_limit_s if self.steady else 1.4):
            raise ValueError('Слишком долгий выход MAIN1/MAIN3')


def send_disarm(link):
    link.mav.command_long_send(*link.target, mav.MAV_CMD_COMPONENT_ARM_DISARM,
                               0, 0, 0, 0, 0, 0, 0, 0)


def request_disarm(link, reason):
    print(f'{reason}. Снимите тяговое питание! Запрашиваю Disarm по USB.',
          file=sys.stderr, flush=True)
    send_disarm(link)
    ack = link.wait('COMMAND_ACK', 1, lambda m: m.command == mav.MAV_CMD_COMPONENT_ARM_DISARM)
    if ack.result != mav.MAV_RESULT_ACCEPTED:
        raise RuntimeError(f'Disarm по USB отклонён: ACK {ack.result}, отключите питание привода!')
    link.wait('HEARTBEAT', 2, lambda m: not m.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
    print('USB: Disarmed подтверждён. Сверьте Hold и остановку.', file=sys.stderr, flush=True)


def wheels(link, seconds, guard):
    end = time.monotonic() + seconds
    deadline = time.monotonic() + 1.5  # allow stream setup before the operator prompt
    while (remaining := end - time.monotonic()) > 0:
        for msg in link.receive(min(.05, remaining) if guard else remaining):
            if guard:
                guard.observe(msg)
            if msg.get_type() == 'WHEEL_DISTANCE':
                deadline = time.monotonic() + .35
                yield msg
        if guard and time.monotonic() > deadline:
            raise RuntimeError('Потерян поток WHEEL_DISTANCE')


def record(link, seconds, output, guard=None):
    samples = []
    outputs = []
    writer = csv.writer(output)
    writer.writerow(['boot_s', 'left_m', 'right_m', 'servo1', 'servo3', 'armed', 'mode',
                     'safety_blocks'])
    # Rover fb773567 denies SET_MESSAGE_INTERVAL for 9000. On USB
    # WHEEL_DISTANCE belongs to EXTRA1. Restore the original stream rate.
    original = int(link.param('MAV1_EXTRA1').param_value)

    def interval(micros):
        link.mav.command_long_send(*link.target, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                   mav.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, micros, 0, 0, 0, 0, 0)
        ack = link.wait('COMMAND_ACK', 2, lambda m: m.command == mav.MAV_CMD_SET_MESSAGE_INTERVAL)
        if ack.result != mav.MAV_RESULT_ACCEPTED:
            raise RuntimeError(f'SERVO_OUTPUT_RAW: ACK {ack.result}')

    def extra1(rate):
        link.mav.request_data_stream_send(*link.target, mav.MAV_DATA_STREAM_EXTRA1,
                                          rate, int(rate > 0))

    try:
        extra1(10)
        interval(100000)
        for msg in wheels(link, seconds, guard):
            if msg.count != 2 or not all(math.isfinite(x) for x in msg.distance[:2]):
                raise ValueError('Недостоверные показания энкодеров')
            sample = (msg.time_usec*1e-6, *msg.distance[:2])
            samples.append(sample)
            received, servo = link.latest.get('SERVO_OUTPUT_RAW', (0., None))
            if time.monotonic() - received > .35 or (servo and servo.port != 0):
                servo = None
            state = link.state()
            outputs.append((sample[0], servo.servo1_raw if servo else None,
                            servo.servo3_raw if servo else None))
            writer.writerow([*sample, *outputs[-1][1:], state['armed'],
                             state['mode'], state['safety_blocks']])
            if guard:
                check_imus(link, stationary=False)
                guard.check(samples, outputs)
                guard.cut_if_ready(link, sample)
            if len(samples) == 5:
                check_timing(samples)
                if guard and (state['armed'] or state['mode'] != 4 or
                              any(pair[1:] != (1000, 1000) for pair in outputs[-3:])):
                    raise RuntimeError('До старта нужны Hold/Disarmed и выходы 1000/1000')
                print('USB: поток WHEEL_DISTANCE, два канала', flush=True)
        if guard and (link.state()['armed'] or not outputs or outputs[-1][1:] != (1000, 1000)):
            raise RuntimeError('К концу записи не подтверждены Disarm и нулевые выходы')
        if guard and guard.test_disarm and guard.disarmed_at is None:
            raise RuntimeError('Тест Disarm под тягой не подтверждён')
    except (OSError, ValueError, RuntimeError, KeyboardInterrupt) as error:
        if guard:
            request_disarm(link, str(error) or 'Прервано')
        raise
    finally:
        extra1(original)
        interval(0)
        if link.param('MAV1_EXTRA1').param_value != original:
            raise RuntimeError('Проверьте восстановление MAV1_EXTRA1')
    summarize(samples)
    return samples, outputs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--domain', required=True, type=int)
    parser.add_argument('--seconds', default=30., type=float)
    parser.add_argument('--pulse', action='store_true',
                        help='После записи проверить продвижение и остановку обоих колёс')
    parser.add_argument('--guard', action='store_true',
                        help='Только с --pulse: при отказе запросить Disarm по USB')
    parser.add_argument('--test-disarm', action='store_true',
                        help='На подставке запросить Disarm после 1 см на обоих энкодерах')
    parser.add_argument('--steady', action='store_true',
                        help='Для test-wheels --steady: один прямой импульс до 3 с')
    args = parser.parse_args()
    if args.steady and (not args.guard or args.test_disarm):
        parser.error('--steady требует --pulse --guard без --test-disarm')
    if args.test_disarm and not args.guard:
        parser.error('--test-disarm требует --guard и --pulse')
    if args.guard and not args.pulse:
        parser.error('--guard требует --pulse для одиночного импульса на подставке')
    if not 1 <= args.seconds <= 300:
        parser.error('Интервал записи: 1–300 секунд')
    directory = Path(__file__).resolve().parents[2]/'local/pixhawk/wrc'
    directory.mkdir(exist_ok=True, parents=True)
    path = directory/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ-wheels.csv')
    with Link(args.port) as link:
        if link.connect() != 'fb773567' or link.param('DDS_DOMAIN_ID').param_value != args.domain:
            raise RuntimeError('Проверьте прошивку и домен')
        boot = link.param('STAT_BOOTCNT').param_value
        print(path, link.state(), f'STAT_BOOTCNT={boot:g}', flush=True)
        if args.guard:
            if link.state()['armed'] or link.state()['mode'] != 4:
                raise RuntimeError('Для запуска --guard требуется Hold/Disarmed')
            for kind in ('RAW_IMU', 'SCALED_IMU2', 'VIBRATION'):
                if kind not in link.latest:
                    link.wait(kind, 2.5)
            check_imus(link, stationary=True)
        with path.open('x', buffering=1, newline='') as output:
            guard = PulseGuard(test_disarm=args.test_disarm, steady=args.steady) if args.guard else None
            samples, outputs = record(link, args.seconds, output, guard)
        state = link.state()
        print(state)
        if args.pulse:
            if state['armed'] or state['mode'] != 4:
                raise RuntimeError('Не подтверждён Hold/Disarmed')
            check_pulse(samples)
            check_outputs(outputs)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, RuntimeError) as error:
        sys.exit(str(error))
