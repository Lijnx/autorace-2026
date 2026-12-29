"""Passive race preparation and an explicit, single-boot operator start."""
import argparse
from collections import Counter
from contextlib import redirect_stdout
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from .bench import Bench, check_boot, exclusive
from .measure import Observer, require_hold
from .meter import RestCheck
from .odometry import summarize
from .recording import recording


ATTEMPTS = Path('/wrc-attempts')
# Private to this container. Unlike the attempt log, readiness must not survive
# stopping the runtime, a new Docker container, or a power cycle.
READY = Path('/dev/shm/robocar-race-ready')


def checked_boot(value, expected=None, directory=ATTEMPTS):
    if (type(value) not in (int, float) or not math.isfinite(value)
            or value <= 0 or int(value) != value):
        raise RuntimeError(f'Некорректный STAT_BOOTCNT: {value}')
    check_boot(directory, int(value) if expected is None else expected, value)
    return int(value)


def prepared_boot(domain, path=READY, directory=ATTEMPTS):
    if not path.is_file():
        raise RuntimeError('Сначала выполните robot prepare-race')
    saved_domain, boot = map(int, path.read_text().split())
    if saved_domain != domain:
        raise RuntimeError('Домен отличается от подготовленного')
    return checked_boot(boot, directory=directory)


def check_rest(samples, cfg):
    rest = RestCheck(cfg)
    rest.duration = max(rest.duration, 5.)
    for row in samples:
        rest.update(row)
    if not rest.ready():
        raise RuntimeError('Недостаточно данных для проверки покоя')
    return summarize(samples)


def sensor_rate(name, stamps, since):
    # Importing OpenCV and creating the detector pauses the bench executor.
    # Count only measurements taken after the perception workers started.
    stamps = [stamp for stamp in stamps if stamp >= since]
    if len(stamps) < 3 or any(not 0 < b-a <= 400_000_000 for a, b in zip(stamps, stamps[1:])):
        raise RuntimeError(f'{name}: проверьте частоту и метки')
    return (len(stamps)-1)*1e9 / (stamps[-1]-stamps[0])


def verify(bench, expected, directory=ATTEMPTS, calibration=Path('/lane.yaml')):
    """Check the profile before and after the runtime restart, without Arm."""
    # Fast DDS can discover services and deliver /ap/status before the
    # subscriber endpoints have acquired their ROS node names.
    bench.wait(1.5)
    bench.confirm_hold(disarmed=True)
    values = bench.read_profile(floor=True, require_wrc=True, lap=True)
    boot = checked_boot(values.get('STAT_BOOTCNT'), expected, directory)
    print(f'Pixhawk №{boot}, домен {bench.domain}, WRC, MOT_THR_MAX={values["MOT_THR_MAX"]}: OK')
    if expected is not None:
        from .track import WAITING, perception
        with perception(bench, calibration) as track:
            bench.track = track
            bench.cfg['scan_timeout_s'] = track.scan_config['scan_timeout']
            bench.cfg['meter']['camera_timeout_s'] = track.scan_config['camera_timeout']
            bench.wait_perception = True
            since = bench.now()
            # Retry a short dropout in the queue, without requiring a lane or
            # a traffic light here. Only a complete healthy window earns READY.
            for attempt in range(3):
                bench.wait(2.)
                bench.floor_graph()
                # Passive sensor check only. Both five-second measurements
                # already passed; the race measures rest again after carrying.
                pending = bench.floor_sensors()
                _, state, _, v, w = track.decision(bench)
                if v or w or (state != 'wait_green' and state not in WAITING):
                    raise RuntimeError(f'Проверка восприятия: {state}')
                try:
                    if pending or state != 'wait_green' or track.points(bench) is None:
                        reason = pending or ('invalid_scan' if state == 'wait_green' else state)
                        raise RuntimeError(WAITING[reason])
                    camera = sensor_rate('Камера', bench.camera_times, since)
                    lidar = sensor_rate('C1', bench.scan_times, since)
                except RuntimeError as exc:
                    if attempt == 2:
                        raise
                    print(f'{exc}. Повторяю проверку датчиков.', flush=True)
                    since = bench.now()
                    continue
                print(f'Камера {camera:.2f} Гц, C1 {lidar:.2f} Гц, OpenCV: OK')
                break
            bench.wait_perception = False
    bench.check_graph()
    status = bench.fresh_status()
    if status is None or '/ap/cmd_vel' in bench.last:
        raise RuntimeError('Нет статуса Pixhawk или обнаружены команды привода')
    require_hold(status)
    return boot


def prepare(expected):
    # First check raw ENU while runtime withholds /odom. Only after a successful
    # restart on the same boot can the second pass validate /odom against TF.
    READY.unlink(missing_ok=True)
    observer = Observer(odom=expected is not None)
    try:
        observer.record(5, preparing=True)
        samples = observer.samples
    finally:
        observer.destroy_node()
    bench = Bench(camera=True)
    try:
        metrics = check_rest(samples, bench.cfg)
        source = 'EKF' if expected is None else '/odom + TF'
        print(f'{source}: {metrics["hz"]:.2f} Гц, смещение '
              f'{1000*metrics["max_displacement_m"]:.2f} мм: OK')
        boot = verify(bench, expected)
        if expected is not None:
            with READY.open('x') as out:
                out.write(f'{bench.domain} {boot}\n')
            print('READY FOR RACE — Hold/Disarmed. Оставьте Safety мигающей до старта.')
        return boot
    finally:
        bench.destroy_node()


def diagnose(domain, seconds=15.):
    """Observe the normal start scene without entering the WRC/Arm code path."""
    from lidar_perception.roadworks import scan_quality
    from std_msgs.msg import Float32, String
    from .track import perception

    boot = prepared_boot(domain)
    print(f'Диагностика, Pixhawk №{boot}, домен {domain}. Safety мигает. Без Arm.', flush=True)
    with recording(domain, boot, 'diagnose') as path:
        if path is None:
            raise RuntimeError('Для диагностики нужна запись')
        bench = Bench(camera=True)
        try:
            lights, scans, reasons = Counter(), Counter(), Counter()
            targets = []
            bench.create_subscription(Float32, '/lane/error_m', lambda m: targets.append(m.data), 10)
            bench.create_subscription(String, '/mission/traffic_light/status',
                                      lambda m: lights.update([m.data]), 10)
            with perception(bench) as track:
                bench.wait(1.5)
                bench.check_graph()
                bench.confirm_hold(disarmed=True)
                checked_boot(bench.read_profile(floor=True, require_wrc=True, lap=True)
                             .get('STAT_BOOTCNT'), boot)
                targets.clear()
                lights.clear()
                frames = len(bench.camera_times)
                last_scan = None
                speed = spin = 0.
                end = time.monotonic()+seconds
                print(f'Запись {seconds:g} с. Оставьте робота неподвижным.', flush=True)
                while time.monotonic() < end:
                    rclpy.spin_once(bench, timeout_sec=.04)
                    status = bench.fresh_status()
                    if status is None or '/ap/cmd_vel' in bench.last or track.emergency:
                        raise RuntimeError('Проверьте статус Pixhawk и выходы')
                    require_hold(status)
                    if '/ap/twist/filtered' in bench.last:
                        twist = bench.last['/ap/twist/filtered'].twist
                        speed = max(speed, math.hypot(twist.linear.x, twist.linear.y))
                        spin = max(spin, abs(twist.angular.z))
                    scan = bench.last.get('/scan')
                    if scan is not None and scan is not last_scan:
                        last_scan = scan
                        cause, _, _ = scan_quality(scan, track.scan_config)
                        scans[cause or 'valid'] += 1
                        if track.latest:
                            reasons[track.wait_reason or track.latest[1]] += 1
                bench.check_graph()
                print(f'C1: {dict(scans)}; состояние при сканах: {dict(reasons)}')
                print(f'Полоса: {len(targets)} целей, {len(bench.camera_times)-frames} кадров; '
                      f'светофор: {dict(lights)}, красный подтверждён: {track.red_confirmed}')
                print(f'Pixhawk: максимум {speed:.4f} м/с, {spin:.4f} рад/с')
                bench.confirm_hold(disarmed=True)
        finally:
            bench.destroy_node()
    if not (path/'summary.json').is_file():
        raise RuntimeError('Проверьте целостность записи')


def race(domain, *, parking=False, no_light=False, no_gate=False):
    from .stand import align
    boot = prepared_boot(domain)
    if not sys.stdin.isatty():
        raise RuntimeError('Отменено')
    scenario = 'с парковкой и задним ходом' if parking else 'без парковки'
    if no_gate:
        scenario += ', без шлагбаума и остановки у стоп-линии'
    confirm = 'PARK' if parking else 'TRACK'
    start = ('Без светофора: Arm и старт сразу после подтверждения и проверок.'
             if no_light else 'Arm по зелёному.')
    print(f'Круг {scenario}, домен {domain}, Pixhawk №{boot}. До 0,30 м/с. '
          f'{start} После пауз движение возобновляется автоматически.')
    print('Оставьте Safety мигающей до подсказки. Установите робота на старт.', flush=True)
    with TemporaryDirectory(dir='/dev/shm') as tmp:
        lane = Path(tmp)/'lane.yaml'
        align(lane, no_light=no_light)
        if no_light or no_gate:
            print(f'Круг {scenario}. {start}', flush=True)
        if input('Трасса свободна, USB снят, разблокируйте Safety, оператор у выключателя. '
                 f'Для разрешения этого проезда введите {confirm}: ') != confirm:
            raise RuntimeError('Отменено')
        with recording(domain, boot, 'parking' if parking else 'race', lane=lane,
                       no_light=no_light, no_gate=no_gate):
            from .track import perception
            bench = Bench(camera=True)
            try:
                with perception(bench, lane, parking=parking, no_light=no_light,
                                no_gate=no_gate) as track:
                    track.aligned = True
                    bench.wrc_test('test-track', boot, track=track, prepared=True)
            finally:
                bench.destroy_node()


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument('action', choices=('ekf', 'odom', 'race', 'diagnose-start'))
    parser.add_argument('domain', type=int)
    parser.add_argument('--boot', type=int)
    parser.add_argument('--parking', action='store_true')
    parser.add_argument('--no-light', action='store_true', help='старт без светофора')
    parser.add_argument('--no-gate', action='store_true', help='проезд без шлагбаума')
    args = parser.parse_args()
    if (args.parking or args.no_light or args.no_gate) and args.action != 'race':
        parser.error('--parking, --no-light и --no-gate доступны только при старте')
    if (args.action == 'odom') != (args.boot is not None):
        parser.error('Номер загрузки передаётся только между этапами подготовки')
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        if rclpy.get_default_context().get_domain_id() != args.domain:
            raise RuntimeError('Домены терминала и контейнера различаются')
        with exclusive():
            if args.action == 'race':
                race(args.domain, parking=args.parking, no_light=args.no_light, no_gate=args.no_gate)
            elif args.action == 'diagnose-start':
                diagnose(args.domain)
            else:
                with redirect_stdout(sys.stderr):
                    boot = prepare(args.boot)
                if args.action == 'ekf':
                    print(boot)
    except (RuntimeError, ValueError, OSError, EOFError, KeyboardInterrupt) as exc:
        print(f'{args.action}: {exc or "прервано"}', file=sys.stderr)
        if args.action == 'race':
            print('При движении снимите питание! Проверьте Hold и Disarm.', file=sys.stderr)
        return 1
    finally:
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
