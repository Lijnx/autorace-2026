"""USB setup for the low-speed stand. No arm, mode or movement commands.

Adapted from Eugen2255/autorace-team (b039cb1), evidence/2026-12-24-bench/
set_params.py. Only the eight wheel settings may be changed.
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys

import yaml

from usb import Link


ROOT = Path(__file__).resolve().parents[2]
CONFIG = yaml.safe_load((ROOT/'src/robocar_hardware/config/bench.yaml').read_text())
WHEEL = CONFIG['wheel_profile_i0']
PREVIOUS = {**WHEEL, 'WRC_RATE_I': 30., 'WRC2_RATE_I': 30., 'CRUISE_THROTTLE': 20}
FACTORY = {'WRC_ENABLE': 0, 'CRUISE_THROTTLE': 35,
           **{f'{wheel}_RATE_{gain}': value for wheel in ('WRC', 'WRC2')
              for gain, value in (('P', 2.), ('I', 2.), ('IMAX', 1.))}}


def different(values, expected):
    return [k for k, v in expected.items()
            if not math.isclose(values.get(k, math.nan), v, abs_tol=1e-6)]


def ensure_idle(link):
    status = link.state()
    if status['armed'] or status['mode'] != 4:
        raise RuntimeError('Требуется Hold/Disarmed')


def snapshot(link, domain):
    firmware = link.connect()
    ensure_idle(link)
    if firmware != 'fb773567':
        raise RuntimeError(f'Неизвестная версия Rover {firmware}')
    expected = {**CONFIG['profile'], **CONFIG['wheel_checks'], 'DDS_DOMAIN_ID': domain}
    params = {name: link.param(name).param_value
              for name in {**expected, **WHEEL, 'STAT_BOOTCNT': 0}}
    ensure_idle(link)
    errors = different(params, {k: v for k, v in expected.items() if k not in FACTORY})
    if errors:
        raise RuntimeError(f'Проверьте домен, привод и энкодеры: {errors}')
    return dict(firmware=firmware, state=link.state(), parameters=params)


def change(link, current, desired):
    if desired not in (FACTORY, WHEEL, PREVIOUS) or set(desired) != set(FACTORY):
        raise ValueError('Неизвестный профиль')
    # Disable first on rollback. Enable last, after all readbacks on setup.
    order = [k for k in desired if k != 'WRC_ENABLE']
    if desired == PREVIOUS:
        order.remove('CRUISE_THROTTLE')
        order.insert(0, 'CRUISE_THROTTLE')
    order.insert(len(order) if desired['WRC_ENABLE'] else 0, 'WRC_ENABLE')
    for key in order:
        value = desired[key]
        if not different(current, {key: value}):
            continue
        before = link.param(key)
        if different(current, {key: before.param_value}):
            raise RuntimeError(f'{key} изменён извне')
        link.wait('HEARTBEAT', 2)
        link.wait('SYS_STATUS', 2)
        ensure_idle(link)
        if not link.state()['safety_blocks']:
            raise RuntimeError('Для записи заблокируйте Safety')
        link.mav.param_set_send(*link.target, key.encode(), value, before.param_type)
        link.wait('PARAM_VALUE', 2, lambda m: m.param_id == key)
        readback = link.param(key).param_value
        print(f'{key}: {before.param_value} → {readback}', flush=True)
        if different({key: readback}, {key: value}):
            raise RuntimeError(f'{key} не подтверждён')
        current[key] = readback


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['inspect', 'apply', 'retune', 'restore'])
    parser.add_argument('--port', required=True)
    parser.add_argument('--domain', required=True, type=int)
    parser.add_argument('--backup', type=Path)
    args = parser.parse_args()
    if (args.action == 'restore') != bool(args.backup):
        parser.error('Только restore требует --backup <снимок до apply>')
    directory = ROOT/'local/pixhawk/wrc'
    directory.mkdir(exist_ok=True, parents=True)
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
    with Link(args.port) as link:
        snap = snapshot(link, args.domain)
        path = directory/f'{stamp}-{args.action}-before.json'
        with path.open('x') as output:
            json.dump(snap, output, indent=2, allow_nan=False)
        params = snap['parameters']
        print(path, snap['state'], {k: params[k] for k in WHEEL}, flush=True)
        if args.action == 'inspect':
            return
        if args.action == 'restore':
            saved = json.loads(args.backup.read_text())
            desired = next((profile for profile in (FACTORY, PREVIOUS)
                            if not different(saved['parameters'], {**CONFIG['profile'],
                                              **CONFIG['wheel_checks'], **profile,
                                              'DDS_DOMAIN_ID': args.domain})), None)
            if saved['firmware'] != snap['firmware'] or desired is None:
                raise RuntimeError('Снимок не соответствует исходному профилю')
        else:
            if different(params, PREVIOUS if args.action == 'retune' else FACTORY):
                raise RuntimeError('Требуется исходный профиль; сверьте снимок перед повтором')
            desired = WHEEL
        change(link, params.copy(), desired)
        after = snapshot(link, args.domain)
        (directory/f'{stamp}-{args.action}-after.json').write_text(json.dumps(after, indent=2))
        errors = different(after['parameters'], {**params, **desired})
        if errors:
            raise RuntimeError(f'Не пройдена итоговая сверка: {errors}')
        print('Профиль подтверждён, Hold/Disarmed.')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, RuntimeError, KeyError) as error:
        sys.exit(f'{error}. Не включайте тягу до полной сверки профиля.')
