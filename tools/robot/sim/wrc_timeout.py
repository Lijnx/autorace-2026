"""Offline experiment on ArduPilot fb773567 (GPL-3.0-or-later).

Use unmodified method bodies from the local source tree. No link to a vehicle.
Model only the PID path with filtering, notches and slew modification disabled.
"""
import hashlib
from pathlib import Path
import subprocess
import sys
import tempfile


def source(path, digest):
    data = (Path(sys.argv[1]) / 'libraries' / path).read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f'Expected ArduPilot fb773567: {path}')
    return data.decode()


def method(text, name):
    start = text.index(name)
    return text[start:text.index('\n}', start) + 2]


pid = source('AC_PID/AC_PID.cpp',
             'd7e0fb25e50b634a89ddef7eed803471509ff1aa9d5bf5067164d37499d07776')
wheel = source('AP_WheelEncoder/AP_WheelRateControl.cpp',
               '4b9fbe65474e82892c459e8d51383fa15d48473980004eee4907e70df0332109')
header = source('AP_WheelEncoder/AP_WheelRateControl.h',
                '2c171600eba14a0f05694fee9eedbce3e6cba0dab0c959d2858dd81c10ef27da')
timer = next(line for line in header.splitlines() if 'uint32_t' in line and '_last_update_ms' in line)
timeout = next(line for line in header.splitlines() if line.startswith('#define AP_WHEEL_RATE_CONTROL_TIMEOUT_MS'))
body = method(wheel, 'float AP_WheelRateControl::get_rate_controlled_throttle')
methods = '\n'.join(method(pid, name) for name in (
    'float AC_PID::update_all', 'void AC_PID::update_i', 'void AC_PID::reset_I',
    'float AC_PID::get_ff()'))

with tempfile.TemporaryDirectory() as tmp:
    binary = Path(tmp) / 'wrc'
    harness = Path(__file__).with_suffix('.cpp').read_text()
    for split in (False, True):
        test = (harness.replace('// TIMEOUT', timeout)
                .replace('// TIMER', timer.replace('_last_update_ms;', '_last_update_ms[2];')
                         if split else timer)
                .replace('// METHODS', methods + '\n' + (
                    body.replace('_last_update_ms', '_last_update_ms[instance]') if split else body)))
        subprocess.run(['g++', '-std=c++17', '-Wall', '-Werror', '-x', 'c++', '-', '-o', binary],
                       check=True, input=test, text=True)
        subprocess.run([binary, 'split' if split else 'shared'], check=True)
