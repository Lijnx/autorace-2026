"""MAVLink over a local serial port or a Windows COM port from WSL2."""
import base64
from collections import deque
import os
import re
import select
import subprocess
import time

from pymavlink.dialects.v20 import ardupilotmega as mav


# Binary pipes, no TCP listener or persistent USB forwarding. On EOF close
# the port even if the device has stopped supplying telemetry.
BRIDGE = r"""
$ErrorActionPreference = 'Stop'
$p = [IO.Ports.SerialPort]::new('PORT_NAME',115200)
try {
    $p.Open()
    $p.WriteTimeout = 500
    $src = [Console]::OpenStandardInput()
    $sink = [Console]::OpenStandardOutput()
    $rx = [byte[]]::new(8192)
    $tx = [byte[]]::new(4096)
    $read = $src.ReadAsync($tx,0,$tx.Length)
    while ($true) {
        if ($read.IsCompleted) {
            $n = $read.Result
            if ($n -eq 0) { break }
            $p.Write($tx,0,$n)
            $read = $src.ReadAsync($tx,0,$tx.Length)
        }
        $avail = [Math]::Min($rx.Length,$p.BytesToRead)
        if ($avail -gt 0) {
            $n = $p.Read($rx,0,$avail)
            $sink.Write($rx,0,$n)
            $sink.Flush()
        } else { [Threading.Thread]::Sleep(4) }
    }
} finally { $p.Dispose() }
"""


class Link:
    def __init__(self, port):
        self.proc = None
        if re.fullmatch(r'COM[1-9][0-9]*', port) and os.name == 'posix':
            code = BRIDGE.replace('PORT_NAME', port).encode('utf-16le')
            self.proc = subprocess.Popen(
                ['powershell.exe', '-NoProfile', '-NonInteractive', '-EncodedCommand',
                 base64.b64encode(code).decode()], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                bufsize=0)
            self.reader, writer = self.proc.stdout, self.proc.stdin
        else:
            import serial
            self.reader = writer = serial.Serial(port, 115200, timeout=0.1, write_timeout=0.5,
                                                exclusive=True)
        self.mav = mav.MAVLink(writer, srcSystem=255, srcComponent=190)
        self.mav.robust_parsing = True
        self.target = None
        self.latest = {}
        self.pending = deque()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        if self.proc:
            self.proc.stdin.close()
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self.reader.close()

    def receive(self, seconds):
        end = time.monotonic() + seconds
        while (left := end-time.monotonic()) > 0:
            if self.pending:
                data = b''
            elif self.proc:
                if not select.select([self.reader], [], [], left)[0]:
                    return
                data = self.reader.read(8192)
                if not data:
                    raise OSError('Нет связи с COM-портом')
            else:
                data = self.reader.read(max(1, self.reader.in_waiting))
            if data:
                self.pending.extend(self.mav.parse_buffer(data) or [])
            # wait() may return before the end of a read containing multiple frames.
            while self.pending:
                msg = self.pending.popleft()
                kind = msg.get_type()
                sender = (msg.get_srcSystem(), msg.get_srcComponent())
                if kind == 'HEARTBEAT' and sender[1] == mav.MAV_COMP_ID_AUTOPILOT1:
                    if (msg.type != mav.MAV_TYPE_GROUND_ROVER
                            or msg.autopilot != mav.MAV_AUTOPILOT_ARDUPILOTMEGA
                            or self.target not in (None, sender)):
                        raise RuntimeError('Ожидается единственный ArduRover')
                    self.target = sender
                if sender == self.target and kind != 'BAD_DATA':
                    self.latest[kind] = (time.monotonic(), msg)
                    yield msg

    def wait(self, kind, timeout=3, test=lambda m: True):
        for msg in self.receive(timeout):
            if msg.get_type() == kind and test(msg):
                return msg
        raise TimeoutError(f'Нет ответа {kind}')

    def connect(self):
        self.wait('HEARTBEAT', 6)
        self.mav.command_long_send(*self.target, mav.MAV_CMD_REQUEST_MESSAGE, 0,
                                   mav.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)
        version = self.wait('AUTOPILOT_VERSION')
        self.wait('SYS_STATUS')
        return bytes(version.flight_custom_version).decode('ascii', 'replace')

    def state(self):
        now = time.monotonic()
        beat_at, beat = self.latest['HEARTBEAT']
        sys_at, status = self.latest['SYS_STATUS']
        if now - min(beat_at, sys_at) > 2.5:
            raise RuntimeError('Устаревший статус Pixhawk')
        return dict(mode=beat.custom_mode,
                    armed=bool(beat.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED),
                    safety_blocks=not bool(status.onboard_control_sensors_enabled
                                           & mav.MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS))

    def param(self, key):
        for _ in range(3):
            self.mav.param_request_read_send(*self.target, key.encode('ascii'), -1)
            try:
                return self.wait('PARAM_VALUE', 1, lambda m: m.param_id == key)
            except TimeoutError:
                pass
        raise TimeoutError(f'Pixhawk не ответил на запрос {key}')
