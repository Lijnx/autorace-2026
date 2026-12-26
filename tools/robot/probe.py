"""Passively detect the incompatible MAVLink 2 configuration seen on the stand."""
import fcntl
import os
import select
import struct
import sys
import termios
import time


def heartbeats(data):
    # MAVLink 2 HEARTBEAT: nine payload bytes, CRC-16/MCRF4XX, CRC_EXTRA=50.
    # Only use a valid frame to veto DDS startup. Silence never proves readiness.
    for i in range(len(data) - 20):
        if data[i:i+2] != b'\xfd\x09' or data[i+7:i+10] != b'\0\0\0':
            continue
        crc = 0xffff
        for value in data[i+1:i+19] + b'\x32':
            value ^= crc & 0xff
            value ^= (value << 4) & 0xff
            crc = (crc >> 8) ^ (value << 8) ^ (value << 3) ^ (value >> 4)
        if crc == int.from_bytes(data[i+19:i+21], 'little'):
            mode, _, _, flags, _, _ = struct.unpack_from('<IBBBBB', data, i+10)
            yield mode, bool(flags & 128)


def listen(fd):
    original = termios.tcgetattr(fd)
    settings = termios.tcgetattr(fd)
    settings[:6] = [0, 0, termios.CLOCAL | termios.CREAD | termios.CS8,
                    0, termios.B57600, termios.B57600]
    settings[6][termios.VMIN] = settings[6][termios.VTIME] = 0
    data = bytearray()
    try:
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        deadline = time.monotonic() + 2.5
        while (remaining := deadline - time.monotonic()) > 0:
            if select.select([fd], [], [], remaining)[0]:
                part = os.read(fd, 4096)
                if not part:
                    raise OSError('UART disconnected')
                data.extend(part)
    finally:
        termios.tcsetattr(fd, termios.TCSANOW, original)
    return data


def main():
    fd = os.open('/dev/ttyS3', os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)
        data = listen(fd)
    finally:
        os.close(fd)
    frames = list(heartbeats(data))
    if frames:
        mode, armed = frames[-1]
        print(f'UART3: MAVLink 2, 57600 baud, {len(frames)} HEARTBEAT, '
              f'mode={mode}, armed={armed}. Нужен XRCE-DDS 115200. Пуск заблокирован.',
              file=sys.stderr)
        return 2
    print('UART3: MAVLink 2 на 57600 не обнаружен. Связь DDS ещё не подтверждена.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
