"""Local camera preview and manual PNG capture over SSH. No laptop dependencies."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import re
import shlex
import subprocess
import threading


HERE = Path(__file__).resolve().parent


def connect(args):
    script = (HERE / 'photo_camera.py').read_text()
    remote = f'''set -e
test "$(stat -Lc %t /dev/video0)" = 51
if fuser -s /dev/video0; then echo 'Камера занята' >&2; exit 1; fi
folder="$HOME/autorace-2026/local/calibration/{args.series}"
mkdir -p "$folder"
exec docker run --rm --init -i --pull never --name autorace-photos --network none \
    --cap-drop ALL --security-opt no-new-privileges --device /dev/video0:/dev/video0:rw \
    --group-add "$(stat -Lc %g /dev/video0)" --mount "type=bind,src=$folder,dst=/photos" \
    --entrypoint python3 autorace-robot:lyrical '''
    ssh = ['ssh', '-T', '-a', '-x', '-o', 'ClearAllForwardings=yes',
           '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=6',
           '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=2']
    if args.socket:
        ssh.extend(['-S', args.socket, '-o', 'BatchMode=yes'])
    command = remote + shlex.join(['-Bu', '-c', script])
    return subprocess.Popen([*ssh, '--', args.robot, command],
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE)


class Camera:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.process = None

    def close(self):
        if self.process is not None:
            proc, self.process = self.process, None
            proc.stdin.close()
            proc.stdout.close()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()

    def request(self, photo=False):
        # Only one request in flight on the SSH channel, even with multiple tabs.
        with self.lock:
            if self.process is None or self.process.poll() is not None:
                self.close()
                self.process = connect(self.args)
            proc = self.process
            try:
                proc.stdin.write(b'P' if photo else b'J')
                proc.stdin.flush()
                count, size = map(int, proc.stdout.readline(64).split())
                if photo and size == 0:
                    return count, b''
                if photo or not 0 < size < 2_000_000:
                    raise ValueError('Некорректный размер кадра')
                data = proc.stdout.read(size)
                if len(data) != size or not data.startswith(b'\xff\xd8'):
                    raise ValueError('Повреждённый кадр')
                return count, data
            except (OSError, ValueError):
                self.close()
                raise


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass  # Avoid a log entry for every preview frame.

    def reply(self, body, content_type, count=None):
        self.send_response(200)
        if count is not None:
            self.send_header('X-Count', str(count))
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
        self.send_header('X-Frame-Options', 'DENY')
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def local(self):
        port = self.server.server_port
        return (self.headers.get('Host') in (f'127.0.0.1:{port}', f'localhost:{port}')
                and (self.path == '/' or self.headers.get('Sec-Fetch-Site') != 'cross-site'))

    def do_GET(self):
        if not self.local():
            return self.send_error(403)
        if self.path == '/':
            return self.reply((HERE / 'photos.html').read_bytes(), 'text/html; charset=utf-8')
        if self.path.partition('?')[0] != '/preview.jpg':
            return self.send_error(404)
        self.frame(False)

    def do_POST(self):
        if not self.local() or self.path != '/photo' or self.headers.get('X-Capture') != '1':
            return self.send_error(403)
        self.frame(True)

    def frame(self, photo):
        try:
            count, data = self.server.camera.request(photo)
        except (OSError, ValueError) as exc:
            print(f'Ошибка съёмки: {exc}', flush=True)
            return self.send_error(503)
        self.reply(data, 'text/plain' if photo else 'image/jpeg', count)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('robot', help='SSH: user@host')
    parser.add_argument('--socket', help='SSH ControlPath')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--series', default='chessboard', help='Capture folder name on Orange Pi')
    args = parser.parse_args()
    if not re.fullmatch(r'[a-zA-Z0-9_-]+', args.series):
        parser.error('Имя серии: латинские буквы, цифры, дефис или подчёркивание')
    with ThreadingHTTPServer(('127.0.0.1', args.port), Handler) as server:
        server.camera = Camera(args)
        print(f'http://127.0.0.1:{server.server_port}/  →  '
              f'~/autorace-2026/local/calibration/{args.series}/', flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.camera.close()


if __name__ == '__main__':
    main()
