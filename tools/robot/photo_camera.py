"""Camera-only container. stdin: J (preview) or P (save); stdout: count, size, JPEG."""
from pathlib import Path
import select
import sys
import time

import cv2 as cv


FOLDER = Path('/photos')


def lock_focus(camera, value):
    if not (camera.set(cv.CAP_PROP_AUTOFOCUS, 0) and camera.set(cv.CAP_PROP_FOCUS, value)):
        raise RuntimeError('Не удалось зафиксировать фокус')
    # Allow the lens to settle and discard frames queued before the change.
    for _ in range(5):
        if not camera.grab():
            raise RuntimeError('Нет кадров с камеры')


def run(camera):
    focus_file = FOLDER / 'focus.txt'
    focus = int(focus_file.read_text()) if focus_file.exists() else -1
    ids = [int(p.stem) for p in FOLDER.glob('*.png') if p.stem.isdecimal()]
    count, index = len(ids), max(ids, default=0) + 1
    yuyv = cv.VideoWriter_fourcc(*'YUYV')
    settings = [(cv.CAP_PROP_FOURCC, yuyv), (cv.CAP_PROP_FRAME_WIDTH, 640),
                (cv.CAP_PROP_FRAME_HEIGHT, 480), (cv.CAP_PROP_FPS, 15),
                (cv.CAP_PROP_BUFFERSIZE, 2)]
    for key, value in settings:
        camera.set(key, value)
    if any(camera.get(key) != value for key, value in settings):
        raise RuntimeError('Требуется YUYV 640×480 при 15 Гц')
    if focus >= 0:
        lock_focus(camera, focus)

    last_request = time.monotonic()
    while time.monotonic() - last_request < 20:
        # Drain V4L2 even when the browser is slower than the camera.
        if not camera.grab():
            raise RuntimeError('Нет кадров с камеры')
        if not select.select([sys.stdin], [], [], 0)[0]:
            continue
        request = sys.stdin.buffer.read(1)
        if request not in (b'J', b'P'):
            return
        last_request = time.monotonic()
        if request == b'P' and focus < 0:
            focus = int(camera.get(cv.CAP_PROP_FOCUS))
            lock_focus(camera, focus)
        if focus >= 0 and (camera.get(cv.CAP_PROP_AUTOFOCUS)
                           or camera.get(cv.CAP_PROP_FOCUS) != focus):
            raise RuntimeError('Фокус камеры изменился')
        ok, frame = camera.retrieve()
        if not ok or frame.shape != (480, 640, 3):
            raise RuntimeError('Ошибка получения кадра')
        if request == b'P':
            if not focus_file.exists():
                focus_file.write_text(f'{focus}\n')
            ok, png = cv.imencode('.png', frame, [cv.IMWRITE_PNG_COMPRESSION, 1])
            if not ok:
                raise RuntimeError('Ошибка кодирования PNG')
            with (FOLDER / f'{index:03d}.png').open('xb') as f:
                f.write(png)
            count += 1
            index += 1
            print(count, 0, flush=True)
            continue
        ok, data = cv.imencode('.jpg', frame, [cv.IMWRITE_JPEG_QUALITY, 65])
        if not ok:
            raise RuntimeError('Ошибка кодирования кадра')
        print(count, len(data), flush=True)
        sys.stdout.buffer.write(data)
        sys.stdout.buffer.flush()


if __name__ == '__main__':
    camera = cv.VideoCapture('/dev/video0', cv.CAP_V4L2)
    if not camera.isOpened():
        raise SystemExit('Камера /dev/video0 недоступна')
    auto = camera.get(cv.CAP_PROP_AUTOFOCUS)
    original = camera.get(cv.CAP_PROP_FOCUS)
    try:
        run(camera)
    finally:
        if auto:
            camera.set(cv.CAP_PROP_AUTOFOCUS, 1)
        else:
            camera.set(cv.CAP_PROP_FOCUS, original)
        camera.release()
