"""Independent evaluation only, after Gazebo and the controller have exited."""
import json
import math
import sys


def points():
    for line in sys.stdin:
        if not line.endswith('\n'):  # The recorder may stop during a write.
            break
        message = json.loads(line)
        for pose in message.get('pose', []):
            if pose.get('name') == 'robocar':
                p = pose['position']
                stamp = message['header']['stamp']
                t = int(stamp.get('sec', 0)) + int(stamp.get('nsec', 0)) * 1e-9
                q = pose['orientation']
                yield t, p.get('x', 0.), p.get('y', 0.), 2*math.atan2(q.get('z', 0.), q['w'])


if __name__ == '__main__':
    rows = list(points())
    _, x, y, yaw = rows[0]
    assert abs(x+1.42) < 0.005 and abs(y+1.84) < 0.005
    end, last_x, last_y, last_yaw = rows[-1]
    distance = last_x - x
    lateral = max(abs(py-y) for _, _, py, _ in rows)
    drift = max(abs(px-last_x)+abs(py-last_y) for t, px, py, _ in rows if end-t <= 0.2)
    print(f'Gazebo: ΔX={distance:.4f} m, peak |ΔY|={lateral:.4f} m, final drift={drift:.5f} m')
    assert drift < 0.001
    scenario = sys.argv[1]
    if scenario in ('left', 'right', 'corner'):
        turn = math.remainder(last_yaw-yaw, 2*math.pi)
        print(f'Gazebo: yaw={math.degrees(turn):+.2f}°, ΔY={last_y-y:.4f} m')
        assert abs(turn - (-1 if scenario == 'right' else 1)*math.pi/2) < .105
        shift = .30 if scenario == 'corner' else 0.
        assert math.hypot(distance-shift, last_y-y-shift) < .07
        assert all(abs(math.remainder(a-last_yaw, 2*math.pi)) < .005
                   for t, _, _, a in rows if end-t <= .2)
        sys.exit(0)
    assert lateral <= 0.05
    if scenario == 'resume':
        paused = [t for t, px, _, _ in rows if abs(px-x-.5) < .01]
        assert paused[-1]-paused[0] >= 3.
    goal = {'meter': 1., 'short': 0.15, 'resume': 1.}.get(scenario)
    if goal:
        assert abs(distance - goal) <= 0.03
    elif sys.argv[1] == 'invalid_front_range':
        assert 0 < distance < 1.
    else:
        assert 0 < distance < 0.15
