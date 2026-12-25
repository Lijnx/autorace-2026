"""Independent evaluation only, after Gazebo and the controller have exited."""
import json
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
                yield t, p.get('x', 0.), p.get('y', 0.)


if __name__ == '__main__':
    rows = list(points())
    _, x, y = rows[0]
    assert abs(x+1.42) < 0.005 and abs(y+1.84) < 0.005
    end, last_x, last_y = rows[-1]
    distance = last_x - x
    lateral = max(abs(py-y) for _, _, py in rows)
    drift = max(abs(px-last_x)+abs(py-last_y) for t, px, py in rows if end-t <= 0.2)
    print(f'Gazebo: ΔX={distance:.4f} m, peak |ΔY|={lateral:.4f} m, final drift={drift:.5f} m')
    assert drift < 0.001
    assert lateral <= 0.05
    goal = {'meter': 1., 'short': 0.15}.get(sys.argv[1])
    if goal:
        assert abs(distance - goal) <= 0.03
    elif sys.argv[1] == 'invalid_front_range':
        assert 0 < distance < 1.
    else:
        assert 0 < distance < 0.15
