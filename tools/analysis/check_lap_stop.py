"""Verify the race watchdog inside a dedicated, network-isolated Gazebo container."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import time

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from referee_console.sim_track_control import set_gate, set_light
from std_msgs.msg import Bool, String


def prepare():
    for attempt in range(3):
        try:
            set_gate('close')
            set_light('green')
            break
        except RuntimeError as exc:
            if attempt == 2 or 'timed out' not in str(exc):
                raise
    for attempt in range(3):
        result = subprocess.run([
            'gz', 'service', '-s', '/world/autorace_2026/set_pose/blocking',
            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '10000',
            '--req', 'name:"robocar",position:{x:-1.42,y:-1.74,z:0.00005},orientation:{w:1}',
        ], capture_output=True, text=True)
        if result.returncode == 0 and 'data: true' in result.stdout:
            return
        if attempt < 2 and 'timed out' in result.stderr:
            continue
        raise RuntimeError(f'Cannot reset Gazebo pose: {result.stderr}')


def exercise(node, mode, commands, states, emergency, parking):
    if node.count_publishers('/cmd_vel') or node.count_publishers('/state_machine/cmd_vel_raw'):
        raise RuntimeError('Stop other controllers first')
    prepare()
    commands.clear()
    states.clear()
    with open(f'local/guard-{mode}.log', 'w') as log:
        process = subprocess.Popen([
            'ros2', 'launch', 'robocar_lane', 'robocar_lane.launch.py', 'start_sim:=false',
            'race:=true', 'drive:='+str(mode != 'preview').lower(),
            'parking:='+str(parking).lower(),
        ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            end = time.monotonic()+35
            sent = None
            while time.monotonic() < end and process.poll() is None:
                rclpy.spin_once(node, timeout_sec=.1)
                if mode == 'preview':
                    if 'accelerate' in states:
                        assert not commands and not node.count_publishers('/cmd_vel')
                        assert not node.count_publishers('/state_machine/cmd_vel_raw')
                        print('preview: no publishers')
                        return
                    continue
                if not commands:
                    continue
                t, v, _ = commands[-1]
                if sent is None and v > .05:
                    assert node.count_publishers('/cmd_vel') == 1
                    sent = t
                    if mode == 'emergency':
                        emergency.publish(Bool(data=True))
                    else:
                        child = 'detector_node' if mode == 'detector' else 'lane_follower'
                        # Only kill the child started by this specific launch.
                        pid = subprocess.check_output(['pgrep', '-P', str(process.pid), '-f', '/'+child+' '])
                        os.kill(int(pid), signal.SIGKILL)
                if sent is not None and t-sent > 1.:
                    zero = next(i for i, (stamp, x, z) in enumerate(commands) if stamp > sent and x == z == 0.)
                    delay = commands[zero][0]-sent
                    print(mode, states, 'first zero:', round(delay, 3), 's')
                    assert delay < {'detector': .52, 'emergency': .10, 'controller': .31}[mode]
                    assert all(x == z == 0. for _, x, z in commands[zero:])
                    return
            raise RuntimeError((mode, states, commands[-3:]))
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=15)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--parking', action='store_true')
    args = parser.parse_args()
    if (not Path('/.dockerenv').exists() or os.listdir('/sys/class/net') != ['lo']
            or any(Path('/dev', d).exists() for d in ('ttyS3', 'ttyS0', 'video0'))):
        raise SystemExit('Only for an isolated Gazebo container')
    Path('local').mkdir(exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('lap_stop_observer')
    commands, states = [], []

    def command(msg):
        stamp = msg.header.stamp
        commands.append((stamp.sec+stamp.nanosec*1e-9, msg.twist.linear.x, msg.twist.angular.z))

    node.create_subscription(TwistStamped, '/cmd_vel', command, 10)
    node.create_subscription(String, '/lane/status', lambda msg: states.append(msg.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    emergency = node.create_publisher(Bool, '/safety/emergency_stop', 1)
    try:
        for mode in ('preview', 'emergency', 'detector', 'controller'):
            exercise(node, mode, commands, states, emergency, args.parking)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
