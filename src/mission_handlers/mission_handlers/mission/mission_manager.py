"""Single race supervisor. All times are ROS seconds, all distances in metres."""
import math

import numpy as np

from motion_control.kinematics import ramp_value
from lidar_perception.roadworks import absolute, block_pair, blocked, refine, relative, scan_points, slalom
from ..barrier.barrier_handler import barrier_state
from ..finish.finish_handler import finish_distance
from ..traffic_light.traffic_light_handler import light_state
from ..stop_line.stop_line_handler import line_distance


class MissionManager:
    def __init__(self, p):
        self.p = p
        self.phase = 'wait_green'
        self.fault = self.start = self.last_tick = None
        self.pose = self.odom_stamp = self.points = None
        self.image_stamp = self.scan_stamp = None
        self.stationary = self.pair = self.finish = None
        self.travel = self.entered = self.velocity = self.spin = 0.
        self.green = self.seen_open = self.seen_closed = self.pair_count = 0
        self.frame_ok = False
        self.detector_stamp = self.ready = self.gate_time = None
        self.line_target = self.hold_pose = None
        self.line_count = 0
        self.closed_at_stop = False
        self.light = self.barrier = 'unknown'
        self.release = True  # physical supervisor holds this false until Guided/enable
        self.can_release = False
        self.recovery_scans = 0
        self.green_after = -math.inf

    def detections(self, stamp, labels):
        if self.detector_stamp is not None:
            gap = stamp-self.detector_stamp
            if gap <= 0:
                return
            if gap > self.p['detector_timeout']:
                self.green = self.seen_open = self.seen_closed = 0
                self.stop('stale_detector')
        self.detector_stamp = stamp
        self.light, self.barrier = light_state(labels), barrier_state(labels)
        if self.phase == 'wait_green':
            self.green = (self.green+1 if self.light == 'green' and not self.recovery_scans
                          and stamp > self.green_after else 0)
        if self.phase in ('to_gate', 'gate_wait'):
            self.seen_closed = self.seen_closed+1 if self.barrier == 'closed' else 0
            if self.phase == 'gate_wait' and stamp > self.gate_time:
                if self.seen_closed >= 3:
                    self.closed_at_stop = True
                self.seen_open = self.seen_open+1 if self.barrier == 'open' else 0
        if self.phase == 'gate_cross' and self.barrier == 'closed':
            self.stop('gate_closed')

    def change(self, phase):
        self.phase = phase
        self.entered = self.travel
        self.stationary = None
        self.hold_pose = None

    def stop(self, reason):
        if self.start is not None:
            self.fault = self.fault or reason
        elif reason == 'invalid_scan':
            self.green = 0
            self.can_release = False
            self.recovery_scans = 3
        return 0., 0., self.fault or reason

    def odom(self, stamp, pose, velocity, spin):
        if not all(map(math.isfinite, (*pose, velocity, spin, stamp))):
            self.stop('invalid_odom')
            self.odom_stamp = None
            return
        if self.odom_stamp is not None:
            dt = stamp-self.odom_stamp
            if dt <= 0.:
                return
            dx, dy, yaw = relative(pose, self.pose)
            if self.start is not None:
                if (dt > self.p['odom_timeout'] or math.hypot(dx, dy) > .015+.17*dt
                        or abs(yaw) > .04+.5*dt or abs(velocity) > .15 or abs(spin) > .55):
                    self.stop('odom_jump')
                self.travel += math.hypot(dx, dy)
        self.odom_stamp, self.pose, self.velocity, self.spin = stamp, pose, velocity, spin
        if abs(velocity) > .005 or abs(spin) > .025:
            self.stationary = None
        elif self.stationary is None:
            self.stationary = stamp
        if self.phase in ('gate_wait', 'brake_hold'):
            if self.hold_pose is None and self.held(.25):
                self.hold_pose = pose
            if self.hold_pose is not None:
                x, y, yaw = relative(pose, self.hold_pose)
                if math.hypot(x, y) > .005 or abs(yaw) > .015:
                    self.stop('hold_drift')

    def scan(self, stamp, scan):
        if self.scan_stamp is not None and stamp <= self.scan_stamp:
            return
        self.points = scan_points(scan, self.p)
        self.scan_stamp = stamp
        if self.points is None or self.pose is None:
            self.stop('invalid_scan')
            return
        if self.phase == 'wait_green' and self.recovery_scans:
            self.recovery_scans -= 1
            self.green_after = stamp
        if self.phase == 'roadworks':
            self.pair = refine(self.points, self.pose, self.pair, self.side, self.p)
        if self.phase == 'track' and self.travel >= self.p['roadworks_after_m']:
            pair = block_pair(self.points, self.p)
            if pair is None:
                self.pair_count = 0
                return
            origin, side = pair
            estimate = absolute(origin, self.pose)
            if self.pair is not None:
                dx, dy, dw = relative(estimate, self.pair)
                if side != self.side or math.hypot(dx, dy) > .035 or abs(dw) > .065:
                    self.pair_count = 0
            self.pair, self.side = estimate, side
            self.pair_count += 1
            if self.pair_count >= 3:
                self.change('roadworks')

    def image(self, stamp, bgr, lane, detector):
        if self.image_stamp is not None and stamp-self.image_stamp > self.p['camera_timeout']:
            self.stop('stale_camera')
            self.green = 0
        self.image_stamp = stamp
        self.frame_ok = bool(np.ptp(lane.road) > 40 and np.std(bgr) > 8)
        if self.phase == 'to_gate' and self.travel-self.entered > self.p['gate_after_m']:
            distance = line_distance(lane.road, detector.origin, detector.SCALE)
            if distance is not None and .18 < distance < .70 and self.line_count < 3:
                target = self.travel + distance
                if self.line_target is None or abs(self.line_target-target) > .04:
                    self.line_count = 0
                self.line_target = target
                self.line_count += 1
            elif self.line_count < 3:
                self.line_count = 0
        elif self.phase == 'finish':
            distance = finish_distance(lane.road, detector.origin, detector.SCALE)
            if distance is not None and .23 < distance < .66:
                target = self.travel + distance + self.p['finish_extra_m']
                if self.finish is not None and abs(self.finish-target) < .04:
                    self.change('cross_line')
                self.finish = target
            else:
                self.finish = None

    def command(self, now, error, yaw_rate, distance):
        self.can_release = False
        if self.fault or self.phase == 'done':
            return 0., 0., self.fault or 'done'
        p = self.p
        for name, stamp in (('camera', self.image_stamp), ('scan', self.scan_stamp),
                            ('odom', self.odom_stamp), ('detector', self.detector_stamp)):
            # Gazebo streams /clock and sensors independently. Bound the skew
            # to one control tick; wall-clock profiles have no such allowance.
            if stamp is None or not -p.get('clock_skew', 0.) <= now-stamp <= p[name+'_timeout']:
                return self.stop('stale_'+name)
        if self.points is None or distance is None or math.isnan(distance):
            return self.stop('invalid_scan')
        if not self.frame_ok:
            return self.stop('invalid_frame')
        if self.phase == 'wait_green':
            if self.ready is None:
                self.ready = now
            if now-self.ready > p['traffic_timeout']:
                self.fault = 'traffic_timeout'
                return self.stop(self.fault)
            self.can_release = (not self.recovery_scans and self.green >= p['green_frames'] and self.held(.25)
                                and error is not None and math.isfinite(error)
                                and distance >= p['stop_range'])
            if not self.can_release or not self.release:
                return 0., 0., 'wait_green'
            self.start = now
            self.change('accelerate')
        if now-self.start >= p['max_duration_s']:
            return self.stop('race_timeout')
        if self.last_tick is not None and not 0 <= now-self.last_tick <= .25:
            return self.stop('timer_gap')
        dt = now-self.last_tick if self.last_tick is not None else 0.
        self.last_tick = now
        if self.phase == 'accelerate' and self.travel >= p['brake_m']:
            self.change('brake_hold')
        if self.phase == 'brake_hold':
            self.can_release = self.held(p['brake_hold_s'])
            if self.can_release and self.release:
                self.change('track')
        if self.phase == 'roadworks':
            x, y, yaw = relative(self.pose, self.pair)
            if abs(y) > .16 or abs(yaw) > .78:
                return self.stop('off_path')
            if x > 2*p['block_pitch_m']+.23:
                self.change('to_gate')
        if self.phase == 'to_gate':
            if self.travel-self.entered > p['gate_limit_m']:
                return self.stop('missing_stop_line')
            if self.line_count >= 3 and self.line_target-self.travel <= p['gate_stop_m']:
                self.change('gate_wait')
                self.gate_time = now
                self.closed_at_stop = self.seen_closed >= 3
                self.seen_open = 0
        if self.phase == 'gate_wait':
            if now-self.gate_time >= p['gate_timeout']:
                return self.stop('gate_timeout')
            self.can_release = (self.held(p['gate_wait_s']) and self.closed_at_stop
                                and self.seen_open >= p['gate_frames'])
            if self.can_release and self.release:
                self.change('gate_cross')
        if self.phase == 'gate_cross' and self.travel-self.entered > 1.:
            self.change('finish')
        if self.phase == 'finish' and self.travel-self.entered > p['finish_limit_m']:
            return self.stop('missing_finish')
        if self.phase == 'cross_line' and self.travel >= self.finish:
            self.change('done')
        if self.phase in ('brake_hold', 'gate_wait', 'done'):
            return 0., 0., self.phase
        if self.phase == 'roadworks':
            v, w = slalom(self.pose, self.pair, self.side, p)
        else:
            if error is None or yaw_rate is None or not math.isfinite(error):
                return self.stop('lost_lane')
            if distance < p['stop_range']:
                return self.stop('obstacle')
            v, w = p['speed'], yaw_rate
            if self.phase == 'accelerate':
                v = ramp_value(0., v, .25*(now-self.start+dt))
                if p['brake_m']-self.travel < .09:
                    v = min(v, .06)
        if not math.isfinite(v+w) or abs(v) > .100001 or abs(w) > .300001:
            return self.stop('invalid_command')
        if blocked(self.points, v, w, p['margin_m']):
            return self.stop('footprint')
        return v, w, self.phase

    def held(self, duration):
        return self.stationary is not None and self.odom_stamp-self.stationary >= duration
