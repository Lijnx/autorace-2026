"""Single race supervisor. All times are ROS seconds, all distances in metres."""
from collections import deque
import math
from statistics import median

import cv2
import numpy as np

from lidar_perception.roadworks import (
    absolute, block_pair, blocked, measure_blocks, refine, relative, scan_points, scan_quality,
    slalom, update_blocks,
)
from ..parking.station import Parking
from ..barrier.barrier_handler import GateFlag, barrier_state, gate_corridor_clear
from ..finish.finish_handler import finish_distance
from ..traffic_light.traffic_light_handler import light_state
from ..stop_line.stop_line_handler import line_distance
from .recovery import EdgeHistory, LaneHistory, jumped


RECOVERABLE = {'invalid_scan', 'stale_scan', 'stale_camera', 'stale_detector', 'stale_odom',
               'incomplete_frame', 'camera_covered', 'lost_lane', 'stale_imu'}
HOLDS = ('brake_hold', 'gate_wait', 'park_select', 'park_hold')
GATE_CROSS_M = 1.


class MissionManager:
    def __init__(self, p, *, supervised_start=False):
        self.p = p
        self.supervised_start = supervised_start
        self.raw_pose = None
        self.history = LaneHistory()
        self.edges = EdgeHistory()
        self.jumps = 0
        self.phase = 'wait_green'
        self.fault = self.start = self.last_tick = None
        self.pose = self.odom_stamp = self.points = None
        self.image_stamp = self.scan_stamp = None
        self.stationary = self.pair = self.finish = None
        self.layout = None
        self.travel = self.entered = self.velocity = self.spin = 0.
        self.green = self.seen_open = self.seen_closed = self.pair_count = 0
        self.camera_fault = self.wait_reason = None
        self.detector_stamp = self.ready = self.gate_time = None
        self.line_target = self.hold_pose = None
        self.line_estimates = deque(maxlen=3)
        self.line_limit = None
        self.gate_sightings = deque(maxlen=2)
        self.closed_at_stop = False
        self.gate_flag = GateFlag()
        self.gate_release = None
        self.open_since = self.last_open = self.clear_since = None
        self.light = self.barrier = 'unknown'
        self.release = not supervised_start  # physical supervisor authorizes motion after Guided/enable
        self.can_release = False
        self.recovery_scans = 0
        self.green_after = -math.inf
        self.green_since = self.red_since = None
        self.red_confirmed = not p.get('require_red', False)
        self.nominal_stop = p['brake_m'] + p['start_behind_m']
        self.brake_target = self.nominal_stop
        self.braking = False
        self.zone = []
        self.ramp_speed = 0.
        self.pause_reason = None
        self.resume_sensors = not p.get('require_red', False)
        self.pause_since = None
        self.braked_at = None
        self.parking = Parking(p) if p.get('parking') else None
        self.heading_ready = False
        self.rear_clear = False
        self.gate_after, self.gate_limit = p['gate_after_m'], p['gate_limit_m']

    def searching_gate(self):
        return (self.phase == 'to_gate' and not self.p.get('no_gate')
                and self.travel-self.entered > self.gate_after)

    def gate_visible(self, stamp):
        return (len(self.gate_sightings) == 2 and self.gate_sightings[-1] <= stamp
                and stamp-self.gate_sightings[0] <= self.p['gate_seen_s'])

    def observe_line(self, stamp, road, detector):
        p = self.p
        if self.line_target is not None and self.line_target-self.travel <= p['gate_line_lock_m']:
            return
        distance = line_distance(road, detector.origin, detector.SCALE, p['gate_line_contrast'])
        if distance is None or not .18 < distance < .70:
            self.line_estimates.clear()
            return
        # Sliding median of positions along the route (autorace-team 97c1b6d).
        estimates = self.line_estimates
        estimates.append(self.travel + distance)
        if len(estimates) < 3 or max(estimates)-min(estimates) > p['gate_line_spread_m']:
            return
        target = median(estimates)
        if self.line_target is None:
            self.line_limit = target + p['gate_line_adjust_m']
        elif target > self.line_target:
            # A missed flag must never move a planned stop farther away.
            if not self.gate_visible(stamp) or target > self.line_limit:
                return
        self.line_target = target

    def detections(self, stamp, labels):
        if self.detector_stamp is not None:
            gap = stamp-self.detector_stamp
            if gap <= 0:
                return
            if gap > self.p['detector_timeout']:
                self.red_since = self.green_since = None
                self.green = self.seen_open = self.seen_closed = 0
                self.stop('stale_detector')
        self.detector_stamp = stamp
        self.light, self.barrier = light_state(labels), barrier_state(labels)
        if self.phase == 'wait_green':
            if self.light == 'red':
                if self.red_since is None:
                    self.red_since = stamp
                if stamp-self.red_since >= self.p['red_min_s']:
                    self.red_confirmed = True
            else:
                self.red_since = None
            if (self.red_confirmed and self.light == 'green' and not self.recovery_scans
                    and stamp > self.green_after):
                if not self.green:
                    self.green_since = stamp
                self.green += 1
            else:
                self.green = 0
        searching = self.searching_gate()
        if searching and self.barrier in ('closed', 'open'):
            self.gate_sightings.append(stamp)
        if self.phase == 'gate_wait' and stamp > self.gate_time:
            at_rest = self.stationary is not None and stamp >= self.stationary
            self.seen_closed = self.seen_closed+1 if self.barrier == 'closed' and at_rest else 0
            if self.seen_closed >= 3:
                self.closed_at_stop = True
            # An ambiguous frame containing a lowered flag vetoes release.
            if 'barrier_closed' in labels:
                if self.clear_since is not None and stamp >= self.clear_since:
                    self.gate_flag.reset()
                self.reset_opening()
            elif self.barrier == 'open' and self.closed_at_stop:
                if self.last_open is None or stamp-self.last_open > self.p['detector_timeout']:
                    self.open_since = stamp
                    self.seen_open = 0
                self.last_open = stamp
                self.seen_open += 1
        if self.phase == 'gate_cross' and 'barrier_closed' in labels:
            self.stop('gate_closed')

    def reset_opening(self):
        self.seen_open = 0
        self.open_since = self.last_open = self.clear_since = None
        self.gate_flag.clear_since = None

    def green_confirmed(self):
        return (self.green >= self.p['green_frames'] and self.green_since is not None
                and self.detector_stamp-self.green_since >= self.p['green_min_s']-1e-8)

    def change(self, phase):
        self.history.clear()
        # The chequered strip changes the stopping target, not the lane.
        if (self.phase, phase) != ('finish', 'cross_line'):
            self.edges.clear()
        if phase == 'to_gate':
            self.line_estimates.clear()
            self.line_target = self.line_limit = None
            self.gate_sightings.clear()
            self.seen_closed = 0
        if phase == 'gate_wait':
            self.closed_at_stop = False
            self.gate_flag.reset()
            self.gate_release = None
            self.seen_closed = 0
            self.reset_opening()
        self.phase = phase
        self.entered = self.travel
        self.stationary = None
        self.hold_pose = None

    def stop(self, reason):
        if self.fault:
            return 0., 0., self.fault
        if reason in RECOVERABLE and self.phase != 'done':
            self.line_estimates.clear()
            self.gate_sightings.clear()
            if reason != 'lost_lane':
                self.history.clear()
                self.edges.clear()
            self.green = self.seen_closed = self.pair_count = 0
            self.gate_flag.reset()
            self.reset_opening()
            self.zone.clear()
            self.recovery_scans = 3
            self.ramp_speed = 0.
            self.can_release = False
            if self.start is None:
                return 0., 0., reason
            if self.parking:
                self.parking.reset_observations()
            if self.phase in HOLDS:
                return 0., 0., self.phase
            self.pause_reason = reason
            return 0., 0., 'sensor_pause'
        if self.start is not None:
            self.fault = self.fault or reason
        return 0., 0., self.fault or reason

    def odom(self, stamp, pose, velocity, spin, heading=None):
        if not all(map(math.isfinite, (*pose, velocity, spin, stamp))):
            self.stop('invalid_odom')
            self.odom_stamp = None
            return
        if self.odom_stamp is not None:
            dt = stamp-self.odom_stamp
            if dt <= 0.:
                return
            delta = relative(pose, self.raw_pose)
            raw = pose
            if self.start is not None:
                if dt > self.p['odom_timeout']:
                    self.stationary = None
                    self.stop('stale_odom')
                if abs(velocity) > .45 or abs(spin) > 1.2:
                    self.stop('odom_jump')
                if jumped(delta, raw, dt):
                    # Preserve the last fused pose and take the next delta
                    # relative to the restarted source. Wait for fresh samples.
                    self.jumps += 1
                    self.stationary = None
                    self.stop('stale_odom')
                    delta = (0., 0., 0.)
                pose = absolute(delta, self.pose)
                self.travel += math.hypot(*delta[:2])
                if self.travel > self.p['max_travel_m']:
                    self.stop('distance_limit')
            self.raw_pose = raw
        else:
            self.raw_pose = pose
        self.odom_stamp, self.pose, self.velocity, self.spin = stamp, pose, velocity, spin
        if self.parking and self.p.get('parking_imu') and (
                self.phase == 'to_parking' or self.phase.startswith('park_')):
            self.heading_ready = heading is not None and math.isfinite(heading)
            if self.heading_ready and self.parking.origin is not None:
                self.parking.update_heading(pose, heading)
        if self.phase == 'wait_green' and self.supervised_start:
            # Bench owns the continuous rest check until it grants release.
            return
        moving = (abs(velocity) >= .02 or abs(spin) >= .04) if self.supervised_start else (
            abs(velocity) > .005 or abs(spin) > .025)
        if moving:
            self.stationary = None
            if self.phase == 'gate_wait':
                self.gate_flag.reset()
                self.seen_closed = 0
        elif self.stationary is None:
            self.stationary = stamp
        if self.phase in HOLDS and not self.supervised_start:
            if self.hold_pose is None and self.held(.25):
                self.hold_pose = pose
            if self.hold_pose is not None:
                x, y, yaw = relative(pose, self.hold_pose)
                if math.hypot(x, y) > .005 or abs(yaw) > .015:
                    self.stop('hold_drift')

    def scan(self, stamp, scan):
        if self.scan_stamp is not None and stamp <= self.scan_stamp:
            return
        if self.scan_stamp is not None and stamp-self.scan_stamp > self.p['scan_timeout']:
            self.clear_since = None
            self.gate_flag.reset()
        self.points = scan_points(scan, self.p)
        if self.parking and self.phase.startswith('park_'):
            self.rear_clear = not scan_quality(scan, self.p, reverse=True)[0]
            if self.phase in ('park_reverse', 'park_exit', 'park_hold') and not self.rear_clear:
                self.points = None
        self.scan_stamp = stamp
        if self.points is None or self.pose is None:
            self.stop('invalid_scan')
            return
        if self.recovery_scans:
            self.recovery_scans -= 1
            self.green_after = stamp
        if self.pause_reason:
            return
        if self.phase == 'gate_wait' and stamp > self.gate_time:
            clear = gate_corridor_clear(self.points, self.p)
            closed = (self.seen_closed >= 3 and self.stationary is not None
                      and stamp >= self.stationary
                      and abs(stamp-self.detector_stamp) <= self.p['detector_timeout'])
            self.gate_flag.observe(stamp, scan, self.p, closed, clear)
            if not clear:
                self.clear_since = None
            elif self.clear_since is None:
                self.clear_since = stamp
        if self.phase == 'park_select' and self.held(.20):
            self.parking.scan(self.pose, self.points)
        if self.phase == 'roadworks':
            if self.layout is not None:
                self.layout = update_blocks(self.points, self.pose, self.pair, self.side, self.layout)
            else:
                self.pair = refine(self.points, self.pose, self.pair, self.side, self.p)
        if self.phase == 'track' and self.travel >= self.p['roadworks_after_m']:
            measured = self.p.get('measure_roadworks') and measure_blocks(self.points, self.p)
            pair = measured[:2] if measured else block_pair(self.points, self.p)
            if pair is None:
                self.pair_count = 0
                return
            origin, side = pair
            layout = measured[2] if measured else None
            estimate = absolute(origin, self.pose)
            if self.pair is not None:
                dx, dy, dw = relative(estimate, self.pair)
                if side != self.side or math.hypot(dx, dy) > .035 or abs(dw) > .065:
                    self.pair_count = 0
                if (layout is None) != (self.layout is None) or (
                        layout and max(abs(a-b) for a, b in zip(layout.near, self.layout.near)) > .05):
                    self.pair_count = 0
            self.layout = layout
            self.pair, self.side = estimate, side
            self.pair_count += 1
            if self.pair_count >= 3:
                self.change('roadworks')

    def image(self, stamp, lane, detector, bgr=None):
        if self.image_stamp is not None and stamp-self.image_stamp > self.p['camera_timeout']:
            self.stop('stale_camera')
            self.green = 0
        self.image_stamp = stamp
        self.camera_fault = None
        if self.p.get('edge_memory_m') and self.phase in (
                'to_parking', 'to_gate', 'finish', 'cross_line'):
            if self.odom_stamp is not None and abs(stamp-self.odom_stamp) <= .15:
                self.edges.observe(self.travel, self.pose, lane, detector, self.p,
                                   gate_bend=self.phase == 'to_gate')
            else:
                # Only compare the two masks; do not map a poorly timed frame.
                self.edges.retry_yellow(self.travel, lane, detector, self.p)
        if (self.phase == 'track' and self.p.get('lane_recovery_s') and lane.error is not None
                and self.odom_stamp is not None and 0 <= stamp-self.odom_stamp <= .15):
            self.history.observe(stamp, self.pose, lane, detector, self.p)
        if self.phase == 'accelerate' and not self.braking:
            # Brown patch in the metric road projection. Use the same colour,
            # consistency and edge thresholds as the real start_brake profile.
            road = lane.road
            mid = int(detector.origin[0])
            strip = road[:, mid-25:mid+25]
            hsv = cv2.cvtColor(strip, cv2.COLOR_BGR2HSV)
            rows = np.flatnonzero((cv2.inRange(hsv, (8, 50, 55), (30, 255, 255)) > 0)
                                  .mean(axis=1) >= .64)
            if len(rows) >= 5 and rows[-1]-rows[-5] <= 10 and rows[-1] < len(road)-2:
                depth = (detector.origin[1]-rows[-1])/detector.SCALE
                estimate = self.travel + depth + self.p['stop_inside_m']
                if .18 <= depth <= .70 and abs(estimate-self.nominal_stop) <= .35:
                    self.zone = [*self.zone[-2:], estimate]
                    if len(self.zone) == 3 and np.ptp(self.zone) <= .045 and depth <= .38:
                        self.brake_target = float(np.median(self.zone))
                        self.braking = True
                else:
                    self.zone.clear()
            else:
                self.zone.clear()
        if self.phase == 'to_parking' and self.travel-self.entered >= self.p['parking_after_m']:
            if not self.pause_reason and self.pose is not None and self.parking.origin is None:
                self.parking.approach(self.pose, lane.white, detector)
        if self.phase == 'park_select' and self.held(.20) and bgr is not None:
            self.parking.image(self.pose, lane.road, bgr, detector)
        if self.searching_gate():
            self.observe_line(stamp, lane.road, detector)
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
        self.wait_reason = None
        if self.fault or self.phase == 'done':
            return 0., 0., self.fault or 'done'
        p = self.p
        if self.start is not None:
            if now-self.start >= p['max_duration_s']:
                return self.stop('race_timeout')
            if self.last_tick is not None and not 0 <= now-self.last_tick <= .25:
                return self.stop('timer_gap')
            if self.pause_since is not None and now-self.pause_since >= p['no_progress_s']:
                return self.stop('sensor_timeout')
            if self.phase == 'gate_wait' and now-self.gate_time >= p['gate_timeout']:
                return self.stop('gate_timeout')
        dt = now-self.last_tick if self.last_tick is not None else 0.
        self.last_tick = now if self.start is not None else None
        for name, stamp in (('camera', self.image_stamp), ('scan', self.scan_stamp),
                            ('odom', self.odom_stamp), ('detector', self.detector_stamp)):
            # Gazebo streams /clock and sensors independently. Bound the skew
            # to one control tick; wall-clock profiles have no such allowance.
            if stamp is not None and now-stamp < -p.get('clock_skew', 0.):
                return self.stop('future_'+name)
            if stamp is None or now-stamp > p[name+'_timeout']:
                if name == 'camera' and self.camera_fault:
                    return self.pause(now, self.camera_fault)
                return self.pause(now, 'stale_'+name)
        if self.points is None:
            return self.pause(now, 'invalid_scan')
        if (p.get('parking_imu') and self.phase.startswith('park_') and not self.heading_ready):
            return self.pause(now, 'stale_imu')
        lane_ready = (error is not None and yaw_rate is not None
                      and math.isfinite(error) and math.isfinite(yaw_rate))
        if lane_ready:
            self.history.active = False
        elif (self.phase == 'track' and p.get('lane_recovery_s') and not self.camera_fault
              and self.travel < p['roadworks_after_m']
              and (self.history.active or (self.pause_reason == 'lost_lane'
                   and self.pause_since is not None and now-self.pause_since >= p['lane_recovery_s']))):
            error = self.history.target(self.pose, now, p)
            if error is not None:
                yaw_rate = float(np.clip(p['kp']*error, -p['max_yaw_rate'], p['max_yaw_rate']))
                lane_ready = self.history.active = True
        if self.pause_reason:
            if self.pause_since is None:
                self.pause_since = now
            if self.phase == 'roadworks':
                v, w = slalom(self.pose, self.pair, self.side, p, self.layout)
            elif self.phase.startswith('park_'):
                next_phase, v, w = self.parking.motion(self.phase, self.pose, lane_ready)
                if next_phase in ('lost_lane', 'off_path') or (v < 0 and not self.rear_clear):
                    return 0., 0., 'sensor_pause'
            elif lane_ready:
                v, w = .10, yaw_rate
            else:
                return 0., 0., 'sensor_pause'
            self.can_release = (not self.recovery_scans and self.held(.25) and math.isfinite(v+w)
                                and not blocked(self.points, v, w, 0., lap=True,
                                                slalom=self.phase == 'roadworks'))
            if not self.can_release or not self.resume_sensors:
                return 0., 0., 'sensor_pause'
            self.pause_reason = None
            self.pause_since = None
            dt = .025
        if self.phase == 'wait_green':
            if self.ready is None:
                self.ready = now
            if now-self.ready > p['traffic_timeout']:
                self.fault = 'traffic_timeout'
                return self.stop(self.fault)
            if self.recovery_scans:
                self.wait_reason = 'recovering'
            elif not lane_ready:
                self.wait_reason = 'lost_lane'
            elif blocked(self.points, p['straight_speed'], 0., 0., lap=True):
                self.wait_reason = 'footprint'
            signal_ready = (self.supervised_start and p.get('no_light')) or self.green_confirmed()
            self.can_release = (not self.wait_reason and signal_ready
                                and (self.supervised_start or self.held(.25)))
            if not self.can_release or not self.release:
                return 0., 0., 'wait_green'
            self.start = now
            self.last_tick = now
            self.change('accelerate')
        if self.phase == 'accelerate' and self.travel >= self.brake_target-p['stop_tolerance_m']:
            self.change('brake_hold')
            self.braked_at = now
        if self.phase == 'brake_hold':
            if not lane_ready and now-self.braked_at > p['no_progress_s']:
                return self.stop('sensor_timeout')
            self.can_release = (lane_ready and not self.recovery_scans and self.held(1.)
                                and now-self.braked_at >= p['brake_hold_s'])
            if self.can_release and self.release:
                self.change('track')
        if self.phase == 'roadworks':
            x, y, yaw = relative(self.pose, self.pair)
            if abs(y) > .16 or abs(yaw) > .78:
                return self.stop('off_path')
            last_edge = (self.layout.near[-1]+p['block_depth_m'] if self.layout is not None
                         else 2*p['block_pitch_m'])
            if x > last_edge+.23:
                self.change('to_parking' if self.parking else 'to_gate')
        if self.phase == 'to_parking':
            if self.parking.origin is not None:
                self.change('park_survey')
                if p.get('parking_imu') and not self.heading_ready:
                    return self.pause(now, 'stale_imu')
            elif self.travel-self.entered > p['parking_limit_m']:
                return self.stop('missing_parking')
        if self.phase in ('park_select', 'park_hold'):
            selecting = self.phase == 'park_select'
            self.can_release = (not self.recovery_scans and
                                (self.held(.35) and self.parking.select(now) if selecting
                                 else self.held(p['parking_hold_s']) and self.rear_clear))
            if not self.can_release or not self.release:
                return 0., 0., self.phase
            self.change('park_align' if selecting else 'park_reverse')
        if self.phase.startswith('park_'):
            phase, v, w = self.parking.motion(self.phase, self.pose, lane_ready)
            if phase == 'lost_lane':
                return self.pause(now, phase)
            if phase == 'off_path':
                return self.stop(phase)
            if phase != self.phase:
                self.change(phase)
            if phase in HOLDS:
                return 0., 0., phase
            if phase == 'to_gate':
                self.gate_after = p['parking_gate_after_m']
                self.gate_limit = p['parking_gate_limit_m']
        if self.phase == 'to_gate' and p.get('no_gate'):
            # Keep tracking both tape edges through the bend. The usual stop-line
            # search limit marks the start of the final stretch without a boom.
            if self.travel-self.entered >= self.gate_limit:
                self.change('finish')
        elif self.phase == 'to_gate':
            if self.travel-self.entered > self.gate_limit:
                return self.stop('missing_stop_line')
            if (self.line_target is not None and
                    self.line_target-self.travel <= p['gate_stop_m'] + p['stop_tolerance_m']):
                self.change('gate_wait')
                self.gate_time = now
        if self.phase == 'gate_wait':
            raised = (self.seen_open >= p['gate_frames'] and self.last_open is not None
                      and now-self.last_open <= p['detector_timeout']
                      and self.last_open-self.open_since >= max(p['gate_open_s'], p['gate_clear_s']))
            gone = (self.gate_flag.clear_since is not None
                    and self.scan_stamp-self.gate_flag.clear_since >= p['gate_clear_s'])
            self.can_release = (lane_ready and not self.recovery_scans and self.held(p['gate_wait_s'])
                                and self.closed_at_stop and (raised or gone)
                                and self.clear_since is not None
                                and self.scan_stamp-self.clear_since >= p['gate_clear_s'])
            if self.can_release and self.release:
                self.gate_release = 'raised flag' if raised else 'lidar through flag zone'
                self.change('gate_cross')
        if self.phase == 'gate_cross' and self.travel-self.entered > GATE_CROSS_M:
            self.change('finish')
        finish_limit = p['finish_limit_m'] + (GATE_CROSS_M if p.get('no_gate') else 0.)
        if self.phase == 'finish' and self.travel-self.entered > finish_limit:
            return self.stop('missing_finish')
        if self.phase == 'cross_line' and self.travel >= self.finish:
            self.change('done')
        if self.phase in ('brake_hold', 'gate_wait', 'done'):
            return 0., 0., self.phase
        if self.phase == 'roadworks':
            v, w = slalom(self.pose, self.pair, self.side, p, self.layout)
        elif not self.phase.startswith('park_'):
            if not lane_ready:
                return self.pause(now, 'lost_lane')
            # Steering was calibrated at 0.10 m/s. Preserve curvature when
            # increasing cruise speed and slow down on tight bends.
            curvature = yaw_rate/.10
            limit = p['speed']
            if self.history.active:
                limit = min(limit, p['lane_recovery_speed'], .10)
            if self.phase == 'accelerate':
                stopping = math.sqrt(2*p['braking']*(self.brake_target-self.travel))
                self.braking |= stopping < p['straight_speed']
                self.ramp_speed = min(p['straight_speed'], self.ramp_speed+p['acceleration']*dt,
                                      stopping)
                limit = self.ramp_speed
            elif self.phase == 'track' and self.travel >= p['roadworks_after_m']:
                limit = p['roadworks_speed']
            elif self.phase == 'to_gate' and self.travel-self.entered >= self.gate_after:
                limit = p['gate_approach_speed']
                if self.line_target is not None:
                    remaining = self.line_target-self.travel-p['gate_stop_m']
                    limit = min(limit, max(.04, 1.8*remaining))
            v = min(limit, p['max_yaw_rate']/max(.01, abs(curvature)))
            w = curvature*v
        minimum = -.10 if self.phase == 'park_reverse' and self.rear_clear else 0.
        if not math.isfinite(v+w) or not minimum <= v <= .300001 or abs(w) > .300001:
            return self.stop('invalid_command')
        if blocked(self.points, v, w, 0., lap=True, slalom=self.phase == 'roadworks'):
            return self.stop('footprint')
        return v, w, self.phase

    def pause(self, now, reason):
        result = self.stop(reason)
        if self.pause_reason and self.pause_since is None:
            self.pause_since = now
        return result

    def held(self, duration):
        return self.stationary is not None and self.odom_stamp-self.stationary >= duration
