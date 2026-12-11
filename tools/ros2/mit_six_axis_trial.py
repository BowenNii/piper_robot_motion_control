"""六轴零位和近零试验的调度与退出逻辑。传输由调用方提供。"""

import argparse
import csv
import gc
import hashlib
import json
import math
from pathlib import Path
import signal
import time

from mit_hold_core import FeedbackGuard, validate_config, vector
from mit_interlock import InterlockedSender
from mit_six_axis_rehearsal import prepare_position
from mit_start_sync import StartupJoin, checked_startup_torque

SIX_AXIS_GOAL = [.3, .3, -.3, .3, .5, .3]
NEAR_ZERO_START = [.03, .03, -.03, .03, .05, .03]
NEAR_ZERO_J1_ZERO_START = [0., .03, -.03, .03, .05, .03]
NEAR_ZERO_POST_ASSIST_STARTS = (
    [0., .0295, -.026, .028, .052, .031],
    [0., .03, -.0295, .03, .0562, .03],
    [0., .03, -.0295, .03, .0661, .03],
    [0., .0302, -.0270, .0299, .0559, .0349],
    [.0013, .0322, -.0268, .0342, .0588, .0368],
    [0., .0358, -.0278, .0342, .0625, .0383],
    [0., .0418, -.0290, .0357, .0657, .0406],
    [0., .0440, -.0286, .0350, .0685, .0448],
    [0., .0480, -.0280, .0352, .0727, .0487],
    [0., .0501, -.0278, .0352, .0748, .0536],
    [0., .0544, -.0298, .0363, .0800, .0574],
)
NEAR_ZERO_ENTRY_TIMEOUT_S = 1.5
SYNC_ASSIST_STEP_NM = (.20, .20, .20, .12, .14, .11)
GOVERNED_ASSIST_FOLLOWUP_NM = (.20, .20, .20, .15, .14, .11)
TRIALS = {
    'six-axis': (48., SIX_AXIS_GOAL),
    'six-axis-near-zero': (48., SIX_AXIS_GOAL),
    'j5-zero-start': (12., [0., 0., 0., 0., .02, 0.]),
    'j4-ruckig': (None, None),
    'ruckig-clean': (None, None),
}

class J5ZeroStartAssist:
    """在小幅位置参考处暂停推进，按反馈起动后逐步撤回正向补偿。"""

    time_limit_s = 1.6
    torque_limit_nm = .09

    def __init__(self):
        self.started_at = None
        self.moved_at = None
        self.complete = False
        self.torque_nm = 0.
        self.motor_quiet_since = None
        self.motor_pulse_seen = False
        self.motor_pause_points = 0

    def update(self, now, period, target, measured, motor_speed=0.):
        if self.complete:
            return False
        if measured < -.0005:
            raise RuntimeError('J5 moved in the opposite direction during zero start')
        if self.moved_at is None and measured >= .0005:
            self.moved_at = now
        if self.moved_at is not None:
            self.torque_nm = max(0., self.torque_nm-.15*period)
            self.complete = self.torque_nm == 0.
            return False
        if target < .0025:
            return False
        if self.started_at is None:
            self.started_at = now
        if now-self.started_at >= self.time_limit_s:
            raise RuntimeError('J5 did not start within the bounded torque-assist window')
        # 速度脉冲可早于位置更新；暂停加力，仍以正向角位移确认起动。
        if motor_speed >= (.04 if self.motor_pulse_seen else .08):
            self.motor_pulse_seen = True
            self.motor_quiet_since = None
        if self.motor_pulse_seen:
            if motor_speed <= .02 and self.motor_quiet_since is None:
                self.motor_quiet_since = now
            elif motor_speed > .02:
                self.motor_quiet_since = None
            if self.motor_quiet_since is None or now-self.motor_quiet_since < .05:
                self.motor_pause_points += 1
                return True
        rate_nm_s = .06 if self.motor_pulse_seen else .12
        self.torque_nm = min(self.torque_limit_nm, self.torque_nm+rate_nm_s*period)
        return True


class SixAxisStartAssist:
    """在首段冻结共同参考进度，按实际位移逐轴撤回有界起动力矩。"""

    # 预留给 5 ms 参考步进和反馈波动的余量，硬跟踪阈值仍由 FeedbackGuard 检查。
    lead_rad = .0042
    motion_rad = .0005
    motor_pause_rad_s = .015
    time_limit_s = 1.6
    ramp_nm_s = .15
    release_nm_s = .60
    release_lead_rad = .001
    release_taper_rad = .003
    j4_release_displacement_rad = .0002
    j4_handoff_assist_nm = .025
    limits_nm = (.15, .15, .15, .09, .14, .09)
    j5_pulse_rad_s = .05
    early_release_speed_rad_s = (
        (.015, .040), (.015, .040), (.015, .040),
        (.015, .035), (.050, .090), (.025, .040),
    )
    speed_confirm_timeout_s = .10
    quiet_dwell_s = .020
    hard_speed_rad_s = .30

    def __init__(self, start, goal, speed_limits=None, assist_limits=None, *,
                 defer_pulse_timeout=False, time_limit_s=None, early_release=False):
        self.start = start
        self.limits_nm = self.limits_nm if assist_limits is None else assist_limits
        self.time_limit_s = self.time_limit_s if time_limit_s is None else time_limit_s
        self.direction = [1 if b > a else -1 if b < a else 0
                          for a, b in zip(start, goal)]
        self.moved = [sign == 0 for sign in self.direction]
        self.releasing = self.moved.copy()
        self.release_at_s = [None]*6
        self.cap_at_s = [None]*6
        self.confirmed_at_s = [None]*6
        self.last_motion_stamp = None
        self.forward_samples = [0]*6
        self.started_at = None
        self.magnitude = [0.]*6
        self.peak = [0.]*6
        self.speed_limits = speed_limits if speed_limits is not None else [.10]*6
        self.defer_pulse_timeout = defer_pulse_timeout
        self.early_release_speeds = self.early_release_speed_rad_s if early_release else (None,)*6
        self.pending_events = [None]*6
        self.speed_events = []
        self.quiet_since = [None]*6

    def confirm_speed(self, j, now, stamp, motor_speed, angle_speed):
        soft_limit = self.speed_limits[j]
        angle_warning = abs(angle_speed) > soft_limit
        over_speed = angle_warning or abs(motor_speed) > soft_limit
        if max(abs(motor_speed), abs(angle_speed)) > self.hard_speed_rad_s:
            raise RuntimeError(f'J{j+1} startup speed hard stop')
        if angle_warning and angle_speed*self.direction[j] < 0:
            raise RuntimeError(f'J{j+1} startup angle speed opposed the target direction')
        event = self.pending_events[j]
        if event is None:
            speeds = self.early_release_speeds[j]
            warning = speeds[0] if speeds else self.j5_pulse_rad_s if j == 4 else None
            early_warning = (warning is not None and not self.moved[j]
                             and motor_speed*self.direction[j] >= warning)
            if not (over_speed or early_warning):
                return False
            event = dict(joint=j+1, start_s=now-self.started_at, status='pending',
                         trigger_motor_rad_s=motor_speed, peak_abs_motor_rad_s=0., peak_abs_angle_rad_s=0.,
                         assist_at_trigger_nm=self.magnitude[j])
            self.pending_events[j] = event
            self.speed_events.append(event)
        event['peak_abs_motor_rad_s'] = max(event['peak_abs_motor_rad_s'], abs(motor_speed))
        event['peak_abs_angle_rad_s'] = max(event['peak_abs_angle_rad_s'], abs(angle_speed))
        if over_speed:
            event.setdefault('over_limit_s', now-self.started_at)
            event.setdefault('continuous_over_since_s', now-self.started_at)
        else:
            event.pop('continuous_over_since_s', None)
        quiet = abs(angle_speed) <= .025 and abs(motor_speed) < self.motor_pause_rad_s
        if not quiet:
            self.quiet_since[j] = None
        elif self.quiet_since[j] is None:
            self.quiet_since[j] = stamp
        elif stamp-self.quiet_since[j] >= self.quiet_dwell_s:
            event.update(status='settled', settled_s=now-self.started_at)
            self.pending_events[j] = self.quiet_since[j] = None
            return False
        timeout_start = event.get('continuous_over_since_s') if self.defer_pulse_timeout else event['start_s']
        if timeout_start is not None and now-self.started_at-timeout_start >= self.speed_confirm_timeout_s:
            event['status'] = 'unconfirmed'
            raise RuntimeError(f'J{j+1} startup speed did not settle within 100 ms')
        return True

    def update(self, now, period, target, measured, motor_speed, stamp, *, angle_speed=None):
        distance = [sign*(q-q0) for sign, q, q0 in zip(self.direction, measured, self.start)]
        if stamp != self.last_motion_stamp:
            self.last_motion_stamp = stamp
            for j, d in enumerate(distance):
                self.forward_samples[j] = self.forward_samples[j]+1 if d >= self.motion_rad else 0
                if not self.moved[j] and self.forward_samples[j] >= 2 and self.started_at is not None:
                    self.confirmed_at_s[j] = now-self.started_at
                self.moved[j] |= self.forward_samples[j] >= 2
        largest_lead = max(abs(ref-actual) for ref, actual in zip(target, measured))
        if self.started_at is None:
            if all(self.moved) or largest_lead < self.lead_rad:
                return False, [0.]*6
            self.started_at = now
        waiting = not all(self.moved)
        speed_paused = ([self.confirm_speed(j, now, stamp, speed, angle)
                         for j, (speed, angle) in enumerate(zip(motor_speed, angle_speed or [0.]*6))]
                        if waiting or any(self.pending_events) else [False]*6)
        paused = waiting or any(speed_paused)
        if waiting and any(d < -self.motion_rad for d in distance):
            raise RuntimeError('Six-axis startup feedback moved against the target direction')
        if paused and now-self.started_at >= self.time_limit_s:
            joints = ', '.join(f'J{j}' for j, moved in enumerate(self.moved, 1) if not moved)
            message = f'Six-axis startup movement not confirmed for {joints}' if joints else 'Startup speed did not settle'
            raise RuntimeError(f'{message} within assist window')
        for j, (sign, speed, limit) in enumerate(zip(self.direction, motor_speed, self.limits_nm)):
            lead = sign*(target[j]-measured[j])
            moving_or_near = sign*speed >= self.motor_pause_rad_s or lead <= self.release_lead_rad
            if not self.releasing[j] and (self.moved[j] or (distance[j] >= self.motion_rad and moving_or_near)):
                self.releasing[j] = True
                self.release_at_s[j] = now-self.started_at
            if self.releasing[j]:
                # 撤回可以早于两帧起动确认。参考进度仍由原来的起动确认控制。
                # 接近参考时压低同向助力。越过参考后由位置反馈负责纠偏。
                fraction = min(1., max(0., lead/self.release_taper_rad))
                position_cap = limit*fraction*fraction*(3.-2.*fraction)
                if j == 3 and self.early_release_speeds[j] and sign*speed >= 0. and abs(speed) < self.speed_limits[j]:
                    # 限制交接余力，并随原轨迹领先量增大而退到零。
                    room = max(0., min(1., (.0035+lead)/.0025))
                    position_cap = max(position_cap, self.j4_handoff_assist_nm*room)
                self.magnitude[j] = min(position_cap, max(0., self.magnitude[j]-self.release_nm_s*period))
            elif lead <= 0.:
                self.magnitude[j] = 0.
            elif self.early_release_speeds[j] and speed_paused[j]:
                # 电机速度可能先于角度反馈变化，随速度抬升提前收回助力。
                if j == 3 and distance[j] < self.j4_release_displacement_rad:
                    # 没有位移的短脉冲先卸一部分，避免完全撤力后反复重爬。
                    warning = self.early_release_speeds[j][0]
                    rate = max(0., min(1., (sign*speed-warning)/(.060-warning)))
                    retained = self.pending_events[j]['assist_at_trigger_nm']*(1.-.45*rate)
                    self.magnitude[j] = min(self.magnitude[j], retained)
                    if abs(speed) > self.speed_limits[j]:
                        self.magnitude[j] = max(0., self.magnitude[j]-self.release_nm_s*period)
                else:
                    warning, release = self.early_release_speeds[j]
                    fraction = min(1., max(0., (release-sign*speed)/(release-warning)))
                    self.magnitude[j] = min(self.magnitude[j], limit*fraction)
            elif abs(speed) < self.motor_pause_rad_s and not speed_paused[j]:
                self.magnitude[j] = min(limit, self.magnitude[j]+self.ramp_nm_s*period)
                if limit > 0. and self.magnitude[j] >= limit and self.cap_at_s[j] is None:
                    self.cap_at_s[j] = now-self.started_at
            self.peak[j] = max(self.peak[j], self.magnitude[j])
        return paused, [sign*value for sign, value in zip(self.direction, self.magnitude)]


class PositionLedStart:
    """用起步位置误差产生 J1–J3 的额外纠偏，已起动后平滑撤回。"""

    position_rate_rad_s = .007
    stiffness_nm_rad = (150., 500., 500.)
    damping_nm_s_rad = .8
    torque_cap_nm = (.40, 1.30, 1.30)
    preload_nm = (0., .50, .50)
    preload_rise_nm_s = 2.
    rise_nm_s = (.60, .95, .60)
    fall_nm_s = (.90, 2., 4.)
    unload_speeds_rad_s = SixAxisStartAssist.early_release_speed_rad_s[:3]

    def __init__(self, start, goal):
        self.start = start[:3]
        self.travel = [b-a for a, b in zip(self.start, goal[:3])]
        self.torque = [0.]*3
        self.peak = [0.]*3
        self.first_assist_s = [None]*3
        self.start_confirmation = [None]*3

    def update(self, period, elapsed, measured, speed, releasing, pending, *, base_torque, total_limits,
               confirmed_at):
        for j, offset in enumerate(self.travel):
            sign = 1. if offset > 0. else -1. if offset < 0. else 0.
            cap = min(self.torque_cap_nm[j], max(0., total_limits[j]-sign*base_torque[j]))
            forward_speed = sign*speed[j]
            distance = min(abs(offset)*.01, self.position_rate_rad_s*elapsed)
            lead = distance-sign*(measured[j]-self.start[j])
            demand = max(0., self.stiffness_nm_rad[j]*lead-self.damping_nm_s_rad*forward_speed)
            rise_rate = self.rise_nm_s[j]
            if self.torque[j] < self.preload_nm[j]:
                demand = self.preload_nm[j]
                rise_rate = self.preload_rise_nm_s
            if not sign or releasing[j] or lead <= 0. or pending[j]:
                demand = 0.
            demand = min(demand, cap)
            warning, release = self.unload_speeds_rad_s[j]
            if forward_speed >= warning:
                remaining = max(0., (release-forward_speed)/(release-warning))
                demand = min(demand, self.torque[j], cap*remaining)
            if (confirmed_at[j] is not None and self.start_confirmation[j] is None
                    and self.first_assist_s[j] is not None):
                self.start_confirmation[j] = {
                    'response_from_first_assist_s': confirmed_at[j]-self.first_assist_s[j],
                    'previous_assist_nm': sign*self.torque[j],
                }
            step = max(-self.fall_nm_s[j]*period, min(rise_rate*period, demand-self.torque[j]))
            release_cap = cap
            if releasing[j] and j in (1, 2):
                travel_budget = .01*abs(offset)
                remaining = max(0., travel_budget-sign*(measured[j]-self.start[j]))
                release_cap *= min(1., remaining/travel_budget)
            self.torque[j] = max(0., min(release_cap, self.torque[j]+step))
            if self.torque[j] > 0. and self.first_assist_s[j] is None:
                self.first_assist_s[j] = elapsed
            self.peak[j] = max(self.peak[j], self.torque[j])
        return [(1. if offset > 0. else -1.)*torque for offset, torque in zip(self.travel, self.torque)]


def j6_startup_brake(direction, start, target, measured, target_speed, motor_speed, base, limit):
    """仅在 J6 已前冲且同向速度偏高时，补充有限的反向阻尼。"""
    if direction*(measured-start) < .0005 or direction*(measured-target) <= .00075:
        return 0.
    desired = max(.015, direction*target_speed+.010)
    excess = max(0., direction*motor_speed-desired)
    headroom = max(0., limit+direction*base)
    return -direction*min(.040, .50*excess, headroom)


class TrackingAssist:
    """主轨迹落后且停滞时补力，并按六轴最大落后量调整参考进度。"""

    torque_caps_nm = (.40, .60, .75, .12, .14, .11)
    stall_s = .050
    progress_rad = .0002
    slow_lag_rad = .0015
    stop_lag_rad = .004
    extra_time_s = 12.

    def __init__(self, direction):
        self.direction = direction
        self.anchor = None
        self.last_progress_s = None
        self.torque = [0.]*6
        self.peak = [0.]*6
        self.activations = [0]*6
        self.rate = 1.
        self.minimum_rate = 1.
        self.budget = 0.
        self.paused_points = 0

    def update(self, stamp, period, reference, measured, target_speed, motor_speed, base, limits, *, terminal):
        if self.anchor is None:
            self.anchor = measured.copy()
            self.last_progress_s = [stamp]*6
        lag = [sign*(target-actual) for sign, target, actual in zip(self.direction, reference, measured)]
        for j, sign in enumerate(self.direction):
            if sign*(measured[j]-self.anchor[j]) >= self.progress_rad:
                self.anchor[j] = measured[j]
                self.last_progress_s[j] = stamp
            speed = sign*motor_speed[j]
            needs_assist = (lag[j] >= self.slow_lag_rad and abs(speed) <= .01
                            and stamp-self.last_progress_s[j] >= self.stall_s)
            done = (lag[j] <= (self.slow_lag_rad if terminal else .001)
                    or speed > max(.015, sign*target_speed[j]+.01))
            cap = min(self.torque_caps_nm[j], max(0., limits[j]-sign*base[j]))
            previous = self.torque[j]
            step = -.9*period if done else .6*period if needs_assist else 0.
            self.torque[j] = max(0., min(cap, previous+step))
            self.activations[j] += int(previous == 0. and self.torque[j] > 0.)
            self.peak[j] = max(self.peak[j], self.torque[j])
        if not terminal:
            wanted = max(0., min(1., (self.stop_lag_rad-max(lag))/(self.stop_lag_rad-self.slow_lag_rad)))
            self.rate = min(wanted, self.rate+.025)
            self.minimum_rate = min(self.minimum_rate, self.rate)
            self.budget += self.rate
            advance = int(self.budget)
            self.budget -= advance
            self.paused_points += int(advance == 0)
        return [sign*value for sign, value in zip(self.direction, self.torque)]


class TrackingReferenceTrim:
    """小幅修正各轴的速度参考，领先轴低速前进，给共同参考追赶时间。"""

    hold_lead_rad = .00075
    velocity_gain_s_inv = .75
    velocity_trim_limit_rad_s = .004
    creep_rad_s = .002
    stop_lead_rad = .0035

    def __init__(self, direction, goal, period):
        self.direction = direction
        self.goal = goal
        self.period = period
        self.hold = [None]*6
        self.hold_count = [0]*6
        self.creep_count = [0]*6
        self.peak_velocity_trim = [0.]*6

    def update(self, q, v, measured, moved, speed_limits, *, terminal=False):
        position = q.copy()
        speed = v.copy()
        for j, sign in enumerate(self.direction):
            if terminal or not sign or not moved[j]:
                self.hold[j] = None
                continue
            lag = sign*(q[j]-measured[j])
            anchor = self.hold[j]
            if anchor is not None and sign*(q[j]-anchor) >= 0.:
                anchor = None
            if lag < -self.hold_lead_rad:
                ahead = min(sign*measured[j], sign*self.goal[j], sign*q[j]+self.stop_lead_rad)
                anchor = sign*max(ahead, sign*anchor) if anchor is not None else sign*ahead
            if anchor is not None:
                lead = max(-lag, sign*(anchor-q[j]))
                ratio = max(0., min(1., (self.stop_lead_rad-lead)/
                                    (self.stop_lead_rad-self.hold_lead_rad)))
                creep = min(self.creep_rad_s, speed_limits[j])*ratio
                forward = min(sign*anchor+creep*self.period, sign*self.goal[j])
                position[j] = anchor = sign*forward
                speed[j] = sign*creep
                self.creep_count[j] += int(creep > 0.)
                self.hold_count[j] += int(creep == 0.)
            else:
                limit = self.velocity_trim_limit_rad_s
                change = max(-limit, min(limit, self.velocity_gain_s_inv*lag))
                speed[j] = sign*max(0., min(speed_limits[j], sign*v[j]+change))
            self.hold[j] = anchor
            self.peak_velocity_trim[j] = max(self.peak_velocity_trim[j], abs(speed[j]-v[j]))
        return position, speed


def load_reference(path, period, limits, *, j2_entry_bias_nm=0., trial='six-axis'):
    """预读并检查每组参考，避免在发送循环中读文件。"""
    references = []
    with Path(path).open(newline='') as stream:
        for index, row in enumerate(csv.DictReader(stream)):
            if abs(float(row['t_s'])-index*period) > 1e-9:
                raise ValueError(f'Wrong reference time at row {index}')
            q = vector([float(row[f'q_j{j}_rad']) for j in range(1, 7)], 'reference position')
            dq = vector([float(row[f'dq_j{j}_rad_s']) for j in range(1, 7)], 'reference velocity')
            ff = vector([float(row[f'tau_rnea_j{j}_nm']) for j in range(1, 7)], 'reference torque')
            # 只在接管和起步段补足一部分 J2 保持力矩，随正向参考平滑退出。
            u = min(1., max(0., q[1]/.02))
            ff[1] += j2_entry_bias_nm*(1.-u*u*(3.-2.*u))
            if trial != 'ruckig-clean':
                dq[4] = 0.  # 旧模式 J5 的驱动器阻尼沿用零速度参考。
            references.append((q, prepare_position(q, limits), dq, ff))
    goal = TRIALS[trial][1]
    if not references or (goal is not None and references[-1][0] != goal):
        raise ValueError('Unexpected trial goal')
    start = references[0][0]
    if trial == 'j4-ruckig':
        delta = references[-1][0][3]-start[3]
        if not 0. < abs(delta) <= .175000000001 or not 2 <= len(references) <= 2001:
            raise ValueError('Expected a short J4-only Ruckig reference')
        direction = 1. if delta > 0. else -1.
        previous = start[3]
        for q, _, dq, _ in references:
            if any(q[j] != start[j] or dq[j] != 0. for j in (0, 1, 2, 4, 5)):
                raise ValueError('J4 experiment requires five stationary reference joints')
            if direction*(q[3]-previous) < -1e-10 or not -1e-10 <= direction*dq[3] <= .0600000001:
                raise ValueError('J4 reference reverses direction or exceeds 0.06 rad/s')
            previous = q[3]
        if abs(references[0][2][3]) > 1e-10 or abs(references[-1][2][3]) > 1e-10:
            raise ValueError('J4 reference must start and end at rest')
    elif trial == 'ruckig-clean':
        if not 2 <= len(references) <= 4001:
            raise ValueError('Expected a 5 ms Ruckig reference (up to 20 s)')
        for j in range(6):
            delta_j = references[-1][0][j] - start[j]
            if abs(references[0][2][j]) > 1e-9 or abs(references[-1][2][j]) > 1e-9:
                raise ValueError(f'J{j+1} Ruckig reference must start and end at rest')
            if abs(delta_j) > 1e-9:
                direction_j = 1. if delta_j > 0. else -1.
                prev_j = start[j]
                for q, _, dq, _ in references:
                    if direction_j*(q[j]-prev_j) < -1e-10 or not -1e-10 <= direction_j*dq[j] <= 1.500000001:
                        raise ValueError(f'J{j+1} Ruckig reference reverses or exceeds 1.50 rad/s')
                    prev_j = q[j]
    elif trial == 'six-axis-near-zero':
        if not any(max(abs(actual-planned) for actual, planned in zip(start, pose)) <= .003
                   for pose in (NEAR_ZERO_START, NEAR_ZERO_J1_ZERO_START, *NEAR_ZERO_POST_ASSIST_STARTS)):
            raise ValueError('Reference start differs from the reviewed near-zero pose')
    elif start != [0.]*6:
        raise ValueError('Unexpected zero-position trial start')
    return references


def run_trial(io, base_config, references, clock, *, trace=None, j5_zero_start_assist=False,
              near_zero_entry=False, six_axis_start_assist=False, sync_start=False,
              sync_assist_step=False, governed_start=False, governed_assist_followup=False,
              position_led_start=False, j4_ruckig=False, j4_coulomb_nm=0., j4_coulomb_eps_rad_s=.01,
              j4_angle_velocity_d=False, j4_kinetic_nm=None,
              coulomb_nm=None, kinetic_nm=None, viscous_nm_s_rad=None, coulomb_eps_rad_s=.01,
              angle_velocity_d_axes=(), ruckig_clean=False, handover_actual_q=False,
              d_filter_alpha=1., drive_pd=False):
    """一次六轴发送，从经核对的起点接管到同目标 MoveJ，任一故障后不重试。"""
    if ruckig_clean and (j5_zero_start_assist or six_axis_start_assist or sync_start
                         or governed_start or position_led_start or j4_ruckig):
        raise ValueError('ruckig-clean mode cannot be combined with legacy assist state machines')
    if (j4_coulomb_nm or j4_angle_velocity_d) and not j4_ruckig:
        raise ValueError('J4 friction/velocity options require the J4 Ruckig trial')
    if not 0. <= j4_coulomb_nm <= .25 or not j4_coulomb_eps_rad_s > 0.:
        raise ValueError('J4 Coulomb feedforward must be within [0, 0.25] N m with positive smoothing')
    coulomb = [0.]*6 if coulomb_nm is None else vector(coulomb_nm, 'coulomb_nm')
    kinetic = coulomb.copy() if kinetic_nm is None else vector(kinetic_nm, 'kinetic_nm')
    viscous = [0.]*6 if viscous_nm_s_rad is None else vector(viscous_nm_s_rad, 'viscous_nm_s_rad')
    if j4_ruckig:
        if j4_coulomb_nm:
            coulomb[3] = j4_coulomb_nm
            kinetic[3] = j4_coulomb_nm if j4_kinetic_nm is None else j4_kinetic_nm
        coulomb_eps_rad_s = j4_coulomb_eps_rad_s
    if not coulomb_eps_rad_s > 0.:
        raise ValueError('Coulomb smoothing speed must be positive')
    for j in range(6):
        max_coulomb = 1.5 if j < 3 else .5
        if not 0. <= coulomb[j] <= max_coulomb or not 0. <= kinetic[j] <= coulomb[j]:
            raise ValueError(f'J{j+1} friction bounds invalid: coulomb={coulomb[j]}, kinetic={kinetic[j]}')
        if not 0. <= viscous[j] <= 1.5:
            raise ValueError(f'J{j+1} viscous friction bound invalid: {viscous[j]}')
    if not 0. < d_filter_alpha <= 1.:
        raise ValueError('d_filter_alpha must be within (0, 1]')
    filtered_d_vel = [0.]*6
    drive_p_trim = [0.]*6
    d_axes = set(angle_velocity_d_axes)
    if j4_ruckig and j4_angle_velocity_d:
        d_axes.add(3)
    friction_moved = [False]*6
    terminal_nudge_nm = [0.]*6
    friction_peak_nm = [0.]*6
    start, first_position, _, first_ff = references[0]
    goal = references[-1][0]
    config = dict(base_config, q_hold_rad=start, ff_nm=first_ff)
    # 六轴试验沿用监控配置；J5 单轴终点字段不属于这条参考。
    config.pop('j5_expanded_goal_rad', None)
    config.pop('j5_goal_gravity_nm', None)
    config = validate_config(config, require_review=True)
    period = config['period_s']
    command_limits = [min(total, ff) for total, ff in zip(config['estimated_total_limit_nm'],
                                                         config['ff_limit_nm'])]
    tolerance = .003
    zeros = [0.]*6
    guard = FeedbackGuard(config, motion=True,
                          j5_motor_speed_limit_rad_s=max(.30, config['max_speed_rad_s'][4]))
    result = dict(success=False, sent_points=0, target_rad=goal, terminal_position_tolerance_rad=tolerance)
    if j5_zero_start_assist and goal != TRIALS['j5-zero-start'][1]:
        raise ValueError('Start assist requires the J5-only zero-position comparison')
    assist = J5ZeroStartAssist() if j5_zero_start_assist else None
    if six_axis_start_assist and (not near_zero_entry or goal != SIX_AXIS_GOAL):
        raise ValueError('Six-axis start assist requires the near-zero six-axis trial')
    six_assist = None
    if sync_start and not six_axis_start_assist:
        raise ValueError('Synchronized startup requires six-axis startup assist')
    if governed_start and (not six_axis_start_assist or sync_start):
        raise ValueError('Governed startup requires six-axis start assist and its own entry mode')
    if sync_assist_step and not (sync_start or governed_start):
        raise ValueError('The reviewed assist step requires a six-axis startup mode')
    if governed_assist_followup and (not governed_start or sync_assist_step):
        raise ValueError('Follow-up requires governed startup and its own assist profile')
    if position_led_start and not governed_assist_followup:
        raise ValueError('Position-led startup requires the governed follow-up profile')
    position_assist = None
    tracking_assist = None
    tracking_trim = None
    j6_brake_peak_nm = 0.
    j6_brake_points = 0
    sync = None
    startup_effort_limits = config['sdk_effort_abort_nm'].copy()
    if assist:
        # 零位 MoveJ 静止基线的 J2 峰值约 3.47；运动或短时接管窗口结束后恢复原阈值。
        startup_effort_limits[1] = 3.60
        result['movej_startup_effort_limits_nm'] = startup_effort_limits
        result['j2_mit_entry_effort_window_s'] = .030
        result['j2_mit_entry_effort_window_points'] = 0
    result['mit_effort_limits_nm'] = config['sdk_effort_abort_nm']
    paused_count = 0
    active_attempted = False
    gate_closed = False

    def close_gate():
        nonlocal gate_closed
        io.gate(False)
        gate_closed = True

    def finish_hold():
        if result.get('mit_settled') and gate_closed and not io.stop_requested():
            try:
                handover_goal = (result['settled_q_rad']
                                 if handover_actual_q and 'settled_q_rad' in result else goal)
                target = io.hold_six_axis_goal(handover_goal, config, position_tolerance_rad=tolerance)
            except Exception as exc:
                result.update(error=f'MoveJ handover failed: {exc}')
            else:
                result['movej_goal_handover'] = {'acknowledged': True, 'commanded_q_rad': target}
                return
        io.hold()

    sender = InterlockedSender(io.publish, close_gate, finish_hold)
    try:
        close_gate()
        io.wait_stationary(dict(config, sdk_effort_abort_nm=startup_effort_limits))
        io.check_graph()
        sample = io.snapshot()
        result['startup_feedback'] = sample
        # 等待期间门控仍关闭。短脉冲可以回落，角度和故障仍按静止要求检查。
        wait_motor_limits = [.30]*6
        guard.check(sample, clock.monotonic(), initial=True, sdk_effort_limits=startup_effort_limits,
                    motor_speed_limits=wait_motor_limits)
        if max(map(abs, vector(sample['motor_velocity_rad_s'], 'startup motor velocity'))) > .01:
            result['initial_motor_pulse'] = sample
            start_q = sample['q']
            quiet_since = None
            deadline = clock.monotonic()+.6
            while clock.monotonic() < deadline and not io.stop_requested():
                io.spin(.005)
                sample = io.snapshot()
                guard.check(sample, clock.monotonic(), initial=True, sdk_effort_limits=startup_effort_limits,
                            motor_speed_limits=wait_motor_limits)
                if max(abs(a-b) for a, b in zip(sample['q'], start_q)) > .0005:
                    raise RuntimeError('MoveJ pose changed while waiting for stationary motor feedback')
                if max(map(abs, sample['motor_velocity_rad_s'])) > .01:
                    quiet_since = None
                    continue
                stamp = sample['joint_receive_s']
                quiet_since = stamp if quiet_since is None else quiet_since
                if stamp-quiet_since >= .050:
                    result['startup_feedback'] = sample
                    break
            else:
                raise RuntimeError('Six-axis startup requires stationary motor feedback')
        guard.check(sample, clock.monotonic(), initial=True, sdk_effort_limits=startup_effort_limits)
        if six_axis_start_assist:
            # 起点允许小幅定位偏差，起动位移必须从本轮实测值累计。
            extra_limits = SYNC_ASSIST_STEP_NM if sync_assist_step else None
            if governed_assist_followup:
                extra_limits = GOVERNED_ASSIST_FOLLOWUP_NM
            if position_led_start:
                position_assist = PositionLedStart(sample['q'], goal)
                extra_limits = (0., 0., 0., *extra_limits[3:])
            six_assist = SixAxisStartAssist(sample['q'], goal, config['max_speed_rad_s'], extra_limits,
                                           defer_pulse_timeout=governed_start,
                                           time_limit_s=3. if position_led_start else
                                           2. if governed_assist_followup else None,
                                           early_release=position_led_start)
        if governed_start:
            progress_budget = 0.
            progress_rate = 1.
            normal_since = None
            result['governed_start'] = dict(admitted=False, minimum_rate=1., first_percent=[None]*6,
                                            ten_percent=[None]*6)
            if position_led_start:
                tracking_assist = TrackingAssist(six_assist.direction)
                tracking_trim = TrackingReferenceTrim(six_assist.direction, goal, period)
                from mit_ros_io import joint_limits

                tracking_limits = joint_limits()
        if sync_start:
            from mit_ros_io import joint_limits

            sync = StartupJoin(sample['q'], goal, (len(references)-1)*period, [.015]*6, [.05]*6)
            sync_position = sample['q'].copy()
            sync_limits = joint_limits()
            sync_bounds = [(min(a, b)-sync.excursion_rad, max(a, b)+sync.excursion_rad)
                           for a, b in zip(sync.start, sync.position)]
            sync_index = round(sync.main_time_s/period)
            result['startup_sync'] = dict(target_rad=sync.position, join_velocity_rad_s=sync.join_velocity,
                                          reference_index=sync_index, admitted=False)
        if drive_pd and not ruckig_clean:
            raise ValueError('drive_pd requires ruckig-clean mode')
        device_kp = (list(config['kp']) if drive_pd
                     else (zeros if (j4_ruckig or ruckig_clean) else [0., 0., 0., 0., config['kp'][4], 0.]))
        device_kd = (list(config['kd']) if drive_pd
                     else (zeros if (j4_ruckig or ruckig_clean) else [0., 0., 0., 0., config['kd'][4], 0.]))
        io.start_publisher(dict(config, q_hold_rad=first_position, kp=device_kp, kd=device_kd))
        io.check_graph()
        if io.stop_requested():
            raise RuntimeError('Stop requested before enabling MIT commands')
        active_attempted = True
        gate_closed = False
        io.gate(True)
        first_tick = clock.monotonic()
        prehold_count = round(.5/period)
        entry_timeout_count = round(NEAR_ZERO_ENTRY_TIMEOUT_S/period)
        entry_budget = entry_timeout_count-prehold_count if near_zero_entry else 0
        entry_pending = near_zero_entry
        entry_pulse_axes = range(6) if position_led_start or j4_ruckig or ruckig_clean else (5,)
        entry_pulses = [None]*6
        entry_quiet_since = [None]*6
        assist_speed_limits = [six_assist.hard_speed_rad_s]*6 if six_assist else None
        final_count = round(2./period)
        settled_since = None
        entry_settled_since = None
        mit_entry_window_ended = False
        assist_count = round(assist.time_limit_s/period) if assist else 0
        six_pause_count = 0
        reference_shift = 0
        six_pause_budget = round(six_assist.time_limit_s/period)+1 if six_assist else 0
        if tracking_assist:
            six_pause_budget += round(tracking_assist.extra_time_s/period)
        for index in range(prehold_count+entry_budget+len(references)+final_count+assist_count+six_pause_budget):
            if not entry_pending and index >= (prehold_count+len(references)+final_count
                                                +assist_count+six_pause_count-reference_shift):
                break
            deadline = first_tick+index*period
            while clock.monotonic() < deadline:
                io.spin(min(.001, deadline-clock.monotonic()))
            io.spin(0.)
            now = clock.monotonic()
            if io.stop_requested() or now-deadline >= period:
                raise RuntimeError('Stop requested or six-axis publish deadline missed')
            if index % 10 == 0:
                io.check_graph()
            reference_index = (0 if entry_pending else
                               max(0, min(index-prehold_count-paused_count+reference_shift, len(references)-1)))
            q, position, dq, ff = references[reference_index]
            sample = io.snapshot()
            syncing = sync is not None and not entry_pending and not result['startup_sync']['admitted'] and reference_index > 0
            governing = (governed_start and not entry_pending and reference_index > 0
                         and not result['governed_start']['admitted'])
            main_tracking = tracking_assist is not None and result['governed_start']['admitted']
            if main_tracking:
                dq = [speed*tracking_assist.rate for speed in dq]
            if governing:
                if six_assist.started_at is None:
                    six_assist.started_at = now
                # 1% 用于卸力和记录，位置退出使用同一轨迹跟踪误差阈值。
                dq = [speed*progress_rate for speed in dq]
            if syncing:
                if six_assist.started_at is None:
                    six_assist.started_at = now
                q, dq = sync_position, sync.command_velocity
                position = prepare_position(q, sync_limits)
            control_position = None
            if tracking_trim is not None and (governing or main_tracking):
                # 首帧有效同向位移可用于控制参考，两帧规则仍用于起动确认。
                active_axes = [moved or sign*(actual-initial) >= six_assist.motion_rad
                               for moved, sign, actual, initial in zip(
                                   six_assist.moved, six_assist.direction, sample['q'], six_assist.start)]
                control_position, dq = tracking_trim.update(
                    q, dq, sample['q'], active_axes, config['max_speed_rad_s'],
                    terminal=reference_index == len(references)-1)
                position = prepare_position(control_position, tracking_limits)
            result['last_sample'] = sample
            result['last_elapsed_s'] = now-first_tick
            try:
                entry_pulse_window = entry_pending and sample['status']['mode_feedback'] == 6
                confirming_startup = syncing or governing or (six_assist and reference_index > 1 and
                                      (six_assist.started_at is not None or
                                       any(abs(ref-val) >= six_assist.lead_rad for ref, val in zip(q, sample['q']))) and
                                      (not all(six_assist.moved) or any(six_assist.pending_events)))
                motor_caps = assist_speed_limits if confirming_startup else None
                if entry_pulse_window:
                    motor_caps = guard.motor_speed_limits.copy()
                    for j in entry_pulse_axes:
                        # J4 单轴测试在整个静止段使用同一脉冲确认，静止结束后恢复原限。
                        if now-first_tick < .12 or entry_pulses[j] is not None or (j4_ruckig and j == 3):
                            motor_caps[j] = max(motor_caps[j], .15)
                still_in_movej = (not guard.mit_seen and sample['status']['mode_feedback'] == 1
                                  and now-first_tick < config['mode_confirm_timeout_s'])
                # 状态帧先于电流帧切换时，允许零位静止的 J2 电流短暂过渡。
                mit_entry_window = False
                if assist and not mit_entry_window_ended and sample['status']['mode_feedback'] == 6:
                    mit_entry_window = (index < round(.030/period) and now-first_tick < .030
                                        and max(abs(a-b) for a, b in zip(sample['q'], start)) <= .0005
                                        and max(map(abs, vector(sample['motor_velocity_rad_s'],
                                                                'MIT entry motor velocity'))) <= .01)
                    mit_entry_window_ended = not mit_entry_window
                checked = guard.check(sample, now, elapsed=now-first_tick, reference=(q, dq), feedforward=ff,
                                      sdk_effort_limits=startup_effort_limits
                                      if still_in_movej or mit_entry_window else None,
                                      motor_speed_limits=motor_caps,
                                      angle_speed_limits=assist_speed_limits if confirming_startup else None,
                                      position_bounds=sync_bounds if syncing else None,
                                      control_position=control_position)
                if mit_entry_window:
                    result['j2_mit_entry_effort_window_points'] += 1
            except RuntimeError:
                result['rejected_reference'] = {
                    'index': reference_index,
                    'target_rad': q,
                    'position_error_rad': [target-actual for target, actual in zip(q, sample['q'])],
                }
                raise
            stamp = sample['joint_receive_s']
            if governed_start and six_assist.started_at is not None:
                control = result['governed_start']
                for name, fraction in (('first_percent', .01), ('ten_percent', .10)):
                    milestones = control[name]
                    for j, (q0, end, angle, sign) in enumerate(zip(
                            six_assist.start, goal, checked['q'], six_assist.direction)):
                        if sign and milestones[j] is None and sign*(angle-q0) >= fraction*abs(end-q0):
                            milestones[j] = dict(elapsed_s=now-first_tick, angle_rad=angle,
                                                 error_rad=q[j]-angle,
                                                 motor_rad_s=checked['motor_velocity_rad_s'][j],
                                                 angle_speed_rad_s=checked['estimated_velocity_rad_s'][j])
            speeds_low = (max(map(abs, checked['motor_velocity_rad_s'])) <= .01
                          and max(map(abs, checked['estimated_velocity_rad_s'])) <= .01)
            if entry_pulse_window:
                for j in entry_pulse_axes:
                    speed = abs(checked['motor_velocity_rad_s'][j])
                    event = entry_pulses[j]
                    if event is None and speed > guard.motor_speed_limits[j]:
                        event = dict(joint=j+1, start_s=now-first_tick, peak_speed_rad_s=speed, outcome='pending')
                        entry_pulses[j] = event
                        result.setdefault('mit_entry_pulse_events', []).append(event)
                        if j == 5:
                            result.setdefault('mit_entry_j6_events', []).append(event)
                    if event is None:
                        continue
                    event['peak_speed_rad_s'] = max(event['peak_speed_rad_s'], speed)
                    if abs(checked['q'][j]-result['startup_feedback']['q'][j]) > .001:
                        event['outcome'] = 'position_changed'
                        raise RuntimeError(f'J{j+1} moved during startup pulse confirmation')
                    quiet = speed <= .01 and abs(checked['estimated_velocity_rad_s'][j]) <= .01
                    if not quiet:
                        entry_quiet_since[j] = None
                    elif entry_quiet_since[j] is None:
                        entry_quiet_since[j] = stamp
                    elif stamp-entry_quiet_since[j] >= .020:
                        event.update(outcome='settled', settled_s=now-first_tick)
                        entry_pulses[j] = entry_quiet_since[j] = None
                    if entry_pulses[j] is not None and now-first_tick-event['start_s'] >= .060:
                        event['outcome'] = 'unconfirmed'
                        raise RuntimeError(f'J{j+1} startup motor-speed pulse did not settle within 60 ms')
            if reference_index == 0:
                entry_tol = .010 if drive_pd else .002
                entry_settled = (guard.mit_seen and speeds_low and not any(entry_pulses)
                                 and max(abs(a-b) for a, b in zip(checked['q'], start)) <= entry_tol)
                entry_settled_since = ((entry_settled_since if entry_settled_since is not None else stamp)
                                       if entry_settled else None)
            entry_ready = entry_settled_since is not None and stamp-entry_settled_since >= .2
            if entry_pending and index >= prehold_count:
                if entry_ready:
                    entry_pending = False
                    prehold_count = index
                    result['mit_entry_settled_at_s'] = now-first_tick
                elif index >= entry_timeout_count:
                    raise RuntimeError('MIT did not settle at the starting pose within 1.5 s')
            if reference_index == 1 and six_pause_count == 0 and (not entry_ready or not speeds_low):
                raise RuntimeError('MIT did not settle at the starting pose before motion')
            torque = list(ff) if drive_pd else checked['estimated_total_nm'].copy()
            if not (j4_ruckig or ruckig_clean):
                torque[4] = ff[4]
            if control_position is not None:
                # J5 的驱动器速度参考继续为零；前馈承载速度参考的 D 项。
                torque[4] += config['kd'][4]*dq[4]
            startup_torque = zeros
            tracking_torque = zeros
            j6_brake_nm = 0.
            if six_assist and reference_index > 0 and (
                    syncing or governing or not (sync_start or governed_start)):
                pause, startup_torque = six_assist.update(now, period, sync.position if syncing else q, checked['q'],
                                                         checked['motor_velocity_rad_s'], stamp,
                                                         angle_speed=checked['estimated_velocity_rad_s'])
                if governing and position_assist is not None:
                    startup_torque[:3] = position_assist.update(
                        period, now-six_assist.started_at, checked['q'], checked['motor_velocity_rad_s'],
                        six_assist.releasing, six_assist.pending_events, base_torque=torque,
                        total_limits=command_limits,
                        confirmed_at=six_assist.confirmed_at_s)
                if governing:
                    control = result['governed_start']
                    lag = max(sign*(target-actual) for sign, target, actual in zip(
                        six_assist.direction, q, checked['q']))
                    # 五次曲线从零速起，前几秒的位移很小。起动期间允许轻微加快
                    # 参考时间，但用实际参考速度和落后量限制推进，接管后恢复 1 倍。
                    base_rate = 1. if all(six_assist.moved) else 4.
                    previous_q = references[reference_index-1][0]
                    slope = max(abs(a-b)/period for a, b in zip(q, previous_q))
                    if slope > 0.:
                        base_rate = min(base_rate, .015/slope)
                    wanted_rate = base_rate*min(1., max(0., (.0042-lag)/.0012))
                    if any(six_assist.pending_events):
                        wanted_rate = min(wanted_rate, .25)
                    progress_rate = min(wanted_rate, progress_rate+.025)
                    control['minimum_rate'] = min(control['minimum_rate'], progress_rate)
                    progress_budget += progress_rate
                    advance = int(progress_budget)
                    progress_budget -= advance
                    pause = advance == 0
                    reference_shift += max(advance-1, 0)
                    tracking = (all(six_assist.moved) and not any(six_assist.pending_events)
                                and not any(startup_torque) and .999 <= progress_rate <= 1.
                                and max(abs(x-y) for x,y in zip(q, checked['q'])) <= .003)
                    normal_since = (stamp if normal_since is None else normal_since) if tracking else None
                    if normal_since is not None and stamp-normal_since >= .020:
                        control.update(admitted=True, admitted_elapsed_s=now-first_tick,
                                       reference_index=reference_index)
                    elif now-six_assist.started_at >= six_assist.time_limit_s:
                        raise RuntimeError(
                            f'Governed startup did not reach normal tracking within {six_assist.time_limit_s:g} s')
                if syncing:
                    elapsed_sync = now-six_assist.started_at
                    if elapsed_sync >= six_assist.time_limit_s:
                        raise RuntimeError('Six-axis 1% startup synchronization timed out')
                    next_speed, ready = sync.update(checked['q'], checked['estimated_velocity_rad_s'],
                                                    six_assist.moved, stamp, period,
                                                    max(.20, six_assist.time_limit_s-elapsed_sync),
                                                    motor_velocity=checked['motor_velocity_rad_s'])
                    sync_position = [min(max(q_ref+v_ref*period, min(q0, q1)), max(q0, q1))
                                     for q_ref, v_ref, q0, q1 in
                                     zip(q, next_speed, sync.start, sync.position)]
                    pause = True
                    if ready and not any(six_assist.pending_events) and not any(startup_torque):
                        result['startup_sync'].update(admitted=True, admitted_elapsed_s=now-first_tick)
                        reference_shift = sync_index-1
                if pause:
                    paused_count += 1
                    six_pause_count += 1
                torque = [value+extra for value, extra in zip(torque, startup_torque)]
                checked_startup_torque(checked['estimated_total_nm'], startup_torque,
                                       config['estimated_total_limit_nm'])
            if governing and position_assist is not None:
                j6_brake_nm = j6_startup_brake(
                    six_assist.direction[5], six_assist.start[5], q[5], checked['q'][5], dq[5],
                    checked['motor_velocity_rad_s'][5], torque[5], command_limits[5])
                torque[5] += j6_brake_nm
                j6_brake_points += int(j6_brake_nm != 0.)
                j6_brake_peak_nm = max(j6_brake_peak_nm, abs(j6_brake_nm))
            if main_tracking:
                terminal = reference_index == len(references)-1
                previous_pauses = tracking_assist.paused_points
                base = checked['estimated_total_nm'].copy()
                sign = six_assist.direction[4]
                if sign*torque[4] > sign*base[4]:
                    base[4] = torque[4]
                tracking_torque = tracking_assist.update(
                    stamp, period, q, checked['q'], dq, checked['motor_velocity_rad_s'], base,
                    command_limits, terminal=terminal)
                pause = tracking_assist.paused_points-previous_pauses
                paused_count += pause
                six_pause_count += pause
                if tracking_assist.paused_points*period > tracking_assist.extra_time_s:
                    raise RuntimeError('Main tracking exceeded its reference slowdown allowance')
                checked_startup_torque(checked['estimated_total_nm'], tracking_torque,
                                       config['estimated_total_limit_nm'])
                torque = [value+extra for value, extra in zip(torque, tracking_torque)]
            if assist and index >= prehold_count:
                if assist.update(now-first_tick, period, q[4], checked['q'][4],
                                 checked['motor_velocity_rad_s'][4]):
                    paused_count += 1
                torque[4] += assist.torque_nm
                if abs(checked['estimated_total_nm'][4]+assist.torque_nm) > config['estimated_total_limit_nm'][4]:
                    raise RuntimeError('J5 start assist exceeds total torque bound')
            friction_nm = [0.]*6
            for j in range(6):
                if (coulomb[j] <= 0. and viscous[j] <= 0. and j not in d_axes) or startup_torque[j] != 0.:
                    terminal_nudge_nm[j] = 0.
                    continue
                if j in d_axes and not drive_pd:
                    # 电机速度存在脉冲时改用 20 ms 角度差分替换 D 项，可选一阶低通滤波。
                    v_raw = checked['estimated_velocity_rad_s'][j]
                    v_d = v_raw if d_filter_alpha >= 1. else (
                        d_filter_alpha*v_raw + (1.-d_filter_alpha)*filtered_d_vel[j])
                    filtered_d_vel[j] = v_d
                    torque[j] += config['kd'][j]*(checked['motor_velocity_rad_s'][j]-v_d)
                if (coulomb[j] > 0. or viscous[j] > 0.) and tracking_torque[j] == 0.:
                    friction_moved[j] = friction_moved[j] or abs(checked['q'][j]-references[0][0][j]) >= .0005
                    amp = kinetic[j] if friction_moved[j] else coulomb[j]
                    dq_ref_j = references[reference_index][2][j]
                    f_j = amp*math.tanh(dq_ref_j/coulomb_eps_rad_s) + viscous[j]*dq_ref_j
                    if reference_index == len(references)-1:
                        err_j = q[j]-checked['q'][j]
                        if (abs(err_j) > .002 and abs(checked['estimated_velocity_rad_s'][j]) <= .02
                                and abs(checked['motor_velocity_rad_s'][j]) <= .05):
                            sign_j = 1. if err_j > 0. else -1.
                            if sign_j*terminal_nudge_nm[j] < 0.:
                                terminal_nudge_nm[j] = 0.
                            terminal_nudge_nm[j] = sign_j*min(coulomb[j], abs(terminal_nudge_nm[j])+1.0*period)
                        else:
                            terminal_nudge_nm[j] = 0.
                        f_j += terminal_nudge_nm[j]
                    else:
                        terminal_nudge_nm[j] = 0.
                    friction_nm[j] = f_j
                    torque[j] += f_j
                    friction_peak_nm[j] = max(friction_peak_nm[j], abs(f_j))
                if abs(torque[j]) > command_limits[j]:
                    raise RuntimeError(f'J{j+1} PD+FF+friction command exceeds its bound')
            if any(abs(tau) > min(cap, encoded_cap) for tau, cap, encoded_cap in
                   zip(torque, config['ff_limit_nm'], (16., 16., 16., 13.012032, 13.012032, 13.012032))):
                raise RuntimeError('Six-axis command torque bound exceeded')
            if clock.monotonic()-deadline >= period:
                raise RuntimeError('Six-axis pre-publish deadline missed')
            if drive_pd and reference_index == len(references)-1:
                for j in range(6):
                    err_j = q[j]-checked['q'][j]
                    if abs(err_j) > .0020:
                        drive_p_trim[j] = max(-.02, min(.02, drive_p_trim[j]+3.0*err_j*period))
            send_q = [qi+ti for qi, ti in zip(q, drive_p_trim)] if drive_pd else position
            send_payload = (send_q, dq, torque) if drive_pd else (position, zeros, torque)
            if not sender.send(send_payload):
                raise RuntimeError('Six-axis sender stopped')
            result['sent_points'] += 1
            result['last_feedback_rad'] = checked['q']
            if trace is not None:
                trace.append(dict(elapsed_s=now-first_tick, reference_index=reference_index,
                                  target_rad=q, requested_position_rad=position, torque_nm=torque,
                                  control_position_rad=control_position, control_velocity_rad_s=dq,
                                  snapshot=sample, diagnostics=checked,
                                  j5_start_assist_nm=assist.torque_nm if assist else 0.,
                                  syncing_startup=syncing,
                                  governing_startup=governing,
                                  six_axis_start_assist_nm=startup_torque,
                                  j6_startup_brake_nm=j6_brake_nm,
                                  tracking_assist_nm=tracking_torque,
                                  j4_friction_nm=friction_nm[3],
                                  coulomb_friction_nm=friction_nm,
                                  tracking_reference_rate=tracking_assist.rate if main_tracking else None))
            if clock.monotonic()-deadline >= period:
                raise RuntimeError('Six-axis publish exceeded its deadline')
            if reference_index == len(references)-1:
                settled = (guard.mit_seen and speeds_low and not any(tracking_torque)
                           and max(abs(a-b) for a, b in zip(checked['q'], goal)) <= tolerance)
                settled_since = (stamp if settled_since is None else settled_since) if settled else None
                if settled_since is not None and stamp-settled_since >= .3:
                    result['mit_settled'] = True
                    result['settled_q_rad'] = list(checked['q'])
                    result['settled_s'] = stamp-settled_since
                    break
        if not result.get('mit_settled'):
            raise RuntimeError('Six-axis target did not settle before MoveJ takeover')
    except Exception as exc:
        result['error'] = f'{type(exc).__name__}: {exc}'
    finally:
        if any(coulomb) or any(viscous) or d_axes:
            result['coulomb_friction'] = dict(coulomb_nm=coulomb, kinetic_nm=kinetic,
                                              viscous_nm_s_rad=viscous,
                                              eps_rad_s=coulomb_eps_rad_s,
                                              angle_velocity_d_joints=[j+1 for j in sorted(d_axes)],
                                              peak_abs_nm=friction_peak_nm)
        if j4_ruckig:
            result['j4_friction'] = dict(coulomb_nm=coulomb[3], eps_rad_s=coulomb_eps_rad_s,
                                         angle_velocity_d=3 in d_axes,
                                         kinetic_nm=kinetic[3],
                                         peak_abs_nm=friction_peak_nm[3])
        if tracking_trim is not None:
            result['tracking_reference_trim'] = dict(hold_sample_count=tracking_trim.hold_count,
                                                     creep_sample_count=tracking_trim.creep_count,
                                                     peak_velocity_trim_rad_s=tracking_trim.peak_velocity_trim)
        if governed_start and 'governed_start' in result:
            control = result['governed_start']
            times = [row['elapsed_s'] for row in control['ten_percent'] if row is not None]
            if len(times) == 6:
                control['ten_percent_arrival_spread_s'] = max(times)-min(times)
        if tracking_assist is not None:
            result['tracking_assist'] = dict(peak_abs_nm=tracking_assist.peak,
                                             activations=tracking_assist.activations,
                                             minimum_reference_rate=tracking_assist.minimum_rate,
                                             reference_delay_s=tracking_assist.paused_points*period)
        if position_assist is not None:
            result['j6_startup_brake'] = dict(peak_abs_nm=j6_brake_peak_nm, active_points=j6_brake_points)
            result['position_led_start'] = dict(joints=[1, 2, 3], peak_abs_nm=position_assist.peak,
                                                cap_nm=position_assist.torque_cap_nm,
                                                preload_nm=position_assist.preload_nm,
                                                first_assist_s=position_assist.first_assist_s,
                                                start_confirmation=position_assist.start_confirmation)
        if six_assist:
            result['six_axis_start_assist'] = dict(
                start_rad=six_assist.start, lead_rad=six_assist.lead_rad,
                displacement_rad=six_assist.motion_rad,
                fresh_motion_samples=2, time_limit_s=six_assist.time_limit_s,
                ramp_nm_s=six_assist.ramp_nm_s,
                release_nm_s=six_assist.release_nm_s, release_at_s=six_assist.release_at_s,
                cap_at_s=six_assist.cap_at_s, confirmed_at_s=six_assist.confirmed_at_s,
                release_taper_rad=six_assist.release_taper_rad,
                hard_speed_rad_s=six_assist.hard_speed_rad_s,
                speed_confirmation_events=six_assist.speed_events,
                j5_confirmation_events=[event for event in six_assist.speed_events if event['joint'] == 5],
                paused_points=paused_count, peak_abs_nm=six_assist.peak,
                moved=six_assist.moved, limits_nm=six_assist.limits_nm)
        if assist:
            result['j5_start_assist'] = dict(started_s=assist.started_at, moved_s=assist.moved_at,
                                            paused_points=paused_count, motor_pause_points=assist.motor_pause_points,
                                            final_nm=assist.torque_nm, limit_nm=assist.torque_limit_nm,
                                            time_limit_s=assist.time_limit_s)
        if active_attempted:
            result['stop'] = sender.finish_stop()
            try:
                result['stop_observation'] = io.observe_stop(dict(config, q_hold_rad=goal))
            except Exception as exc:
                result.setdefault('error', f'Stop observation failed: {exc}')
            observation = result.get('stop_observation', {})
            final_q = observation.get('final_q_rad')
            if result.get('movej_goal_handover') and not result.get('error'):
                if (observation.get('stationary_samples_observed') and final_q is not None
                        and max(abs(a-b) for a, b in zip(final_q, goal)) <= tolerance):
                    result['success'] = True
                else:
                    result['error'] = 'MoveJ final observation did not meet six-axis goal tolerance'
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference', type=Path)
    parser.add_argument('config', type=Path)
    parser.add_argument('--reference-sha256', required=True)
    parser.add_argument('--config-sha256', required=True)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--trial', choices=TRIALS, default='six-axis')
    parser.add_argument('--j5-zero-start-assist', action='store_true')
    parser.add_argument('--six-axis-start-assist', action='store_true')
    parser.add_argument('--sync-start', action='store_true', help='启用六轴 1%% 起动和接入')
    parser.add_argument('--governed-start', action='store_true', help='起动后按跟踪落后量调节共同进度')
    parser.add_argument('--sync-assist-step', action='store_true', help='使用本轮五轴起动补偿上调方案')
    parser.add_argument('--governed-assist-followup', action='store_true',
                        help='共同进度模式下的 J4 补偿和到顶时间对照')
    parser.add_argument('--position-led-start', action='store_true',
                        help='J1–J3 以受限的位置闭环纠偏起动')
    parser.add_argument('--j2-entry-bias-nm', type=float, choices=(0., .30), default=0.,
                        help='可选 J2 零位保持补偿，在 J2 参考达到 0.02 rad 前平滑退出')
    parser.add_argument('--j4-coulomb-nm', type=float, default=0.,
                        help='J4 单轴：按参考速度方向的平滑库仑摩擦前馈幅值，0–0.25 N m')
    parser.add_argument('--j4-coulomb-eps-rad-s', type=float, default=.01,
                        help='J4 摩擦前馈 tanh 平滑速度')
    parser.add_argument('--j4-kinetic-nm', type=float, default=None,
                        help='J4 起动后的动摩擦前馈幅值，默认等于 --j4-coulomb-nm')
    parser.add_argument('--j4-angle-velocity-d', action='store_true',
                        help='J4 单轴 D 项改用 20 ms 角度差分速度')
    parser.add_argument('--coulomb-nm', nargs=6, type=float, default=None,
                        help='六轴分轴库仑起动摩擦前馈幅值（N m），0–0.5')
    parser.add_argument('--kinetic-nm', nargs=6, type=float, default=None,
                        help='六轴分轴动摩擦前馈幅值（N m），默认等于 --coulomb-nm')
    parser.add_argument('--viscous-nm-s-rad', nargs=6, type=float, default=None,
                        help='六轴分轴粘性摩擦前馈系数（N m s/rad），0–1.5')
    parser.add_argument('--coulomb-eps-rad-s', type=float, default=.01,
                        help='六轴摩擦前馈 tanh 平滑速度')
    parser.add_argument('--angle-velocity-d-joints', nargs='*', type=int, choices=range(1, 7), default=(),
                        help='指定 D 项改用 20 ms 角度差分速度的关节号（1–6）')
    parser.add_argument('--handover-actual-q', action='store_true',
                        help='MoveJ 交接时下发当前稳态实测位置而非理想目标，消除末端阶跃抖动')
    parser.add_argument('--d-filter-alpha', type=float, default=1.,
                        help='D 项角度差分速度一阶低通滤波系数 (0, 1]，默认 1.0 不滤波')
    parser.add_argument('--drive-pd', action='store_true',
                        help='混合 MIT 模式：启用电机端本地硬件 kp/kd + 上位机 Ruckig (q,dq) + RNEA 前馈')
    parser.add_argument('--confirm-real-hardware', action='store_true', required=True)
    args = parser.parse_args()
    for path, expected in ((args.reference, args.reference_sha256), (args.config, args.config_sha256)):
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            parser.error(f'Input changed since review: {path}')
    config = validate_config(json.loads(args.config.read_text()), require_review=True)
    from mit_ros_io import RosIO, joint_limits
    references = load_reference(args.reference, config['period_s'], joint_limits(),
                                j2_entry_bias_nm=args.j2_entry_bias_nm, trial=args.trial)
    duration = TRIALS[args.trial][0]
    if config['period_s'] != .005:
        parser.error('This trial requires a 5 ms sample period')
    if duration is not None and len(references) != round(duration/.005)+1:
        parser.error(f'This trial requires the reviewed {duration:g} s, 5 ms reference')
    if args.trial in ('j4-ruckig', 'ruckig-clean') and (args.j2_entry_bias_nm or references[0][0] != config['q_hold_rad']):
        parser.error('Ruckig trial requires matching configuration start and no J2 bias')
    if args.trial == 'j5-zero-start' and args.j2_entry_bias_nm != .30:
        parser.error('The J5 zero-position comparison uses the reviewed +0.30 N m J2 startup bias')
    if args.j5_zero_start_assist and args.trial != 'j5-zero-start':
        parser.error('J5 start assist requires --trial j5-zero-start')
    if args.trial == 'six-axis-near-zero' and args.j2_entry_bias_nm:
        parser.error('The near-zero trial does not use the zero-position J2 bias')
    if args.six_axis_start_assist and args.trial != 'six-axis-near-zero':
        parser.error('Six-axis start assist requires --trial six-axis-near-zero')
    if args.sync_start and not args.six_axis_start_assist:
        parser.error('--sync-start requires --six-axis-start-assist')
    if args.governed_start and (not args.six_axis_start_assist or args.sync_start):
        parser.error('--governed-start requires --six-axis-start-assist and cannot combine with --sync-start')
    if args.sync_assist_step and not (args.sync_start or args.governed_start):
        parser.error('--sync-assist-step requires a six-axis startup mode')
    if args.governed_assist_followup and (not args.governed_start or args.sync_assist_step):
        parser.error('--governed-assist-followup requires --governed-start without --sync-assist-step')
    if args.position_led_start and not args.governed_assist_followup:
        parser.error('--position-led-start requires --governed-assist-followup')
    args.output.mkdir(parents=True, exist_ok=False)
    trace = []
    io = RosIO(active=True, require_single_mode=True)
    saved_handlers = {kind: signal.getsignal(kind) for kind in (signal.SIGINT, signal.SIGTERM)}
    for kind in saved_handlers:
        signal.signal(kind, lambda signum, frame: io.request_stop())
    gc_was_enabled = gc.isenabled()
    try:
        gc.collect()
        gc.disable()
        result = run_trial(io, config, references, time, trace=trace,
                           j5_zero_start_assist=args.j5_zero_start_assist,
                           near_zero_entry=args.trial in ('six-axis-near-zero', 'j4-ruckig', 'ruckig-clean'),
                           six_axis_start_assist=args.six_axis_start_assist, sync_start=args.sync_start,
                           sync_assist_step=args.sync_assist_step, governed_start=args.governed_start,
                           governed_assist_followup=args.governed_assist_followup,
                           position_led_start=args.position_led_start, j4_ruckig=args.trial == 'j4-ruckig',
                           ruckig_clean=args.trial == 'ruckig-clean',
                           j4_coulomb_nm=args.j4_coulomb_nm, j4_coulomb_eps_rad_s=args.j4_coulomb_eps_rad_s,
                           j4_angle_velocity_d=args.j4_angle_velocity_d, j4_kinetic_nm=args.j4_kinetic_nm,
                           coulomb_nm=args.coulomb_nm, kinetic_nm=args.kinetic_nm,
                           viscous_nm_s_rad=args.viscous_nm_s_rad,
                           coulomb_eps_rad_s=args.coulomb_eps_rad_s,
                           angle_velocity_d_axes=[j-1 for j in args.angle_velocity_d_joints],
                           handover_actual_q=args.handover_actual_q,
                           d_filter_alpha=args.d_filter_alpha,
                           drive_pd=args.drive_pd)
    finally:
        if gc_was_enabled:
            gc.enable()
        for kind, handler in saved_handlers.items():
            signal.signal(kind, handler)
        io.close()
    result.update(trial=args.trial, reference_sha256=args.reference_sha256, config_file_sha256=args.config_sha256,
                  j2_entry_bias_nm=args.j2_entry_bias_nm, j4_coulomb_nm=args.j4_coulomb_nm,
                  j4_angle_velocity_d=args.j4_angle_velocity_d)
    if trace:
        result['peak_abs_mit_command_nm'] = [max(abs(row['torque_nm'][j]) for row in trace) for j in range(6)]
        feedback = [row['snapshot']['effort'] for row in trace]
        if 'last_sample' in result:
            feedback.append(result['last_sample']['effort'])
        result['peak_abs_sdk_effort_nm'] = [max(abs(effort[j]) for effort in feedback) for j in range(6)]
    (args.output/'trace.json').write_text(json.dumps(trace)+'\n')
    (args.output/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
    return 0 if result['success'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
