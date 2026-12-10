"""首次MIT静止接入的纯逻辑：配置、反馈守卫、调度、停止和记录。

不导入ROS/SDK，不自行打开CAN。运行六轴静止参考或有限的J5单程，
不执行使能、回零、reset或自动重试。诊断阈值不是硬件安全认证。
"""
import hashlib
import json
import math
from collections import deque
from pathlib import Path
import time

from mit_interlock import InterlockedSender


CONTROL_TOPICS = ('joint_states', 'move_j', 'move_js', 'move_mit',
                  'move_p', 'move_l', 'move_c', 'move_cpv')


def vector(value, name, positive=False):
    """校验六轴有限实数；拒绝bool、缺失值及错误维度。"""
    if not isinstance(value, (list, tuple)) or len(value) != 6:
        raise ValueError(f'{name}: require six explicitly reviewed numbers')
    if any(isinstance(x, bool) or not isinstance(x, (int, float))
           or not math.isfinite(x) or (positive and x <= 0) for x in value):
        raise ValueError(f'{name}: invalid value')
    return [float(x) for x in value]


def validate_config(c, require_review=False):
    """校验静止接入配置；require_review=True时必须显式确认限值与现场保护。

    这些确认是操作者声明，软件无法证明现场承托/停止措施有效。
    ff和各类监控边界不提供伪装成真机限值的自动默认值。
    """
    expected = {'schema_version', 'kind', 'firmware_profile', 'period_s', 'duration_s',
                'feedback_timeout_s', 'status_timeout_s', 'header_timeout_s',
                'mode_confirm_timeout_s', 'stop_timeout_s', 'start_tolerance_rad',
                'q_hold_rad', 'kp', 'kd', 'ff_nm', 'max_deviation_rad',
                'max_speed_rad_s', 'ff_limit_nm', 'estimated_total_limit_nm',
                'sdk_effort_abort_nm', 'limits_reviewed', 'site_protection_confirmed'}
    if 'j5_expanded_goal_rad' in c or 'j5_goal_gravity_nm' in c:
        expected.update(('j5_expanded_goal_rad', 'j5_goal_gravity_nm'))
    if set(c) != expected:
        raise ValueError(f'Configuration keys mismatch: {sorted(set(c)^expected)}')
    if (type(c['schema_version']) is not int or c['schema_version'] != 1
            or c['kind'] != 'mit_static_hold_v1'
            or c['firmware_profile'] != 'v189'):
        raise ValueError('Require explicit v189 static-hold configuration v1')
    for key in ('period_s', 'duration_s', 'feedback_timeout_s', 'status_timeout_s',
                'header_timeout_s', 'mode_confirm_timeout_s', 'stop_timeout_s',
                'start_tolerance_rad'):
        value = c[key]
        if (isinstance(value, bool) or not isinstance(value, (float, int))
                or not math.isfinite(value) or value <= 0):
            raise ValueError(f'Invalid {key}')
    if c['period_s'] != .005 or c['duration_s'] > 1:
        raise ValueError('First-stage tool permits 5ms and at most 1s only')
    if not .01 <= c['feedback_timeout_s'] <= .05:
        raise ValueError('Feedback timeout must be 10~50ms for this first-stage tool')
    if max(c['status_timeout_s'], c['header_timeout_s']) > .1:
        raise ValueError('Status/header timeout exceeds first-stage bound')
    if c['mode_confirm_timeout_s'] > .2 or c['stop_timeout_s'] > 2:
        raise ValueError('Mode confirmation / stop observation window too long')
    for key in ('q_hold_rad', 'kp', 'kd', 'ff_nm', 'max_deviation_rad',
                'max_speed_rad_s', 'ff_limit_nm', 'estimated_total_limit_nm',
                'sdk_effort_abort_nm'):
        vector(c[key], key, key in ('max_deviation_rad', 'max_speed_rad_s',
                                   'ff_limit_nm', 'estimated_total_limit_nm',
                                   'sdk_effort_abort_nm'))
    if any(not 0 <= x <= 500 for x in c['kp']) or any(not 0 < x <= 5 for x in c['kd']):
        raise ValueError('kp must be [0,500], kd must be positive and <=5')
    scales = [1, 1, 1, .813252, .813252, .813252]
    if any(abs(x) > min(cap, 16*s) for x, cap, s in
           zip(c['ff_nm'], c['ff_limit_nm'], scales)):
        raise ValueError('Feedforward exceeds reviewed bound or SDK encoding range')
    if 'j5_expanded_goal_rad' in c:
        goal = c['j5_expanded_goal_rad']
        if isinstance(goal, bool) or not isinstance(goal, (int, float)):
            raise ValueError('Expanded J5 goal must be a finite angle in radians')
        travel = goal-c['q_hold_rad'][4]
        if not .02 < travel <= math.radians(10)+1e-12:
            raise ValueError('Invalid reviewed expanded J5 goal')
        goal_gravity = vector(c['j5_goal_gravity_nm'], 'j5_goal_gravity_nm')
        if any(abs(x) > min(cap, 16*s) for x, cap, s in
               zip(goal_gravity, c['ff_limit_nm'], scales)):
            raise ValueError('Goal gravity exceeds reviewed bound or SDK encoding range')
    for key in ('limits_reviewed', 'site_protection_confirmed'):
        if not isinstance(c[key], bool) or (require_review and not c[key]):
            raise ValueError(f'{key} must be explicitly true before live use')
    return c


def config_digest(c):
    """配置内容指纹；用于绑定记录，不代表安全认证。"""
    return hashlib.sha256(json.dumps(c, sort_keys=True, allow_nan=False).encode()).hexdigest()


class FeedbackGuard:
    """检查接收新鲜度、ROS header年龄、状态和位置差分速度。

    ROS接收新鲜不等于驱动底层CAN值新鲜；本模块不能检测所有缓存故障。
    速度只由角度差分得到粗略监控值，不把未核定单位的电机速度当关节速度。
    """

    def __init__(self, config, *, motion=False, j5_motor_speed_limit_rad_s=None):
        self.c = config
        self.motion = motion
        self.motor_speed_limits = config['max_speed_rad_s'].copy()
        if j5_motor_speed_limit_rad_s is not None:
            self.motor_speed_limits[4] = j5_motor_speed_limit_rad_s
        self.angle_history = deque()
        self.previous = None
        self.mit_seen = False
        self.velocity = [0.]*6

    def check(self, snapshot, now, initial=False, elapsed=None, observing=False, reference=None,
              feedforward=None, j5_path_start=None, confirm_j5_angle_speed=False,
              sdk_effort_limits=None, motor_speed_limits=None, angle_speed_limits=None,
              position_bounds=None, control_position=None):
        c = self.c
        q = vector(snapshot['q'], 'feedback.q')
        effort = vector(snapshot['effort'], 'feedback.effort')
        target, target_speed = reference if reference is not None else (c['q_hold_rad'], [0.]*6)
        feedforward = c['ff_nm'] if feedforward is None else feedforward
        status = snapshot['status']
        for name, limit in (('joint_age_s', c['feedback_timeout_s']),
                            ('status_age_s', c['status_timeout_s']),
                            ('header_age_s', c['header_timeout_s'])):
            age = snapshot[name]
            if not isinstance(age, (int, float)) or not math.isfinite(age) or not 0 <= age <= limit:
                raise RuntimeError(f'{name}: stale, future-dated or invalid')
        if (status['ctrl_mode'] not in ((0, 1) if observing else (1,))
                or status['arm_status'] != 0
                or status['err_status'] != 0 or status['teach_status'] != 0
                or len(status['joint_angle_limit']) != 6
                or len(status['communication_status_joint']) != 6
                or any(status['joint_angle_limit']) or any(status['communication_status_joint'])):
            raise RuntimeError('Arm status/limit/communication fault')
        if initial and (status['mode_feedback'] != 1 or status['motion_status'] != 0):
            raise RuntimeError('Start requires stopped MoveJ feedback mode=1')
        if not initial and not observing:
            mode = status['mode_feedback']
            if mode == 6:
                self.mit_seen = True  # v189 inherits v188 feedback MIT=0x06.
            elif mode != 1 or self.mit_seen:
                raise RuntimeError('Unexpected mode or MIT was overridden by another command')
            if elapsed is not None and elapsed >= c['mode_confirm_timeout_s'] and not self.mit_seen:
                raise RuntimeError('MIT mode was not confirmed in time')
        bound_center = target
        if j5_path_start is not None and not initial:
            bound_center = target.copy()
            lower, upper = sorted((j5_path_start, target[4]))
            bound_center[4] = min(max(q[4], lower), upper)
        if position_bounds is not None and not initial:
            if any(not lo <= angle <= hi for angle, (lo, hi) in zip(q, position_bounds)):
                raise RuntimeError('Measured position outside the 1% startup envelope')
        elif any(abs(a-b) > (c['start_tolerance_rad'] if initial else cap)
                 for a, b, cap in zip(q, bound_center, c['max_deviation_rad'])):
            if initial:
                joint = max(range(len(q)), key=lambda i: abs(q[i]-bound_center[i]))
                error = q[joint]-bound_center[joint]
                raise RuntimeError(f'Position exceeds startup/hold envelope: J{joint+1} '
                                   f'actual {q[joint]:+.6f} rad, reference {bound_center[joint]:+.6f} rad, '
                                   f'error {error:+.6f} rad (limit {c["start_tolerance_rad"]:g})')
            raise RuntimeError('Position exceeds startup/hold envelope')
        effort_limits = c['sdk_effort_abort_nm'] if sdk_effort_limits is None else sdk_effort_limits
        for joint, (value, cap) in enumerate(zip(effort, effort_limits), 1):
            if abs(value) > cap:
                raise RuntimeError(f'SDK effort diagnostic threshold exceeded (not calibrated torque): '
                                   f'J{joint}={value:+.6f} N m (limit {cap:g})')
        stamp = snapshot['joint_receive_s']
        if not math.isfinite(stamp) or stamp > now:
            raise RuntimeError('Invalid monotonic receive timestamp')
        velocity = self.velocity
        motor_speed = None
        if self.motion:
            motor_speed = vector(snapshot['motor_velocity_rad_s'], 'feedback.motor_velocity')
            caps = self.motor_speed_limits if motor_speed_limits is None else motor_speed_limits
            for j, (v, cap) in enumerate(zip(motor_speed, caps), 1):
                if abs(v) > cap:
                    raise RuntimeError(f'Motor feedback speed threshold exceeded: J{j}={v:+.6f} rad/s (limit {cap:g})')
        if self.previous is not None:
            old_stamp, old_q = self.previous
            if stamp < old_stamp:
                raise RuntimeError('Feedback receive time reversed')
            if stamp > old_stamp and not self.motion:
                velocity = [(a-b)/(stamp-old_stamp) for a, b in zip(q, old_q)]
                exceeded = [f'J{j}={v:+.6f} rad/s (limit {cap:g})'
                            for j, (v, cap) in enumerate(zip(velocity, c['max_speed_rad_s']), 1)
                            if abs(v) > cap]
                if exceeded:
                    raise RuntimeError('Position-difference speed threshold exceeded: '
                                       + ', '.join(exceeded)
                                       + f' over {(stamp-old_stamp)*1000:.3f} ms')
        if self.previous is None or stamp > self.previous[0]:
            if self.motion:
                self.angle_history.append((stamp, q))
                while len(self.angle_history) > 1 and stamp-self.angle_history[1][0] >= .020:
                    self.angle_history.popleft()
                old_stamp, old_q = self.angle_history[0]
                if stamp-old_stamp >= .020:
                    velocity = [(a-b)/(stamp-old_stamp) for a, b in zip(q, old_q)]
                    caps = c['max_speed_rad_s'] if angle_speed_limits is None else angle_speed_limits
                    if any(abs(v) > cap for j, (v, cap) in
                           enumerate(zip(velocity, caps))
                           if j != 4 or not confirm_j5_angle_speed):
                        raise RuntimeError('20ms position-difference speed threshold exceeded')
            self.previous = (stamp, q)
            self.velocity = velocity
        speed_for_torque = motor_speed if motor_speed is not None else velocity
        pd_target = target if control_position is None else control_position
        estimate = [ff+kp*(ref-actual)+kd*(dv-v) for ff, kp, kd, ref, actual, dv, v in
                    zip(feedforward, c['kp'], c['kd'], pd_target, q, target_speed, speed_for_torque)]
        if not observing and any(abs(x) > cap for x, cap in zip(estimate, c['estimated_total_limit_nm'])):
            raise RuntimeError('Estimated PD+FF diagnostic bound exceeded')
        result = {'q': q, 'estimated_velocity_rad_s': velocity, 'estimated_total_nm': estimate}
        if self.motion:
            result['motor_velocity_rad_s'] = motor_speed
        if confirm_j5_angle_speed:
            result['j5_angle_speed_exceeded'] = abs(velocity[4]) > c['max_speed_rad_s'][4]
        return result


class J5PointMove:
    """一次 J5 单程，前后各保持 0.5 s。"""

    def __init__(self, start, goal_j5=None, *, ramp_s=2.0):
        self.start = vector(start, 'J5 start')
        self.goal = self.start.copy()
        self.goal[4] = self.start[4]+.02 if goal_j5 is None else goal_j5
        self.distance = self.goal[4]-self.start[4]
        self.ramp_s = ramp_s
        self.duration = ramp_s+1.

    def reference(self, t):
        if t < .5:
            return 'entry', (self.start, [0.]*6)
        if t >= .5+self.ramp_s:
            return 'settle', (self.goal, [0.]*6)
        u = (t-.5)/self.ramp_s
        q, v = self.start.copy(), [0.]*6
        q[4] += self.distance*u**3*(10-15*u+6*u*u)
        v[4] = self.distance/self.ramp_s*30*u*u*(1-u)**2
        return 'move', (q, v)


class J5StartAssist:
    """限制 J5 正向起步补偿。检测到起步或窗口结束后，只减不增。"""

    limit_nm = .06
    rate_nm_s = .20
    end_s = .95

    def __init__(self, period_s):
        self.increment = self.rate_nm_s*period_s
        self.torque = 0.
        self.released = False

    def update(self, phase, time_s, displacement, speed):
        if phase == 'entry':
            return 0.
        if time_s >= self.end_s or displacement >= .00035 or speed >= .015:
            self.released = True
        if self.released or phase != 'move':
            self.torque = max(0., self.torque-self.increment)
        else:
            self.torque = min(self.limit_nm, self.torque+self.increment)
        return self.torque


class J5Breakaway:
    """在 J5 参考尚未前进时辨识正向起步，保持原定绝对终点。"""

    limit_nm = .10
    rate_nm_s = .20
    deadline_s = 1.10
    displacement_rad = .00035
    entry_wait_limit_s = .90

    def __init__(self, motion):
        self.motion = motion
        self.start_s = None
        self.continuation = None
        self.torque_at_start_nm = 0.
        self.last_torque_nm = 0.

    def reference(self, t):
        if t < .5:
            return self.motion.reference(t)
        if self.start_s is None:
            return 'breakaway', (self.motion.start, [0.]*6)
        return self.continuation.reference(.5+t-self.start_s)

    def update(self, t, measured_j5):
        if t < .5:
            return 0.
        if self.start_s is not None:
            return max(0., self.torque_at_start_nm-self.rate_nm_s*(t-self.start_s))
        if t >= self.deadline_s:
            raise RuntimeError('J5 did not move before the breakaway torque/time limit')
        torque = min(self.limit_nm, self.rate_nm_s*(t-.5))
        if measured_j5-self.motion.start[4] >= self.displacement_rad:
            if self.last_torque_nm == 0:
                raise RuntimeError('J5 moved before the breakaway ramp was applied')
            if measured_j5 >= self.motion.goal[4]:
                raise RuntimeError('J5 reached or overshot the goal during breakaway')
            start = self.motion.start.copy()
            start[4] = measured_j5
            self.continuation = J5PointMove(start, self.motion.goal[4])
            self.start_s = t
            # 当前采样看到的是上一组及更早命令的响应。
            self.torque_at_start_nm = self.last_torque_nm
            return self.torque_at_start_nm
        self.last_torque_nm = torque
        return torque


def run_hold(io, config, output, clock=time, *, passive_stop=False, j5_move=False, j3_step=False,
             host_pd=False, j5_start_assist=False, j5_breakaway=False, drive_position_step=False,
             drive_position_ramp=False, host_hold_other_axes=False, drive_ramp_s=2.0,
             j5_motor_speed_limit_rad_s=None, confirm_j5_angle_speed=False, j5_terminal_trim=False,
             j5_travel_rad=.02, recover_single_missed_period=False, j5_pause_lead_relief=False,
             j5_terminal_trim_limit_nm=.06, j5_terminal_fast_release=False,
             j5_bidirectional_trim=False, j5_staged_terminal=False, movej_goal_handover=False):
    """运行有限静止参考。passive_stop使用0.5s保持和2秒只读观察。

    io可以是假驱动或真实ROS适配器。创建输出目录时拒绝覆盖。
    默认结束流程请求保持。只读观察时发生异常，转回同一软件中止流程。
    成功只代表软件观测完成。机械臂结束时可能仍在MIT且电机仍使能。
    """
    validate_config(config, require_review=True)
    if passive_stop and config['duration_s'] != .5:
        raise ValueError('Passive stop requires a 0.5s static hold')
    if sum((passive_stop, j5_move, j3_step)) > 1:
        raise ValueError('Select only one trial mode')
    if host_pd and not j5_move:
        raise ValueError('Host PD is only available for J5 point-to-point')
    if (j5_start_assist or j5_breakaway) and not host_pd:
        raise ValueError('J5 start options require host PD')
    if j5_start_assist and j5_breakaway:
        raise ValueError('Select one J5 start option')
    drive_position = drive_position_step or drive_position_ramp
    if drive_position and (not j5_move or host_pd or config['kp'][4] <= 0):
        raise ValueError('J5 position command requires drive PD with positive J5 kp')
    if drive_position_step and drive_position_ramp:
        raise ValueError('Select one drive position reference')
    if host_hold_other_axes and not drive_position_ramp:
        raise ValueError('Host hold for the other axes requires the J5 drive ramp')
    if drive_ramp_s not in (2.0, 4.0, 36.0, 48.0) or (drive_ramp_s != 2.0 and not drive_position_ramp):
        raise ValueError('Select a supported J5 drive ramp duration')
    if j5_motor_speed_limit_rad_s is not None and (
            not drive_position_ramp or not host_hold_other_axes
            or not 0 < j5_motor_speed_limit_rad_s <= .3):
        raise ValueError('An independent J5 motor limit up to 0.30 rad/s requires mixed drive ramp')
    if confirm_j5_angle_speed and not (drive_position_ramp and host_hold_other_axes):
        raise ValueError('J5 angle-speed confirmation requires mixed drive ramp')
    if j5_terminal_trim and not confirm_j5_angle_speed:
        raise ValueError('J5 terminal trim requires mixed drive ramp with angle-speed confirmation')
    if j5_terminal_trim_limit_nm != .06 and not (
            j5_terminal_trim and j5_terminal_trim_limit_nm == .09
            and (0 < abs(j5_travel_rad) <= .0055
                 or (j5_travel_rad > .02 and j5_staged_terminal))):
        raise ValueError('The 0.09 N m trim requires a small correction or the staged expanded J5 trial')
    if j5_terminal_fast_release and not j5_terminal_trim:
        raise ValueError('Fast release requires J5 terminal trim')
    if j5_bidirectional_trim and not j5_terminal_fast_release:
        raise ValueError('Bidirectional J5 trim requires fast release')
    if j5_staged_terminal and not j5_bidirectional_trim:
        raise ValueError('Staged J5 terminal trim requires bidirectional trim and fast release')
    if movej_goal_handover and not drive_position_ramp:
        raise ValueError('MoveJ goal handover requires the J5 drive ramp')
    expanded_j5 = j5_travel_rad > .02
    terminal_tolerance_rad = .003 if expanded_j5 else .002
    valid_travel = 0 < j5_travel_rad <= math.radians(10) or (
        j5_bidirectional_trim and -.0055 <= j5_travel_rad < 0
    )
    if not valid_travel or (j5_travel_rad != .02 and not j5_move):
        raise ValueError('J5 travel must be positive up to 10 degrees, or a reviewed reverse endpoint correction')
    if expanded_j5 and not (drive_ramp_s in (36.0, 48.0) and j5_terminal_trim):
        raise ValueError('Expanded J5 travel requires a 36 or 48 s ramp and the reviewed terminal trim')
    if drive_ramp_s == 48.0 and not expanded_j5:
        raise ValueError('The 48 s ramp is reserved for the expanded J5 trial')
    if recover_single_missed_period and not expanded_j5:
        raise ValueError('Single-period recovery is enabled for the expanded J5 trial only')
    if j5_pause_lead_relief and not (expanded_j5 and confirm_j5_angle_speed):
        raise ValueError('J5 pause lead relief requires the expanded trial with angle-speed confirmation')
    start_q = config['q_hold_rad']
    motion = J5PointMove(start_q, start_q[4]+j5_travel_rad, ramp_s=drive_ramp_s) if j5_move else None
    if expanded_j5 and not math.isclose(motion.goal[4], config.get('j5_expanded_goal_rad', math.inf),
                                       rel_tol=0., abs_tol=1e-12):
        raise ValueError('J5 goal differs from the reviewed expanded plan')
    assist = J5StartAssist(config['period_s']) if j5_start_assist else None
    breakaway = J5Breakaway(motion) if j5_breakaway else None
    step_feedforward = None
    if j3_step:
        step_feedforward = config['ff_nm'].copy()
        step_feedforward[2] -= .10
        if abs(step_feedforward[2]) > min(config['ff_limit_nm'][2], 16.):
            raise ValueError('J3 step would exceed feedforward bound')
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    guard = FeedbackGuard(config, motion=j5_move or j3_step,
                          j5_motor_speed_limit_rad_s=j5_motor_speed_limit_rad_s)
    active_attempted = False
    rows = []
    observation_rows = []
    start = None
    result = {'success': False, 'config_sha256': config_digest(config),
              'config': config, 'physical_stop_verified': False}

    gate_closed = False

    def close_gate():
        nonlocal gate_closed
        io.gate(False)
        gate_closed = True

    def finish_hold():
        if movej_goal_handover and result['success'] and io.stop_requested():
            result.update(success=False, error='Manual stop before MoveJ goal handover')
        if not (movej_goal_handover and result['success'] and gate_closed and not io.stop_requested()):
            io.hold()
            return
        try:
            target = io.hold_j5_goal(motion.goal, config,
                                     position_tolerance_rad=terminal_tolerance_rad)
        except Exception as exc:
            result['movej_goal_handover'] = {'acknowledged': False, 'error': f'{type(exc).__name__}: {exc}'}
            result.update(success=False, error='MoveJ goal handover failed')
            io.hold()
        else:
            result['movej_goal_handover'] = {'acknowledged': True, 'commanded_q_rad': target}

    sender = InterlockedSender(io.publish, close_gate, finish_hold)
    if passive_stop:
        result['end_policy'] = 'close_ros_gate_and_observe'
    if motion:
        result.update(end_policy='request_movej_goal_on_success' if movej_goal_handover else 'request_movej_hold',
                      j5_target_rad=motion.goal[4],
                      terminal_position_tolerance_rad=terminal_tolerance_rad,
                      j5_movement_started=False,
                      pd_location='host' if host_pd else 'drive')
    if movej_goal_handover:
        result['j5_mit_settled'] = False
    if drive_position:
        result['j5_reference_mode'] = 'drive_position_ramp' if drive_position_ramp else 'drive_position_step'
    if drive_position_ramp:
        result['j5_ramp_s'] = motion.ramp_s
        result['j5_travel_rad'] = motion.distance
        result['motor_speed_limits_rad_s'] = guard.motor_speed_limits
        result['angle_difference_speed_limits_rad_s'] = config['max_speed_rad_s']
    if confirm_j5_angle_speed:
        result['j5_angle_speed_events'] = []
    if j5_terminal_trim:
        result['j5_terminal_trim'] = {'limit_nm': j5_terminal_trim_limit_nm,
                                      'rate_nm_s': .12, 'peak_nm': 0.}
        if j5_terminal_fast_release:
            result['j5_terminal_trim']['release_rate_nm_s'] = 1.2
        if j5_bidirectional_trim:
            result['j5_terminal_trim'].update(bidirectional=True, min_nm=0., max_nm=0.,
                                               motor_only_hold_groups=0)
        if j5_staged_terminal:
            result['j5_terminal_trim'].update(approach_rad=.004, rest_before_retry_s=.060,
                                               retry_rate_nm_s=.06, releases=0)
        if expanded_j5 and j5_terminal_trim_limit_nm > .06:
            result['j5_terminal_trim'].update(near_goal_rad=.0055, far_limit_nm=.06)
    if recover_single_missed_period:
        result['missed_period_events'] = []
    if j5_pause_lead_relief:
        result['j5_pause_lead_relief'] = {
            'retreat_rate_rad_s': .20, 'rejoin_rate_rad_s': .0125, 'timeout_s': .10,
            'rejoin_lead_limit_rad': .006, 'lead_limited_groups': 0,
            'lead_hold_s': .06, 'lead_release_s': .20,
            'motor_pause_rad_s': .11,
        }
        result['j5_terminal_window_s'] = 2.
        if expanded_j5 and j5_staged_terminal:
            result['j5_terminal_extension'] = {'limit_s': .75, 'granted': False}
    if host_hold_other_axes:
        result['other_axes_pd_location'] = 'host'
    if assist:
        result['j5_start_assist'] = {'limit_nm': assist.limit_nm, 'rate_nm_s': assist.rate_nm_s,
                                     'latest_ramp_down_start_s': assist.end_s}
    if breakaway:
        result['j5_breakaway_limit_nm'] = breakaway.limit_nm
        result['j5_breakaway_detected'] = False
    if j3_step:
        result.update(end_policy='request_movej_hold', j3_step_start_s=.03,
                      j3_step_end_s=.07, j3_step_delta_nm=-.10)
    try:
        io.gate(False)
        io.wait_stationary(config)
        # 服务可用早于 ROS 图完整发现。先收到静止反馈，再校验控制端点。
        io.check_graph()
        snapshot = io.snapshot()
        guard.check(snapshot, clock.monotonic(), initial=True)
        io.check_position_limits(config)
        if motion:
            io.check_position_limits(dict(config, q_hold_rad=motion.goal))
        # 同一个快照确定参考；配置变更/起点漂移必须重新准备，绝不自动追上起点。
        if io.stop_requested():
            raise RuntimeError('Stop already requested')
        message_config = dict(config, kp=[0.]*6, kd=[0.]*6) if host_pd else config
        if host_hold_other_axes:
            message_config = dict(config, kp=[0., 0., 0., 0., config['kp'][4], 0.],
                                  kd=[0., 0., 0., 0., config['kd'][4], 0.])
        io.start_publisher(message_config)
        io.check_graph()
        active_attempted = True  # 开门控请求超时也按可能已执行处理。
        io.gate(True)
        io.spin(0.)
        if io.stop_requested():
            raise RuntimeError('Stop requested before first command')
        start = clock.monotonic()
        if drive_position:
            duration = motion.duration if drive_position_ramp else 2.0
            if j5_terminal_trim:
                duration += 1.0
            if j5_staged_terminal and not j5_pause_lead_relief:
                duration += 1.
            if j5_pause_lead_relief:
                # 暂停和回归参考不占用最后的到位窗口，整轮仍受固定时限约束。
                duration += 3.
        else:
            duration = (breakaway.deadline_s+2.5+breakaway.entry_wait_limit_s-.5 if breakaway else
                        motion.duration if motion else .12 if j3_step else config['duration_s'])
        count = round(duration/config['period_s'])+1 if motion else math.ceil(duration/config['period_s'])
        extension = result.get('j5_terminal_extension')
        relief = result.get('j5_pause_lead_relief')
        reserve = round(extension['limit_s']/config['period_s']) if extension else 0
        entry_settled_since = final_settled_since = None
        entry_verified = False
        entry_delay_s = 0.
        paused_s = 0.
        angle_event = None
        last_reference = None
        rejoin_started_at = None
        terminal_trim_nm = 0.
        terminal_releasing = False
        terminal_rest_since = None
        schedule_shift_s = 0.
        recovering = False
        terminal_goal_since = None
        terminal_progress_at = None
        terminal_trim_ramp_at = None
        for k in range(count+reserve):
            if k >= count and not extension['granted']:
                break
            period = config['period_s']
            deadline = start+k*period+schedule_shift_s
            remaining = deadline-clock.monotonic()
            while remaining > 0:
                io.spin(min(.001, remaining))
                if io.stop_requested():
                    raise RuntimeError('Manual stop requested')
                remaining = deadline-clock.monotonic()
            io.spin(0.)
            now = clock.monotonic()
            if io.stop_requested():
                raise RuntimeError('Manual stop requested')
            lateness = now-deadline
            if lateness >= period:
                if (not recover_single_missed_period or not rows or recovering
                        or lateness >= 2*period):
                    result['timing_failure'] = {
                        'command_index': k, 'elapsed_s': now-start, 'lateness_s': lateness,
                        'since_last_publish_s': (now-start-rows[-1]['elapsed_s'] if rows else None),
                        'recovering': recovering,
                    }
                    raise RuntimeError('Whole command period missed; no catch-up publishing')
                recovering = True
                result['missed_period_events'].append({'skipped_index': k, 'elapsed_s': now-start,
                                                       'lateness_s': lateness, 'resumed': False})
                # 废弃过期组。下一组沿用冻结前的轨迹时间，并从当前时刻重新排期。
                paused_s += period
                schedule_shift_s += lateness-period
                final_settled_since = None
                continue
            if k % 10 == 0:
                io.check_graph()
            snapshot = io.snapshot()
            elapsed_reference = k*config['period_s']
            sample_time = elapsed_reference-entry_delay_s-paused_s
            phase, reference = motion.reference(sample_time) if motion else (None, None)
            if drive_position:
                # 位置目标从第一组开始交给驱动器位置环。保留零速度目标作阻尼。
                phase, position = 'drive_target', motion.goal
                if drive_position_ramp:
                    profile_phase, (position, _) = motion.reference(.5+sample_time)
                    phase = 'drive_ramp' if profile_phase == 'move' else 'drive_target'
                if j5_pause_lead_relief and last_reference is not None:
                    rejoin_rate = relief['rejoin_rate_rad_s']
                    rejoin_cap = last_reference[0][4]+rejoin_rate*period
                    if position[4] > rejoin_cap:
                        if phase == 'drive_ramp' and rejoin_started_at is not None:
                            # 暂停恢复后短时限制领先量，随后渐放并退出，避免静摩擦造成长期停滞。
                            release_elapsed = now-rejoin_started_at-relief['lead_hold_s']
                            if release_elapsed < relief['lead_release_s']:
                                lead_limit = relief['rejoin_lead_limit_rad']+rejoin_rate*max(0., release_elapsed)
                                lead_cap = max(snapshot['q'][4]+lead_limit,
                                               last_reference[0][4]-relief['retreat_rate_rad_s']*period)
                                if lead_cap < rejoin_cap:
                                    rejoin_cap = lead_cap
                                    relief['lead_limited_groups'] += 1
                        position = position.copy()
                        position[4] = rejoin_cap
                        phase = 'drive_rejoin'
                reference = (position, [0.]*6)
            elif breakaway:
                phase, reference = breakaway.reference(sample_time)
            feedforward = None
            gravity_feedforward = config['ff_nm']
            if expanded_j5:
                progress = max(0., min(1., (snapshot['q'][4]-motion.start[4])/motion.distance))
                gravity_feedforward = [
                    a+progress*(b-a) for a, b in zip(config['ff_nm'], config['j5_goal_gravity_nm'])
                ]
                feedforward = gravity_feedforward
            assist_torque = 0.
            terminal_trim_ramping = False
            if j3_step:
                reference = (config['q_hold_rad'], [0.]*6)
                phase = 'baseline' if sample_time < .03 else 'step' if sample_time < .07 else 'restore'
                feedforward = step_feedforward if phase == 'step' else config['ff_nm']
            try:
                checked = guard.check(snapshot, now, elapsed=now-start, reference=reference,
                                      feedforward=feedforward,
                                      j5_path_start=motion.start[4] if drive_position else None,
                                      confirm_j5_angle_speed=confirm_j5_angle_speed)
                if confirm_j5_angle_speed:
                    stamp = snapshot['joint_receive_s']
                    motor_lead_warning = (relief is not None and phase in ('drive_ramp', 'drive_rejoin')
                                          and reference[0][4]-checked['q'][4] > relief['rejoin_lead_limit_rad']
                                          and checked['motor_velocity_rad_s'][4] >= relief['motor_pause_rad_s'])
                    if angle_event is None and (checked['j5_angle_speed_exceeded'] or motor_lead_warning):
                        angle_event = {'trigger_elapsed_s': now-start, 'trigger_stamp_s': stamp,
                                       'trigger_q_rad': checked['q'][4], 'outcome': 'pending'}
                        if motor_lead_warning:
                            angle_event['reason'] = 'motor_speed_with_reference_lead'
                        result['j5_angle_speed_events'].append(angle_event)
                    if angle_event is not None:
                        since_trigger = stamp-angle_event['trigger_stamp_s']
                        stable_angle = abs(checked['q'][4]-angle_event['trigger_q_rad']) <= .001
                        pause_timeout_s = .050
                        if j5_pause_lead_relief:
                            # 允许停在触发点附近的新位置，以最近窗口判断是否减速。
                            stable_angle = abs(checked['estimated_velocity_rad_s'][4]) <= .025
                            pause_timeout_s = .10
                        if (since_trigger >= .020 and not checked['j5_angle_speed_exceeded']
                                and stable_angle
                                and abs(checked['motor_velocity_rad_s'][4]) <= config['max_speed_rad_s'][4]):
                            angle_event.update(outcome='resumed', resume_elapsed_s=now-start)
                            angle_event = None
                            rejoin_started_at = now
                        elif now-start-angle_event['trigger_elapsed_s'] >= pause_timeout_s:
                            angle_event['outcome'] = 'unconfirmed'
                            raise RuntimeError(
                                f'J5 angle-speed discrepancy did not settle within {pause_timeout_s*1000:g} ms')
                        else:
                            if last_reference is not None:
                                reference = last_reference
                                if j5_pause_lead_relief:
                                    position = last_reference[0].copy()
                                    position[4] = min(position[4], max(checked['q'][4], position[4]-.20*period))
                                    reference = (position, last_reference[1])
                                checked = guard.check(
                                    snapshot, now, elapsed=now-start, reference=reference,
                                    feedforward=gravity_feedforward,
                                    j5_path_start=motion.start[4], confirm_j5_angle_speed=True)
                            phase = 'drive_pause'
                            final_settled_since = None
                            paused_s += config['period_s']
                if host_pd or host_hold_other_axes:
                    # 主机 PD 与重力前馈合成后，只在可选起步窗口内补偿 J5。
                    feedforward = checked['estimated_total_nm'].copy()
                    if host_hold_other_axes:
                        # J5 的 PD 在驱动器内计算，只下发重力项及可选终点纠偏。
                        feedforward[4] = gravity_feedforward[4]
                    if j5_terminal_trim:
                        # 终点停住且误差超容差时才加力，底层 PD 始终跟踪原目标。
                        trim = result['j5_terminal_trim']
                        step = trim['rate_nm_s']*config['period_s']
                        goal_error = motion.goal[4]-checked['q'][4]
                        trim_error = abs(goal_error) if j5_bidirectional_trim else goal_error
                        trim_sign = math.copysign(1., goal_error) if j5_bidirectional_trim else 1.
                        trim_limit = trim['limit_nm']
                        if 'near_goal_rad' in trim and abs(goal_error) > trim['near_goal_rad']:
                            trim_limit = trim['far_limit_nm']
                        motor_speed = abs(checked['motor_velocity_rad_s'][4])
                        angle_speed = abs(checked['estimated_velocity_rad_s'][4])
                        moving = motor_speed > .02 or angle_speed > .01
                        # 未伴随关节位移的电机脉冲只暂停加力，按实际电机反馈限值判定。
                        motor_only_hold = (j5_bidirectional_trim and phase == 'drive_target'
                                           and trim_error > terminal_tolerance_rad and angle_speed <= .01
                                           and .02 < motor_speed <= guard.motor_speed_limits[4])
                        stalled = phase == 'drive_target' and trim_error > terminal_tolerance_rad and not moving
                        reversed_error = j5_bidirectional_trim and terminal_trim_nm*goal_error < 0.
                        approach = trim.get('approach_rad', .003)
                        if (j5_terminal_fast_release and terminal_trim_nm != 0.
                                and (trim_error <= terminal_tolerance_rad
                                     or (trim_error <= approach and moving and not motor_only_hold)
                                     or reversed_error)):
                            if j5_staged_terminal and not terminal_releasing:
                                trim['releases'] += 1
                            terminal_releasing = True
                        if j5_staged_terminal and trim['releases']:
                            if moving or terminal_releasing or phase != 'drive_target':
                                terminal_rest_since = None
                            elif terminal_rest_since is None:
                                terminal_rest_since = snapshot['joint_receive_s']
                            ready_to_retry = (terminal_rest_since is not None
                                              and snapshot['joint_receive_s']-terminal_rest_since
                                              >= trim['rest_before_retry_s'])
                            stalled = stalled and ready_to_retry
                            step = trim['retry_rate_nm_s']*config['period_s']
                        magnitude = abs(terminal_trim_nm)
                        if terminal_releasing:
                            release_step = trim['release_rate_nm_s']*config['period_s']
                            terminal_trim_nm = math.copysign(max(0., magnitude-release_step), terminal_trim_nm)
                            if terminal_trim_nm == 0.:
                                terminal_releasing = False
                        elif stalled:
                            terminal_trim_nm = trim_sign*max(magnitude-step, min(trim_limit, magnitude+step))
                            terminal_trim_ramping = abs(terminal_trim_nm) > magnitude
                        elif motor_only_hold:
                            trim['motor_only_hold_groups'] += 1
                        else:
                            terminal_trim_nm = math.copysign(max(0., magnitude-step), terminal_trim_nm)
                        total = checked['estimated_total_nm'][4]+terminal_trim_nm
                        if abs(total) > config['estimated_total_limit_nm'][4]:
                            raise RuntimeError('J5 terminal trim exceeds estimated total torque bound')
                        feedforward[4] += terminal_trim_nm
                        checked['estimated_total_nm'][4] = total
                        trim['peak_nm'] = max(trim['peak_nm'], abs(terminal_trim_nm))
                        if j5_bidirectional_trim:
                            trim['min_nm'] = min(trim['min_nm'], terminal_trim_nm)
                            trim['max_nm'] = max(trim['max_nm'], terminal_trim_nm)
                    if assist:
                        assist_torque = assist.update(
                            phase, sample_time, checked['q'][4]-motion.start[4],
                            checked['motor_velocity_rad_s'][4])
                        feedforward[4] += assist_torque
                        if abs(feedforward[4]) > config['estimated_total_limit_nm'][4]:
                            raise RuntimeError('J5 assisted torque exceeds diagnostic bound')
                    if any(abs(torque) > min(limit, 16*scale) for torque, limit, scale in
                           zip(feedforward, config['ff_limit_nm'], (1, 1, 1, .813252, .813252, .813252))):
                        raise RuntimeError('Host PD plus gravity exceeds MIT feedforward bound')
                if expanded_j5 and reference[0][4]-checked['q'][4] > .02:
                    raise RuntimeError('J5 tracking lag exceeds the previously tested 0.02 rad reference lead')
                if j3_step and phase == 'step' and not guard.mit_seen:
                    raise RuntimeError('MIT mode not confirmed before J3 step')
                if motion:
                    stamp = snapshot['joint_receive_s']
                    position_tolerance_rad = terminal_tolerance_rad if phase in ('settle', 'drive_target') else .002
                    settled = (max(abs(a-b) for a, b in zip(checked['q'], reference[0])) <= position_tolerance_rad
                               and max(map(abs, checked['motor_velocity_rad_s'])) <= .01
                               and max(map(abs, checked['estimated_velocity_rad_s'])) <= .01)
                    if phase == 'entry':
                        entry_settled_since = (stamp if entry_settled_since is None else entry_settled_since) if settled else None
                    elif phase in ('move', 'breakaway') and not entry_verified:
                        if breakaway:
                            if not settled:
                                entry_settled_since = None
                            elif entry_settled_since is None:
                                entry_settled_since = stamp
                        ready = (guard.mit_seen and entry_settled_since is not None
                                 and stamp-entry_settled_since >= .2)
                        if ready:
                            entry_verified = True
                            if breakaway:
                                entry_delay_s = elapsed_reference-.5
                                sample_time = .5
                                result['j5_breakaway_begin_s'] = now-start
                        elif breakaway and elapsed_reference < breakaway.entry_wait_limit_s:
                            # 只延长原位保持，不提前加力，也不放宽连续静止门槛。
                            phase = 'entry_wait'
                        else:
                            raise RuntimeError('MIT entry did not settle before J5 motion')
                    elif phase in ('settle', 'drive_target'):
                        if drive_position:
                            settled = settled and guard.mit_seen
                        final_settled_since = (stamp if final_settled_since is None else final_settled_since) if settled else None
                if breakaway and entry_verified:
                    assist_torque = breakaway.update(sample_time, checked['q'][4])
                    feedforward[4] += assist_torque
                    if abs(feedforward[4]) > min(config['ff_limit_nm'][4],
                                                config['estimated_total_limit_nm'][4], 16*.813252):
                        raise RuntimeError('J5 breakaway command exceeds torque bound')
                    if breakaway.start_s is not None and not result['j5_breakaway_detected']:
                        result.update(j5_breakaway_detected=True,
                                      j5_breakaway_detection_s=now-start,
                                      j5_breakaway_last_added_torque_nm=breakaway.torque_at_start_nm,
                                      j5_breakaway_feedback_rad=checked['q'][4])
            except Exception:
                # 失败样本尚未发布，单独存放，保持trace与实际发布次数一致。
                record = {'next_group_index': k, 'elapsed_s': now-start}
                if guard.previous is not None:
                    stamp, q = guard.previous
                    record['previous_valid_feedback'] = {'joint_receive_s': stamp, 'q': q}
                try:
                    json.dumps(snapshot, allow_nan=False)
                except ValueError:
                    record['snapshot_error'] = 'Non-finite feedback could not be written to JSON'
                else:
                    record['snapshot'] = snapshot
                result['hold_failure_feedback'] = record
                raise
            before = clock.monotonic()
            if before-deadline >= config['period_s']:
                raise RuntimeError('Pre-publish checks exceeded deadline')
            if recovering and before-start-rows[-1]['elapsed_s'] >= 3*period:
                raise RuntimeError('J5 single-period recovery exceeded the 15 ms send-gap budget')
            epoch_before = clock.time() if hasattr(clock, 'time') else None
            if host_pd:
                payload = ([0.]*6, [0.]*6, feedforward)
            else:
                payload = (*reference, feedforward) if j3_step or host_hold_other_axes else reference
            if not sender.send(payload):
                raise RuntimeError('Sender stopped')
            if confirm_j5_angle_speed:
                last_reference = reference
            after = clock.monotonic()
            if j5_pause_lead_relief:
                if phase == 'drive_target':
                    if terminal_goal_since is None:
                        terminal_goal_since = before
                    result['j5_terminal_active_s'] = before-terminal_goal_since
                else:
                    terminal_goal_since = None
                    result['j5_terminal_active_s'] = 0.
            if recovering:
                result['missed_period_events'][-1].update(resumed=True, resumed_elapsed_s=before-start)
                # 不让恢复后下一组追赶原时钟。保持至少一个发送周期。
                schedule_shift_s += before-deadline
                recovering = False
            rows.append({'index': k, 'elapsed_s': before-start,
                         'publish_start_epoch_s': epoch_before,
                         'publish_return_epoch_s': clock.time() if hasattr(clock, 'time') else None,
                         'lateness_s': before-deadline, 'publish_duration_s': after-before,
                         'snapshot': snapshot, 'diagnostics': checked})
            if motion:
                rows[-1].update(phase=phase, target_q_rad=reference[0], target_speed_rad_s=reference[1])
                if host_pd or host_hold_other_axes:
                    rows[-1]['requested_ff_nm'] = feedforward
                if assist or breakaway:
                    rows[-1]['j5_start_assist_nm'] = assist_torque
                if j5_terminal_trim:
                    rows[-1]['j5_terminal_trim_nm'] = terminal_trim_nm
                if phase == 'move':
                    result['j5_movement_started'] = True
                if drive_position:
                    direction = math.copysign(1., motion.distance)
                    result['j5_movement_started'] |= direction*(checked['q'][4]-motion.start[4]) >= .002
            if j3_step:
                rows[-1].update(phase=phase, target_q_rad=reference[0],
                                requested_ff_nm=feedforward)
            if after-deadline >= config['period_s']:
                raise RuntimeError('Publish exceeded command deadline')
            if (drive_position and final_settled_since is not None
                    and stamp-final_settled_since >= .3):
                break
            if extension and extension['granted'] and before-start-extension['at_elapsed_s'] >= extension['limit_s']:
                break
            if extension and phase == 'drive_target':
                error = motion.goal[4]-checked['q'][4]
                angle_speed = checked['estimated_velocity_rad_s'][4]
                trim = result['j5_terminal_trim']
                trim_pending = (terminal_tolerance_rad < abs(error) <= trim.get('near_goal_rad', .004)
                                and .06 <= abs(terminal_trim_nm) < trim['limit_nm']
                                and error*terminal_trim_nm > 0. and not terminal_releasing)
                if not trim_pending:
                    terminal_trim_ramp_at = None
                elif terminal_trim_ramping:
                    terminal_trim_ramp_at = before
                if abs(error) <= .004 and (final_settled_since is not None
                                          or error*angle_speed > 0. and abs(angle_speed) > .01):
                    terminal_progress_at = before
            else:
                terminal_trim_ramp_at = None
            if (terminal_goal_since is not None
                    and before-terminal_goal_since >= result['j5_terminal_window_s']):
                if not extension:
                    break
                if not extension['granted']:
                    recent_progress = terminal_progress_at is not None and before-terminal_progress_at <= .15
                    # 容许短暂速度脉冲打断爬升，不延长已撤力或已达上限的补偿。
                    ramp_pending = (terminal_trim_ramp_at is not None
                                    and before-terminal_trim_ramp_at <= .05)
                    if not (recent_progress or ramp_pending):
                        break
                    extension.update(granted=True, at_elapsed_s=before-start,
                                     reason='recent_progress' if recent_progress else 'trim_still_ramping')
            if breakaway and breakaway.start_s is not None and sample_time >= breakaway.start_s+2.5-1e-9:
                break
        if not guard.mit_seen:
            raise RuntimeError('No MIT mode acknowledgement')
        if motion:
            stamp = rows[-1]['snapshot']['joint_receive_s']
            result['j5_final_error_rad'] = rows[-1]['diagnostics']['q'][4]-motion.goal[4]
            if final_settled_since is None or stamp-final_settled_since < .3:
                raise RuntimeError('J5 target did not settle before MoveJ takeover')
            if movej_goal_handover:
                result['j5_mit_settled'] = True
        if passive_stop:
            sender.request_stop()
            remaining = start+config['duration_s']-clock.monotonic()
            while remaining > 0:
                io.spin(min(.001, remaining))
                if io.stop_requested():
                    raise RuntimeError('Manual stop requested at end of hold')
                remaining = start+config['duration_s']-clock.monotonic()
            # 关门控只停止接收新的控制话题，正常观察期间不请求MoveJ或失能。
            result['last_publish_return_epoch_s'] = rows[-1]['publish_return_epoch_s']
            io.gate(False)
            observation_start = clock.monotonic()
            remaining = 2.0
            while remaining > 0:
                if io.stop_requested():
                    raise RuntimeError('Manual stop requested during observation')
                snapshot = io.snapshot()
                now = clock.monotonic()
                record = {'elapsed_s': now-observation_start, 'snapshot': snapshot}
                observation_rows.append(record)
                checked = guard.check(snapshot, now, observing=True)
                record['estimated_velocity_rad_s'] = checked['estimated_velocity_rad_s']
                io.spin(min(.005, remaining))
                remaining = observation_start+2.0-clock.monotonic()
            if io.stop_requested():
                raise RuntimeError('Manual stop requested during observation')
            result['observation_duration_s'] = clock.monotonic()-observation_start
        result['success'] = True
    except BaseException as exc:
        result['error'] = f'{type(exc).__name__}: {exc}'
    finally:
        sender.request_stop()
        if passive_stop and result['success']:
            result['stop'] = {'sender_latched': True, 'gate_closed': True,
                              'hold_requested': False, 'physical_stop_verified': False}
        elif active_attempted:
            result['stop'] = sender.finish_stop()
            try:
                observe_config = dict(config, q_hold_rad=motion.goal) if motion else config
                result['stop_observation'] = io.observe_stop(observe_config)
            except Exception as exc:
                result['stop_observation'] = {'stationary_samples_observed': False,
                                              'error': f'{type(exc).__name__}: {exc}'}
            if (not result['stop']['close_gate']['returned']
                    or not result['stop']['hold_request']['returned']
                    or not result['stop_observation'].get('stationary_samples_observed', False)):
                result['success'] = False
            if motion and result['success']:
                final_q = result['stop_observation'].get('final_q_rad')
                if (final_q is None
                        or max(abs(a-b) for a, b in zip(final_q, motion.goal)) > terminal_tolerance_rad):
                    result.update(success=False, error='MoveJ settled outside the MIT goal tolerance')
        else:
            try:
                io.gate(False)
                result['stop'] = {'gate_closed': True, 'MIT_not_attempted': True}
            except Exception as exc:
                result['stop'] = {'gate_closed': False, 'error': str(exc)}
        result['sent_points'] = len(rows)
        if j3_step:
            result['j3_step_published_groups'] = sum(row['phase'] == 'step' for row in rows)
        reports = [('trace.json', rows), ('summary.json', result)]
        if passive_stop:
            reports.insert(1, ('passive_observation.json', observation_rows))
        for name, value in reports:
            with (output/name).open('x') as file:
                json.dump(value, file, ensure_ascii=False, indent=2, allow_nan=False)
    return result
