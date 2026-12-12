"""六轴 1% 接入参考计算。模块不读取设备、不发送指令。"""

import math

from mit_hold_core import vector


def startup_waypoint(start, goal, duration_s):
    """返回五次主轨迹的 1% 接入时间、角度和速度。"""
    start = vector(start, 'start position')
    goal = vector(goal, 'goal position')
    if not math.isfinite(duration_s) or duration_s <= 0.:
        raise ValueError('Main trajectory duration must be positive')
    lo, hi = 0., 1.
    for _ in range(45):
        u = (lo+hi)/2.
        if u**3*(10.-15.*u+6.*u*u) < .01:
            lo = u
        else:
            hi = u
    u = (lo+hi)/2.
    rate = 30.*u*u*(1.-u)**2/duration_s
    delta = [end-first for first, end in zip(start, goal)]
    position = [first+.01*step for first, step in zip(start, delta)]
    velocity = [rate*step for step in delta]
    return u*duration_s, position, velocity


def startup_velocity_targets(position, measured, terminal_velocity, speed_limits, time_to_join_s):
    """用剩余位移和共同剩余时间更新各轴起动速度需求。

    速度只沿目标方向。到达接入点的轴等待接入，实际发送器仍需独立限制加速度。
    """
    position = vector(position, 'join position')
    measured = vector(measured, 'measured position')
    terminal_velocity = vector(terminal_velocity, 'join velocity')
    speed_limits = vector(speed_limits, 'startup reference speed limits', True)
    if not math.isfinite(time_to_join_s) or time_to_join_s <= 0.:
        raise ValueError('Time to join must be positive')
    result = []
    for goal, q, join_speed, cap in zip(position, measured, terminal_velocity, speed_limits):
        direction = 1. if join_speed > 0. else -1. if join_speed < 0. else 0.
        remaining = direction*(goal-q)
        # 剩余距离缩小时，所需速度也减小，避免领先轴继续向前追赶。
        speed = min(cap, max(0., 2.*remaining/time_to_join_s-abs(join_speed)))
        result.append(direction*speed)
    return result


class StartupJoin:
    """在线限制起动速度变化，并等待六轴同时满足接入条件。"""

    position_tolerance_rad = .001
    excursion_rad = .001
    velocity_tolerance_rad_s = .01
    dwell_s = .020

    def __init__(self, start, goal, main_duration_s, speed_limits, acceleration_limits):
        self.start = vector(start, 'start position')
        self.main_time_s, self.position, self.join_velocity = startup_waypoint(start, goal, main_duration_s)
        self.speed_limits = vector(speed_limits, 'startup reference speed limits', True)
        self.acceleration_limits = vector(acceleration_limits, 'startup reference acceleration limits', True)
        self.command_velocity = [0.]*6
        self.last_stamp = None
        self.ready_since = None

    def update(self, measured, velocity, started, stamp, period_s, time_to_join_s, *, motor_velocity=None):
        measured = vector(measured, 'measured position')
        velocity = vector(velocity, 'measured velocity')
        if len(started) != 6:
            raise ValueError('Expected six startup confirmation flags')
        if not math.isfinite(period_s) or period_s <= 0. or not math.isfinite(stamp):
            raise ValueError('Invalid startup time')
        if self.last_stamp is not None and stamp < self.last_stamp:
            raise RuntimeError('Startup feedback timestamp reversed')
        fresh = stamp != self.last_stamp
        self.last_stamp = stamp
        for j, (q0, q1, q) in enumerate(zip(self.start, self.position, measured), 1):
            if not min(q0, q1)-self.excursion_rad <= q <= max(q0, q1)+self.excursion_rad:
                raise RuntimeError(f'J{j} outside the 1% startup position envelope')
        near = all(abs(goal-q) <= self.position_tolerance_rad for goal, q in zip(self.position, measured))
        demand = (self.join_velocity if near and all(started) else
                  startup_velocity_targets(self.position, measured, self.join_velocity,
                                           self.speed_limits, time_to_join_s))
        if any(abs(v) > cap for v, cap in zip(demand, self.speed_limits)):
            raise RuntimeError('Main trajectory join speed exceeds startup reference cap')
        self.command_velocity = [
            old+max(-limit*period_s, min(limit*period_s, target-old))
            for old, target, limit in zip(self.command_velocity, demand, self.acceleration_limits)
        ]
        speed_channels = [velocity]
        if motor_velocity is not None:
            speed_channels.append(vector(motor_velocity, 'motor velocity'))
        matching = all(abs(v-v_ref) <= self.velocity_tolerance_rad_s and v*v_ref >= 0.
                       for channel in speed_channels for v, v_ref in zip(channel, self.join_velocity))
        command_ready = all(abs(v-v_ref) <= limit*period_s for v, v_ref, limit in
                            zip(self.command_velocity, self.join_velocity, self.acceleration_limits))
        if not (all(started) and near and matching and command_ready):
            self.ready_since = None
        elif fresh and self.ready_since is None:
            self.ready_since = stamp
        ready = self.ready_since is not None and stamp-self.ready_since >= self.dwell_s
        return self.command_velocity.copy(), ready


def checked_startup_torque(base, assist, total_limits):
    """合并一次起动补偿，并拒绝超出总力矩限值的请求。"""
    base = vector(base, 'PD plus feedforward torque')
    assist = vector(assist, 'startup assist torque')
    limits = vector(total_limits, 'total torque limits', True)
    total = [ff+extra for ff, extra in zip(base, assist)]
    for j, (value, cap) in enumerate(zip(total, limits), 1):
        if abs(value) > cap:
            raise RuntimeError(f'J{j} startup total torque exceeds {cap:g} N m')
    return total
