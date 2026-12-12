#!/usr/bin/env python3
"""MIT首次静止接入工具：默认只显示帮助，不自动连接或控制机械臂。

prepare：读取真实反馈并关闭门控，生成未审核配置；不创建MIT发布者。
prepare-j5：从已定位的 MoveJ 反馈生成 J5 点到点候选配置。
check：纯离线校验，不连接ROS/CAN。
hold：仅在显式审核/确认/配置指纹一致时，发送5ms、最多1s的静止参考。
hold-passive：0.5s静止保持，关门控后只读观察2s。成功退出时不请求保持。
j5-move：一次正向0.02 rad单程，接入检查与MoveJ接管在同一轮完成。
j3-step：一次短时 J3 前馈阶跃，六轴位置目标保持不变。
stop：请求本工具锁存停止；失败时尝试关门控及官方当前位置保持服务。
没有自动使能、失能、reset、回零或第二个SDK实例。
"""
import argparse
import gc
import hashlib
from importlib import metadata
import json
import math
from pathlib import Path
import signal
import sys

from mit_hold_core import J5PointMove, config_digest, run_hold, validate_config, vector

REPO = Path(__file__).resolve().parents[2]


def write_json(path, value):
    """独占创建记录，不覆盖已有文件。"""
    with Path(path).open('x') as file:
        json.dump(value, file, ensure_ascii=False, indent=2, allow_nan=False)


def template(q):
    """返回必须人工补充边界/前馈的配置，不默认允许真机执行。"""
    return dict(schema_version=1, kind='mit_static_hold_v1', firmware_profile='v189',
                period_s=.005, duration_s=.5, feedback_timeout_s=.03,
                status_timeout_s=.05, header_timeout_s=.05,
                mode_confirm_timeout_s=.1, stop_timeout_s=1., start_tolerance_rad=.001,
                q_hold_rad=q, kp=[10.]*6, kd=[.8]*6, ff_nm=None,
                max_deviation_rad=None, max_speed_rad_s=None, ff_limit_nm=None,
                estimated_total_limit_nm=None, sdk_effort_abort_nm=None,
                limits_reviewed=False, site_protection_confirmed=False)


def prepare(folder):
    """读反馈/参数/图、关闭门控；模板不含可直接执行的假定安全力矩。"""
    from mit_ros_io import RosIO, URDF
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=False)
    io = RosIO()
    try:
        io.gate(False)
        state = io.read_snapshot()
        io.check_graph()
        parameters = io.parameters()
        config = template(state['q'])
        candidates = {}
        try:
            sys.path.insert(0, str(REPO/'analysis/src'))
            import numpy as np
            from piper_analysis.robot_model.gripper import load_piper_with_gripper
            from piper_analysis.dynamics.rnea import rnea
            model = load_piper_with_gripper(0.)
            candidates = {'closed_gripper_nominal_gravity_nm':
                          rnea(state['q'], np.zeros(6), np.zeros(6), model).tolist(),
                          'warning': 'Nominal model suggestion only; NOT auto-applied as t_ff'}
        except Exception as exc:
            candidates = {'unavailable': f'{type(exc).__name__}: {exc}'}
        try:
            dist = metadata.distribution('pyAgxArm')
            sdk = {'version': dist.version, 'path': str(dist.locate_file('pyAgxArm'))}
        except metadata.PackageNotFoundError:
            sdk = {'version': None}
        write_json(folder/'config.json', config)
        write_json(folder/'snapshot.json', {'state': state, 'parameters': parameters,
                    'sdk': sdk, 'python': sys.executable, 'candidates': candidates,
                    'urdf_sha256': hashlib.sha256(URDF.read_bytes()).hexdigest(),
                    'ready_for_hardware': False, 'gate_close_returned': True,
                    'note': 'Runtime service gate state is not reliably represented by declared ROS parameter'})
        print(f'准备记录：{folder}；未发送MIT。配置尚未审核，不能直接hold。')
    finally:
        io.close()


def prepare_j5(base_path, output):
    """读取已停稳的六轴反馈，重新计算空载闭合夹爪重力前馈并写出候选。"""
    from mit_ros_io import RosIO

    config = validate_config(json.loads(base_path.read_text()))
    # 只接纳候选定位点附近的反馈，生成的试验配置仍使用原启动容差。
    positioning = dict(config, start_tolerance_rad=.005)
    io = RosIO(require_single_mode=True)
    try:
        # 新建的 ROS 节点须先收到反馈，给 DDS 完成发现的时间。
        io.wait_stationary(positioning)
        io.check_graph()
        io.parameters()
        state = io.snapshot()
        q = state['q']
        if max(abs(a-b) for a, b in zip(q, config['q_hold_rad'])) > .005:
            raise ValueError('MoveJ positioning differs from the screened target by more than 0.005 rad')
        if max(map(abs, vector(state['motor_velocity_rad_s'], 'motor velocity'))) > .01:
            raise RuntimeError('Motor feedback does not confirm a stationary start')
        io.check_position_limits(dict(config, q_hold_rad=q))
        io.check_position_limits(dict(config, q_hold_rad=J5PointMove(q).goal))
    finally:
        io.close()

    sys.path.insert(0, str(REPO/'analysis/src'))
    from piper_analysis.dynamics.rnea import rnea
    from piper_analysis.robot_model.gripper import load_piper_with_gripper

    ff = rnea(q, [0.]*6, [0.]*6, load_piper_with_gripper(0.)).tolist()
    config.update(q_hold_rad=q, ff_nm=ff, limits_reviewed=False, site_protection_confirmed=False)
    validate_config(config)
    write_json(output, config)
    print(json.dumps({'candidate': str(output.resolve()), 'q_start_rad': q, 'ff_nm': ff}, indent=2))


def stop():
    """停止入口；本机服务返回只证明锁存请求，不证明机械臂已停止。"""
    from mit_ros_io import RosIO
    io = RosIO()
    try:
        trigger = io.node.create_client(io.types[3], '/mit_hold_probe/stop')
        if trigger.wait_for_service(timeout_sec=.2):
            try:
                response = io._call(trigger, io.types[3].Request())
                if not response.success:
                    raise RuntimeError(response.message)
                print(response.message)
                print('查看发送端summary.json的停止结果；必要时执行独立现场停机。')
                return 0
            except Exception as exc:
                print(f'锁存服务失败：{exc}；尝试关闭驱动门控和保持。', file=sys.stderr)
        else:
            print('未找到发送端停止服务；仅尝试关闭门控和保持。', file=sys.stderr)
        results = {}
        for name, action in [('gate_close', lambda: io.gate(False)), ('hold', io.hold)]:
            try:
                action()
                results[name] = 'request returned; physical stop unverified'
            except Exception as exc:
                results[name] = f'FAILED: {type(exc).__name__}: {exc}'
        print(json.dumps(results, ensure_ascii=False, indent=2))
        return 1 if any(value.startswith('FAILED') for value in results.values()) else 0
    finally:
        io.close()


def analyze_hold(folder, output):
    """只读一次hold的JSON记录，导出时序/偏差/诊断摘要；不导入ROS。

    不把SDK effort当实测力矩，不把软件停止返回当独立物理停机。
    原始CAN/bag和停止后的实际终态仍需单独核查。
    """
    folder = Path(folder)
    summary = json.loads((folder/'summary.json').read_text())
    rows = json.loads((folder/'trace.json').read_text())
    config = validate_config(summary['config'])
    if summary['config_sha256'] != config_digest(config):
        raise ValueError('Recorded config digest mismatch')
    if not isinstance(rows, list) or summary['sent_points'] != len(rows):
        raise ValueError('Trace count mismatch')
    elapsed, lateness, publish = [], [], []
    deviation, effort, torque = [0.]*6, [0.]*6, [0.]*6
    modes = []
    for index, row in enumerate(rows):
        if row['index'] != index:
            raise ValueError('Trace index mismatch')
        values = [row[k] for k in ('elapsed_s', 'lateness_s', 'publish_duration_s')]
        if any(not isinstance(x, (int, float)) or isinstance(x, bool)
               or not math.isfinite(x) or x < 0 for x in values):
            raise ValueError('Invalid timing values')
        if elapsed and values[0] <= elapsed[-1]:
            raise ValueError('Trace time did not advance')
        elapsed.append(values[0]); lateness.append(values[1]); publish.append(values[2])
        q = vector(row['snapshot']['q'], 'trace.q')
        e = vector(row['snapshot']['effort'], 'trace.effort')
        tau = vector(row['diagnostics']['estimated_total_nm'], 'trace.estimated_total')
        deviation = [max(old, abs(a-b)) for old, a, b in zip(deviation, q, config['q_hold_rad'])]
        effort = [max(old, abs(x)) for old, x in zip(effort, e)]
        torque = [max(old, abs(x)) for old, x in zip(torque, tau)]
        modes.append(row['snapshot']['status']['mode_feedback'])
    gaps = [b-a for a, b in zip(elapsed, elapsed[1:])]
    report = dict(offline_only=True, physical_stop_verified=False,
                  physical_torque_limits_verified=False, raw_CAN_and_bag_reviewed=False,
                  reported_success=summary['success'], error=summary.get('error'),
                  logged_publish_count=len(rows), config_sha256=summary['config_sha256'],
                  max_publish_start_gap_ms=1000*max(gaps) if gaps else None,
                  max_lateness_ms=1000*max(lateness) if rows else None,
                  max_publish_duration_ms=1000*max(publish) if rows else None,
                  max_reference_deviation_rad=deviation if rows else None,
                  SDK_effort_diagnostic_abs_peak_nm=effort if rows else None,
                  estimated_total_diagnostic_abs_peak_nm=torque if rows else None,
                  MIT_mode_observed=6 in modes,
                  stop_request_results=summary.get('stop'),
                  stop_feedback_observation=summary.get('stop_observation'),
                  limitation='Logged ROS/publish observations only; no certified stop, calibrated torque or post-stop terminal accuracy.')
    write_json(output, report)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command')
    p = commands.add_parser('prepare', help='关闭门控并读取，不发送MIT')
    p.add_argument('folder', type=Path)
    p = commands.add_parser('prepare-j5', help='已到位后读取反馈，生成 J5 候选，不发送指令')
    p.add_argument('base_config', type=Path)
    p.add_argument('--output', type=Path, required=True)
    p = commands.add_parser('check', help='纯离线配置检查')
    p.add_argument('config', type=Path)
    for name, help_text in (
        ('hold', '有限静止接入，结束时请求当前位置保持'),
        ('hold-passive', '0.5s静止保持，随后停发并只读观察2s'),
        ('j5-move', 'J5 正向 0.02 rad 单程，结束时交回 MoveJ'),
        ('j3-step', 'J3 前馈响应诊断，结束时交回 MoveJ'),
    ):
        p = commands.add_parser(name, help=help_text)
        p.add_argument('config', type=Path)
        p.add_argument('--output', type=Path, required=True)
        p.add_argument('--confirm-real-hardware', action='store_true')
        p.add_argument('--confirm-static-only', action='store_true')
        p.add_argument('--config-sha256', required=True)
        if name == 'hold-passive':
            p.add_argument('--require-single-mode-driver', action='store_true',
                           help='验证ROS驱动启用了单次MIT模式请求')
        if name == 'j5-move':
            p.add_argument('--confirm-reviewed-motion', dest='confirm_static_only', action='store_true',
                           help='确认本次已审核的 J5 单程及现场承托')
            p.add_argument('--host-pd', action='store_true', help='主机计算 PD，输出通过 MIT 力矩字段发送')
            p.add_argument('--host-hold-other-axes', action='store_true',
                           help='J5 平滑位置控制时，其余五轴由主机 PD 保持')
            p.add_argument('--drive-ramp-s', type=float, choices=(2.0, 4.0, 36.0, 48.0), default=2.0,
                           help='J5 驱动器位置参考的过渡时间，单位秒')
            p.add_argument('--j5-travel-rad', type=float, default=.02,
                           help='J5 相对构型起点的位移，单位 rad')
            p.add_argument('--recover-single-missed-period', action='store_true',
                           help='扩幅试验中跳过单个过期指令，重新排期并检查反馈')
            p.add_argument('--j5-motor-speed-limit-rad-s', type=float,
                           help='仅覆盖 J5 电机反馈的中止阈值，角度差分阈值保持配置原值')
            p.add_argument('--confirm-j5-angle-speed', action='store_true',
                           help='J5 单次角差超限暂停参考推进，复核新反馈后继续或退出')
            p.add_argument('--j5-pause-lead-relief', action='store_true',
                           help='扩幅试验暂停时逐步撤除 J5 正向位置领先量')
            p.add_argument('--j5-terminal-trim', action='store_true',
                           help='仅在 J5 终点欠位且停住时限幅缓慢增力')
            p.add_argument('--j5-terminal-trim-limit-nm', type=float, choices=(.06, .09), default=.06,
                           help='J5 终点纠偏力矩上限，0.09 仅在微调范围内生效')
            p.add_argument('--j5-terminal-fast-release', action='store_true',
                           help='J5 接近终点开始运动时，以有界速率提前收力')
            p.add_argument('--j5-bidirectional-trim', action='store_true',
                           help='J5 终点静止偏差可向两个方向纠正，允许小幅反向微调')
            p.add_argument('--j5-staged-terminal', action='store_true',
                           help='接近终点提前收力，实测静止后才允许较慢地补偿剩余误差')
            p.add_argument('--movej-goal-handover', action='store_true',
                           help='MIT 独立到位并停稳后，由低速 MoveJ 保持同一 J5 终点')
            start = p.add_mutually_exclusive_group()
            start.add_argument('--drive-position-step', action='store_true',
                               help='直接发送单一 J5 位置目标，由驱动器执行 PD')
            start.add_argument('--drive-position-ramp', action='store_true',
                               help='平滑更新 J5 位置目标，由驱动器执行 PD')
            start.add_argument('--j5-start-assist', action='store_true',
                               help='主机 PD 下启用有界 J5 起步补偿')
            start.add_argument('--j5-breakaway', action='store_true',
                               help='缓慢加力并检测 J5 起步后接续单程轨迹')
    commands.add_parser('stop', help='真实软件停止请求，不是独立硬件急停')
    p = commands.add_parser('analyze', help='只读hold记录，不连接ROS/CAN')
    p.add_argument('folder', type=Path)
    p.add_argument('--output', required=True, type=Path)
    args = parser.parse_args(argv)
    if args.command is None:
        parser.print_help()
        return 0
    if args.command == 'prepare':
        prepare(args.folder)
        return 0
    if args.command == 'prepare-j5':
        prepare_j5(args.base_config, args.output)
        return 0
    if args.command == 'stop':
        return stop()
    if args.command == 'analyze':
        print(json.dumps(analyze_hold(args.folder, args.output), ensure_ascii=False, indent=2))
        return 0
    live = args.command in ('hold', 'hold-passive', 'j5-move', 'j3-step')
    if live and not (args.confirm_real_hardware and args.confirm_static_only):
        raise ValueError('Live trial requires explicit real-hardware and trial-scope confirmations')
    config = json.loads(args.config.read_text())
    validate_config(config, require_review=live)
    digest = config_digest(config)
    if args.command == 'check':
        from mit_ros_io import RosIO, joint_limits
        checker = RosIO.__new__(RosIO)  # 只用纯位置校验方法，不初始化ROS。
        checker.limits = joint_limits()
        checker.check_position_limits(config)
        if 'j5_expanded_goal_rad' in config:
            q = config['q_hold_rad'].copy()
            q[4] = config['j5_expanded_goal_rad']
            checker.check_position_limits(dict(config, q_hold_rad=q))
        print(json.dumps({'configuration_valid': True, 'sha256': digest,
                          'live_authorized': False, 'hardware_validated': False}, indent=2))
        return 0
    if args.config_sha256 != digest:
        raise ValueError('Configuration changed since review: SHA256 mismatch')
    from mit_ros_io import RosIO
    j5_move = args.command == 'j5-move'
    j3_step = args.command == 'j3-step'
    io = RosIO(active=True, require_single_mode=(j5_move or j3_step or
                                                getattr(args, 'require_single_mode_driver', False)))
    old_handlers = {kind: signal.getsignal(kind) for kind in (signal.SIGINT, signal.SIGTERM)}
    for kind in old_handlers:
        signal.signal(kind, lambda signum, frame: io.request_stop())
    recover_missed = getattr(args, 'recover_single_missed_period', False)
    suspend_gc = recover_missed and gc.isenabled()
    try:
        if suspend_gc:
            # 将循环引用回收移到发送之前，避免 Python GC 暂停打断定时发布。
            gc.collect()
            gc.disable()
        result = run_hold(io, config, args.output, passive_stop=args.command == 'hold-passive',
                          j5_move=j5_move, j3_step=j3_step, host_pd=getattr(args, 'host_pd', False),
                          j5_start_assist=getattr(args, 'j5_start_assist', False),
                          j5_breakaway=getattr(args, 'j5_breakaway', False),
                          drive_position_step=getattr(args, 'drive_position_step', False),
                          drive_position_ramp=getattr(args, 'drive_position_ramp', False),
                          host_hold_other_axes=getattr(args, 'host_hold_other_axes', False),
                          drive_ramp_s=getattr(args, 'drive_ramp_s', 2.0),
                          j5_motor_speed_limit_rad_s=getattr(args, 'j5_motor_speed_limit_rad_s', None),
                          confirm_j5_angle_speed=getattr(args, 'confirm_j5_angle_speed', False),
                          j5_terminal_trim=getattr(args, 'j5_terminal_trim', False),
                          j5_travel_rad=getattr(args, 'j5_travel_rad', .02),
                          recover_single_missed_period=recover_missed,
                          j5_pause_lead_relief=getattr(args, 'j5_pause_lead_relief', False),
                          j5_terminal_trim_limit_nm=getattr(args, 'j5_terminal_trim_limit_nm', .06),
                          j5_terminal_fast_release=getattr(args, 'j5_terminal_fast_release', False),
                          j5_bidirectional_trim=getattr(args, 'j5_bidirectional_trim', False),
                          j5_staged_terminal=getattr(args, 'j5_staged_terminal', False),
                          movej_goal_handover=getattr(args, 'movej_goal_handover', False))
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0 if result['success'] else 1
    finally:
        if suspend_gc:
            gc.enable()
        for kind, handler in old_handlers.items():
            signal.signal(kind, handler)
        io.close()


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except Exception as exc:
        print(f'{type(exc).__name__}: {exc}', file=sys.stderr)
        raise SystemExit(2)
