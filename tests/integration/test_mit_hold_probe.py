"""静止MIT工具的纯假驱动故障注入测试，不初始化ROS、不连接CAN。"""
import csv
from copy import deepcopy
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'tools/ros2'))
from mit_hold_core import FeedbackGuard, J5PointMove, J5StartAssist, config_digest, run_hold, validate_config
from mit_hold_probe import template, main, analyze_hold
from mit_ros_io import RosIO, joint_limits
from mit_six_axis_rehearsal import prepare_position, rehearse, wire_position
from mit_six_axis_trial import J5ZeroStartAssist, SixAxisStartAssist, load_reference, run_trial


def config():
    c = template([.3, .3, -.3, .3, .2, .5])
    c.update(duration_s=.03, ff_nm=[0., 3., -5., 0., -.9, 0.],
             max_deviation_rad=[.01]*6, max_speed_rad_s=[.5]*6,
             ff_limit_nm=[8.]*6, estimated_total_limit_nm=[10.]*6,
             sdk_effort_abort_nm=[10.]*6,
             limits_reviewed=True, site_protection_confirmed=True)
    return c


class SixAxisRehearsalTests(unittest.TestCase):
    def test_six_axis_assist_waits_for_directional_motion_and_limits_torque(self):
        start = [0.]*6
        direction = [1, 1, -1, 1, 1, 1]
        target = [.0042*d for d in direction]
        assist = SixAxisStartAssist(start, direction)
        self.assertEqual(assist.update(0., .005, start, start, start, 0.), (False, start))
        for i in range(181):
            paused, torque = assist.update(i*.005, .005, target, start, start, i*.005)
            self.assertTrue(paused)
            self.assertTrue(all(abs(x) <= cap for x, cap in zip(torque, assist.limits_nm)))
        self.assertLess(torque[2], 0.)
        self.assertGreater(torque[4], 0.)
        measured = [.0006*d for d in direction]
        self.assertTrue(assist.update(.905, .005, target, measured, start, .905)[0])
        paused, torque = assist.update(.91, .005, target, measured, start, .905)
        self.assertTrue(paused)
        paused, releasing = assist.update(.915, .005, target, measured, start, .915)
        self.assertFalse(paused)
        self.assertTrue(all(abs(x) < abs(y) for x, y in zip(releasing, torque)))

        stalled = SixAxisStartAssist(start, direction)
        stalled.update(0., .005, target, start, start, 0.)
        with self.assertRaisesRegex(RuntimeError, 'J1, J2, J3, J4, J5, J6'):
            stalled.update(1.6, .005, target, start, start, 1.6)

    def test_six_axis_j5_startup_pulse_waits_without_adding_torque(self):
        start = [0.]*6
        target = [0., 0., 0., 0., .0042, 0.]
        speeds = [0.]*6
        pulse = SixAxisStartAssist(start, target)
        _, torque = pulse.update(0., .005, target, start, speeds, 0.)
        speeds[4] = .067
        self.assertEqual(pulse.update(.005, .005, target, start, speeds, .005), (True, torque))
        speeds[4] = 0.
        measured = [0., 0., 0., 0., .00218, 0.]
        self.assertTrue(pulse.update(.05, .005, target, measured, speeds, .05,
                                     angle_speed=[0., 0., 0., 0., .108, 0.])[0])
        self.assertTrue(pulse.update(.055, .005, target, measured, speeds, .055)[0])
        self.assertTrue(pulse.update(.06, .005, target, measured, speeds, .055)[0])
        self.assertFalse(pulse.update(.08, .005, target, measured, speeds, .08)[0])
        self.assertEqual(pulse.speed_events[0]['status'], 'settled')

        for angle, end, error in ((.108, .111, 'did not settle'), (.301, .015, 'hard stop')):
            with self.subTest(angle=angle):
                sustained = SixAxisStartAssist(start, target)
                sustained.update(0., .005, target, start, speeds, 0.)
                sustained.update(.005, .005, target, measured, speeds, .005,
                                 angle_speed=[0., 0., 0., 0., .108, 0.])
                with self.assertRaisesRegex(RuntimeError, error):
                    sustained.update(end, .005, target, measured, speeds, end,
                                     angle_speed=[0., 0., 0., 0., angle, 0.])

    def test_six_axis_j4_pulse_holds_its_assist_until_fresh_quiet_feedback(self):
        start = [0.]*6
        target = [0., 0., 0., .0042, .003, 0.]
        assist = SixAxisStartAssist(start, target)
        _, baseline = assist.update(0., .005, target, start, start, 0.)
        pulses = [0., 0., 0., .147, 0., 0.]
        paused, held = assist.update(.005, .005, target, start, pulses, .005)
        self.assertTrue(paused)
        self.assertEqual(held[3], baseline[3])
        self.assertGreater(held[4], baseline[4])
        _, held = assist.update(.010, .005, target, start, start, .010)
        self.assertEqual(held[3], baseline[3])
        _, held = assist.update(.035, .005, target, start, start, .010)
        self.assertEqual(held[3], baseline[3])
        _, resumed = assist.update(.04, .005, target, start, start, .04)
        self.assertGreater(resumed[3], baseline[3])
        self.assertEqual(assist.speed_events[0]['status'], 'settled')

    def test_six_axis_releases_moving_joint_before_advancing_common_reference(self):
        start = [0.]*6
        target = [0., 0., 0., 0., .0042, .003]
        assist = SixAxisStartAssist(start, target)
        for i in range(101):
            _, before = assist.update(i*.005, .005, target, start, start, i*.005)
        measured = [0., 0., 0., 0., .0021, 0.]
        speeds = [0., 0., 0., 0., .055, 0.]
        paused, after = assist.update(.505, .005, target, measured, speeds, .505)
        self.assertTrue(paused)
        self.assertFalse(assist.moved[4])
        self.assertTrue(assist.releasing[4])
        self.assertAlmostEqual(after[4], before[4]-.60*.005)
        self.assertAlmostEqual(after[5], before[5]+.15*.005)
        paused, later = assist.update(.510, .005, target, measured, speeds, .510)
        self.assertTrue(paused)
        self.assertTrue(assist.moved[4])
        self.assertFalse(assist.moved[5])
        self.assertLess(later[4], after[4])
        measured[4] = .0034
        _, near = assist.update(.515, .005, target, measured, speeds, .515)
        self.assertLess(near[4], later[4]-.60*.005)
        self.assertGreater(near[4], 0.)
        measured[4] = .0043
        paused, crossed = assist.update(.520, .005, target, measured, speeds, .520)
        self.assertTrue(paused)
        self.assertEqual(crossed[4], 0.)
        self.assertGreater(crossed[5], near[5])

    def test_j2_zero_hold_effort_allowance_ends_after_entry_window_or_motion(self):
        class Driver(SixAxisFakeIO):
            def snapshot(self):
                sample = super().snapshot()
                sample['effort'][1] = 3.61 if self.fault == 'movej_exceeded' else 3.46
                if self.fault == 'moving' and self.sent:
                    sample['motor_velocity_rad_s'][4] = .02
                return sample

        c = config()
        c['sdk_effort_abort_nm'][1] = 3.35
        zero = [0.]*6
        goal = [0., 0., 0., 0., .02, 0.]
        refs = [(q, prepare_position(q, joint_limits()), zero, zero) for q in (zero, goal)]
        for fault, count, limit in ((None, 6, '3.35'), ('moving', 1, '3.35'),
                                    ('movej_exceeded', 0, '3.6')):
            with self.subTest(fault=fault):
                io = Driver(c, fault)
                result = run_trial(io, c, refs, io.clock, j5_zero_start_assist=True)
                self.assertFalse(result['success'])
                self.assertEqual(len(io.sent), count)
                self.assertIn('J2=', result['error'])
                self.assertIn(f'limit {limit}', result['error'])

    def test_zero_start_assist_ramps_releases_and_aborts(self):
        assist = J5ZeroStartAssist()
        self.assertFalse(assist.update(0., .005, .0024, 0.))
        for i in range(100):
            self.assertTrue(assist.update(i*.005, .005, .0025, 0.))
        previous = assist.torque_nm
        self.assertFalse(assist.update(.5, .005, .0025, .0005))
        self.assertAlmostEqual(previous-assist.torque_nm, .15*.005)
        for i in range(101, 220):
            assist.update(i*.005, .005, .0025, .001)
        self.assertTrue(assist.complete)
        self.assertEqual(assist.torque_nm, 0.)

        stalled = J5ZeroStartAssist()
        for i in range(round(stalled.time_limit_s/.005)):
            stalled.update(i*.005, .005, .0025, 0.)
        self.assertEqual(stalled.torque_nm, .09)
        with self.assertRaisesRegex(RuntimeError, 'did not start'):
            stalled.update(stalled.time_limit_s, .005, .0025, 0.)
        with self.assertRaisesRegex(RuntimeError, 'opposite direction'):
            J5ZeroStartAssist().update(0., .005, .0025, -.001)

    def test_zero_start_motor_pulse_holds_then_halves_ramp_rate(self):
        assist = J5ZeroStartAssist()
        assist.update(0., .005, .0025, 0.)
        initial = assist.torque_nm
        assist.update(.005, .005, .0025, 0., .116)
        for i in range(2, 11):
            self.assertTrue(assist.update(i*.005, .005, .0025, 0.))
            self.assertEqual(assist.torque_nm, initial)
        assist.update(.061, .005, .0025, 0.)
        self.assertAlmostEqual(assist.torque_nm-initial, .0003)

    def test_only_legal_positive_j2_code_is_used_at_nominal_zero(self):
        limits = joint_limits()
        q = [0.]*6
        command = prepare_position(q, limits)
        self.assertEqual(q[1], 0.)
        self.assertLess(wire_position(q[1]), 0.)
        self.assertAlmostEqual(wire_position(command[1]), .0001907377737087046)
        with self.assertRaisesRegex(ValueError, 'J2 reference outside URDF'):
            prepare_position([0., -.001, 0., 0., 0., 0.], limits)
        with self.assertRaisesRegex(ValueError, 'J3 reference outside URDF'):
            prepare_position([0., 0., .3, 0., 0., 0.], limits)

    def test_six_axis_offline_replay_reaches_the_reviewed_target(self):
        goal = [.3, .3, -.3, .3, .5, .3]
        with tempfile.TemporaryDirectory() as tmp:
            trajectory = Path(tmp)/'reference.csv'
            with trajectory.open('w', newline='') as stream:
                writer = csv.writer(stream)
                channels = [f'{kind}_j{j}_{unit}' for kind, unit in
                            (('q', 'rad'), ('dq', 'rad_s'), ('tau_rnea', 'nm')) for j in range(1, 7)]
                writer.writerow(['t_s', *channels])
                for k in range(2401):
                    u = k/2400
                    fraction = u**3*(10-15*u+6*u*u)
                    rate = 30*u*u*(1-u)**2/12.
                    writer.writerow([k*.005, *(x*fraction for x in goal),
                                     *(x*rate for x in goal), *([0.]*6)])
            result = rehearse(trajectory, config())
            references = load_reference(trajectory, .005, joint_limits())
            biased = load_reference(trajectory, .005, joint_limits(), j2_entry_bias_nm=.30)
        self.assertAlmostEqual(biased[0][3][1] - references[0][3][1], .30)
        self.assertEqual(biased[-1][3], references[-1][3])
        self.assertTrue(all(new[3][1] >= old[3][1] for old, new in zip(references, biased)))
        self.assertEqual(result['commands_sent_to_hardware'], 0)
        self.assertEqual(result['last_command']['position_rad'], goal)
        self.assertEqual(result['last_command']['kp'], [0., 0., 0., 0., 10., 0.])
        self.assertGreaterEqual(result['ideal_terminal_dwell_s'], .3)
        for fault in (None, 'stale', 'j3_speed'):
            with self.subTest(fault=fault):
                io = SixAxisFakeIO(config(), fault)
                trial = run_trial(io, config(), references, io.clock)
                self.assertEqual(trial['success'], fault is None, trial.get('error'))
                self.assertEqual(io.sent[0][0][1], .0002)
                self.assertTrue(trial['stop']['sender_latched'])
                if fault is None:
                    self.assertEqual(trial['movej_goal_handover']['commanded_q_rad'], goal)
                    self.assertGreaterEqual(trial['settled_s'], .3)
                else:
                    self.assertEqual(len(io.sent), 2)
                    self.assertNotIn('movej_goal_handover', trial)
                    self.assertIn('joint_age_s' if fault == 'stale' else 'J3=', trial['error'])

    def test_j4_friction_feedforward_and_kinetic_switch(self):
        c = config()
        c['kp'][3] = 10.
        c['kd'][3] = .2
        c['max_deviation_rad'][3] = .02
        c['max_speed_rad_s'][3] = .8
        with tempfile.TemporaryDirectory() as tmp:
            trajectory = Path(tmp)/'j4_ref.csv'
            with trajectory.open('w', newline='') as stream:
                writer = csv.writer(stream)
                channels = [f'{kind}_j{j}_{unit}' for kind, unit in
                            (('q', 'rad'), ('dq', 'rad_s'), ('tau_rnea', 'nm')) for j in range(1, 7)]
                writer.writerow(['t_s', *channels])
                for k in range(801):
                    u = k/800
                    q4 = -.10*(u**3*(10-15*u+6*u*u))
                    dq4 = -.10*(30*u*u*(1-u)**2/4.)
                    writer.writerow([k*.005, 0., 0., 0., q4, 0., 0.,
                                     0., 0., 0., dq4, 0., 0., *([0.]*6)])
            references = load_reference(trajectory, .005, joint_limits(), trial='j4-ruckig')
        io = SixAxisFakeIO(c)
        trace = []
        trial = run_trial(io, c, references, io.clock, trace=trace, j4_ruckig=True, near_zero_entry=True,
                          j4_coulomb_nm=.10, j4_kinetic_nm=.07, j4_angle_velocity_d=True)
        self.assertTrue(trial['success'], trial.get('error'))
        self.assertEqual(trial['j4_friction']['coulomb_nm'], .10)
        self.assertEqual(trial['j4_friction']['kinetic_nm'], .07)
        self.assertTrue(trial['j4_friction']['angle_velocity_d'])
        self.assertLess(trial['j4_friction']['peak_abs_nm'], .101)
        # 起动脱离后切到动摩擦幅值，不再超过 0.07 N·m。
        settled_motion = [row['j4_friction_nm'] for row in trace
                          if abs(row['snapshot']['q'][3]-references[0][0][3]) >= .001]
        self.assertTrue(settled_motion)
        self.assertLessEqual(max(abs(x) for x in settled_motion), .0701)
        self.assertAlmostEqual(trace[-1]['j4_friction_nm'], 0., places=6)

    def test_j4_terminal_nudge_clears_inside_tolerance(self):
        c = config()
        c['kp'][3] = 10.
        c['kd'][3] = .2
        c['max_deviation_rad'][3] = .02
        c['max_speed_rad_s'][3] = .8
        with tempfile.TemporaryDirectory() as tmp:
            trajectory = Path(tmp)/'j4_ref.csv'
            with trajectory.open('w', newline='') as stream:
                writer = csv.writer(stream)
                channels = [f'{kind}_j{j}_{unit}' for kind, unit in
                            (('q', 'rad'), ('dq', 'rad_s'), ('tau_rnea', 'nm')) for j in range(1, 7)]
                writer.writerow(['t_s', *channels])
                for k in range(401):
                    u = k/400
                    q4 = .05*(u**3*(10-15*u+6*u*u))
                    dq4 = .05*(30*u*u*(1-u)**2/2.)
                    writer.writerow([k*.005, 0., 0., 0., q4, 0., 0.,
                                     0., 0., 0., dq4, 0., 0., *([0.]*6)])
            references = load_reference(trajectory, .005, joint_limits(), trial='j4-ruckig')

        class StuckTerminalIO(SixAxisFakeIO):
            def __init__(self, cfg):
                super().__init__(cfg)
                self.stuck_until_nudge = True

            def snapshot(self):
                s = super().snapshot()
                if self.sent and s['q'][3] >= .045 and self.stuck_until_nudge:
                    if abs(self.sent[-1][2][3]) < .09:
                        s['q'][3] = .045
                    else:
                        self.stuck_until_nudge = False
                return s

        io = StuckTerminalIO(c)
        trace = []
        trial = run_trial(io, c, references, io.clock, trace=trace, j4_ruckig=True, near_zero_entry=True,
                          j4_coulomb_nm=.10, j4_kinetic_nm=.05, j4_angle_velocity_d=True)
        self.assertTrue(trial['success'], trial.get('error'))
        self.assertAlmostEqual(trace[-1]['j4_friction_nm'], 0., places=6)

    def test_six_axis_per_joint_friction_feedforward(self):
        c = config()
        c['kp'][3] = 10.
        c['kd'][3] = .2
        goal = [.3, .3, -.3, .3, .5, .3]
        with tempfile.TemporaryDirectory() as tmp:
            trajectory = Path(tmp)/'six_ref.csv'
            with trajectory.open('w', newline='') as stream:
                writer = csv.writer(stream)
                channels = [f'{kind}_j{j}_{unit}' for kind, unit in
                            (('q', 'rad'), ('dq', 'rad_s'), ('tau_rnea', 'nm')) for j in range(1, 7)]
                writer.writerow(['t_s', *channels])
                for k in range(2401):
                    u = k/2400
                    f = u**3*(10-15*u+6*u*u)
                    df = 30*u*u*(1-u)**2/12.
                    writer.writerow([k*.005, *(x*f for x in goal), *(x*df for x in goal), *([0.]*6)])
            references = load_reference(trajectory, .005, joint_limits())
        io = SixAxisFakeIO(c)
        trace = []
        trial = run_trial(io, c, references, io.clock, trace=trace,
                          coulomb_nm=[.20, 0., 0., .10, 0., 0.],
                          kinetic_nm=[.12, 0., 0., .05, 0., 0.],
                          angle_velocity_d_axes=(3,))
        self.assertTrue(trial['success'], trial.get('error'))
        self.assertEqual(trial['coulomb_friction']['angle_velocity_d_joints'], [4])
        self.assertGreater(trial['coulomb_friction']['peak_abs_nm'][0], .11)
        self.assertGreater(trial['coulomb_friction']['peak_abs_nm'][3], .04)
        self.assertEqual(trial['coulomb_friction']['peak_abs_nm'][1], 0.)
        self.assertAlmostEqual(trace[-1]['coulomb_friction_nm'][0], 0., places=6)

    def test_ruckig_clean_mode_and_mutual_exclusion(self):
        c = config()
        c['kp'][3] = 10.
        c['kd'][3] = .2
        ref_path = (Path(__file__).resolve().parents[2] /
                    'experiments/project2/mit/six_axis_ruckig_clean01/ref_full/reference.csv')
        references = load_reference(ref_path, .005, joint_limits(), trial='ruckig-clean')
        c['q_hold_rad'] = references[0][0].copy()

        class CleanIO(SixAxisFakeIO):
            def snapshot(self):
                s = super().snapshot()
                if not self.sent:
                    s['q'] = c['q_hold_rad'][:]
                return s

        io = CleanIO(c)
        with self.assertRaises(ValueError):
            run_trial(io, c, references, io.clock, ruckig_clean=True, six_axis_start_assist=True)

        trace = []
        trial = run_trial(io, c, references, io.clock, trace=trace,
                          near_zero_entry=True, ruckig_clean=True,
                          coulomb_nm=[.255, .51, .65, .061, .09, .064],
                          viscous_nm_s_rad=[.495, 0., .712, .137, 0., .128],
                          coulomb_eps_rad_s=.005, angle_velocity_d_axes=(3,))
        self.assertTrue(trial['success'], trial.get('error'))
        self.assertEqual(trial['coulomb_friction']['viscous_nm_s_rad'], [.495, 0., .712, .137, 0., .128])
        self.assertAlmostEqual(trace[-1]['coulomb_friction_nm'][0], 0., places=6)


class Clock:
    def __init__(self):
        self.now = 100.

    def monotonic(self):
        return self.now


class FakeIO:
    def __init__(self, c, fault=None):
        self.c = c
        self.clock = Clock()
        self.sent = []
        self.events = []
        self.fault = fault
        self.triggered = False
        self.closed_count = 0

    def gate(self, value):
        self.events.append(('gate', value))
        if not value:
            self.closed_count += 1
        if self.fault == 'gate_open_timeout' and value:
            raise TimeoutError('Gate result unknown')
        if self.fault == 'gate_close_failure' and self.closed_count >= 2:
            raise TimeoutError('Gate close timed out')

    def check_graph(self):
        if self.fault == 'competitor' and self.sent:
            raise RuntimeError('Other control publisher')

    def wait_stationary(self, c):
        if self.fault == 'not_stationary':
            raise RuntimeError('Not stationary')

    def check_position_limits(self, c):
        pass

    def snapshot(self):
        s = dict(q=self.c['q_hold_rad'][:], effort=[0.]*6,
                 joint_receive_s=self.clock.now, joint_age_s=0., status_age_s=0.,
                 header_age_s=0., status=dict(ctrl_mode=1, arm_status=0, err_status=0,
                 teach_status=0, motion_status=0, mode_feedback=6 if self.sent else 1,
                 joint_angle_limit=[False]*6, communication_status_joint=[False]*6))
        if self.sent:
            if self.fault == 'stale':
                s['joint_age_s'] = .1
            if self.fault == 'stale_status':
                s['status_age_s'] = .1
            if self.fault == 'fault_status':
                s['status']['err_status'] = 1
            if self.fault == 'large_deviation':
                s['q'][4] += .02
            if self.fault == 'speed':
                s['q'][4] += .004
            if self.fault == 'effort':
                s['effort'][4] = 12.
            if self.fault == 'nonfinite':
                s['q'][4] = float('nan')
            if self.fault == 'no_mode':
                s['status']['mode_feedback'] = 1
            if self.fault == 'mode_override' and len(self.sent) >= 2:
                s['status']['mode_feedback'] = 1
        return s

    def start_publisher(self, c):
        self.events.append(('publisher', 'mock'))

    def stop_requested(self):
        return self.fault == 'manual' and bool(self.sent)

    def spin(self, seconds):
        self.clock.now += max(0., seconds)
        if self.fault == 'late' and self.sent and not self.triggered:
            self.clock.now += .01
            self.triggered = True

    def publish(self, unused):
        if self.fault == 'publish_failure':
            raise RuntimeError('Mock transport error')
        self.sent.append(self.clock.now)
        if self.fault == 'slow_publish':
            self.clock.now += .006

    def hold(self):
        self.events.append(('hold', 'mock'))
        if self.fault == 'hold_failure':
            raise TimeoutError('Holding request timed out')

    def observe_stop(self, c):
        if self.fault == 'observe_failure':
            raise RuntimeError('Lost feedback while stopping')
        return {'stationary_samples_observed': self.fault != 'hold_failure'}


class SixAxisFakeIO(FakeIO):
    def snapshot(self):
        sample = super().snapshot()
        sample['q'] = self.sent[-1][0].copy() if self.sent else [0.]*6
        sample['motor_velocity_rad_s'] = [0.]*6
        if self.fault == 'stale':
            sample['joint_age_s'] = .1 if len(self.sent) >= 2 else 0.
        if self.fault == 'j3_speed' and len(self.sent) >= 2:
            sample['motor_velocity_rad_s'][2] = .6
        return sample

    def publish(self, reference):
        self.sent.append(reference)

    def hold_six_axis_goal(self, goal, config, *, position_tolerance_rad):
        return list(goal)

    def observe_stop(self, config):
        return dict(stationary_samples_observed=True, final_q_rad=self.snapshot()['q'])


class HoldTests(unittest.TestCase):
    def test_waits_for_feedback_discovery_before_checking_driver_graph(self):
        class DiscoveryDriver(FakeIO):
            def wait_stationary(self, c):
                self.discovered = True

            def check_graph(self):
                if not getattr(self, 'discovered', False):
                    raise RuntimeError('Driver discovery is still in progress')

        c = config()
        io = DiscoveryDriver(c)
        with tempfile.TemporaryDirectory() as tmp:
            result = run_hold(io, c, Path(tmp)/'run', io.clock)
        self.assertTrue(result['success'], result.get('error'))

    def test_repeated_ros_angle_header_does_not_freshen_position(self):
        io = RosIO.__new__(RosIO)
        io._joint = io._invalid = None
        msg = SimpleNamespace(name=[f'joint{i}' for i in range(1, 7)],
                              position=[0.]*6, velocity=[0.]*6, effort=[0.]*6,
                              header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)))
        io._on_joint(msg)
        first_receive = io._joint['receive_s']
        msg.velocity[4] = -.159
        io._on_joint(msg)
        self.assertEqual(io._joint['receive_s'], first_receive)
        self.assertEqual(io._joint['motor_velocity_rad_s'][4], -.159)
        self.assertIsNone(io._invalid)
        msg.position[4] = .001
        io._on_joint(msg)
        self.assertEqual(io._joint['receive_s'], first_receive)
        self.assertEqual(io._joint['q'][4], .001)
        self.assertIsNone(io._invalid)

    def test_numeric_candidate_full_mock_run_and_abort(self):
        path = Path(__file__).resolve().parents[2] / 'config/project2_hybrid_mit.json'
        c = json.loads(path.read_text())
        # 仅在内存假驱动测试中模拟两项声明，不修改磁盘配置或确认真实现场。
        c.update(limits_reviewed=True, site_protection_confirmed=True,
                 max_speed_rad_s=[.3]*6, max_deviation_rad=[.015]*6,
                 sdk_effort_abort_nm=[1., 4., 6., .5, 1.5, .5])
        for fault in (None, 'large_deviation', 'speed', 'effort', 'no_mode'):
            with self.subTest(fault=fault):
                io, result = self.run_case(fault, deepcopy(c))
                self.assertEqual(result['success'], fault is None)
                if fault is None:
                    self.assertEqual(len(io.sent), 100)
                else:
                    self.assertLess(len(io.sent), 100)
                self.assertEqual(io.events[-2:], [('gate', False), ('hold', 'mock')])

    def test_offline_analysis_and_no_overwrite(self):
        c = config()
        io = FakeIO(c)
        with tempfile.TemporaryDirectory() as root:
            folder = Path(root)/'run'
            run_hold(io, c, folder, io.clock)
            output = Path(root)/'audit.json'
            report = analyze_hold(folder, output)
            self.assertTrue(report['reported_success'])
            self.assertTrue(report['MIT_mode_observed'])
            self.assertFalse(report['physical_stop_verified'])
            self.assertFalse(report['physical_torque_limits_verified'])
            self.assertEqual(report['max_reference_deviation_rad'], [0.]*6)
            self.assertEqual(report['logged_publish_count'], 6)
            with self.assertRaises(FileExistsError):
                analyze_hold(folder, output)
            trace = json.loads((folder/'trace.json').read_text())
            trace.pop()
            (folder/'trace.json').write_text(json.dumps(trace))
            with self.assertRaises(ValueError):
                analyze_hold(folder, Path(root)/'bad.json')

    def run_case(self, fault=None, c=None):
        c = c or config()
        io = FakeIO(c, fault)
        with tempfile.TemporaryDirectory() as root:
            out = Path(root)/'run'
            result = run_hold(io, c, out, io.clock)
            self.assertTrue((out/'summary.json').is_file())
            self.assertEqual(json.loads((out/'summary.json').read_text()), result)
            trace = json.loads((out/'trace.json').read_text())
            self.assertEqual(result['sent_points'], len(trace))
            self.assertEqual(result['config_sha256'], config_digest(c))
            self.assertFalse(result['physical_stop_verified'])
        return io, result

    def test_normal_and_order(self):
        io, r = self.run_case()
        self.assertTrue(r['success'])
        self.assertEqual(len(io.sent), 6)
        self.assertEqual(io.events[-2:], [('gate', False), ('hold', 'mock')])

    def test_j5_move_executes_once_and_preserves_motor_speed_abort(self):
        class PointDriver(FakeIO):
            def __init__(self, c, fault, host):
                super().__init__(c)
                self.q = c['q_hold_rad'][:]
                self.velocity = [0.]*6
                self.motor_fault = fault
                self.host = host
                self.motion = J5PointMove(self.q)

            def start_publisher(self, config):
                if self.host:
                    assert config['kp'] == [0.]*6 and config['kd'] == [0.]*6
                super().start_publisher(config)

            def snapshot(self):
                snapshot = super().snapshot()
                snapshot['q'] = self.q[:]
                snapshot['motor_velocity_rad_s'] = self.velocity[:]
                if self.motor_fault and len(self.sent) == 12:
                    snapshot['motor_velocity_rad_s'][2] = .138
                return snapshot

            def publish(self, reference):
                if self.host:
                    q, speed, torque = reference
                    assert q == speed == [0.]*6
                    assert len(torque) == 6
                    self.q, self.velocity = self.motion.reference(len(self.sent)*.005)[1]
                else:
                    self.q, self.velocity = reference
                super().publish(None)

            def observe_stop(self, config):
                return dict(stationary_samples_observed=True, final_q_rad=self.q)

        c = dict(config(), max_speed_rad_s=[.1]*6)
        for host, fault, assist in [(False, False, False), (False, True, False),
                                   (True, False, False), (True, True, False), (True, False, True)]:
            with self.subTest(motor_fault=fault, host_pd=host, assist=assist), tempfile.TemporaryDirectory() as tmp:
                io = PointDriver(c, fault, host)
                output = Path(tmp)/'result'
                result = run_hold(io, c, output, io.clock, j5_move=True, host_pd=host,
                                  j5_start_assist=assist)
                self.assertEqual(result['pd_location'], 'host' if host else 'drive')
                self.assertEqual(result['success'], not fault)
                self.assertEqual(result['j5_movement_started'], not fault)
                self.assertEqual(io.events[-2:], [('gate', False), ('hold', 'mock')])
                if fault:
                    self.assertEqual(len(io.sent), 12)
                    self.assertIn('Motor feedback speed threshold exceeded', result['error'])
                else:
                    self.assertEqual(len(io.sent), 601)
                    self.assertAlmostEqual(io.q[4], c['q_hold_rad'][4]+.02)
                    self.assertAlmostEqual(result['j5_final_error_rad'], 0.)
                if assist:
                    rows = json.loads((output/'trace.json').read_text())
                    self.assertEqual(rows[0]['j5_start_assist_nm'], 0.)
                    self.assertEqual(rows[-1]['j5_start_assist_nm'], 0.)
                    self.assertGreater(max(row['j5_start_assist_nm'] for row in rows), 0.)

    def test_drive_position_step_requires_measured_arrival_and_respects_speed_limit(self):
        class DriveStep(FakeIO):
            def snapshot(self):
                snapshot = super().snapshot()
                distance = min(.02, len(self.sent)*.0002) if self.fault != 'stuck' else 0.
                snapshot['q'][4] += distance
                speed = .04 if 0 < distance < .02 else 0.
                if self.fault == 'overspeed' and self.sent:
                    speed = .143
                snapshot['motor_velocity_rad_s'] = [0., 0., 0., 0., speed, 0.]
                return snapshot

            def publish(self, reference):
                target, velocity = reference
                self.asserted_target = target
                if velocity != [0.]*6:
                    raise AssertionError('Drive position step must send zero target velocity')
                super().publish(reference)

            def observe_stop(self, c):
                return dict(stationary_samples_observed=True, final_q_rad=self.snapshot()['q'])

        c = dict(config(), max_speed_rad_s=[.1]*6, max_deviation_rad=[.005]*6)
        for fault, error in [(None, None), ('stuck', 'did not settle'), ('overspeed', 'Motor feedback speed')]:
            with self.subTest(fault=fault), tempfile.TemporaryDirectory() as tmp:
                io = DriveStep(c, fault)
                result = run_hold(io, c, Path(tmp)/'result', io.clock, j5_move=True,
                                  drive_position_step=True)
                self.assertAlmostEqual(io.asserted_target[4], c['q_hold_rad'][4]+.02)
                self.assertEqual(result['success'], fault is None)
                self.assertEqual(result['j5_movement_started'], fault is None)
                if error:
                    self.assertIn(error, result['error'])
                else:
                    self.assertAlmostEqual(result['j5_final_error_rad'], 0.)
                    self.assertLess(result['sent_points'], 401)

    def test_drive_position_ramp_starts_from_zero_lead_and_settles_at_goal(self):
        class RampDriver(FakeIO):
            def start_publisher(self, cfg):
                self.drive_kp, self.drive_kd = cfg['kp'], cfg['kd']
                super().start_publisher(cfg)

            def snapshot(self):
                snapshot = super().snapshot()
                if self.sent:
                    snapshot['q'] = self.sent[-1][0]
                snapshot['motor_velocity_rad_s'] = [0.]*6
                return snapshot

            def publish(self, reference):
                self.sent.append(reference)

            def observe_stop(self, c):
                return dict(stationary_samples_observed=True, final_q_rad=self.snapshot()['q'])

        c = dict(config(), max_speed_rad_s=[.1]*6, max_deviation_rad=[.005]*6)
        for mixed, ramp_s in ((False, 2.0), (True, 2.0), (True, 4.0)):
            with self.subTest(mixed=mixed, ramp_s=ramp_s), tempfile.TemporaryDirectory() as tmp:
                io = RampDriver(c)
                result = run_hold(io, c, Path(tmp)/'result', io.clock, j5_move=True,
                                  drive_position_ramp=True, host_hold_other_axes=mixed,
                                  drive_ramp_s=ramp_s)
                self.assertTrue(result['success'], result.get('error'))
                self.assertEqual(result['j5_ramp_s'], ramp_s)
                self.assertGreaterEqual(io.clock.now-100., ramp_s+.3)
                self.assertEqual(io.sent[0][0], c['q_hold_rad'])
                self.assertAlmostEqual(io.sent[-1][0][4], c['q_hold_rad'][4]+.02)
                self.assertTrue(all(row[1] == [0.]*6 for row in io.sent))
                self.assertTrue(all(a[0][4] <= b[0][4] for a, b in zip(io.sent, io.sent[1:])))
                self.assertTrue(all([*q[:4], q[5]] == [*c['q_hold_rad'][:4], c['q_hold_rad'][5]]
                                    for q, *_ in io.sent))
                if mixed:
                    self.assertEqual(io.drive_kp, [0., 0., 0., 0., c['kp'][4], 0.])
                    self.assertEqual(io.drive_kd, [0., 0., 0., 0., c['kd'][4], 0.])
                    self.assertTrue(all(row[2][4] == c['ff_nm'][4] for row in io.sent))

    def test_j5_angle_speed_confirmation_freezes_and_resumes_or_stops(self):
        class JumpDriver(FakeIO):
            def snapshot(self):
                snapshot = super().snapshot()
                elapsed = self.clock.now-100.
                if elapsed >= 1.9:
                    displacement = .0062
                    if self.fault == 'moving':
                        displacement += .05*(elapsed-1.9)
                    elif elapsed >= 1.96:
                        displacement = min(self.sent[-1][0][4]-self.c['q_hold_rad'][4],
                                           displacement+.04*(elapsed-1.96))
                    snapshot['q'][4] += displacement
                speed = .12 if self.fault == 'moving' and elapsed >= 1.9 else 0.
                snapshot['motor_velocity_rad_s'] = [0., 0., 0., 0., speed, 0.]
                return snapshot

            def publish(self, reference):
                self.sent.append(reference)

            def observe_stop(self, c):
                return dict(stationary_samples_observed=True, final_q_rad=self.snapshot()['q'])

        c = dict(config(), max_speed_rad_s=[.1]*6, max_deviation_rad=[.005]*6)
        for fault in (None, 'moving'):
            with self.subTest(fault=fault), tempfile.TemporaryDirectory() as tmp:
                io = JumpDriver(c, fault)
                folder = Path(tmp)/'result'
                result = run_hold(io, c, folder, io.clock, j5_move=True, drive_position_ramp=True,
                                  host_hold_other_axes=True, drive_ramp_s=4.,
                                  j5_motor_speed_limit_rad_s=.3, confirm_j5_angle_speed=True)
                events = result['j5_angle_speed_events']
                self.assertEqual(len(events), 1, result)
                self.assertEqual(events[0]['outcome'], 'resumed' if fault is None else 'unconfirmed')
                self.assertEqual(result['success'], fault is None, result.get('error'))
                rows = json.loads((folder/'trace.json').read_text())
                pause = [row for row in rows if row['phase'] == 'drive_pause']
                self.assertTrue(pause)
                self.assertEqual(len({row['target_q_rad'][4] for row in pause}), 1)

    def test_expanded_j5_rejoin_limits_reference_lead_without_a_position_step(self):
        class LaggedDriver(FakeIO):
            def __init__(self, config):
                super().__init__(config)
                self.q5 = config['q_hold_rad'][4]

            def snapshot(self):
                sample = super().snapshot()
                sample['q'][4] = self.q5
                sample['motor_velocity_rad_s'] = [0.]*6
                if 108.99 <= self.clock.now < 109.005:
                    sample['motor_velocity_rad_s'][4] = .115
                return sample

            def publish(self, reference):
                self.sent.append(reference)
                elapsed = self.clock.now-100.
                if 9. <= elapsed < 10.:
                    self.q5 = self.c['q_hold_rad'][4]+.0022
                elif elapsed >= 10.:
                    self.q5 = min(reference[0][4], self.q5+.00008)

            def observe_stop(self, config):
                return dict(stationary_samples_observed=True, final_q_rad=self.snapshot()['q'])

        travel = .17453292519943295
        c = dict(config(), max_speed_rad_s=[.1]*6,
                 j5_expanded_goal_rad=config()['q_hold_rad'][4]+travel,
                 j5_goal_gravity_nm=config()['ff_nm'])
        io = LaggedDriver(c)
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)/'result'
            result = run_hold(io, c, folder, io.clock, j5_move=True, drive_position_ramp=True,
                              host_hold_other_axes=True, drive_ramp_s=36., j5_travel_rad=travel,
                              j5_motor_speed_limit_rad_s=.3,
                              confirm_j5_angle_speed=True, j5_terminal_trim=True,
                              j5_pause_lead_relief=True)
            rows = json.loads((folder/'trace.json').read_text())
        self.assertTrue(result['success'], result.get('error'))
        self.assertGreater(result['j5_pause_lead_relief']['lead_limited_groups'], 0)
        self.assertEqual(result['j5_angle_speed_events'][0]['reason'], 'motor_speed_with_reference_lead')
        resume = result['j5_angle_speed_events'][0]['resume_elapsed_s']
        rejoin = [row for row in rows if row['phase'] == 'drive_rejoin']
        held = [row for row in rejoin if resume+.035 < row['elapsed_s'] < resume+.06]
        self.assertTrue(held)
        self.assertTrue(all(row['target_q_rad'][4]-row['snapshot']['q'][4] <= .006+1e-12
                            for row in held))
        released = [row for row in rejoin if resume+.32 < row['elapsed_s'] < 10.]
        self.assertTrue(any(row['target_q_rad'][4]-row['snapshot']['q'][4] > .0085
                            for row in released))
        self.assertTrue(all(b['target_q_rad'][4]-a['target_q_rad'][4] <= .0000625+1e-12
                            for a, b in zip(rows, rows[1:]) if b['phase'] == 'drive_rejoin'))
        self.assertTrue(all(a['target_q_rad'][4]-b['target_q_rad'][4] <= .001+1e-12
                            for a, b in zip(rows, rows[1:]) if b['phase'] == 'drive_rejoin'))

    def test_expanded_j5_recovers_one_missed_period_and_stops_if_recovery_fails(self):
        class DelayedDriver(FakeIO):
            delays = 0

            def spin(self, seconds):
                super().spin(seconds)
                limit = 2 if self.fault == 'repeated' else 1
                if seconds == 0. and len(self.sent) == 1493 and self.delays < limit:
                    self.clock.now += .0055
                    self.delays += 1

            def snapshot(self):
                sample = super().snapshot()
                if self.sent:
                    sample['q'] = self.sent[-1][0][:]
                if self.delays and self.fault == 'stale_after_miss':
                    sample['joint_age_s'] = .1
                sample['motor_velocity_rad_s'] = [0.]*6
                return sample

            def publish(self, reference):
                self.sent.append(reference)

            def observe_stop(self, c):
                return dict(stationary_samples_observed=True, final_q_rad=self.snapshot()['q'])

        travel = .17453292519943295
        c = dict(config(), max_speed_rad_s=[.1]*6, max_deviation_rad=[.005]*6,
                 j5_expanded_goal_rad=config()['q_hold_rad'][4]+travel,
                 j5_goal_gravity_nm=config()['ff_nm'])
        for fault, ramp_s in ((None, 36.), (None, 48.), ('repeated', 36.), ('stale_after_miss', 36.)):
            with self.subTest(fault=fault, ramp_s=ramp_s), tempfile.TemporaryDirectory() as tmp:
                io = DelayedDriver(c, fault)
                folder = Path(tmp)/'result'
                result = run_hold(io, c, folder, io.clock, j5_move=True, drive_position_ramp=True,
                                  host_hold_other_axes=True, drive_ramp_s=ramp_s,
                                  confirm_j5_angle_speed=True, j5_terminal_trim=True,
                                  j5_travel_rad=travel, recover_single_missed_period=True)
                self.assertEqual(result['success'], fault is None, result.get('error'))
                self.assertEqual(result['j5_ramp_s'], ramp_s)
                event, = result['missed_period_events']
                self.assertEqual(event['skipped_index'], 1493)
                self.assertEqual(event['resumed'], fault is None)
                if fault:
                    self.assertEqual(len(io.sent), 1493)
                    self.assertIn('period missed' if fault == 'repeated' else 'joint_age_s', result['error'])
                else:
                    rows = json.loads((folder/'trace.json').read_text())
                    before, resumed, following = rows[1492:1495]
                    self.assertEqual(resumed['index'], 1494)
                    self.assertGreater(resumed['elapsed_s']-before['elapsed_s'], .010)
                    self.assertAlmostEqual(following['elapsed_s']-resumed['elapsed_s'], .005)
                    self.assertLess(resumed['target_q_rad'][4]-before['target_q_rad'][4], .00005)
                    self.assertAlmostEqual(result['j5_final_error_rad'], 0.)

    def test_j5_bidirectional_trim_releases_before_reversing(self):
        class EndpointDriver(FakeIO):
            def __init__(self, c):
                super().__init__(c)
                self.q = c['q_hold_rad'].copy()
                self.goal = self.q[4]-.0033
                self.target = self.q[4]
                self.phase = 0

            def snapshot(self):
                sample = super().snapshot()
                sample['q'] = self.q.copy()
                sample['motor_velocity_rad_s'] = [0.]*6
                return sample

            def publish(self, reference):
                self.sent.append(reference)
                trim = reference[2][4]-self.c['ff_nm'][4]
                if self.phase == 0 and trim <= -.04:
                    self.target = self.goal-.0026
                    self.phase = 1
                elif self.phase == 1 and trim >= .035:
                    self.target = self.goal
                    self.phase = 2
                self.q[4] += max(-.00015, min(.00015, self.target-self.q[4]))

            def observe_stop(self, c):
                return dict(stationary_samples_observed=True, final_q_rad=self.q)

        c = dict(config(), max_speed_rad_s=[.1]*6, max_deviation_rad=[.005]*6)
        io = EndpointDriver(c)
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)/'result'
            result = run_hold(io, c, output, io.clock, j5_move=True, drive_position_ramp=True,
                              host_hold_other_axes=True, drive_ramp_s=4., j5_travel_rad=-.0033,
                              j5_motor_speed_limit_rad_s=.3, confirm_j5_angle_speed=True,
                              j5_terminal_trim=True, j5_terminal_trim_limit_nm=.09,
                              j5_terminal_fast_release=True, j5_bidirectional_trim=True)
            rows = json.loads((output/'trace.json').read_text())
        self.assertTrue(result['success'], result.get('error'))
        trim = [row['j5_terminal_trim_nm'] for row in rows]
        negative = next(i for i, value in enumerate(trim) if value < 0)
        positive = next(i for i, value in enumerate(trim) if value > 0)
        self.assertLess(negative, positive)
        self.assertIn(0., trim[negative:positive])
        self.assertLessEqual(max(map(abs, trim)), .09)
        self.assertTrue(all(abs(a-b) <= .006+1e-12 for a, b in zip(trim, trim[1:])))

    def test_j5_staged_terminal_waits_for_stillness_before_retry(self):
        class StickSlipDriver(FakeIO):
            def __init__(self, c):
                super().__init__(c)
                self.q = c['q_hold_rad'].copy()
                self.goal = self.q[4]+.0052
                self.target = self.q[4]
                self.phase = 0
                self.motor_pulse_injected = False

            def snapshot(self):
                data = super().snapshot()
                data['q'] = self.q.copy()
                data['motor_velocity_rad_s'] = [0.]*6
                if self.phase == 2 and not self.motor_pulse_injected:
                    trim = self.sent[-1][2][4]-self.c['ff_nm'][4]
                    if trim >= .022:
                        self.motor_pulse_injected = True
                        data['motor_velocity_rad_s'][4] = .111
                return data

            def publish(self, reference):
                self.sent.append(reference)
                trim = reference[2][4]-self.c['ff_nm'][4]
                if self.phase == 0 and trim >= .065:
                    self.phase = 1
                    self.target += .0016
                elif self.phase == 1 and abs(trim) < 1e-12:
                    self.phase = 2
                elif self.phase == 2 and trim >= .035:
                    self.phase = 3
                    self.target = self.goal
                self.q[4] = min(self.target, self.q[4]+.00016)

            def observe_stop(self, c):
                return dict(stationary_samples_observed=True, final_q_rad=self.q)

        c = dict(config(), max_speed_rad_s=[.1]*6)
        io = StickSlipDriver(c)
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)/'result'
            result = run_hold(io, c, output, io.clock, j5_move=True, drive_position_ramp=True,
                              host_hold_other_axes=True, drive_ramp_s=4., j5_travel_rad=.0052,
                              j5_motor_speed_limit_rad_s=.3, confirm_j5_angle_speed=True,
                              j5_terminal_trim=True, j5_terminal_trim_limit_nm=.09,
                              j5_terminal_fast_release=True, j5_bidirectional_trim=True,
                              j5_staged_terminal=True)
            rows = json.loads((output/'trace.json').read_text())
        self.assertTrue(result['success'], result.get('error'))
        self.assertGreaterEqual(result['j5_terminal_trim']['releases'], 1)
        values = [row['j5_terminal_trim_nm'] for row in rows]
        release = next(i for i, u in enumerate(values) if i > 801 and values[i-1] > 0. and u == 0.)
        retry = next(i for i in range(release+1, len(values)) if values[i] > 0.)
        self.assertGreaterEqual(rows[retry]['elapsed_s']-rows[release]['elapsed_s'], .06)
        self.assertAlmostEqual(values[retry], .0003)
        pulse, = (i for i, row in enumerate(rows)
                  if row['snapshot']['motor_velocity_rad_s'][4] == .111)
        self.assertAlmostEqual(values[pulse], values[pulse-1])
        self.assertGreaterEqual(result['j5_terminal_trim']['motor_only_hold_groups'], 1)

    def test_expanded_j5_terminal_extension_is_conditional_and_bounded(self):
        class LateArrivalDriver(FakeIO):
            def __init__(self, config, fault):
                super().__init__(config, fault)
                self.q = config['q_hold_rad'].copy()

            def snapshot(self):
                sample = super().snapshot()
                sample['q'] = self.q.copy()
                sample['motor_velocity_rad_s'] = [0.]*6
                if self.fault == 'late_stale' and self.clock.now > 138.08:
                    sample['joint_age_s'] = .1
                if self.fault == 'trim_still_ramping':
                    if 136. <= self.clock.now < 137.38:
                        sample['motor_velocity_rad_s'][4] = .03
                    elif 137.99 <= self.clock.now < 138.03:
                        sample['motor_velocity_rad_s'][4] = .047
                return sample

            def publish(self, reference):
                self.sent.append(reference)
                elapsed = self.clock.now-100.
                goal = self.c['j5_expanded_goal_rad']
                cap = goal-.0025 if self.fault == 'within_new_tolerance' else goal-.0035
                if elapsed >= 37.88 and self.fault not in ('stalled', 'trim_still_ramping', 'within_new_tolerance'):
                    if self.fault != 'leaves_tolerance' or elapsed < 38.04:
                        cap = goal
                target = min(reference[0][4], cap)
                self.q[4] += max(-.00012, min(.00012, target-self.q[4]))

            def observe_stop(self, config):
                return dict(stationary_samples_observed=True, final_q_rad=self.q)

        travel = .17453292519943295
        c = dict(config(), max_speed_rad_s=[.1]*6,
                 j5_expanded_goal_rad=config()['q_hold_rad'][4]+travel,
                 j5_goal_gravity_nm=config()['ff_nm'])
        for fault in (None, 'stalled', 'leaves_tolerance', 'late_stale', 'trim_still_ramping', 'within_new_tolerance'):
            with self.subTest(fault=fault), tempfile.TemporaryDirectory() as tmp:
                io = LateArrivalDriver(c, fault)
                result = run_hold(io, c, Path(tmp)/'result', io.clock, j5_move=True,
                                  drive_position_ramp=True, host_hold_other_axes=True,
                                  drive_ramp_s=36., j5_travel_rad=travel, confirm_j5_angle_speed=True,
                                  j5_terminal_trim=True, j5_terminal_fast_release=True,
                                  j5_terminal_trim_limit_nm=.09,
                                  j5_bidirectional_trim=True, j5_staged_terminal=True,
                                  j5_pause_lead_relief=True)
                self.assertEqual(result['success'], fault in (None, 'within_new_tolerance'), result.get('error'))
                self.assertEqual(result['terminal_position_tolerance_rad'], .003)
                extension = result['j5_terminal_extension']
                self.assertEqual(extension['granted'], fault not in ('stalled', 'within_new_tolerance'),
                                 result.get('error'))
                if fault == 'leaves_tolerance':
                    self.assertLessEqual(io.clock.now-100.-extension['at_elapsed_s'], .76)
                if fault == 'late_stale':
                    self.assertIn('joint_age_s', result['error'])
                if fault == 'trim_still_ramping':
                    self.assertEqual(extension['reason'], 'trim_still_ramping')
                    self.assertTrue(37.99 <= extension['at_elapsed_s'] < 38.03)
                    self.assertLessEqual(io.clock.now-100.-extension['at_elapsed_s'], .76)

    def test_planned_movej_handover_is_used_only_after_mit_has_settled(self):
        class HandoverDriver(FakeIO):
            def snapshot(self):
                data = super().snapshot()
                if self.sent and self.fault != 'not_at_goal':
                    data['q'] = self.sent[-1][0].copy()
                data['motor_velocity_rad_s'] = [0.]*6
                return data

            def publish(self, reference):
                self.sent.append(reference)

            def hold_j5_goal(self, goal, config, *, position_tolerance_rad):
                self.events.append(('hold_goal', goal))
                if self.fault == 'ack_lost':
                    raise TimeoutError('MoveJ acknowledgement lost')
                return goal

            def observe_stop(self, config):
                return dict(stationary_samples_observed=True, final_q_rad=self.snapshot()['q'])

        c = config()
        for fault in (None, 'not_at_goal', 'gate_close_failure', 'ack_lost'):
            with self.subTest(fault=fault), tempfile.TemporaryDirectory() as tmp:
                io = HandoverDriver(c, fault)
                result = run_hold(io, c, Path(tmp)/'result', io.clock, j5_move=True,
                                  drive_position_ramp=True, j5_travel_rad=.004,
                                  movej_goal_handover=True)
                attempts = [value for event, value in io.events if event == 'hold_goal']
                self.assertEqual(result['j5_mit_settled'], fault != 'not_at_goal')
                self.assertEqual(result['success'], fault is None)
                self.assertEqual(bool(attempts), fault in (None, 'ack_lost'))
                if attempts:
                    self.assertAlmostEqual(attempts[0][4], c['q_hold_rad'][4]+.004)
                if fault:
                    self.assertIn(('hold', 'mock'), io.events)

    def test_j5_terminal_trim_is_bounded_and_only_applied_after_ramp(self):
        class StalledJ5(FakeIO):
            def snapshot(self):
                snapshot = super().snapshot()
                snapshot['motor_velocity_rad_s'] = [0.]*6
                return snapshot

        c = dict(config(), max_speed_rad_s=[.1]*6, max_deviation_rad=[.005]*6)
        io = StalledJ5(c)
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)/'result'
            result = run_hold(io, c, folder, io.clock, j5_move=True, drive_position_ramp=True,
                              host_hold_other_axes=True, drive_ramp_s=4.,
                              j5_motor_speed_limit_rad_s=.3, confirm_j5_angle_speed=True,
                              j5_terminal_trim=True)
            rows = json.loads((folder/'trace.json').read_text())
        self.assertFalse(result['success'])
        self.assertIn('did not settle', result['error'])
        self.assertTrue(all(row['j5_terminal_trim_nm'] == 0. for row in rows if row['phase'] == 'drive_ramp'))
        applied = [row['j5_terminal_trim_nm'] for row in rows]
        self.assertEqual(max(applied), .06)
        self.assertTrue(all(0. <= b-a <= .0006+1e-12 for a, b in zip(applied, applied[1:])))
        for row, trim in zip(rows, applied):
            self.assertAlmostEqual(row['requested_ff_nm'][4], c['ff_nm'][4]+trim)

    def test_j5_start_assist_is_bounded_and_never_reapplies_after_motion(self):
        assist = J5StartAssist(.005)
        self.assertEqual(assist.update('entry', .495, 0., 0.), 0.)
        values = [assist.update('move', .5+k*.005, 0., 0.) for k in range(70)]
        self.assertEqual(max(values), .06)
        self.assertAlmostEqual(values[0], .001)
        self.assertAlmostEqual(assist.update('move', .85, .0004, .01), .059)
        released = [assist.update('move', .855+k*.005, 0., 0.) for k in range(80)]
        self.assertTrue(all(a >= b for a, b in zip(released, released[1:])))
        self.assertEqual(released[-1], 0.)

    def test_j5_breakaway_continues_to_absolute_goal_or_stops_without_advancing(self):
        class BreakawayDriver(FakeIO):
            def __init__(self, c, moves):
                super().__init__(c)
                self.q, self.velocity = c['q_hold_rad'][:], [0.]*6
                self.moves = moves
                start = self.q.copy()
                start[4] += .0005
                self.continuation = J5PointMove(start, self.q[4]+.02)

            def snapshot(self):
                data = super().snapshot()
                data.update(q=self.q, motor_velocity_rad_s=self.velocity)
                return data

            def publish(self, reference):
                k = len(self.sent)
                self.sent.append(reference)
                if self.moves and k == 160:
                    self.q = self.continuation.start
                elif self.moves and k > 161:
                    self.q, self.velocity = self.continuation.reference(.5+(k-161)*.005)[1]

            def observe_stop(self, config):
                return dict(stationary_samples_observed=True, final_q_rad=self.q)

        c = dict(config(), max_speed_rad_s=[.1]*6)
        for moves in (True, False):
            with self.subTest(moves=moves), tempfile.TemporaryDirectory() as tmp:
                io = BreakawayDriver(c, moves)
                folder = Path(tmp)/'result'
                result = run_hold(io, c, folder, io.clock, j5_move=True, host_pd=True, j5_breakaway=True)
                self.assertEqual(result['success'], moves, result.get('error'))
                self.assertEqual(result['j5_breakaway_detected'], moves)
                self.assertEqual(result['j5_movement_started'], moves)
                self.assertEqual(io.events[-2:], [('gate', False), ('hold', 'mock')])
                trace = json.loads((folder/'trace.json').read_text())
                self.assertLessEqual(max(row['j5_start_assist_nm'] for row in trace), .1)
                if moves:
                    self.assertAlmostEqual(trace[-1]['target_q_rad'][4], c['q_hold_rad'][4]+.02)
                    self.assertAlmostEqual(result['j5_final_error_rad'], 0.)
                else:
                    self.assertIn('breakaway torque/time limit', result['error'])
                    self.assertTrue(all(row['target_q_rad'][4] == c['q_hold_rad'][4] for row in trace))

    def test_j5_breakaway_waits_for_a_fresh_stationary_window(self):
        class EntryPulseDriver(FakeIO):
            def snapshot(self):
                snapshot = super().snapshot()
                velocity = -.049 if len(self.sent) in (74, 75) or self.fault == 'never_settles' else 0.
                snapshot['motor_velocity_rad_s'] = [0., 0., 0., 0., velocity, 0.]
                return snapshot

        c = dict(config(), max_speed_rad_s=[.1]*6)
        for fault in (None, 'never_settles'):
            with self.subTest(fault=fault), tempfile.TemporaryDirectory() as tmp:
                io = EntryPulseDriver(c, fault)
                folder = Path(tmp)/'result'
                result = run_hold(io, c, folder, io.clock, j5_move=True, host_pd=True, j5_breakaway=True)
                trace = json.loads((folder/'trace.json').read_text())
                waiting = [row for row in trace if row['phase'] == 'entry_wait']
                self.assertTrue(waiting)
                self.assertTrue(all(row['j5_start_assist_nm'] == 0 for row in waiting))
                self.assertTrue(all(row['target_q_rad'] == c['q_hold_rad'] for row in waiting))
                self.assertFalse(result['j5_movement_started'])
                if fault is None:
                    self.assertAlmostEqual(result['j5_breakaway_begin_s'], .58)
                    self.assertTrue(any(row['j5_start_assist_nm'] > 0 for row in trace))
                    self.assertIn('breakaway torque/time limit', result['error'])
                else:
                    self.assertNotIn('j5_breakaway_begin_s', result)
                    self.assertEqual(result['sent_points'], 180)
                    self.assertIn('MIT entry did not settle', result['error'])

    def test_j3_step_changes_only_j3_and_restores_feedforward(self):
        class StepDriver(FakeIO):
            def snapshot(self):
                snapshot = super().snapshot()
                snapshot['motor_velocity_rad_s'] = [0.]*6
                return snapshot

            def publish(self, reference):
                self.sent.append(reference)

        c = config()
        io = StepDriver(c)
        with tempfile.TemporaryDirectory() as tmp:
            result = run_hold(io, c, Path(tmp)/'result', io.clock, j3_step=True)
        self.assertTrue(result['success'], result.get('error'))
        self.assertEqual(result['j3_step_published_groups'], 8)
        self.assertEqual(len(io.sent), 24)
        stepped = c['ff_nm'].copy()
        stepped[2] -= .1
        for k, (q, velocity, torque) in enumerate(io.sent):
            self.assertEqual(q, c['q_hold_rad'])
            self.assertEqual(velocity, [0.]*6)
            self.assertEqual(torque, stepped if 6 <= k < 14 else c['ff_nm'])
        self.assertEqual(io.events[-2:], [('gate', False), ('hold', 'mock')])

    def test_passive_stop_switches_to_software_hold_on_stale_feedback(self):
        c = dict(config(), duration_s=.5)

        class StaleAfterGateClosed(FakeIO):
            def snapshot(self):
                snapshot = super().snapshot()
                if self.closed_count == 2:
                    snapshot['joint_age_s'] = .2
                return snapshot

        io = StaleAfterGateClosed(c)
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)/'run'
            result = run_hold(io, c, output, io.clock, passive_stop=True)
            observed = json.loads((output/'passive_observation.json').read_text())
        self.assertFalse(result['success'])
        self.assertEqual(result['sent_points'], 100)
        self.assertIn('joint_age_s', result['error'])
        self.assertEqual(io.events[-2:], [('gate', False), ('hold', 'mock')])
        self.assertEqual(observed[0]['snapshot']['joint_age_s'], .2)

    def test_faults_latch_and_stop(self):
        cases = ['stale', 'stale_status', 'fault_status', 'large_deviation', 'speed',
                 'effort', 'nonfinite', 'manual', 'late', 'slow_publish',
                 'publish_failure', 'mode_override', 'gate_open_timeout']
        for fault in cases:
            with self.subTest(fault=fault):
                io, r = self.run_case(fault)
                self.assertFalse(r['success'])
                self.assertIn(('hold', 'mock'), io.events)
                self.assertEqual(io.events[-2:], [('gate', False), ('hold', 'mock')])
                self.assertLess(len(io.sent), 6)
                if fault == 'speed':
                    self.assertIn('J5=', r['error'])
                    rejected = r['hold_failure_feedback']
                    self.assertEqual(rejected['next_group_index'], len(io.sent))
                    self.assertIn('previous_valid_feedback', rejected)

    def test_missing_mode_ack(self):
        c = config()
        c['duration_s'] = .15
        _, r = self.run_case('no_mode', c)
        self.assertFalse(r['success'])
        self.assertIn('confirmed', r['error'])

    def test_competing_publisher(self):
        _, r = self.run_case('competitor', dict(config(), duration_s=.1))
        self.assertFalse(r['success'])

    def test_stop_failures_are_not_reported_success(self):
        for fault in ['gate_close_failure', 'hold_failure', 'observe_failure']:
            with self.subTest(fault=fault):
                io, r = self.run_case(fault)
                self.assertFalse(r['success'])
                self.assertIn(('hold', 'mock'), io.events)

    def test_no_hold_or_open_on_startup_failure(self):
        io, r = self.run_case('not_stationary')
        self.assertFalse(r['success'])
        self.assertEqual(io.sent, [])
        self.assertNotIn(('gate', True), io.events)
        self.assertNotIn(('hold', 'mock'), io.events)

    def test_invalid_config_rejected_before_io_or_output(self):
        for changes in [{'site_protection_confirmed': False}, {'limits_reviewed': False},
                        {'duration_s': 2}, {'period_s': .001}, {'ff_nm': None},
                        {'kp': [True]*6}, {'kd': [0.]*6}, {'ff_nm': [100.]*6},
                        {'feedback_timeout_s': float('inf')}, {'unexpected': 1}]:
            c = dict(config(), **changes)
            io = FakeIO(c)
            with tempfile.TemporaryDirectory() as root:
                out = Path(root)/'run'
                with self.assertRaises(ValueError):
                    run_hold(io, c, out, io.clock)
                self.assertFalse(out.exists())
                self.assertEqual(io.events, [])

    def test_no_overwrite(self):
        with tempfile.TemporaryDirectory() as root:
            io = FakeIO(config())
            with self.assertRaises(FileExistsError):
                run_hold(io, config(), Path(root), io.clock)
            self.assertEqual(io.events, [])

    def test_template_blocks_live(self):
        with self.assertRaises(ValueError):
            validate_config(template([0.]*6), require_review=True)

    def test_guard_rejects_header_clock_and_flags(self):
        for changes in [{'header_age_s': -.01}, {'header_age_s': 1.},
                        {'joint_receive_s': 101.}]:
            io = FakeIO(config())
            state = dict(io.snapshot(), **changes)
            with self.assertRaises(RuntimeError):
                FeedbackGuard(config()).check(state, 100., initial=True)

    def test_cli_missing_confirmations_does_not_import_ros(self):
        # 缺少显式确认时，连配置文件或ROS都不应读取/连接。
        with self.assertRaises(ValueError):
            main(['hold', '/does/not/exist', '--output', '/unused', '--config-sha256', 'bad'])

    def test_zero_encoding_boundary_is_rejected_without_ros(self):
        checker = RosIO.__new__(RosIO)
        checker.limits = joint_limits()
        with self.assertRaises(RuntimeError):
            checker.check_position_limits({'q_hold_rad': [0.]*6})
        checker.check_position_limits(config())

    def test_total_estimate_limit_rejects_before_opening(self):
        c = config()
        c['estimated_total_limit_nm'] = [.01]*6
        io, r = self.run_case(c=c)
        self.assertFalse(r['success'])
        self.assertNotIn(('gate', True), io.events)

    def test_config_digest_changes(self):
        a = config()
        b = deepcopy(a)
        b['kp'][4] = 11.
        self.assertNotEqual(config_digest(a), config_digest(b))


if __name__ == '__main__':
    unittest.main()
