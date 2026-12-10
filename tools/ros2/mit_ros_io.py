"""MIT静止接入的ROS适配器；导入本模块不初始化ROS或发送CAN。

只有显式实例化才建立ROS连接。只经现有驱动话题/服务工作，不创建第二个SDK。
stop服务锁存的是本发送端；不能覆盖电脑/CAN失效，也不能保证独立硬件停止。
"""
from pathlib import Path
from threading import Event
import time
import xml.etree.ElementTree as ET

from mit_hold_core import CONTROL_TOPICS, vector

REPO = Path(__file__).resolve().parents[2]
URDF = REPO/'models/agx_arm/urdf/piper_description.urdf'


def joint_limits():
    doc = ET.parse(URDF).getroot()
    joints = {j.get('name'): j for j in doc.findall('joint')}
    return [(float(joints[f'joint{i}'].find('limit').get('lower')),
             float(joints[f'joint{i}'].find('limit').get('upper'))) for i in range(1, 7)]


class RosIO:
    """单线程spin；服务调用有超时。只在start_publisher后创建MIT发布者。

    snapshot的age基于本机接收及ROS header，不能证明固件内部数据未缓存。
    静止试验用角度差分。运动试验同时检查 ROS 转发的 SDK 电机速度。
    """

    def __init__(self, service_timeout_s=.5, active=False, require_single_mode=False):
        import rclpy
        from agx_arm_msgs.msg import AgxArmStatus, MoveMITMsg
        from sensor_msgs.msg import JointState
        from std_srvs.srv import Empty, SetBool, Trigger
        from rcl_interfaces.srv import GetParameters
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        self.rclpy = rclpy
        self.owns_context = not rclpy.ok()
        if self.owns_context:
            # 活跃发送由CLI锁存SIGINT/SIGTERM后清理；不能先关闭ROS再请求保持。
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO if active
                        else SignalHandlerOptions.ALL)
        self.node = rclpy.create_node('mit_hold_probe' if active else 'mit_hold_inspector')
        self.timeout = service_timeout_s
        self.require_single_mode = require_single_mode
        self._stop = Event()
        self._joint = None
        self._status = None
        self._invalid = None
        self.publisher = None
        self.joint_state_type = JointState
        self.types = (MoveMITMsg, Empty, SetBool, Trigger, GetParameters)
        self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        self.node.create_subscription(JointState, '/feedback/joint_states', self._on_joint, self.qos)
        self.node.create_subscription(AgxArmStatus, '/feedback/arm_status', self._on_status, self.qos)
        self.gate_client = self.node.create_client(SetBool, '/control_enable')
        self.hold_client = self.node.create_client(Empty, '/emergency_stop')
        self.param_client = self.node.create_client(GetParameters,
                                                   '/agx_arm_ctrl_single_node/get_parameters')
        if active:
            self.node.create_service(Trigger, '/mit_hold_probe/stop', self._on_stop)
        self.limits = joint_limits()

    def _on_joint(self, msg):
        try:
            names = list(msg.name)
            if len(names) != len(set(names)):
                raise ValueError('Duplicate joint names')
            indices = [names.index(f'joint{i}') for i in range(1, 7)]
            q = vector([float(msg.position[i]) for i in indices], 'q')
            effort = vector([float(msg.effort[i]) for i in indices], 'effort')
            motor_velocity = (vector([float(msg.velocity[i]) for i in indices], 'motor velocity')
                              if len(msg.velocity) == len(names) else None)
            header_ns = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if self._joint is not None:
                if header_ns < self._joint['header_ns']:
                    raise ValueError('Joint header moved backwards')
                if header_ns == self._joint['header_ns']:
                    # 底层 0x2A5–0x2A7 三帧异步拼装 joint_states，角度更新可能先于 timestamp；
                    # 允许同步最新角度与电机反馈，但不刷新 receive_s（陈旧仍由超时门拦截）。
                    self._joint.update(q=q, motor_velocity_rad_s=motor_velocity, effort=effort)
                    return
            self._joint = {'q': q, 'effort': effort, 'motor_velocity_rad_s': motor_velocity, 'header_ns': header_ns,
                           'receive_s': time.monotonic()}
        except (ValueError, IndexError, TypeError) as exc:
            self._invalid = str(exc)  # 锁存无效反馈，不被后续正常帧自动清除。

    def _on_status(self, msg):
        self._status = {'receive_s': time.monotonic(),
                        'value': {key: list(getattr(msg, key)) if key in
                                  ('joint_angle_limit', 'communication_status_joint')
                                  else int(getattr(msg, key)) for key in
                                  ('ctrl_mode', 'arm_status', 'mode_feedback', 'teach_status',
                                   'motion_status', 'err_status', 'joint_angle_limit',
                                   'communication_status_joint')}}

    def _on_stop(self, request, response):
        self._stop.set()
        response.success = True
        response.message = 'Sender stop latched; physical stop NOT yet confirmed'
        return response

    def stop_requested(self):
        return self._stop.is_set()

    def request_stop(self):
        self._stop.set()

    def spin(self, seconds):
        self.rclpy.spin_once(self.node, timeout_sec=max(0., seconds))

    def _call(self, client, request):
        if not client.wait_for_service(timeout_sec=self.timeout):
            raise TimeoutError(f'Service unavailable: {client.srv_name}')
        future = client.call_async(request)
        deadline = time.monotonic()+self.timeout
        while not future.done() and time.monotonic() < deadline:
            self.spin(min(.005, max(0., deadline-time.monotonic())))
        if not future.done():
            future.cancel()
            raise TimeoutError(f'Service timed out; execution UNKNOWN: {client.srv_name}')
        answer = future.result()
        if answer is None:
            raise RuntimeError(f'Service failed: {client.srv_name}')
        return answer

    def gate(self, enabled):
        request = self.types[2].Request()
        request.data = bool(enabled)
        answer = self._call(self.gate_client, request)
        if not answer.success:
            raise RuntimeError(f'Gate rejected: {answer.message}')

    def hold(self):
        self._call(self.hold_client, self.types[1].Request())

    def snapshot(self):
        if self._invalid:
            raise RuntimeError(f'Invalid feedback latched: {self._invalid}')
        if self._joint is None or self._status is None:
            raise RuntimeError('No joint/status feedback')
        now = time.monotonic()
        q = self._joint['q']
        exceeded = [f'J{index}={value:+.6f} rad outside [{lo:g}, {hi:g}]'
                    for index, (value, (lo, hi)) in enumerate(zip(q, self.limits), 1)
                    if not lo <= value <= hi]
        if exceeded:
            raise RuntimeError('Measured angle outside nominal URDF limits: ' + '; '.join(exceeded))
        return {'q': q, 'effort': self._joint['effort'],
                'motor_velocity_rad_s': self._joint['motor_velocity_rad_s'],
                'header_epoch_s': self._joint['header_ns']/1e9,
                'joint_receive_s': self._joint['receive_s'],
                'joint_age_s': now-self._joint['receive_s'],
                'status_age_s': now-self._status['receive_s'],
                'header_age_s': (self.node.get_clock().now().nanoseconds-self._joint['header_ns'])/1e9,
                'status': self._status['value']}

    def read_snapshot(self, seconds=.5):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            self.spin(.005)
        return self.snapshot()

    def parameters(self):
        names = ['arm_type', 'can_port', 'auto_enable', 'fast_mode', 'speed_percent',
                 'fw_version', 'pub_rate', 'tcp_offset', 'effector_type']
        if self.require_single_mode:
            names.append('mit_single_mode_request')
        request = self.types[4].Request()
        request.names = names
        values = self._call(self.param_client, request).values
        fields = {1: 'bool_value', 2: 'integer_value', 3: 'double_value',
                  4: 'string_value', 8: 'double_array_value'}
        result = {}
        for name, value in zip(names, values):
            if value.type not in fields:
                raise RuntimeError(f'Missing/unsupported parameter {name}')
            data = getattr(value, fields[value.type])
            result[name] = list(data) if value.type == 8 else data
        if len(result) != len(names) or result['arm_type'] != 'piper' or result['can_port'] != 'can0':
            raise RuntimeError('Unexpected driver configuration')
        if result['auto_enable']:
            raise RuntimeError('Require explicit manual enable, not auto_enable')
        if self.require_single_mode and (result['mit_single_mode_request'] is not True
                                         or result['fw_version'] != 'v189'):
            raise RuntimeError('Use the experimental single-mode driver with explicit fw_version=v189')
        return result

    def check_graph(self, active_topic='move_mit'):
        nodes = self.node.get_node_names_and_namespaces()
        if nodes.count(('agx_arm_ctrl_single_node', '/')) != 1:
            raise RuntimeError('Require exactly one root real driver')
        if sum(name == self.node.get_name() for name, namespace in nodes) != 1:
            raise RuntimeError('Duplicate probe nodes')
        for suffix in CONTROL_TOPICS:
            for info in self.node.get_publishers_info_by_topic('/control/'+suffix):
                if not (suffix == active_topic and info.node_name == self.node.get_name()
                        and info.node_namespace == self.node.get_namespace()):
                    raise RuntimeError(f'Competing control publisher: {suffix}/{info.node_name}')
        subscribers = self.node.get_subscriptions_info_by_topic('/control/'+active_topic)
        drivers = [x for x in subscribers if x.node_name == 'agx_arm_ctrl_single_node'
                   and x.node_namespace == '/']
        if len(drivers) != 1:
            raise RuntimeError(f'Require one driver subscription for {active_topic}')

    def hold_j5_goal(self, goal, config, *, position_tolerance_rad):
        """MIT 已到位后用一次低速 MoveJ 接管；其他轴保持交接时实测值。"""
        return self._hold_goal(goal, config, position_tolerance_rad=position_tolerance_rad,
                               j5_only=True)

    def hold_six_axis_goal(self, goal, config, *, position_tolerance_rad):
        """六轴同步试验接管时，重发原来的六轴目标。"""
        return self._hold_goal(goal, config, position_tolerance_rad=position_tolerance_rad,
                               j5_only=False)

    def _hold_goal(self, goal, config, *, position_tolerance_rad, j5_only):
        self.node.destroy_publisher(self.publisher)
        self.publisher = None
        params = self.parameters()
        if params['fast_mode'] or not 0 < params['speed_percent'] <= 5:
            raise RuntimeError('Goal handover requires the trial low-speed MoveJ setting')
        publisher = self.node.create_publisher(self.joint_state_type, '/control/move_j', self.qos)
        try:
            deadline = time.monotonic()+self.timeout
            while publisher.get_subscription_count() < 1 and time.monotonic() < deadline:
                if self.stop_requested():
                    raise RuntimeError('Manual stop before MoveJ handover')
                self.spin(.005)
            if publisher.get_subscription_count() < 1:
                raise RuntimeError('MoveJ handover publisher did not match driver')
            self.check_graph('move_j')
            try:
                self.gate(True)
                sample = self.snapshot()
                status = sample['status']
                if (self.stop_requested() or status['ctrl_mode'] != 1 or status['mode_feedback'] != 6
                        or status['arm_status'] or status['err_status'] or status['teach_status']
                        or any(status['joint_angle_limit']) or any(status['communication_status_joint'])
                        or any(not 0 <= sample[key] <= config[cap] for key, cap in (
                            ('joint_age_s', 'feedback_timeout_s'), ('status_age_s', 'status_timeout_s'),
                            ('header_age_s', 'header_timeout_s')))
                        or max(abs(a-b) for a, b in zip(sample['q'], goal)) > position_tolerance_rad
                        or any(abs(v) > cap for v, cap in zip(
                            sample['motor_velocity_rad_s'], config['max_speed_rad_s']))):
                    raise RuntimeError('MIT terminal condition no longer valid for goal handover')
                target = sample['q'].copy() if j5_only else list(goal)
                if j5_only:
                    target[4] = goal[4]
                self.check_position_limits(dict(config, q_hold_rad=target))
                message = self.joint_state_type()
                message.name = [f'joint{j}' for j in range(1, 7)]
                message.position = target
                publisher.publish(message)
                deadline = time.monotonic()+self.timeout
                while time.monotonic() < deadline:
                    self.spin(.005)
                    if self.stop_requested():
                        raise RuntimeError('Manual stop during MoveJ handover')
                    if self.snapshot()['status']['mode_feedback'] == 1:
                        return target
                raise RuntimeError('MoveJ handover mode was not acknowledged')
            finally:
                self.gate(False)
        finally:
            self.node.destroy_publisher(publisher)

    def check_position_limits(self, config):
        # SDK截断量化可能将边界上的0编码为略负，必须显式检查，不能默默放宽URDF。
        for q, (lo, hi) in zip(config['q_hold_rad'], self.limits):
            decoded = -12.5+int((q+12.5)*65535/25)*25/65535
            if not lo <= q <= hi or not lo <= decoded <= hi:
                raise RuntimeError('Reference or decoded position outside URDF; use reviewed interior pose')

    def wait_stationary(self, config):
        from mit_hold_core import FeedbackGuard
        # 新节点发现订阅需要时间；先限时获取首帧，不能把一次2ms spin
        # 没有收到首帧误当作已经失去反馈。收到后仍执行全部新鲜度/静止检查。
        if self._joint is None or self._status is None:
            self.read_snapshot()
        guard = FeedbackGuard(config)
        end = time.monotonic()+.3
        samples = []
        seen = set()
        while time.monotonic() < end:
            self.spin(.002)
            if self.stop_requested():
                raise RuntimeError('Stop requested while waiting for stationary feedback')
            data = self.snapshot()
            guard.check(data, time.monotonic(), initial=True)
            if data['joint_receive_s'] not in seen:
                seen.add(data['joint_receive_s'])
                samples.append(data['q'])
        if len(samples) < 20 or any(max(row[j] for row in samples)-min(row[j] for row in samples)
                                    > .0005 for j in range(6)):
            raise RuntimeError('Fresh stationary samples not confirmed')

    def start_publisher(self, config):
        self.parameters()
        self.message = self.types[0]()
        self.message.joint_index = [1, 2, 3, 4, 5, 6]
        self.message.p_des = config['q_hold_rad']
        self.message.v_des = [0.]*6
        self.message.kp = config['kp']
        self.message.kd = config['kd']
        self.message.torque = config['ff_nm']
        self.publisher = self.node.create_publisher(self.types[0], '/control/move_mit', self.qos)
        deadline = time.monotonic()+self.timeout
        while self.publisher.get_subscription_count() < 1 and time.monotonic() < deadline:
            self.spin(.005)
        if self.publisher.get_subscription_count() < 1:
            raise RuntimeError('MIT publisher did not match driver')

    def publish(self, reference):
        if self._stop.is_set():
            raise RuntimeError('Manual stop latched before publish')
        if reference is not None:
            self.message.p_des, self.message.v_des = reference[:2]
            if len(reference) == 3:
                self.message.torque = reference[2]
        self.publisher.publish(self.message)

    def observe_stop(self, config):
        end = time.monotonic()+config['stop_timeout_s']
        samples = []
        seen = set()
        peak_error = [0.]*6
        while time.monotonic() < end:
            self.spin(.005)
            data = self.snapshot()
            status = data['status']
            if data['joint_age_s'] > config['feedback_timeout_s'] or data['status_age_s'] > config['status_timeout_s']:
                continue
            peak_error = [max(old, abs(actual-target)) for old, actual, target in
                          zip(peak_error, data['q'], config['q_hold_rad'])]
            if (status['mode_feedback'] != 1 or status['motion_status'] != 0
                    or status['err_status'] or status['arm_status']):
                samples.clear()
                continue
            if data['joint_receive_s'] not in seen:
                seen.add(data['joint_receive_s'])
                samples.append((data['joint_receive_s'], data['q']))
                samples = [x for x in samples if x[0] >= data['joint_receive_s']-.12]
            if len(samples) >= 15 and samples[-1][0]-samples[0][0] >= .1:
                span = [max(x[1][j] for x in samples)-min(x[1][j] for x in samples) for j in range(6)]
                if max(span) <= .0005:
                    return {'stationary_samples_observed': True, 'q_span_rad': span,
                            'final_q_rad': data['q'], 'peak_observed_error_rad': peak_error,
                            'note': 'ROS samples only, not independent physical safety verification'}
        return {'stationary_samples_observed': False, 'error': 'Stop observation timed out'}

    def close(self):
        self.node.destroy_node()
        if self.owns_context:
            self.rclpy.shutdown()
