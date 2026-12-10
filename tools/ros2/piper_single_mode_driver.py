#!/usr/bin/env python3
"""启动实验用 PiPER ROS 节点，仅改变六轴 MIT 指令组的模式请求次数。"""

import argparse
from collections import deque
import json
import math
from pathlib import Path
import time

import rclpy
from agx_arm_ctrl.agx_arm_ctrl_single_node import AgxArmRosNode
from rcl_interfaces.msg import ParameterDescriptor
from std_srvs.srv import Trigger


class TxTrace:
    """记录进入 SocketCAN send() 的控制帧，不在控制回调里写磁盘。"""

    def __init__(self, output):
        self.output = output
        # 200 Hz × 6 轴，保留约 20 秒控制帧，覆盖一次 12 秒起步诊断。
        self.pending = deque(maxlen=24000)
        self.sequence = 0

    def attach(self, bus):
        send = bus.send

        def recorded_send(message, *args, **kwargs):
            identifier = message.arbitration_id
            if not (0x150 <= identifier <= 0x15f or identifier == 0x471):
                return send(message, *args, **kwargs)
            self.sequence += 1
            sample = {'sequence': self.sequence, 'can_id': identifier,
                      'data_hex': message.data.hex(), 'send_start_epoch_ns': time.time_ns()}
            try:
                result = send(message, *args, **kwargs)
            except Exception as exc:
                sample['send_error'] = f'{type(exc).__name__}: {exc}'
                raise
            else:
                sample['send_error'] = None
                return result
            finally:
                sample['send_return_epoch_ns'] = time.time_ns()
                self.pending.append(sample)

        bus.send = recorded_send

    def flush(self):
        """写出待保存帧，返回成功写入的条数。"""
        count = len(self.pending)
        self.output.writelines(json.dumps(sample) + '\n' for sample in self.pending)
        self.output.flush()
        self.pending.clear()
        return count


class SingleModePiper(AgxArmRosNode):
    """沿用原节点的通信、MoveJ、门控和紧急保持服务。"""

    def __init__(self, trace=None):
        super().__init__()
        self.declare_parameter('mit_single_mode_request', True, ParameterDescriptor(read_only=True))
        self._mit_entry_requested = False
        self.tx_trace = trace
        if trace is not None:
            trace.attach(self.agx_arm._ctx.get_comm().send_bus)
            self.create_service(Trigger, 'mit_tx_trace/flush', self._flush_tx_trace)

    def _flush_tx_trace(self, request, response):
        try:
            count = self.tx_trace.flush()
        except OSError as exc:
            response.message = str(exc)
        else:
            response.success = True
            response.message = f'Saved {count} CAN send attempts'
        return response

    def _control_gate_callback(self, request, response):
        response = super()._control_gate_callback(request, response)
        if not request.data:
            self._mit_entry_requested = False
        return response

    def _move_mit_callback(self, msg):
        """输入一组六轴 MoveMITMsg。一次开门控内只在首次进入时请求 MIT。"""
        if not self._check_can_control():
            return
        channels = (msg.p_des, msg.v_des, msg.kp, msg.kd, msg.torque)
        if list(msg.joint_index) != list(range(1, 7)) or any(
                len(values) != 6 or not all(math.isfinite(value) for value in values)
                for values in channels):
            self.get_logger().error('Single-mode MIT requires one finite command for each of J1–J6')
            return

        sdk = self.agx_arm
        previous_auto = sdk.get_auto_set_motion_mode_enabled()
        try:
            if not self._mit_entry_requested or not self.is_mit_mode:
                sdk.set_motion_mode('mit')
                self._mit_entry_requested = True
            sdk.set_auto_set_motion_mode_enabled(False)
            super()._move_mit_callback(msg)
        except Exception as exc:
            # 部分帧可能已到达，关闭门控并让试验客户端走原有中止服务。
            self.control_enabled = False
            self.get_logger().error(f'MIT group failed, external control gate closed: {exc}')
        finally:
            sdk.set_auto_set_motion_mode_enabled(previous_auto)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tx-trace', type=Path, help='新建控制帧发送记录 JSONL')
    args, ros_args = parser.parse_known_args()
    if args.tx_trace is None:
        spin_driver(ros_args)
    else:
        with args.tx_trace.open('x') as output:
            spin_driver(ros_args, TxTrace(output))


def spin_driver(ros_args, trace=None):
    rclpy.init(args=ros_args)
    node = None
    try:
        node = SingleModePiper(trace)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if trace is not None:
            trace.flush()


if __name__ == '__main__':
    main()
