"""发送端停止锁存原语；本模块不导入ROS、SDK，不打开CAN。

只保证使用此对象的发送入口不会在停止完成后继续发送。不能撤回在途消息，
不能阻止其他发布者，也不是硬件看门狗。阻塞的传输调用仍可能使停止完成延迟。
真实驱动适配、反馈监控、限幅及现场停止效果尚需独立实现和验证。
"""
from threading import Event, Lock


class InterlockedSender:
    """将单一发送入口与不可自动解除的停止锁存串行化。

    Args:
        send: 测试或传输回调send(payload)。本模块不提供真实发送回调。
        close_gate: 阻止驱动后续控制话题的回调。
        hold: 请求当前位置保持的回调，不是失能、reset或回零。

    request_stop只锁存本发送端；finish_stop尝试关门控和保持，并分别记录结果。
    回调不抛异常仅表示调用返回，不能宣称机械臂已停止。
    """

    def __init__(self, send, close_gate, hold):
        if not all(callable(f) for f in (send, close_gate, hold)):
            raise TypeError('All transport callbacks must be callable')
        self._send = send
        self._close_gate = close_gate
        self._hold = hold
        self._stopped = Event()
        self._lock = Lock()
        self._report = None

    @property
    def stopped(self):
        """是否已锁存本发送端；不代表机器人已停止。"""
        return self._stopped.is_set()

    def request_stop(self):
        """立即锁存停止；不能取消已经进入传输回调的那一次发送。"""
        self._stopped.set()

    def send(self, payload):
        """未停止时串行调用传输；已锁存时返回False，不调用传输。

        传输异常会先锁存停止再向上传播；调用者仍须执行finish_stop。
        """
        with self._lock:
            if self._stopped.is_set():
                return False
            try:
                self._send(payload)
            except BaseException:
                self.request_stop()
                raise
            return True

    def finish_stop(self):
        """锁存、等待在途发送结束，然后依次尝试关门控、请求保持。

        任一回调失败仍尝试另一个。重复调用不自动重试、不解除锁存。
        阻塞的发送或服务可使本函数阻塞；真实适配器必须另设超时。
        """
        self.request_stop()
        with self._lock:
            if self._report is None:
                self._report = {'sender_latched': True,
                                'physical_stop_verified': False}
                for name, callback in (('close_gate', self._close_gate),
                                       ('hold_request', self._hold)):
                    try:
                        callback()
                    except Exception as exc:
                        self._report[name] = {'returned': False,
                                              'error': f'{type(exc).__name__}: {exc}'}
                    else:
                        self._report[name] = {'returned': True, 'error': None}
            return {key: value.copy() if isinstance(value, dict) else value
                    for key, value in self._report.items()}
