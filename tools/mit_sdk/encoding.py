"""v189 MIT纯编码与量化工具；不导入SDK、不连接CAN、不发送指令。"""
import numpy as np
from reference import six

TORQUE_C = np.array([1., 1., 1., .813252, .813252, .813252])


def quantize(value, lo, hi, bits):
    """SDK截断编码的线性反解；越界拒绝，不偷偷夹限。不是固件标定。"""
    value = six(value, 'wire value')
    if np.any((value < lo) | (value > hi)):
        raise ValueError('MIT encoding range exceeded')
    levels = 2**bits-1
    return lo+np.floor((value-lo)*levels/(hi-lo))*(hi-lo)/levels


def nearest_torque_request(torque):
    """为SDK截断编码选择最近力矩码；只返回请求量，不发送、不做时间抖动。

    输入/输出为六轴Nm。先拒绝超范围的理想力矩，再选最近可用码，
    请求值取该码量化区间的内部点，避免浮点数落在截断边界。
    编码后的误差不超过半LSB；零仍不精确可表示，不承诺消除误差。
    """
    value = six(torque, 'torque')/TORQUE_C
    if np.any(abs(value) > 16):
        raise ValueError('MIT torque encoding range exceeded')
    step = 32/4095
    code = np.floor((value+16)/step+.5)
    request = np.where(code == 4095, 16., -16+(code+.25)*step)
    return request*TORQUE_C


def packet(target_q, target_v, total, measured_q, measured_v, K, B, location, wire=True,
           nearest_torque=False):
    """把同一总力矩分配给主机t_ff或底层PD+t_ff；仅返回数学参数。

    drive使用量化后的p/v/kp/kd计算补偿t_ff；drive_residual进一步用位置码补偿
    t_ff量化残差，参考轨迹本身不变。damping只把D项交给底层、P仍在主机，
    使在采样状态处的总力矩
    与旧主机控制律相符，再对t_ff编码。host严格模拟当前send_joint：
    v_des=kp=kd=0，t_ff=主机算出的总力矩。
    物理PD项按SDK文档的关节侧理想公式解释，另做c缩放敏感性算例。
    """
    if location not in ('host', 'drive', 'damping', 'drive_residual'):
        raise ValueError('Unknown PD location')
    q = six(target_q, 'target q')
    v = six(target_v, 'target v') if location != 'host' else np.zeros(6)
    kp = six(K, 'K') if location in ('drive', 'drive_residual') else np.zeros(6)
    kd = six(B, 'B') if location != 'host' else np.zeros(6)
    if location == 'drive_residual' and (not wire or np.any(kp <= 0)):
        raise ValueError('Residual allocation requires wire encoding and positive position gains')
    if wire:
        q, v = quantize(q, -12.5, 12.5, 16), quantize(v, -45, 45, 12)
        kp, kd = quantize(kp, 0, 500, 12), quantize(kd, -5, 5, 12)
        if location == 'drive_residual' and np.any(kp <= 0):
            raise ValueError('Position gain quantizes to zero; residual cannot be allocated')
    ff = six(total, 'total torque').copy()
    if location != 'host':
        ff -= kp*(q-six(measured_q, 'measured q'))+kd*(v-six(measured_v, 'measured v'))
    if wire:
        if nearest_torque:
            ff = nearest_torque_request(ff)
        ff = quantize(ff/TORQUE_C, -16, 16, 12)*TORQUE_C
        if location == 'drive_residual':
            # 先选t_ff码，再把残余力矩分配给p_des；不是修改参考或积分状态。
            # 位置码比力矩码更细，但这是一个不同于D-only的离线控制候选。
            residual = six(total, 'total torque')-(ff+kp*(q-measured_q)+kd*(v-measured_v))
            ideal_q = q+residual/kp
            step = 25/65535
            q = -12.5+np.floor((ideal_q+12.5)/step+.5)*step
            if np.any((q < -12.5) | (q > 12.5)):
                raise ValueError('Residual position allocation outside MIT encoding range')
    return dict(q=q, v=v, kp=kp, kd=kd, ff=ff)


def native_packet(controller, target_q, target_v, measured_q, measured_v, wire=True):
    """仅离线：底层PD请求按SDK截断规则反解，不做残差换算或重复主机PD。

    输入角度rad、速度rad/s，输出q/v/kp/kd/ff六轴数组。ff只有当前nle。
    正Kp对应的编码目标超出URDF时拒绝（例如零位J2编码为负值）。
    此公式须和真实SDK假发送逐字节对照；量化模型不是固件执行仿真。
    """
    request = controller.native_pd_request(target_q, target_v, measured_q, measured_v)
    result = {out: six(request[key], key) for out, key in
              [('q', 'p_des'), ('v', 'v_des'), ('kp', 'kp'), ('kd', 'kd'), ('ff', 't_ff')]}
    if wire:
        for field, lo, hi, bits in [('q', -12.5, 12.5, 16), ('v', -45, 45, 12),
                                    ('kp', 0, 500, 12), ('kd', -5, 5, 12)]:
            result[field] = quantize(result[field], lo, hi, bits)
        result['ff'] = quantize(result['ff']/TORQUE_C, -16, 16, 12)*TORQUE_C
    active = result['kp'] > 0
    if np.any(active & ((result['q'] < controller.lower) | (result['q'] > controller.upper))):
        raise ValueError('Active encoded position target outside URDF limits')
    return result


def sdk_request_from_packet(encoded):
    """离线反解码适配：为已经选定的码取量化区间内部SDK请求值。

    输入packet()返回的编码反解q/v/kp/kd/ff；输出公开move_mit五字段数组。
    不用反解值直接再次截断，避免浮点边界使编码少一位。取内部点不改变所选码，
    不是额外调增益；此工具不发送指令，必须由真实SDK假构帧再核对。
    """
    result = {}
    for source, target, lo, hi, bits, scale in [
            ('q', 'p_des', -12.5, 12.5, 16, np.ones(6)),
            ('v', 'v_des', -45, 45, 12, np.ones(6)),
            ('kp', 'kp', 0, 500, 12, np.ones(6)),
            ('kd', 'kd', -5, 5, 12, np.ones(6)),
            ('ff', 't_ff', -16, 16, 12, TORQUE_C)]:
        value = six(encoded[source], source)/scale
        levels = 2**bits-1
        code = np.rint((value-lo)*levels/(hi-lo))
        if np.any((code < 0) | (code > levels)):
            raise ValueError('Encoded field outside SDK range')
        decoded = lo+code*(hi-lo)/levels
        if not np.allclose(value, decoded, rtol=0, atol=1e-11):
            raise ValueError('Expected decoded integer-code values, not unquantized requests')
        result[target] = np.where(code == levels, hi, lo+(code+.25)*(hi-lo)/levels)*scale
    return result

