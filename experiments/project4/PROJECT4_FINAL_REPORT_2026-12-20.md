# Project 4 Final Report — 无传感器外力观测（GMO）、碰撞保护、零力拖动示教与柔顺导纳控制

**日期**：2026-12-20  
**硬件平台**：AgileX PiPER 6-DOF 机械臂（无外接六维力传感器，固件 v189，ROS 2 Jazzy）  
**执行架构**：200 Hz 进程内 Pinocchio 4.1.0（`9.1 μs/tick`）+ 混合 MIT 电机 kHz 硬件内环（[mit_force_daemon.py](../../tools/project4/mit_force_daemon.py)）

---

## 1. 核心成果总览

![Project 4 Real-Hardware Summary](project4_real_hardware_summary.png)

Project 4 在不安装任何外部六维力传感器的条件下，基于 Project 2 动力学/摩擦标定与 Project 3 真机日志，实现了完整的**无传感器力感知与人机柔顺交互闭环**，并同步将核心算法以**零动态堆分配 C++17 / Eigen3** 落地进 CI：

1. **无传感器广义动量观测器（GMO，[momentum_observer.py](../../tools/project4/momentum_observer.py)）**：
   - 基于广义动量 $p = M(q)\dot{q}$ 与能量守恒恒等式 $\dot{M} = C + C^T$ 构造一阶低通外力观测残差（彻底消除 $\ddot{q}$ 微分噪声）；
   - 通过阻尼雅可比转置伪逆 $\hat{F}_{\text{ext}} = (J_p J_p^T + \lambda^2 I)^{-1} J_p r$ 实时映射为末端 3D 外力；
   - **离线回放盲测称重验证**（[gmo_offline_calibration.png](gmo_offline_calibration.png)）：在 Project 3 真机日志上，空载穿桩均值 $F_z = -0.13\text{ N}$，携带 250 mL 牛奶时观测到 $F_z = -2.88\text{ N}$，**无传感器反算牛奶质量 `279.7 g`**！
2. **Demo 1｜碰撞检测与安全软停（`collision_demo`）**：
   - 200 Hz 实时运行 GMO 碰撞检测（3 帧去抖 `15 ms`），正常往复摆动 **`29.86 s`（5 个完整周期）零误报**；
   - 人手轻挡侧向仅 **`7.92 N`**（`J1 = -1.28 Nm`，低于 0.8 kg 轻阻力）即毫秒级触发安全停稳。
3. **Demo 2｜重力+摩擦补偿零力拖动示教 + 一键回放（`drag` / `playback`）**：
   - `kp = 0` + 轻阻尼 `kd_drag` + 标定重力 + `72%` 动摩擦助力（留 `28%` 被动静摩擦实现松手原地悬停，实测悬停残差仅 **`0.5 N`**）+ **虚拟关节软限位墙**（离 URDF 限位 `< 0.12 rad` 自动产生柔和弹簧回推力）；
   - 自动 20 Hz 录制手教轨迹，一键拟合平滑样条并实时 200 Hz RNEA 前馈精准复现 **`23.66 s`（4737 帧）** 六轴手教动作。
4. **Demo 3｜可编程刚度柔顺导纳控制（`admittance:soft` / `stiff`）**：
   - 外环采用虚拟质量-阻尼-弹簧方程 $M_d\ddot{q}_c + D_d\dot{q}_c + K_d(q_c - q_{\text{eq}}) = \text{deadband}(\hat{\tau}_{\text{ext}})$，输出平滑目标位置喂给电机本地 kHz 高刚度硬件 PD 内环（有效碾压谐波减速器静摩擦并规避上位机 200 Hz 带宽墙）；
   - 真机实测对比：`soft`（$K_d=4\text{ Nm/rad}$）轻推 `13.8 N` 丝滑让位 `0.35 rad` 并无超调回弹；`stiff`（$K_d=18\text{ Nm/rad}$）需 `21.45 N` 推力，手感紧实回弹干脆。

---

## 2. 真机量化指标汇总

| 验证项 | 核心实测数据 | 对应日志 / 图表 |
| --- | --- | --- |
| **GMO 无传感器负载盲测** | 空载 `Fz = -0.13 N` vs 携奶 `Fz = -2.88 N` → 反算质量 **`279.7 g`** | [gmo_offline_calibration.png](gmo_offline_calibration.png) |
| **碰撞保护（零误报 + 灵敏度）** | 连续摆动 `29.86 s` 零误报；人手轻挡 **`7.92 N`**（`J1=-1.28 Nm`）瞬间停稳 | [project4_real_hardware_summary.png](project4_real_hardware_summary.png) |
| **零力拖动 + 轨迹回放** | 悬停外力残差 **`0.5 N`**；完整复现 **`23.66 s`（4737 帧）** 六轴手教曲线 | [project4_real_hardware_summary.png](project4_real_hardware_summary.png) |
| **柔顺导纳（软 vs 硬刚度）** | Soft 峰值推力 `13.8 N`（让位 `0.35 rad`）vs Stiff 峰值推力 `21.45 N`，松手精准回零 | [project4_real_hardware_summary.png](project4_real_hardware_summary.png) |

---

## 3. 软件工程与 C++17 落地

- **C++17 / Eigen3 零堆分配核心**：[joint_impedance.hpp](../../core/include/piper_control/control/joint_impedance.hpp) & [joint_impedance.cpp](../../core/src/control/joint_impedance.cpp)（固定维度 `Matrix<double,6,1>`，热路径零 `malloc`，GMO 单拍仅 **`46 ns`**）。
- **CI 全绿回归**：Python 53 项离线测试 + C++17 TOPP-RA + C++17 GMO/Admittance 单元测试（`-Wall -Wextra` 零警告），见 [.github/workflows/ci.yml](../../.github/workflows/ci.yml)。
