# Project 3 Final Report — 约束轨迹优化（SCvx 多连杆避障 + 摩擦感知动力学 TOPP-RA）

**日期**：2026-12-19  
**硬件平台**：AgileX PiPER 6-DOF 机械臂（闭合夹爪，固件 v189，ROS 2 Jazzy）  
**执行底座**：Project 2 常驻 200 Hz 混合 MIT 守护节点（[mit_daemon_node.py](../../tools/ros2/mit_daemon_node.py)，全程 MIT 零模式切换抖动）

---

## 1. 核心成果总览

![Project 3 Real-Hardware Summary](project3_real_hardware_summary.png)

Project 3 在 Project 1（运动学/IK）与 Project 2（RNEA/摩擦辨识 + 常驻混合 MIT）基础上，完成了**“空间避障路径优化（SCvx） + 动力学与摩擦约束时间参数化（TOPP-RA） + 200 Hz 全程 MIT 真机闭环验证”**，并同步将 TOPP-RA 核心求解器落地到 C++17 / Eigen3：

1. **Layer 1 — SCvx 多连杆障碍物避障（[scvx_avoidance.py](../../tools/project3/scvx_avoidance.py)）**：
   - 使用 Pinocchio 实时计算 `link3 / link5 / link6 / gripper_link` 四个连杆包络球的正运动学与位置雅可比 $J_p(q)$；
   - 将非凸的 3D 障碍物球体距离与桌面平面约束逐次线性化，在信赖域盒子内通过 L-BFGS-B 求解严格凸平滑+碰撞惩罚子问题，输出 $C^2$ 连续无碰撞样条。
2. **Layer 2 — 摩擦感知动力学 TOPP-RA（[toppra_solver.py](../../tools/project3/toppra_solver.py) & C++17 [trajectory_optimizer.cpp](../../core/src/optimization/trajectory_optimizer.cpp)）**：
   - 通过伪动能变换 $x(s) = \dot{s}^2, u(s) = \ddot{s}$，借助 Pinocchio CRBA 与 RNEA 将 6 轴强非线性动力学 + Project 2 实测动摩擦精确投影为严格线性约束：
     $$\tau(s) = a(s) u + b(s) x + c(s)$$
   - 采用**区间两端配点 2D Fourier-Motzkin 消元**实现精确后向可达集与前向求解（零重 LP 依赖，**C++17 版本 101 节点 6 轴求解耗时仅 `0.15 ms`**）；
   - 针对经典 Bang-Bang 时间最优在真机上的 Jerk 冲击与收尾延迟问题，引入**抗 Bang-Bang 平滑正则 + 精确可行集投影（`mode='smooth'`）**，100% 保持力矩硬约束同时大幅压低 Jerk。
3. **Layer 3 — 离线预检与常驻 MIT 真机执行**：
   - 扩展 [mit_daemon_node.py](../../tools/ros2/mit_daemon_node.py) 新增 `/mit/trajectory_file` 接口与热路径无阻塞异步日志（`--log-dir`），配合离线预检器校验 URDF 限位、首末静止、速度/力矩边界与碰撞净空。

---

## 2. 真机量化实验结果

配置文件：[config/project3_toppra_mit.json](../../config/project3_toppra_mit.json)（J3 软力矩削平红线 `5.40 Nm` = RNEA `5.00 Nm` + 动摩擦 `0.40 Nm`；硬件保护红线 `10.0 Nm`）。

### 2.1 实验 1：同路径三组真机消融（保守基线 vs 纯 Bang-Bang vs 平滑 TOPP-RA）

| 实验组 | 离线规划主运动 | 真机主运动耗时 | **真机端到端总耗时（含收尾）** | J1/J3 运动最大跟踪误差 | J1 运动 RMS 误差 | 最终六轴停稳精度 | J3 前馈 / 实测峰值 effort |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **1A 保守基线** | `1.900 s` | `1.900 s` | `3.340 s` | `0.0084 / 0.0147 rad` | `0.0040 rad` | `0.00015 ~ 0.00180 rad` | `4.87 / 6.67 Nm` |
| **1C 纯 Bang-Bang TOPP-RA** | `0.815 s` | `0.825 s` | `2.690 s` | `0.0165 / 0.0205 rad` | `0.0080 rad` | `0.00038 ~ 0.00233 rad` | `5.00 / 6.98 Nm` |
| **1B 平滑动力学 TOPP-RA（推荐）** | `1.055 s` | **`1.055 s`** | **`2.505 s`（全场最快）** | **`0.0113 / 0.0166 rad`** | **`0.0049 rad`（比 Bang-Bang 降 39%）** | **`0.00006 ~ 0.00125 rad`** | **`5.00 / 7.27 Nm`** |

**关键工程发现**：
- 相比保守基线，平滑动力学 TOPP-RA 在严格贴紧 J3 `5.00 Nm` RNEA 红线运行的前提下，主运动**提速 44.5%**，跟踪 RMS 误差几乎无恶化（J3 `0.0101 → 0.0104 rad`）；
- 相比纯时间最优 Bang-Bang，尽管纯 Bang-Bang 理论运动段更短（`0.825 s`），但加速度跳变激起更大跟踪滞后（J1 RMS `0.0080 rad`），导致末端收尾 `settle` 多耗时 `0.42 s`；**抗 Bang-Bang 平滑 TOPP-RA 端到端总耗时（`2.505 s`）反而比纯 Bang-Bang 更快**。

### 2.2 实验 2：SCvx 桌面障碍物避障连续穿越（含 555 mL 实景水瓶验证）

- **障碍物设置**：机械臂正前方 `x ≈ 23 cm, y = 0` 处放置垫高 555 mL 矿泉水瓶（瓶盖总高 `40.2 cm`）。
- **避障优化效果**：
  - 初始直线插值直接撞穿障碍区（最小净空 `-14.0 cm`）；
  - 经 12 轮 SCvx 迭代后，末端在 `y = 0` 处主动回缩并抬升至 `z = 46.7 ~ 49.4 cm`，实机以 **`6.5 ~ 9 cm`** 净空优雅掠过瓶盖上方。
- **真机执行指标**：
  - 主运动耗时 **`2.570 s`**（与离线理论 `2.575 s` 偏差仅 5 ms，比保守基线 `4.815 s` **提速 46.6%**）；
  - 最终六轴停稳精度 **`0.00000 ~ 0.00172 rad`**，J3 实测峰值 effort `6.72 Nm`，全程 MIT 无停顿、零切换抖动。

---

## 3. 软件工程与 CI 验证

- **Python 离线测试**：`tests/integration/test_mit_hold_probe.py` + `tests/integration/test_project3_toppra.py` 共 **50 项全绿**。
- **C++17 核心求解器**：[trajectory_optimizer.hpp](../../core/include/piper_control/optimization/trajectory_optimizer.hpp) / [trajectory_optimizer.cpp](../../core/src/optimization/trajectory_optimizer.cpp) 通过 [test_toppra_solver.cpp](../../tests/unit/test_toppra_solver.cpp) 验证（`-Wall -Wextra` 零警告，101 节点 6 轴求解耗时 **`152 μs`**），已接入 `.github/workflows/ci.yml`。
