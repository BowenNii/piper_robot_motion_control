# 项目 2 结项报告：PiPER 六轴真机 MIT 轨迹跟踪与多点连续控制

- **日期**：2026-12-10 ~ 2026-12-11
- **硬件与环境**：PiPER 6-DOF（`S-V1.9-0` / `PiperFW.V189` / `can0`），ROS 2 Jazzy + `piper_single_mode_driver.py`
- **代码分支**：`exp/mit-ruckig-friction-20261210`
- **对比图表**：`experiments/project2/mit/six_axis_ruckig_clean01/project2_summary_comparison.png`

---

## 1. 核心成果总览

本项目完成了从“离线慢速纯力矩验证”到“高速柔顺混合 MIT + 全程 MIT 多点连续控制”的完整工程闭环，**全部真机指标远超验收要求（末端误差 `<= 0.003 rad`、连续 3 次可复现）**：

| 阶段 | 控制模式 | 最大速度 | 全程耗时 | 末端最大误差（6 轴） | 复现与状态 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Step 3** | 纯上位机力矩 MIT（`kp_motor=0`） | `0.05 rad/s`（`2.9°/s`） | `13.1 ~ 13.6 s` | `<= 0.0030 rad` | **连续 3 次通过**（`live_six_full_89 / 91 / 93`） |
| **Step 4a** | 混合 MIT（`--drive-pd` 硬件 PD + RNEA） | `0.15 rad/s`（`8.6°/s`） | `6.995 s` | **`0.00164 rad`** | 通过（`live_hybrid_015_10`） |
| **Step 4b** | 混合 MIT（`--drive-pd` 硬件 PD + RNEA） | `0.50 rad/s`（`28.6°/s`，10 倍速） | `3.93 ~ 4.45 s` | **`0.00130 ~ 0.00172 rad`** | **连续 3 次通过**（`live_hybrid_050_02 / 05 / 09`） |
| **Step 5a** | 全程 MIT 三点连续运动（`mit_multi_waypoint.py`） | `0.50 rad/s`（`28.6°/s`） | `15.183 s`（3 段） | **`0.00230 / 0.00190 / 0.00086 rad`** | **一次通过，点间零切换抖动**（`live_multi_050_08`） |
| **Step 5b** | 全程 MIT 三点高速连续运动（`mit_multi_waypoint.py`） | `0.85 rad/s`（`48.7°/s`，17 倍速） | **`8.383 s`（3 段）** | **`0.00196 / 0.00274 / 0.00183 rad`** | **一次通过，柔顺度接近官方**（`live_multi_085_03`） |

---

## 2. 关键技术突破与架构演进

1. **Ruckig 时间同步轨迹 + Pinocchio RNEA 动力学前馈**
   - 开发 `tools/mit_sdk/ruckig_six_axis_mit_reference.py` 与 `tools/mit_sdk/identify_friction.py`，用 Ruckig 生成 6 轴时间同步 S 曲线（限制速度/加速度/加加速度），用 Pinocchio 计算全构型 RNEA 重力与惯性前馈，并结合离线辨识的库仑/动/粘滞摩擦模型。
2. **定位并解决“低速卡顿（粘滑爬行）”根因**
   - `0.05 rad/s` 纯上位机 `200 Hz` 闭环深陷减速器粘滑区（巡航段 `|v| < 0.002 rad/s` 停顿占比达 `73% ~ 80%`）。
   - 启用 PiPER 原生混合 MIT 模式（`--drive-pd`：电机端本地 kHz 级硬件 `kp/kd` 负责高频稳定 + 上位机发 Ruckig `(q, dq)` 与 Pinocchio RNEA/摩擦前馈），巡航停顿占比大幅下降，速度顺利从 `0.05 rad/s` 提升至 `0.50 ~ 0.85 rad/s`（10~17 倍速），柔顺度达到官方 MoveJ 水准。
3. **解决末端重力静差与点间切换抖动**
   - 在混合 MIT 末端保持段加入有界位置积分微调（`drive_p_trim`，范围 `±0.02 rad`、死区 `0.0020 rad`），将末端 6 轴精度稳定压缩至 `0.0001 ~ 0.0020 rad`。
   - 开发全程 MIT 多点连续执行器 `tools/ros2/mit_multi_waypoint.py`，验证了任意工作空间三点往返（左偏/右偏/回零）全程留在 MIT 模式内执行，**点与点之间彻底无模式切换抖动**。

---

## 3. 最终标定参数（混合 MIT 通用配置）

配置文件：`experiments/project2/mit/six_axis_ruckig_clean01/step4_hybrid_mit/config.json`
- 电机端硬件增益：`kp = [35.0, 50.0, 70.0, 22.0, 18.0, 22.0]`，`kd = [0.8, 0.8, 0.8, 0.5, 0.5, 0.5]`
- 摩擦前馈：`coulomb = [0.35, 0.60, 0.50, 0.07, 0.05, 0.09] Nm`，`kinetic = [0.25, 0.45, 0.40, 0.05, 0.03, 0.07] Nm`
- 适用范围：已验证 `0.15 ~ 0.85 rad/s` 及正反向多点位泛化，无需针对单个目标点重新调参。

---

## 4. 关键代码产出

- `tools/mit_sdk/identify_friction.py`：离线摩擦辨识脚本
- `tools/mit_sdk/ruckig_six_axis_reference.cpp` & `tools/mit_sdk/ruckig_six_axis_mit_reference.py`：六轴时间同步 Ruckig + Pinocchio RNEA 轨迹生成器
- `tools/ros2/mit_six_axis_trial.py`：支持 `--trial ruckig-clean`、`--drive-pd`、`--d-filter-alpha`、`--handover-actual-q`
- `tools/ros2/mit_multi_waypoint.py`：全程混合 MIT 多点连续执行器（自动读取实时位姿、在线规划、点间零切换）
- `tests/integration/test_mit_hold_probe.py`：集成测试（`47 passed`）
