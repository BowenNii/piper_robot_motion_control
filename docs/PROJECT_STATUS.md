# 实现状态与下一阶段边界

更新日期：2026-12-20。区分目录框架、代码实现、软件测试和真机验证。

## Project1已有成果

- C++ SO(3)/SE(3)、POE FK、Jacobian、奇异性指标与四种数值IK。
- 时间缩放、轨迹CSV、离线检查及MATLAB交叉复核。
- CAN解码、按周期组装与原始文件摘要检查。
- 34段单轴/六轴ABC执行记录，空间路径、关节跟随、响应与误差分析。

报告中的末端路径是反馈角回算的link6路径。未完成TCP外部标定、绝对精度认证、抓取成功率和硬实时验证，参见[收尾报告](../experiments/project1/2026-10-27_movej_repeat/project1_closeout/REPORT.md)。

## Project2已有成果（2026-12-11 真机结项）

- 离线摩擦辨识（`SDK effort - Pinocchio RNEA`）与六轴时间同步 Ruckig + Pinocchio RNEA 轨迹生成。
- 纯上位机 MIT（`0.05 rad/s`）真机连续 3 次达标（`<= 0.003 rad`）；混合 MIT（`--drive-pd` 电机本地硬件 PD + RNEA，[config/project2_hybrid_mit.json](../config/project2_hybrid_mit.json)）真机 `0.50 rad/s` 连续 3 次达标（末端误差 `0.0001 ~ 0.0017 rad`）。
- 全程 MIT 多点连续执行器（[mit_multi_waypoint.py](../tools/ros2/mit_multi_waypoint.py)）与常驻 MIT 守护节点（[mit_daemon_node.py](../tools/ros2/mit_daemon_node.py)）真机验证通过（`0.85 rad/s` 三点连续 8.38 s，点间与终点零切换抖动，异常自动切 MoveJ 锁死），详见[Project2 结项报告](../experiments/project2/PROJECT2_FINAL_REPORT_2026-12-11.md)。

## 未完成范围

| 范围 | 当前情况 | 下一步 |
| --- | --- | --- |
| 动力学/RNEA/CRBA & MIT控制 | **Project2 已真机结项**（含常驻混合MIT守护节点与47项离线测试） | 可选：底层驱动增加 100 ms 心跳看门狗 |
| C++约束优化 | **Project3 已真机结项**（SCvx避障 + 摩擦感知TOPP-RA真机验证通过；C++17 Eigen3核心求解器 `0.15 ms` 接入CI） | 推进 Project4 无传感器外力观测与柔顺控制 |
| C++力感知/阻抗 | **Project4 已真机结项**（无传感器GMO + 碰撞保护 + 零力拖动回放 + 柔顺导纳控制真机验证通过；C++17零堆分配核心 `46 ns/tick` 接入CI） | 进阶专题：脱离MoveJ黑盒辨识 + C++17实时控制节点 |
| MATLAB动力学/控制/优化 | 有数值原型与软件测试 | 不等于C++同名功能完成或可真机部署 |
| Python分析/动力学 | Project1分析保留；Project2仅保留Pinocchio交叉验证和通用算法，旧实验入口已清理 | Project2用MATLAB交互仿真；真机辨识与控制未验证 |
| 视觉抓取 | 未纳入本轮验收 | 相机/TCP标定、任务容差与重复抓取 |

预留应用默认不构建。不把空源文件可编译、CTest通过或模块名称存在解释为对应项目完成。

## 数据与验证

正式实验保留四阶段。历史归档目录当前不在工作树中，不承诺可恢复。34段原始记录和修正解码保留，旧解码统计的对照表也在正式结果中。

C++和纯Python离线测试由CTest运行；project1预设额外核查实验数据。MATLAB另行运行，未测试或跳过不能写成通过。自动配置不注册真机动作。

## 本次收尾核查

2026-10-30：Debug配置构建与25项CTest通过，独立Project1配置构建与26项CTest通过；MATLAB `run_all_tests(false)`的16组通过。Release已配置检查，未在本轮另行完整编译测试；符号测试未在本轮执行。

清单保存的原绝对路径不改写；分析和保留数据测试按当前仓库重定位。配置JSON、CMake预设、本地任务与入口链接已检查。未发送真机指令，未自动提交或推送。

2026-10-31：Project1四阶段Python迁移完成并生成结果；主实验37个数值字段及历史88个数值字段对照通过。
Python单元测试16项、迁移测试5项通过，Project1 CTest共28/28通过。
Project2 Python离线数值基础通过MATLAB基准及物理一致性验证，但未完成真机辨识与模型控制。
详见[迁移核查报告](../analysis/MIGRATION_REPORT.md)。

2026-10-31后续工程化：Python按职责分类，实验流程、算法、读写和绘图分离；旧导入兼容。
24项Python单元/结构测试、5项迁移核查、2项端到端回归通过；Project1 CTest共29/29通过。
对照首轮Python的17份结果CSV与44份数值NPZ一致，正式结果和原始数据未覆盖，详见[重构核查](../analysis/REFACTOR_REPORT.md)。
