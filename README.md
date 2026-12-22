# PiPER Robot Motion Control

C++17算法实现、Python数据分析、Pinocchio/Ruckig动力学轨迹规划、SCvx+TOPP-RA约束优化、无传感器GMO力控与PiPER六轴真机MIT控制全栈框架。
当前已全部真机结项：**Project1（运动学/IK）**、**Project2（动力学/摩擦辨识与常驻混合MIT）**、**Project3（SCvx避障 + 动力学TOPP-RA）** 与 **Project4（无传感器外力观测、碰撞保护、拖动示教与柔顺导纳控制）**。

## 项目状态

| 项目 | 内容 | 当前状态 |
| --- | --- | --- |
| Project1 | FK、Jacobian、数值IK、时间参数化、真机位置执行与反馈分析 | **已完成**：四阶段实验和收尾报告归档（`v1.0.0`） |
| Project2 | 动力学建模（Pinocchio RNEA）、摩擦辨识、Ruckig时间同步与真机MIT控制 | **已完成**：混合MIT `0.50 rad/s` 3次复现、全程MIT多点 `0.85 rad/s` 零抖动（`v2.0.0`），详见[结项报告](experiments/project2/PROJECT2_FINAL_REPORT_2026-12-11.md) |
| Project3 | 约束轨迹优化（SCvx多连杆避障 + 摩擦感知动力学TOPP-RA + C++17核心求解器） | **已完成**：真机三组消融（提速 `44.5%`、抗Bang-Bang降J1 RMS误差 `39%`）与三水瓶穿桩搬牛奶验证，C++17核心 `0.15 ms` 求解（`v3.0.0`），详见[结项报告](experiments/project3/PROJECT3_FINAL_REPORT_2026-12-19.md) |
| Project4 | 无传感器外力观测（GMO）、碰撞保护、零力拖动示教与柔顺导纳控制 | **已完成**：GMO盲测称出 `279.7 g` 牛奶、碰撞保护（`29.9 s` 零误报、`7.9 N` 轻碰即停）、零力拖动（`0.5 N` 悬停 + `23.7 s` 回放）与软/硬导纳回弹，C++17零堆分配核心 `46 ns/tick`（`v4.0.0`），详见[结项报告](experiments/project4/PROJECT4_FINAL_REPORT_2026-12-20.md) |
| 专题 1（SysID） | 脱离MoveJ、不拆机从零黑盒动力学与摩擦联合辨识（傅里叶激励 + IDIM-WLS） | **已完成**：零先验质量辨识 36 基惯性+12 摩擦参数，独立验证集力矩 RMSE 较官方 URDF 降 **`65.28%`**（`0.334 → 0.116 Nm`），真机闭环跟踪误差再降 **`19.4%`**（`v4.1.0`），详见[专题报告](experiments/sysid/SYSID_FINAL_REPORT_2026-12-22.md) |
| 专题 2（C++17 RT） | 原生 C++17 + ROS 2 `rclcpp` 200 Hz 实时 MIT 控制器与抖动对比评测 | **已完成**：独立 ROS 线程 + `clock_nanosleep(TIMER_ABSTIME)` 零堆分配热环，实测平均周期 **`4999.99 μs`**，P99 抖动较 Python `rclpy` 降 **`89.33%`**（`580 → 61.9 μs`），热环计算仅 **`34.2 μs`**（`v4.2.0`），详见[实时报告](experiments/rt_cpp/RT_CPP_REPORT_2026-12-22.md) |
| Project5 | 无传感器笛卡尔空间混合力位控制（Z 轴恒力贴面擦拭 + 3D 碰壁自动爬阶梯 + C++17 DLS-CLIK） | **已完成**：纯电流 GMO + 一阶纯阻尼导纳在硬桌面实现 **`4.86 N`**（目标 `5.0 N`、`1.07 N` RMSE）恒力擦拭与 **`1.67 mm`** XY 精度，侧碰直角书本自动爬升 **`17.3 mm`** 翻上书皮并往复随形，C++17 DLS-CLIK 仅 **`222 ns/tick`**（`v5.0.0`），详见[结项报告](experiments/project5/PROJECT5_FINAL_REPORT_2026-12-22.md) |

### Project5 真机核心成果：无传感器笛卡尔混合力位控制与 3D 自动爬书本（`v5.0.0`）

![Project5 3D Step-Climbing Wipe](experiments/project5/project5_hybrid_wipe_summary.png)

- **工业级任务空间力/位解耦**（[mit_hybrid_wipe_daemon.py](tools/project5/mit_hybrid_wipe_daemon.py) / [hybrid_force_position.cpp](core/src/control/hybrid_force_position.cpp)）：XY 平面与 3D 姿态由 6-DOF 阻尼最小二乘 CLIK（C++17 仅 `222 ns/tick`）闭环跟踪；Z 轴采用对硬桌面无条件稳定的一阶纯阻尼导纳恒力控制（实测均值 `4.86 N`、`1.07 N` RMSE）。
- **3D 切向碰壁自动爬阶梯**：实时监测水平切向力 $F_{xy}$，侧碰 90° 书本直角边缘时自动降速 XY 并主动抬升 Z 轴 `17.3 mm` 翻上书皮继续恒力擦拭，滑下后自动贴回桌面、回程再次自动爬升！

### 专题 2：C++17 `rclcpp` 200 Hz 实时 MIT 节点真机抖动对比（`v4.2.0`）

![Python vs C++17 200 Hz Real-Hardware Jitter](experiments/rt_cpp/python_vs_cpp_jitter_comparison.png)

- **原生 C++17 实时节点**（[rt_mit_controller.cpp](apps/rt_mit_node/src/rt_mit_controller.cpp)）：独立 `SingleThreadedExecutor` 通信线程 + `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` 200 Hz 控制线程，热环零堆内存分配、零磁盘 I/O，直接链接 `core/` 控制库（`-O3 -Wall -Wextra` 零警告）。
- **同轨迹真机实测对比**（[compare_python_vs_cpp_jitter.py](tools/rt_benchmark/compare_python_vs_cpp_jitter.py)）：平均抖动 `108.6 → 8.2 μs`（收窄 **13.2 倍**），P99 抖动 `580.0 → 61.9 μs`（**-89.3%**），最坏最大抖动 `870.0 → 115.0 μs`（**-86.8%**）。

### 专题 1：脱离 MoveJ 的从零黑盒动力学与摩擦辨识（`v4.1.0`）

![Black-Box SysID Closed-Loop Tracking](experiments/sysid/sysid_closed_loop_comparison.png)

- **全程零先验闭环验证**（[exciting_trajectory.py](tools/sysid/exciting_trajectory.py) / [mit_blind_collector.py](tools/sysid/mit_blind_collector.py) / [identify_dynamics.py](tools/sysid/identify_dynamics.py)）：仅利用 URDF 运动学尺寸构造最小惯性参数回归矩阵（`κ = 24.29`），在真机盲采数据上通过零相位滤波 + IDIM-WLS 辨识 48 维基参数，独立验证集 RMSE 降 **65.3%**，真机闭环 RMS 跟踪误差降至 **`6.03 mrad`**（较零前馈降 **54.0%**，较官方标称 URDF 再降 **19.4%**）。

### Project4 真机核心成果

![Project4 Real-Hardware Summary](experiments/project4/project4_real_hardware_summary.png)

- **200 Hz 进程内 Pinocchio 多模式力控守护节点**（[mit_force_daemon.py](tools/project4/mit_force_daemon.py)）：单拍动力学与 GMO 计算仅 `9.1 μs`，一套节点在线无抖动切换 `hold` / `collision_demo` / `drag`（含虚拟关节软限位墙） / `playback` / `admittance:soft|stiff`。
- **C++17 / Eigen3 零堆分配核心落地**：[joint_impedance.cpp](core/src/control/joint_impedance.cpp)（GMO + 导纳控制器，单拍 `46 ns`，接入 GitHub Actions CI）。

### Project3 真机核心成果

![Project3 Real-Hardware Summary](experiments/project3/project3_real_hardware_summary.png)

- **双层解耦优化框架**：Layer 1 [scvx_avoidance.py](tools/project3/scvx_avoidance.py)（Pinocchio 多连杆雅可比逐次凸化避障）+ Layer 2 [toppra_solver.py](tools/project3/toppra_solver.py)（精确区间配点 Fourier-Motzkin 摩擦感知动力学 TOPP-RA 与抗 Bang-Bang 平滑正则）。
- **C++17 / Eigen3 核心求解器落地**：[trajectory_optimizer.cpp](core/src/optimization/trajectory_optimizer.cpp)（101 节点 6 轴动力学求解 `152 μs`，接入 GitHub Actions CI）。
- **常驻 MIT 无缝执行**：[mit_daemon_node.py](tools/ros2/mit_daemon_node.py) 新增 `/mit/trajectory_file` 预优化轨迹播放与异步日志记录，实机验证力矩红线削平与桌面障碍物连续丝滑绕行。

### Project2 真机核心成果

![Project2 MIT Control Progression](experiments/project2/mit/six_axis_ruckig_clean01/project2_summary_comparison.png)

- **常驻全程 MIT 守护节点**（[tools/ros2/mit_daemon_node.py](tools/ros2/mit_daemon_node.py)）：200 Hz 混合 MIT（电机本地 kHz 级硬件 `kp/kd` + 上位机 Ruckig `(q, dq)` + Pinocchio RNEA/摩擦前馈），后台线程异步在线规划，到位后原地 MIT 保持（零模式切换抖动），仅在安全护栏触发异常或退出时强制切 MoveJ 原地锁死。
- **标准标定配置**：[config/project2_hybrid_mit.json](config/project2_hybrid_mit.json)（已真机验证 `0.15 ~ 0.85 rad/s` 多点泛化，末端精度 `0.0001 ~ 0.0020 rad`）。

详见[实现状态与边界](docs/PROJECT_STATUS.md)。MATLAB数值原型通过测试，不代表同名C++模块或真机功能已经实现。

## 目录与依赖

```text
core/          通用C++算法，不依赖ROS、HAL或实验文件读写
hal/           CAN字节解码与离线帧组装，不直接控制机械臂
apps/          程序入口，组合算法、HAL和实验I/O
tools/         ROS适配、日志缓冲、离线导出
MATLAB/        独立验算、数值/符号算法、实验绘图与测试
analysis/      Python正式分析、Project2离线原型、绘图与测试
models/        agx_arm、agx_gripper分类资源，assemblies组合模型及来源追溯说明
experiments/   正式实验数据、结果、报告
tests/         C++与Python测试，硬件测试不自动执行
config/        显式读取的离线分析JSON，不是硬件运行配置
docs/          跨实验技术说明
templates/     实验文档模板，MATLAB/template另放代码模板
build/         本地生成目录，已忽略，不提交
```

依赖方向：`apps → core / hal / experiment_io`，ROS适配位于`tools/ros2`。当前C++模型使用源于URDF的标称常量，编辑URDF不会自动同步C++；修改模型必须做跨语言复核。模型入口、夹爪与历史兼容说明见[models/README.md](models/README.md)。

## 环境

- CMake ≥3.21、Ninja、C++17编译器、Eigen3。
- Python ≥3.10：默认离线Python测试，不需要ROS。
- Python科学计算依赖/环境配置见[分析入口](analysis/README.md)；Project1数据预设需要NumPy/SciPy/Matplotlib。
- MATLAB：本机验证R2024b；优化/符号测试缺少工具箱时明确SKIP。
- ROS2 Jazzy：只在使用ROS适配工具时需要，基础构建与CTest不连接机器人。

Ubuntu可按需安装：`sudo apt install build-essential cmake ninja-build libeigen3-dev python3`，本次不自动执行安装。

## 日常构建与测试

在仓库根目录运行：

```bash
cmake --preset debug
cmake --build --preset debug-build
ctest --preset debug-test
```

默认构建Project1和离线测试，不构建未完成的Project2～4示例，不注册真机动作或自动使能。

带34段保留数据的收尾核查：

```bash
cmake --preset project1
cmake --build --preset project1-build
ctest --preset project1-test
```

使用独立`build/project1`。数据缺失明确失败，不以跳过代替通过。发布构建对应`release`、`release-build`、`release-test`。
编译数据库在`build/<preset>/compile_commands.json`。目前没有install打包规则。

| CMake开关 | 默认 | 用途 |
| --- | --- | --- |
| `BUILD_TESTING` | ON | 构建/注册离线测试 |
| `PIPER_ENABLE_OFFLINE_PYTHON_TESTS` | ON | 纯Python假节点、保护与配置测试，不启动ROS |
| `PIPER_ENABLE_EXPERIMENT_DATA_TESTS` | OFF | 数据回归，project1预设显式ON |
| `PIPER_ENABLE_ANALYSIS_TESTS` | OFF | NumPy/SciPy分析及动力学测试，project1预设ON |
| `PIPER_BUILD_PLACEHOLDER_APPS` | OFF | 可选编译未完成历史示例，不代表对应任务已实现 |

机器专属覆盖放`CMakeUserPresets.json`，不提交。VS Code的本地任务与离线IK调试已配置在`.vscode`，该目录仍按现有规则忽略；共享构建以CMake预设为准。调试需要C/C++扩展及GDB。

## Project1使用入口

先读[实验索引](experiments/project1/README.md)与[最终收尾报告](experiments/project1/2026-10-27_movej_repeat/project1_closeout/REPORT.md)。
四阶段为静态FK、动态FK、精简离线IK和最终真机验证。

```bash
./build/debug/ik_trajectory_validation
```

以上只读离线验证，不连接机器人、不写文件。导出必须指定不存在的文件：

```bash
./build/debug/ik_trajectory_validation /tmp/piper_ik_new.csv 10
```

ROS适配限制见[工具索引](tools/ros2/README.md)。历史`--wide-preview`、`--relative-target`、`--endpoint-joint-target`不是当前C++ CLI支持的功能。

## Python分析与MATLAB基准

Project1四阶段分析见[Python入口](analysis/README.md)。Project2当前阅读只需[精简索引](experiments/project2/README.md)，不用通读历史探索脚本。
Python代码按数学、模型、运动学、动力学、辨识、控制、信号、验证、读写、绘图和实验组织分层，见[工程结构](analysis/ARCHITECTURE.md)。
已有结果位于`experiments/project1/2026-10-27_movej_repeat/project1_closeout/python/`，不覆盖原MATLAB结果。

```bash
.venv-analysis/bin/python analysis/scripts/view_project1.py 9
.venv-analysis/bin/python -m unittest discover -s analysis/tests -v
```

生成新分析使用`analysis/scripts/analyze_project1.py --output <不存在的新目录>`。
Project2旧合成演示与消融入口已删除；保留MIT测试、J5离线调参和Pinocchio交叉验证。原始实验记录不删。

以下MATLAB入口用于历史复现/可选验算，不再是后续实验分析的前置条件：

```matlab
addpath('/home/nbw/piper_robot_motion_control/MATLAB'); % 换成实际仓库路径
results = run_all_tests(false); % 数值与保留数据测试
% run_all_tests(true) 额外测试符号模块，缺少工具箱标注SKIP
```

进入`MATLAB/experiments/project1/2026-10-27_movej_repeat`，运行`view_project1_figure(2)`即可打开可读数值的路径图，不必重跑分析。

`analyze_today`默认读取[分析JSON](config/project1_analysis.json)。容差null表示未设任务验收要求，不代表零误差；显式cfg参数覆盖默认JSON。配置只影响重新分析，不影响真机增益、速度、限位或停止，详见[配置说明](config/README.md)。已有结果拒绝覆盖。

## 历史与复现边界

当前工作树没有`archives`目录。历史内容曾在整理时移出，但不能再宣称仍可从本仓库恢复；恢复需要独立备份。四阶段正式数据与报告仍保留。

旧解码对照已保存于正式结果的`decode_comparison.csv`。重新导出可用`--output-dir`指定新目录，默认读取保存的对照表，不依赖缺失归档；缺少旧统计时明确写NaN，不伪造数据。参见[实验说明](experiments/project1/2026-10-27_movej_repeat/README.md)。

## 技术文档与限制

- [POE数值IK](docs/ik_methods.md)
- [DH推导（未完成草稿）](docs/piper_dh_derivation.md)
- [CAN解码与组装](hal/README.md)
- [MATLAB数学约定](MATLAB/README.md)

反馈角回算、厂家内部位姿和模型一致性不是独立外部精度。TCP、带载、全工作区、抓取和硬实时需要单独验证。软件门控不等于硬件急停，离线测试通过不是安全放行。

收尾后先核对`git status`和差异，再决定提交或打标签。本配置不自动提交、推送或操作真机。
