# Special Topic 2 — C++17 + ROS 2 `rclcpp` 200 Hz Real-Time MIT Controller Report

**Date**: 2026-12-22  
**Branch**: `feat/cpp-realtime-mit-node`  
**Hardware**: AgileX PiPER 6-DOF Manipulator (1 Mbps CAN, FW `S-V1.8-9`, Ubuntu 24.04 + ROS 2 Jazzy)

---

## 1. Engineering Motivation

In Python (`rclpy`) control loops running at 200 Hz (`5000 μs` period), GIL contention, garbage collection pauses, and `time.sleep()` relative-drift scheduling routinely introduce `300–900 μs` of control-period jitter. In high-gain MIT impedance/admittance loops, irregular sampling intervals directly distort discrete derivative/integral terms and induce micro-chatter.

To eliminate interpreter-level jitter and demonstrate production-grade embedded/RT Linux deployment, we implemented a standalone **C++17 + ROS 2 `rclcpp` 200 Hz Real-Time Hybrid MIT Controller** ([`apps/rt_mit_node/src/rt_mit_controller.cpp`](../../apps/rt_mit_node/src/rt_mit_controller.cpp)).

---

## 2. Real-Time Architecture

| Design Aspect | Implementation |
|---|---|
| **Thread Decoupling** | Dedicated `rclcpp::executors::SingleThreadedExecutor` communication thread + independent 200 Hz real-time control thread synchronized via minimal-lock `JointFeedbackSnapshot`. |
| **Zero-Drift Timing** | `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_wake, nullptr)` using absolute monotonic timestamps (`+5,000,000 ns` increments), eliminating cumulative drift. |
| **Optional RT Priority** | Automatic `pthread_setschedparam(..., SCHED_FIFO, 70)` attempt with graceful fallback to standard user scheduling. |
| **Zero-Heap Hot Loop** | Pre-allocated `agx_arm_msgs::msg::MoveMITMsg`, fixed-size `Eigen::Matrix<double, 6, 1>`, pre-reserved `std::vector<TelemetryRow>`, and deferred post-run CSV disk flush (zero `malloc`/`new` and zero disk I/O inside the 200 Hz loop). |
| **Hardware Safety Guardrails** | Real-time checks on feedback freshness (`250 ms`), URDF joint limits, per-joint tracking deviation (`0.12 rad`), and SDK effort limits; automatic MoveJ lock on exit or fault. |
| **Core Algorithm Reuse** | Links the header/source control library `core/src/control/joint_impedance.cpp` with `-O3 -Wall -Wextra` (zero compiler warnings). |

---

## 3. Real-Hardware 200 Hz Benchmark: Python `rclpy` vs C++17 `rclcpp`

Both controllers executed the exact same 12-second 6-axis Fourier validation trajectory (`experiments/sysid/exciting_val.csv`) at **200 Hz (`5000.00 μs` target period)** on the physical PiPER arm on the same evening (standard Linux kernel, non-root user):

| Metric | Python `rclpy` (200 Hz) | C++17 `rclcpp` (200 Hz) | Improvement |
|---|---:|---:|---:|
| Sample Count | 2,209 | 2,519 | — |
| Mean Control Period (`μs`) | 4972.58 | **4999.99** | **0.01 μs mean drift** |
| Mean Absolute Jitter `\|dt - 5000\|` (`μs`) | 108.59 | **8.21** | **-92.4% (13.2× tighter)** |
| P95 Jitter (`μs`) | 370.00 | **26.82** | **-92.8% (13.8× tighter)** |
| **P99 Jitter (`μs`)** | **580.00** | **61.89** | **-89.33% (9.4× tighter)** |
| Max Worst-Case Jitter (`μs`) | 870.00 | **114.95** | **-86.8% (7.6× tighter)** |
| Hot-Loop Compute Time (`μs`) | ~400–800 (incl. Python overhead) | **34.17 mean / 58.36 P99 / 83.18 max** | **0.68% of 5000 μs budget** |

![Real-Hardware 200 Hz Jitter Comparison](python_vs_cpp_jitter_comparison.png)

---

## 4. Build & Reproducibility

```bash
source /opt/ros/jazzy/setup.bash && source ~/agx_arm_ws/install/setup.bash
cmake -S apps/rt_mit_node -B build/rt_mit_node -DCMAKE_BUILD_TYPE=Release
cmake --build build/rt_mit_node -j4

# Real hardware execution (with piper_single_mode_driver.py running)
./build/rt_mit_node/rt_mit_controller \
  experiments/sysid/exciting_val.csv \
  --confirm-real-hardware \
  --log-csv experiments/rt_cpp/cpp_rt_trace.csv

# Reproduce benchmark plot & JSON summary
python3 tools/rt_benchmark/compare_python_vs_cpp_jitter.py \
  experiments/sysid/live_val_ff_sysid.json \
  experiments/rt_cpp/cpp_rt_trace.csv
```
