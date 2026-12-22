#include <agx_arm_msgs/msg/move_mit_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "piper_control/control/joint_impedance.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <pthread.h>
#include <sched.h>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace
{

using Vec6 = Eigen::Matrix<double, 6, 1>;

constexpr int64_t kPeriodNs = 5'000'000;  // 200 Hz = 5000 us
constexpr double kPeriodS = 0.005;

std::atomic<bool> g_stop_requested{false};

void handleSignal(int)
{
  g_stop_requested.store(true, std::memory_order_relaxed);
}

int64_t monotonicNs()
{
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1'000'000'000LL + static_cast<int64_t>(ts.tv_nsec);
}

void addNs(timespec& ts, int64_t ns)
{
  ts.tv_nsec += ns;
  while (ts.tv_nsec >= 1'000'000'000LL)
  {
    ts.tv_nsec -= 1'000'000'000LL;
    ts.tv_sec += 1;
  }
}

bool tryEnableRealtimePriority(int priority = 70)
{
  sched_param param{};
  param.sched_priority = priority;
  return pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0;
}

struct TrajectorySample
{
  double t_s{0.0};
  Vec6 q{Vec6::Zero()};
  Vec6 dq{Vec6::Zero()};
  Vec6 tau_ff{Vec6::Zero()};
};

struct JointFeedbackSnapshot
{
  bool valid{false};
  int64_t rx_ns{0};
  Vec6 q{Vec6::Zero()};
  Vec6 dq{Vec6::Zero()};
  Vec6 effort{Vec6::Zero()};
};

struct TelemetryRow
{
  double t_s{0.0};
  double period_us{0.0};
  double compute_us{0.0};
  Vec6 q_ref{Vec6::Zero()};
  Vec6 q_act{Vec6::Zero()};
  Vec6 eff_act{Vec6::Zero()};
};

std::vector<TrajectorySample> loadTrajectoryCsv(const std::string& path)
{
  std::ifstream ifs(path);
  if (!ifs.is_open())
  {
    throw std::runtime_error("Cannot open trajectory CSV: " + path);
  }
  std::string header;
  std::getline(ifs, header);
  std::vector<TrajectorySample> out;
  std::string line;
  while (std::getline(ifs, line))
  {
    if (line.empty()) continue;
    std::stringstream ss(line);
    std::string tok;
    std::vector<double> vals;
    while (std::getline(ss, tok, ','))
    {
      vals.push_back(std::stod(tok));
    }
    if (vals.size() < 13) continue;
    TrajectorySample s;
    s.t_s = vals[0];
    for (int j = 0; j < 6; ++j)
    {
      s.q[j] = vals[1 + j];
      s.dq[j] = vals[7 + j];
      // 支持带 tau_rnea (25列) 或仅 (t, q, dq, ddq) (19列) 的 CSV
      s.tau_ff[j] = (vals.size() >= 25) ? vals[19 + j] : 0.0;
    }
    out.push_back(s);
  }
  if (out.size() < 5)
  {
    throw std::runtime_error("Trajectory CSV too short: " + path);
  }
  return out;
}

class RealtimeMitControllerNode : public rclcpp::Node
{
public:
  RealtimeMitControllerNode() : Node("piper_rt_mit_controller")
  {
    sub_joint_ = create_subscription<sensor_msgs::msg::JointState>(
        "/feedback/joint_states", rclcpp::QoS(10),
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) { onJointState(msg); });
    pub_mit_ = create_publisher<agx_arm_msgs::msg::MoveMITMsg>("/control/move_mit", rclcpp::QoS(10));
    pub_movej_ = create_publisher<sensor_msgs::msg::JointState>("/control/move_j", rclcpp::QoS(10));
  }

  JointFeedbackSnapshot latestFeedback() const
  {
    std::lock_guard<std::mutex> lk(fb_mtx_);
    return fb_;
  }

  void publishMit(const agx_arm_msgs::msg::MoveMITMsg& msg) { pub_mit_->publish(msg); }

  void lockInMoveJ(const Vec6& q_hold)
  {
    sensor_msgs::msg::JointState js;
    js.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
    js.position.assign(q_hold.data(), q_hold.data() + 6);
    pub_movej_->publish(js);
  }

private:
  void onJointState(const sensor_msgs::msg::JointState::SharedPtr& msg)
  {
    if (msg->position.size() < 6) return;
    JointFeedbackSnapshot snap;
    snap.valid = true;
    snap.rx_ns = monotonicNs();
    for (int j = 0; j < 6; ++j)
    {
      snap.q[j] = msg->position[static_cast<std::size_t>(j)];
      snap.dq[j] = (msg->velocity.size() >= 6) ? msg->velocity[static_cast<std::size_t>(j)] : 0.0;
      snap.effort[j] = (msg->effort.size() >= 6) ? msg->effort[static_cast<std::size_t>(j)] : 0.0;
    }
    std::lock_guard<std::mutex> lk(fb_mtx_);
    fb_ = snap;
  }

  mutable std::mutex fb_mtx_;
  JointFeedbackSnapshot fb_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joint_;
  rclcpp::Publisher<agx_arm_msgs::msg::MoveMITMsg>::SharedPtr pub_mit_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_movej_;
};

}  // namespace

int main(int argc, char** argv)
{
  std::string csv_path;
  std::string log_csv_path = "experiments/rt_cpp/cpp_rt_trace.csv";
  bool confirm_hw = false;
  for (int i = 1; i < argc; ++i)
  {
    const std::string arg = argv[i];
    if (arg == "--confirm-real-hardware")
    {
      confirm_hw = true;
    }
    else if (arg == "--log-csv" && i + 1 < argc)
    {
      log_csv_path = argv[++i];
    }
    else if (csv_path.empty() && arg[0] != '-')
    {
      csv_path = arg;
    }
  }
  if (csv_path.empty() || !confirm_hw)
  {
    std::cerr << "Usage: rt_mit_controller <trajectory.csv> --confirm-real-hardware [--log-csv out.csv]\n";
    return 2;
  }

  std::signal(SIGINT, handleSignal);
  std::signal(SIGTERM, handleSignal);

  const auto traj = loadTrajectoryCsv(csv_path);
  std::cout << "[RT-CPP] Loaded " << traj.size() << " trajectory points from " << csv_path << "\n";

  rclcpp::init(argc, argv);
  auto node = std::make_shared<RealtimeMitControllerNode>();

  // 独立 ROS 通信线程（与 200 Hz 确定性控制线程解耦）
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::thread ros_thread([&exec]() { exec.spin(); });

  // 等待首帧反馈
  JointFeedbackSnapshot init_fb;
  const int64_t wait_start = monotonicNs();
  while (!g_stop_requested.load() && (monotonicNs() - wait_start) < 4'000'000'000LL)
  {
    init_fb = node->latestFeedback();
    if (init_fb.valid) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (!init_fb.valid)
  {
    std::cerr << "[RT-CPP] Timeout waiting for /feedback/joint_states\n";
    exec.cancel();
    ros_thread.join();
    rclcpp::shutdown();
    return 1;
  }

  // 构造平滑前置归位段 (2.5s) + 主轨迹 + 末端 0.6s 收尾保持段
  std::vector<TrajectorySample> schedule;
  const std::size_t n_app = static_cast<std::size_t>(2.5 / kPeriodS);
  const std::size_t n_settle = static_cast<std::size_t>(0.6 / kPeriodS);
  schedule.reserve(n_app + traj.size() + n_settle);

  const Vec6 q_start = init_fb.q;
  const Vec6 q_t0 = traj.front().q;
  const Vec6 ff_t0 = traj.front().tau_ff;
  for (std::size_t k = 0; k < n_app; ++k)
  {
    const double s = static_cast<double>(k) / static_cast<double>(std::max<std::size_t>(1, n_app - 1));
    const double alpha = 3.0 * s * s - 2.0 * s * s * s;
    const double dalpha = (6.0 * s - 6.0 * s * s) / 2.5;
    TrajectorySample pt;
    pt.q = q_start + alpha * (q_t0 - q_start);
    pt.dq = dalpha * (q_t0 - q_start);
    pt.tau_ff = alpha * ff_t0;
    schedule.push_back(pt);
  }
  for (const auto& pt : traj) schedule.push_back(pt);
  for (std::size_t k = 0; k < n_settle; ++k)
  {
    TrajectorySample pt;
    pt.q = traj.back().q;
    pt.dq.setZero();
    pt.tau_ff = traj.back().tau_ff;
    schedule.push_back(pt);
  }

  // 预分配遥测缓冲与 MIT 消息对象（热路径零动态堆分配！）
  std::vector<TelemetryRow> telemetry;
  telemetry.reserve(schedule.size());

  const Vec6 kp = (Vec6() << 35.0, 50.0, 70.0, 22.0, 18.0, 22.0).finished();
  const Vec6 kd = (Vec6() << 0.8, 0.8, 0.8, 0.5, 0.5, 0.5).finished();
  const Vec6 kinetic = (Vec6() << 0.25, 0.45, 0.40, 0.05, 0.03, 0.07).finished();
  const Vec6 effort_abort = (Vec6() << 8.0, 16.0, 11.0, 2.0, 3.5, 2.0).finished();
  const Vec6 urdf_lo = (Vec6() << -2.618, 0.0, -2.967, -1.745, -1.221, -2.094).finished();
  const Vec6 urdf_hi = (Vec6() << 2.618, 3.141, 0.0, 1.745, 1.221, 2.094).finished();

  agx_arm_msgs::msg::MoveMITMsg mit_msg;
  mit_msg.joint_index = {1, 2, 3, 4, 5, 6};
  mit_msg.p_des.resize(6, 0.0);
  mit_msg.v_des.resize(6, 0.0);
  mit_msg.kp.assign(kp.data(), kp.data() + 6);
  mit_msg.kd.assign(kd.data(), kd.data() + 6);
  mit_msg.torque.resize(6, 0.0);

  const bool rt_ok = tryEnableRealtimePriority(70);
  std::cout << "[RT-CPP] Starting 200 Hz clock_nanosleep(TIMER_ABSTIME) loop (SCHED_FIFO="
            << (rt_ok ? "ENABLED" : "normal_user") << ")...\n";

  timespec next_wake{};
  clock_gettime(CLOCK_MONOTONIC, &next_wake);
  int64_t prev_tick_ns = monotonicNs();
  const int64_t loop_t0_ns = prev_tick_ns;
  Vec6 last_q = q_start;
  Vec6 drive_p_trim = Vec6::Zero();
  bool faulted = false;

  for (std::size_t idx = 0; idx < schedule.size() && !g_stop_requested.load(); ++idx)
  {
    addNs(next_wake, kPeriodNs);
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_wake, nullptr);

    const int64_t tick_ns = monotonicNs();
    const double period_us = static_cast<double>(tick_ns - prev_tick_ns) * 1e-3;
    prev_tick_ns = tick_ns;

    const auto fb = node->latestFeedback();
    const int64_t age_ns = tick_ns - fb.rx_ns;
    if (!fb.valid || age_ns > 250'000'000LL)
    {
      std::cerr << "[RT-CPP] SAFETY ABORT: stale joint feedback (age_ms="
                << (static_cast<double>(age_ns) * 1e-6) << ", idx=" << idx << ")\n";
      faulted = true;
      break;
    }
    last_q = fb.q;

    // 实时安全检查：URDF限位 + 跟踪偏差 + SDK力矩护栏
    const auto& ref = schedule[idx];
    for (int j = 0; j < 6; ++j)
    {
      if (fb.q[j] < urdf_lo[j] - 0.01 || fb.q[j] > urdf_hi[j] + 0.01)
      {
        std::cerr << "[RT-CPP] SAFETY ABORT: URDF limit exceeded on J" << (j + 1) << "\n";
        faulted = true;
        break;
      }
      if (std::abs(fb.effort[j]) > effort_abort[j])
      {
        std::cerr << "[RT-CPP] SAFETY ABORT: Effort exceeded on J" << (j + 1) << "=" << fb.effort[j] << "\n";
        faulted = true;
        break;
      }
      if (std::abs(ref.q[j] - fb.q[j]) > 0.12)
      {
        std::cerr << "[RT-CPP] SAFETY ABORT: Tracking deviation > 0.12 rad on J" << (j + 1) << "\n";
        faulted = true;
        break;
      }
    }
    if (faulted) break;

    // 积分分离（运动段平滑衰减，末端收尾段死区积分）
    const bool is_settle = (idx >= n_app + traj.size());
    for (int j = 0; j < 6; ++j)
    {
      if (is_settle)
      {
        const double err_j = ref.q[j] - fb.q[j];
        if (std::abs(err_j) > 0.0020)
        {
          drive_p_trim[j] = std::clamp(drive_p_trim[j] + 3.0 * err_j * kPeriodS, -0.02, 0.02);
        }
      }
      else
      {
        drive_p_trim[j] *= 0.96;
      }
      mit_msg.p_des[static_cast<std::size_t>(j)] = ref.q[j] + drive_p_trim[j];
      mit_msg.v_des[static_cast<std::size_t>(j)] = ref.dq[j];
      mit_msg.torque[static_cast<std::size_t>(j)] =
          ref.tau_ff[j] + kinetic[j] * std::tanh(ref.dq[j] / 0.008);
    }

    node->publishMit(mit_msg);

    const double compute_us = static_cast<double>(monotonicNs() - tick_ns) * 1e-3;
    // 只记录主轨迹段（idx >= n_app）的精确周期抖动与跟踪遥测
    if (idx >= n_app)
    {
      TelemetryRow row;
      row.t_s = static_cast<double>(tick_ns - loop_t0_ns) * 1e-9;
      row.period_us = period_us;
      row.compute_us = compute_us;
      row.q_ref = ref.q;
      row.q_act = fb.q;
      row.eff_act = fb.effort;
      telemetry.push_back(row);
    }
  }

  // 安全退出：切回 MoveJ 锁死在当前角度
  node->lockInMoveJ(last_q);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  // 控制环结束后再写磁盘（热路径零 I/O！）
  if (!telemetry.empty())
  {
    std::ofstream ofs(log_csv_path);
    ofs << "t_s,period_us,compute_us";
    for (int j = 1; j <= 6; ++j) ofs << ",q_ref_j" << j;
    for (int j = 1; j <= 6; ++j) ofs << ",q_act_j" << j;
    for (int j = 1; j <= 6; ++j) ofs << ",eff_j" << j;
    ofs << "\n";
    ofs << std::fixed << std::setprecision(6);
    for (const auto& r : telemetry)
    {
      ofs << r.t_s << "," << r.period_us << "," << r.compute_us;
      for (int j = 0; j < 6; ++j) ofs << "," << r.q_ref[j];
      for (int j = 0; j < 6; ++j) ofs << "," << r.q_act[j];
      for (int j = 0; j < 6; ++j) ofs << "," << r.eff_act[j];
      ofs << "\n";
    }
    std::cout << "[RT-CPP] Saved " << telemetry.size() << " frames -> " << log_csv_path << "\n";
  }

  exec.cancel();
  ros_thread.join();
  rclcpp::shutdown();
  return faulted ? 1 : 0;
}
