#include "piper_control/control/hybrid_force_position.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace piper_control::control;

static void check(bool cond, const char* msg)
{
  if (!cond)
  {
    throw std::runtime_error(std::string("TEST FAILED: ") + msg);
  }
}

int main()
{
  // 1. 恒力导纳闭环仿真：模拟 200 Hz 下在 1500 N/m 弹性桌面擦拭并遭遇 +1.5 cm 书本阶跃台阶
  ZForceAdmittanceConfig cfg;
  cfg.f_des_n = 5.0;
  cfg.z_min_m = 0.02;
  cfg.z_max_m = 0.25;
  ZForceAdmittanceController adm(0.11, cfg);

  const double dt = 0.005;
  const double k_env = 1500.0;  // 桌垫/海绵接触刚度 [N/m]
  double f_meas = 0.0;
  for (int k = 0; k < 2000; ++k)
  {
    const double t = k * dt;
    const double z_surface = (t < 4.0) ? 0.100 : 0.115;  // t=4s 突增 +1.5 cm 阶跃！
    const double pen = std::max(0.0, z_surface - adm.z());
    f_meas = k_env * pen;
    double vz = 0.0, ferr = 0.0;
    adm.step(f_meas, dt, vz, ferr);
  }
  // 稳态接触力应收敛到 5.0 N ± 0.45 N，且末端 Z 已自动随形抬高至 ~0.1117 m
  check(std::abs(f_meas - 5.0) < 0.45, "Z force admittance did not converge after +1.5 cm step");
  check(adm.z() > 0.109 && adm.z() < 0.115, "Z height did not climb over +1.5 cm surface step");

  // 2. 6-DOF DLS-CLIK 收敛与零堆分配性能基准
  DlsClikSolver clik;
  DlsClikSolver::Vec6 q = DlsClikSolver::Vec6::Zero();
  DlsClikSolver::Vec3 p_cur(0.25, 0.0, 0.15);
  DlsClikSolver::Vec3 p_des(0.28, -0.02, 0.14);
  DlsClikSolver::Mat3 R_cur = DlsClikSolver::Mat3::Identity();
  DlsClikSolver::Mat3 R_des =
      Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitY()).toRotationMatrix();
  DlsClikSolver::Mat6 J6 = DlsClikSolver::Mat6::Identity() * 0.35;
  DlsClikSolver::Vec3 v_des(0.02, -0.01, 0.0);
  DlsClikSolver::Vec3 w_des = DlsClikSolver::Vec3::Zero();
  DlsClikSolver::Vec6 q_next, dq;

  const auto t0 = std::chrono::steady_clock::now();
  constexpr int kIters = 10000;
  for (int i = 0; i < kIters; ++i)
  {
    clik.step(q, p_cur, R_cur, J6, p_des, R_des, v_des, w_des, dt, q_next, dq);
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double ns_per_tick =
      std::chrono::duration<double, std::nano>(t1 - t0).count() / static_cast<double>(kIters);

  check(dq.norm() > 0.01, "DLS-CLIK produced zero velocity");
  check(dq.cwiseAbs().maxCoeff() <= 0.9001, "DLS-CLIK exceeded max_dq");
  check(ns_per_tick < 20000.0, "DLS-CLIK too slow for 200 Hz RT");

  std::cout << "[PASS] C++17 Project 5 Hybrid Force-Position tests passed! "
            << "(step F_z=" << f_meas << " N, z=" << adm.z() * 100.0 << " cm, "
            << "CLIK=" << ns_per_tick << " ns/tick)\n";
  return 0;
}
