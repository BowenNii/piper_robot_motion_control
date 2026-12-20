#include "piper_control/control/joint_impedance.hpp"

#include <chrono>
#include <cmath>
#include <iostream>

namespace
{

void check(bool cond, const char* msg)
{
  if (!cond)
  {
    std::cerr << "FAIL: " << msg << "\n";
    std::exit(1);
  }
}

}  // namespace

int main()
{
  using namespace piper_control;

  // 1. GMO 阶跃外力矩收敛与碰撞检测验证（模拟 200 Hz 500 拍 = 2.5 s）
  GmoConfig gcfg;
  gcfg.k_o.setConstant(20.0);
  GeneralizedMomentumObserver gmo(gcfg);

  const Matrix6d M = Matrix6d::Identity() * 0.5;
  const Vector6d zero = Vector6d::Zero();
  const Vector6d g = (Vector6d() << 0.0, 2.0, -4.0, 0.0, -0.5, 0.0).finished();
  const Vector6d true_ext = (Vector6d() << 2.5, 0.0, 0.0, 0.0, 0.0, 0.0).finished();
  // 静态静止且受外力矩 true_ext 时，电机维持静止需输出 tau_motor = g - true_ext
  const Vector6d tau_meas = g - true_ext;

  const auto t0 = std::chrono::steady_clock::now();
  Vector6d r = Vector6d::Zero();
  for (int k = 0; k < 200; ++k)
  {
    r = gmo.update(M, zero, g, zero, tau_meas, 0.005);
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double us_per_tick = std::chrono::duration<double, std::micro>(t1 - t0).count() / 200.0;

  check(std::abs(r[0] - 2.5) < 0.02, "GMO did not converge to step external torque");
  check(std::abs(r[1]) < 1e-6 && std::abs(r[2]) < 1e-6, "GMO cross-axis leakage");
  const auto col = gmo.checkCollision();
  check(col.triggered && col.joint_index_1based == 1, "GMO failed to flag J1 collision");

  // 2. 导纳控制：外力推偏 -> 松手后无超调弹回平衡点
  const Vector6d q_eq = (Vector6d() << 0.0, 0.5, -0.5, 0.0, 0.2, 0.0).finished();
  JointAdmittanceController adm(q_eq);
  // 施加 1.0 s 恒定外力推动 J1
  for (int k = 0; k < 200; ++k)
  {
    adm.step(true_ext, 0.005);
  }
  const double pushed_offset = adm.position()[0] - q_eq[0];
  check(pushed_offset > 0.15 && pushed_offset <= 0.35 + 1e-9, "Admittance did not yield compliantly");

  // 松手（外力归零）2.0 s，检查平滑回弹至平衡点
  for (int k = 0; k < 400; ++k)
  {
    adm.step(zero, 0.005);
  }
  check(std::abs(adm.position()[0] - q_eq[0]) < 0.01, "Admittance failed to rebound to equilibrium");

  std::cout << "C++17 Project 4 GMO + Admittance passed! gmo_us_per_tick=" << us_per_tick
            << " pushed_offset_rad=" << pushed_offset << "\n";
  return 0;
}
