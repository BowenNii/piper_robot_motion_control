#include "piper_control/optimization/trajectory_optimizer.hpp"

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

piper_control::ToppraInput makeCubicInput(int n_pts, bool with_dynamics)
{
  piper_control::ToppraInput in;
  in.s_grid.resize(static_cast<std::size_t>(n_pts));
  in.q.resize(static_cast<std::size_t>(n_pts));
  in.qp.resize(static_cast<std::size_t>(n_pts));
  in.qpp.resize(static_cast<std::size_t>(n_pts));

  Eigen::VectorXd q0(6), q1(6);
  q0 << 0.0, 0.1, -0.1, 0.0, 0.0, 0.0;
  q1 << 0.6, 0.8, -0.9, 0.3, 0.4, -0.3;
  const Eigen::VectorXd dq = q1 - q0;

  // 五次多项式几何路径 q(s) = q0 + dq * (10s^3 - 15s^4 + 6s^5)
  for (int i = 0; i < n_pts; ++i)
  {
    const double s = static_cast<double>(i) / static_cast<double>(n_pts - 1);
    in.s_grid[static_cast<std::size_t>(i)] = s;
    const double p = 10.0 * std::pow(s, 3) - 15.0 * std::pow(s, 4) + 6.0 * std::pow(s, 5);
    const double dp = 30.0 * s * s - 60.0 * std::pow(s, 3) + 30.0 * std::pow(s, 4);
    const double ddp = 60.0 * s - 180.0 * s * s + 120.0 * std::pow(s, 3);
    in.q[static_cast<std::size_t>(i)] = q0 + dq * p;
    in.qp[static_cast<std::size_t>(i)] = dq * dp;
    in.qpp[static_cast<std::size_t>(i)] = dq * ddp;
  }

  in.v_max = Eigen::VectorXd::Constant(6, 1.2);
  in.a_max = Eigen::VectorXd::Constant(6, 2.5);
  in.use_dynamics = with_dynamics;

  if (with_dynamics)
  {
    Eigen::VectorXd m_diag(6), g_const(6);
    m_diag << 0.5, 0.8, 0.6, 0.15, 0.1, 0.08;
    g_const << 0.0, 2.0, -3.2, 0.0, -0.5, 0.0;
    in.a_coeff.resize(static_cast<std::size_t>(n_pts));
    in.b_coeff.resize(static_cast<std::size_t>(n_pts));
    in.c_coeff.resize(static_cast<std::size_t>(n_pts));
    for (int i = 0; i < n_pts; ++i)
    {
      const auto idx = static_cast<std::size_t>(i);
      in.a_coeff[idx] = m_diag.cwiseProduct(in.qp[idx]);
      in.b_coeff[idx] = m_diag.cwiseProduct(in.qpp[idx]) + 0.15 * in.qp[idx];
      in.c_coeff[idx] = g_const;
    }
    in.tau_max = (Eigen::VectorXd(6) << 1.5, 3.5, 4.2, 0.6, 1.5, 0.5).finished();
    in.tau_min = -in.tau_max;
  }
  return in;
}

}  // namespace

int main()
{
  // 1. 动力学 TOPP-RA 求解 + 力矩/加速度硬约束核验 + 耗时基准
  const auto in = makeCubicInput(101, true);
  const auto t0 = std::chrono::steady_clock::now();
  const auto out = piper_control::solveToppraTimeOptimal(in);
  const auto t1 = std::chrono::steady_clock::now();
  const double us = std::chrono::duration<double, std::micro>(t1 - t0).count();

  check(out.success, "C++ TOPP-RA dynamics solve failed");
  check(out.duration_s > 0.2 && out.duration_s < 10.0, "Unexpected TOPP-RA duration");

  for (std::size_t i = 0; i + 1 < in.s_grid.size(); ++i)
  {
    const double x = out.x_grid[i];
    const double u = out.u_grid[i];
    const Eigen::VectorXd tau = in.a_coeff[i] * u + in.b_coeff[i] * x + in.c_coeff[i];
    for (int j = 0; j < 6; ++j)
    {
      check(tau[j] <= in.tau_max[j] + 1e-6 && tau[j] >= in.tau_min[j] - 1e-6,
            "Torque bound violated in C++ TOPP-RA");
    }
  }

  // 2. 不可行静态力矩拦截核验
  auto bad = makeCubicInput(41, true);
  bad.tau_max.setConstant(1.0);
  bad.tau_min.setConstant(-1.0);
  const auto bad_out = piper_control::solveToppraTimeOptimal(bad);
  check(!bad_out.success, "Infeasible static torque should be rejected");

  std::cout << "C++17 TOPP-RA passed! duration_s=" << out.duration_s
            << " solve_time_us=" << us << "\n";
  return 0;
}
