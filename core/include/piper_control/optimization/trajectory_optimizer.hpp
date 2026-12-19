#pragma once

#include <Eigen/Dense>
#include <string>
#include <vector>

namespace piper_control
{

struct ToppraInput
{
  std::vector<double> s_grid;         // 严格递增路径参数 s ∈ [0, 1]，长度 N+1
  std::vector<Eigen::VectorXd> q;     // 路径关节位置 q(s_i)
  std::vector<Eigen::VectorXd> qp;    // 一阶导数 q'(s_i)
  std::vector<Eigen::VectorXd> qpp;   // 二阶导数 q''(s_i)

  Eigen::VectorXd v_max;              // 关节速度上限 [rad/s]
  Eigen::VectorXd a_max;              // 关节加速度上限 [rad/s^2]

  // 可选动力学+摩擦投影系数：tau(s) = a(s) * u + b(s) * x + c(s), x = s_dot^2, u = s_ddot
  bool use_dynamics{false};
  std::vector<Eigen::VectorXd> a_coeff;
  std::vector<Eigen::VectorXd> b_coeff;
  std::vector<Eigen::VectorXd> c_coeff;
  Eigen::VectorXd tau_min;
  Eigen::VectorXd tau_max;

  double sd_start{0.0};
  double sd_end{0.0};
};

struct ToppraOutput
{
  bool success{false};
  double duration_s{0.0};
  std::vector<double> x_grid;         // 求解得到的伪动能 x_i = s_dot_i^2
  std::vector<double> u_grid;         // 求解得到的路径加速度 u_i = s_ddot_i (长度 N)
  std::vector<double> x_min_grid;     // 后向可控下界
  std::vector<double> x_max_grid;     // 后向可控上界
  std::vector<double> t_nodes;        // 各路径节点对应的精确时刻 [s]
  std::string message;
};

/**
 * @brief 精确区间两端配点 2D Fourier-Motzkin TOPP-RA 求解器（纯 Eigen3，毫秒级）。
 *
 * 对应 Python tools/project3/toppra_solver.py 的核心动力学时间参数化算法：
 *   1. Backward Pass：计算每个路径点精确可控集合 [x_min[i], x_max[i]]；
 *   2. Forward Pass：在精确可行控制区间 [u_lo, u_hi] 内求时间最优路径加速度 u_i；
 *   3. 精确分段积分计算总耗时 duration_s。
 */
ToppraOutput solveToppraTimeOptimal(const ToppraInput& input);

}  // namespace piper_control
