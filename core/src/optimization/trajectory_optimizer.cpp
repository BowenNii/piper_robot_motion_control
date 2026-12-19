#include "piper_control/optimization/trajectory_optimizer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace piper_control
{
namespace
{

constexpr double kEps = 1e-12;

struct StageInequalities
{
  std::vector<double> alpha;
  std::vector<double> beta;
  std::vector<double> gamma;

  void add(double a, double b, double g)
  {
    alpha.push_back(a);
    beta.push_back(b);
    gamma.push_back(g);
  }
};

StageInequalities buildStageConstraints(const ToppraInput& in, std::size_t i, double ds_i,
                                        double x_next_min, double x_next_max)
{
  StageInequalities cons;
  const int dof = static_cast<int>(in.v_max.size());
  cons.alpha.reserve(static_cast<std::size_t>(dof * (in.use_dynamics ? 8 : 4) + 2));
  cons.beta.reserve(cons.alpha.capacity());
  cons.gamma.reserve(cons.alpha.capacity());

  const auto& qp_i = in.qp[i];
  const auto& qpp_i = in.qpp[i];
  const auto& qp_n = in.qp[i + 1];
  const auto& qpp_n = in.qpp[i + 1];

  // 1. 左右端点加速度硬约束
  for (int j = 0; j < dof; ++j)
  {
    const double a_lim = in.a_max[j];
    cons.add(qp_i[j], qpp_i[j], a_lim);
    cons.add(-qp_i[j], -qpp_i[j], a_lim);

    const double qp_r_u = qp_n[j] + 2.0 * ds_i * qpp_n[j];
    cons.add(qp_r_u, qpp_n[j], a_lim);
    cons.add(-qp_r_u, -qpp_n[j], a_lim);
  }

  // 2. 左右端点动力学 + 摩擦硬力矩约束
  if (in.use_dynamics)
  {
    const auto& a_i = in.a_coeff[i];
    const auto& b_i = in.b_coeff[i];
    const auto& c_i = in.c_coeff[i];
    const auto& a_n = in.a_coeff[i + 1];
    const auto& b_n = in.b_coeff[i + 1];
    const auto& c_n = in.c_coeff[i + 1];

    for (int j = 0; j < dof; ++j)
    {
      cons.add(a_i[j], b_i[j], in.tau_max[j] - c_i[j]);
      cons.add(-a_i[j], -b_i[j], -in.tau_min[j] + c_i[j]);

      const double a_r_u = a_n[j] + 2.0 * ds_i * b_n[j];
      cons.add(a_r_u, b_n[j], in.tau_max[j] - c_n[j]);
      cons.add(-a_r_u, -b_n[j], -in.tau_min[j] + c_n[j]);
    }
  }

  // 3. 下一阶段可控集合转移约束：x_next_min <= x_i + 2*ds_i*u_i <= x_next_max
  cons.add(2.0 * ds_i, 1.0, x_next_max);
  cons.add(-2.0 * ds_i, -1.0, -x_next_min);
  return cons;
}

std::pair<double, double> eliminateUForXBounds(const StageInequalities& cons, double x_lo,
                                               double x_hi)
{
  std::vector<std::pair<double, double>> upper_u;  // u <= p + r * x
  std::vector<std::pair<double, double>> lower_u;  // u >= q + w * x

  for (std::size_t k = 0; k < cons.alpha.size(); ++k)
  {
    const double a = cons.alpha[k];
    const double b = cons.beta[k];
    const double g = cons.gamma[k];
    if (std::abs(a) <= kEps)
    {
      if (b > kEps)
      {
        x_hi = std::min(x_hi, g / b);
      }
      else if (b < -kEps)
      {
        x_lo = std::max(x_lo, g / b);
      }
      else if (g < -1e-9)
      {
        return {1.0, -1.0};
      }
    }
    else if (a > kEps)
    {
      upper_u.emplace_back(g / a, -b / a);
    }
    else
    {
      lower_u.emplace_back(g / a, -b / a);
    }
  }

  if (x_lo > x_hi + 1e-10)
  {
    return {1.0, -1.0};
  }

  for (const auto& [q, w] : lower_u)
  {
    for (const auto& [p, r] : upper_u)
    {
      const double coef = w - r;
      const double rhs = p - q;
      if (coef > kEps)
      {
        x_hi = std::min(x_hi, rhs / coef);
      }
      else if (coef < -kEps)
      {
        x_lo = std::max(x_lo, rhs / coef);
      }
      else if (rhs < -1e-9)
      {
        return {1.0, -1.0};
      }
    }
  }

  x_lo = std::max(0.0, x_lo);
  if (x_lo > x_hi + 1e-9)
  {
    return {1.0, -1.0};
  }
  if (x_lo > x_hi)
  {
    const double mid = 0.5 * (x_lo + x_hi);
    return {mid, mid};
  }
  return {x_lo, x_hi};
}

std::pair<double, double> feasibleUInterval(const StageInequalities& cons, double x_i)
{
  double u_min = -std::numeric_limits<double>::infinity();
  double u_max = std::numeric_limits<double>::infinity();
  for (std::size_t k = 0; k < cons.alpha.size(); ++k)
  {
    const double a = cons.alpha[k];
    const double rhs = cons.gamma[k] - cons.beta[k] * x_i;
    if (a > kEps)
    {
      u_max = std::min(u_max, rhs / a);
    }
    else if (a < -kEps)
    {
      u_min = std::max(u_min, rhs / a);
    }
  }
  if (u_min > u_max)
  {
    const double mid = 0.5 * (u_min + u_max);
    return {mid, mid};
  }
  return {u_min, u_max};
}

}  // namespace

ToppraOutput solveToppraTimeOptimal(const ToppraInput& input)
{
  ToppraOutput out;
  const std::size_t n_pts = input.s_grid.size();
  if (n_pts < 2 || input.q.size() != n_pts || input.qp.size() != n_pts ||
      input.qpp.size() != n_pts)
  {
    out.message = "Invalid grid size";
    return out;
  }

  const std::size_t N = n_pts - 1;
  const int dof = static_cast<int>(input.v_max.size());
  if (input.use_dynamics)
  {
    for (std::size_t idx : {std::size_t{0}, N})
    {
      for (int j = 0; j < dof; ++j)
      {
        if (input.c_coeff[idx][j] < input.tau_min[j] - 1e-6 ||
            input.c_coeff[idx][j] > input.tau_max[j] + 1e-6)
        {
          out.message = "Static torque exceeds bounds";
          return out;
        }
      }
    }
  }

  // 关节速度诱导的伪动能上限
  std::vector<double> x_vel(n_pts, 1e6);
  for (std::size_t i = 0; i < n_pts; ++i)
  {
    double cap = 1e6;
    for (int j = 0; j < dof; ++j)
    {
      const double qpj = std::abs(input.qp[i][j]);
      if (qpj > kEps)
      {
        const double r = input.v_max[j] / qpj;
        cap = std::min(cap, r * r);
      }
    }
    x_vel[i] = cap;
  }

  out.x_min_grid.assign(n_pts, 0.0);
  out.x_max_grid.assign(n_pts, 0.0);
  out.x_min_grid[N] = input.sd_end * input.sd_end;
  out.x_max_grid[N] = std::min(input.sd_end * input.sd_end, x_vel[N]);

  // 1. Backward Pass
  for (std::size_t rev = N; rev > 0; --rev)
  {
    const std::size_t i = rev - 1;
    const double ds_i = input.s_grid[i + 1] - input.s_grid[i];
    if (ds_i <= 0.0)
    {
      out.message = "s_grid must be strictly increasing";
      return out;
    }
    const auto cons =
        buildStageConstraints(input, i, ds_i, out.x_min_grid[i + 1], out.x_max_grid[i + 1]);
    const auto [lo, hi] = eliminateUForXBounds(cons, 0.0, x_vel[i]);
    if (lo > hi)
    {
      out.message = "Infeasible backward controllable set";
      return out;
    }
    out.x_min_grid[i] = lo;
    out.x_max_grid[i] = hi;
  }

  const double x0 = input.sd_start * input.sd_start;
  if (x0 < out.x_min_grid[0] - 1e-6 || x0 > out.x_max_grid[0] + 1e-6)
  {
    out.message = "Start state outside controllable set";
    return out;
  }

  // 2. Forward Pass (Time-Optimal)
  out.x_grid.assign(n_pts, 0.0);
  out.u_grid.assign(N, 0.0);
  out.t_nodes.assign(n_pts, 0.0);
  out.x_grid[0] = std::clamp(x0, out.x_min_grid[0], out.x_max_grid[0]);

  for (std::size_t i = 0; i < N; ++i)
  {
    const double ds_i = input.s_grid[i + 1] - input.s_grid[i];
    const auto cons =
        buildStageConstraints(input, i, ds_i, out.x_min_grid[i + 1], out.x_max_grid[i + 1]);
    const auto [u_lo, u_hi] = feasibleUInterval(cons, out.x_grid[i]);
    out.u_grid[i] = u_hi;
    out.x_grid[i + 1] = std::clamp(out.x_grid[i] + 2.0 * ds_i * u_hi, out.x_min_grid[i + 1],
                                   out.x_max_grid[i + 1]);

    const double denom = std::sqrt(std::max(0.0, out.x_grid[i])) +
                         std::sqrt(std::max(0.0, out.x_grid[i + 1]));
    if (denom < kEps)
    {
      out.message = "Zero velocity stall";
      return out;
    }
    out.t_nodes[i + 1] = out.t_nodes[i] + 2.0 * ds_i / denom;
  }

  out.duration_s = out.t_nodes[N];
  out.success = true;
  out.message = "ok";
  return out;
}

}  // namespace piper_control
