#include "piper_control/control/hybrid_force_position.hpp"

#include <algorithm>
#include <cmath>

namespace piper_control::control
{

ZForceAdmittanceController::ZForceAdmittanceController(
    double z_init, const ZForceAdmittanceConfig& cfg)
    : cfg_(cfg), z_c_(z_init)
{
}

void ZForceAdmittanceController::reset(double z_init, double f_des_n)
{
  z_c_ = z_init;
  vz_c_ = 0.0;
  int_err_ = 0.0;
  if (f_des_n > 0.0)
  {
    cfg_.f_des_n = f_des_n;
  }
}

double ZForceAdmittanceController::step(
    double f_z_meas, double dt, double& vz_out, double& f_err_out)
{
  const double f_err = f_z_meas - cfg_.f_des_n;
  f_err_out = f_err;

  double f_eff = 0.0;
  if (std::abs(f_err) > cfg_.deadband_n)
  {
    const double sgn = (f_err >= 0.0) ? 1.0 : -1.0;
    f_eff = sgn * (std::abs(f_err) - cfg_.deadband_n);
  }

  const double tentative_int =
      std::clamp(int_err_ + f_eff * dt, -cfg_.int_limit_n_s, cfg_.int_limit_n_s);
  const double drive_f = cfg_.k_pf * f_eff + cfg_.k_if * tentative_int;

  const double az = (drive_f - cfg_.d_z * vz_c_) / cfg_.m_z;
  double vz_new = std::clamp(vz_c_ + az * dt, -cfg_.max_vz_m_s, cfg_.max_vz_m_s);
  double z_new = z_c_ + vz_new * dt;

  if (z_new < cfg_.z_min_m)
  {
    z_new = cfg_.z_min_m;
    vz_new = std::max(0.0, vz_new);
  }
  else if (z_new > cfg_.z_max_m)
  {
    z_new = cfg_.z_max_m;
    vz_new = std::min(0.0, vz_new);
  }
  else
  {
    int_err_ = tentative_int;
  }

  z_c_ = z_new;
  vz_c_ = vz_new;
  vz_out = vz_c_;
  return z_c_;
}

DlsClikSolver::DlsClikSolver(const ClikConfig& cfg) : cfg_(cfg) {}

DlsClikSolver::Vec3 DlsClikSolver::rotationErrorWorld(
    const Mat3& R_cur, const Mat3& R_des)
{
  return 0.5 * (R_cur.col(0).cross(R_des.col(0)) +
                R_cur.col(1).cross(R_des.col(1)) +
                R_cur.col(2).cross(R_des.col(2)));
}

void DlsClikSolver::step(const Vec6& q_cur,
                         const Vec3& p_cur,
                         const Mat3& R_cur,
                         const Mat6& J6,
                         const Vec3& p_des,
                         const Mat3& R_des,
                         const Vec3& v_des,
                         const Vec3& w_des,
                         double dt,
                         Vec6& q_next_out,
                         Vec6& dq_out) const
{
  Vec6 twist_cmd;
  twist_cmd.head<3>() = v_des + cfg_.kp_pos * (p_des - p_cur);
  twist_cmd.tail<3>() = w_des + cfg_.kp_ori * rotationErrorWorld(R_cur, R_des);

  Mat6 A = J6 * J6.transpose();
  const double lam2 = cfg_.damping * cfg_.damping;
  for (int i = 0; i < 6; ++i)
  {
    A(i, i) += lam2;
  }

  Vec6 dq = J6.transpose() * A.ldlt().solve(twist_cmd);
  for (int j = 0; j < 6; ++j)
  {
    dq[j] = std::clamp(dq[j], -cfg_.max_dq_rad_s, cfg_.max_dq_rad_s);
    const double q_try = q_cur[j] + dq[j] * dt;
    if (q_try <= cfg_.lower_limits[j])
    {
      q_next_out[j] = cfg_.lower_limits[j];
      dq[j] = 0.0;
    }
    else if (q_try >= cfg_.upper_limits[j])
    {
      q_next_out[j] = cfg_.upper_limits[j];
      dq[j] = 0.0;
    }
    else
    {
      q_next_out[j] = q_try;
    }
  }
  dq_out = dq;
}

}  // namespace piper_control::control
