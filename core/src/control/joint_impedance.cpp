#include "piper_control/control/joint_impedance.hpp"

#include <algorithm>
#include <cmath>

namespace piper_control
{

GeneralizedMomentumObserver::GeneralizedMomentumObserver(const GmoConfig& cfg) : cfg_(cfg)
{
  reset();
}

void GeneralizedMomentumObserver::reset()
{
  initialized_ = false;
  p0_.setZero();
  integral_.setZero();
  residual_.setZero();
}

Vector6d GeneralizedMomentumObserver::update(const Matrix6d& M, const Vector6d& C_T_dq,
                                             const Vector6d& g, const Vector6d& dq,
                                             const Vector6d& sdk_effort, double dt)
{
  const Vector6d p = M * dq;
  if (!initialized_)
  {
    p0_ = p;
    integral_.setZero();
    residual_.setZero();
    initialized_ = true;
    return residual_;
  }

  Vector6d tau_motor;
  Vector6d tau_fric;
  for (int j = 0; j < 6; ++j)
  {
    tau_motor[j] = (sdk_effort[j] - cfg_.bias_nm[j]) / cfg_.scale[j];
    tau_fric[j] = cfg_.coulomb_nm[j] * std::tanh(dq[j] / cfg_.friction_eps) +
                  cfg_.viscous_nm_s[j] * dq[j];
  }

  const Vector6d beta = tau_motor + C_T_dq - g - tau_fric;
  for (int j = 0; j < 6; ++j)
  {
    const double num = cfg_.k_o[j] * (p[j] - p0_[j] - integral_[j] - dt * beta[j]);
    residual_[j] = num / (1.0 + cfg_.k_o[j] * dt);
    integral_[j] += dt * (beta[j] + residual_[j]);
  }
  return residual_;
}

CollisionStatus GeneralizedMomentumObserver::checkCollision(double scale_factor) const
{
  CollisionStatus st;
  int worst = 0;
  double max_r = 0.0;
  for (int j = 0; j < 6; ++j)
  {
    const double denom = cfg_.collision_thresh_nm[j] * scale_factor;
    const double r = std::abs(residual_[j]) / denom;
    if (r > max_r)
    {
      max_r = r;
      worst = j;
    }
  }
  st.triggered = (max_r >= 1.0);
  st.joint_index_1based = worst + 1;
  st.max_ratio = max_r;
  return st;
}

Eigen::Vector3d GeneralizedMomentumObserver::estimateEndEffectorForce(const Matrix3x6d& J_pos,
                                                                      const Vector6d& tau_ext,
                                                                      double damping)
{
  const Eigen::Matrix3d A = J_pos * J_pos.transpose() + (damping * damping) * Eigen::Matrix3d::Identity();
  return A.ldlt().solve(J_pos * tau_ext);
}

JointAdmittanceController::JointAdmittanceController(const Vector6d& q_eq,
                                                     const AdmittanceConfig& cfg)
  : cfg_(cfg), q_eq_(q_eq), q_c_(q_eq)
{
}

void JointAdmittanceController::reset(const Vector6d& q_eq)
{
  q_eq_ = q_eq;
  q_c_ = q_eq;
  dq_c_.setZero();
}

void JointAdmittanceController::step(const Vector6d& tau_ext, double dt)
{
  for (int j = 0; j < 6; ++j)
  {
    const double mag = std::abs(tau_ext[j]);
    const double eff = (mag > cfg_.deadband_nm[j])
                           ? std::copysign(mag - cfg_.deadband_nm[j], tau_ext[j])
                           : 0.0;
    const double offset = q_c_[j] - q_eq_[j];
    const double ddq = (eff - cfg_.D_d[j] * dq_c_[j] - cfg_.K_d[j] * offset) / cfg_.M_d[j];
    dq_c_[j] = std::clamp(dq_c_[j] + ddq * dt, -cfg_.max_speed_rad_s, cfg_.max_speed_rad_s);
    const double next_q = q_c_[j] + dq_c_[j] * dt;
    const double lo = std::max(cfg_.lower_limits[j], q_eq_[j] - cfg_.max_offset_rad);
    const double hi = std::min(cfg_.upper_limits[j], q_eq_[j] + cfg_.max_offset_rad);
    const double clamped = std::clamp(next_q, lo, hi);
    if (clamped != next_q)
    {
      dq_c_[j] = 0.0;
    }
    q_c_[j] = clamped;
  }
}

}  // namespace piper_control
