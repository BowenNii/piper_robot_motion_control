#pragma once

#include <Eigen/Dense>

namespace piper_control
{

using Vector6d = Eigen::Matrix<double, 6, 1>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Matrix3x6d = Eigen::Matrix<double, 3, 6>;

struct GmoConfig
{
  Vector6d k_o = (Vector6d() << 15.0, 15.0, 15.0, 18.0, 18.0, 18.0).finished();
  Vector6d scale = Vector6d::Ones();
  Vector6d bias_nm = Vector6d::Zero();
  Vector6d coulomb_nm = Vector6d::Zero();
  Vector6d viscous_nm_s = Vector6d::Zero();
  Vector6d collision_thresh_nm = (Vector6d() << 1.5, 2.2, 2.0, 0.55, 0.65, 0.45).finished();
  double friction_eps{0.03};
};

struct CollisionStatus
{
  bool triggered{false};
  int joint_index_1based{0};
  double max_ratio{0.0};
};

/**
 * @brief 零堆分配 6-DOF 广义动量观测器（Generalized Momentum Observer, GMO）。
 *
 * 固定维度 Eigen 矩阵实现（实时控制热路径零动态内存分配），基于动量守恒：
 *   r_k = K_O * (p_k - p_0 - I_{k-1} - dt * beta_k) / (1 + K_O * dt)
 *   其中 beta_k = tau_motor + C^T dq - g - tau_friction。
 */
class GeneralizedMomentumObserver
{
public:
  explicit GeneralizedMomentumObserver(const GmoConfig& cfg = GmoConfig{});

  void reset();

  Vector6d update(const Matrix6d& M, const Vector6d& C_T_dq, const Vector6d& g,
                  const Vector6d& dq, const Vector6d& sdk_effort, double dt);

  CollisionStatus checkCollision(double scale_factor = 1.0) const;

  const Vector6d& residual() const { return residual_; }

  static Eigen::Vector3d estimateEndEffectorForce(const Matrix3x6d& J_pos,
                                                  const Vector6d& tau_ext,
                                                  double damping = 0.035);

private:
  GmoConfig cfg_;
  bool initialized_{false};
  Vector6d p0_{Vector6d::Zero()};
  Vector6d integral_{Vector6d::Zero()};
  Vector6d residual_{Vector6d::Zero()};
};

struct AdmittanceConfig
{
  Vector6d M_d = (Vector6d() << 0.25, 0.35, 0.30, 0.08, 0.08, 0.06).finished();
  Vector6d D_d = (Vector6d() << 2.8, 3.8, 3.4, 1.0, 0.9, 0.8).finished();
  Vector6d K_d = (Vector6d() << 8.0, 12.0, 10.0, 3.0, 2.5, 2.5).finished();
  Vector6d deadband_nm = (Vector6d() << 0.45, 0.70, 0.70, 0.20, 0.20, 0.20).finished();
  double max_offset_rad{0.35};
  double max_speed_rad_s{1.2};
  Vector6d lower_limits = Vector6d::Constant(-3.14);
  Vector6d upper_limits = Vector6d::Constant(3.14);
};

/**
 * @brief 零堆分配 6-DOF 关节空间柔顺导纳控制器（虚拟质量-阻尼-弹簧）。
 *
 * 方程：M_d * ddq_c + D_d * dq_c + K_d * (q_c - q_eq) = soft_deadband(tau_ext)
 */
class JointAdmittanceController
{
public:
  JointAdmittanceController(const Vector6d& q_eq, const AdmittanceConfig& cfg = AdmittanceConfig{});

  void reset(const Vector6d& q_eq);
  void step(const Vector6d& tau_ext, double dt);

  const Vector6d& position() const { return q_c_; }
  const Vector6d& velocity() const { return dq_c_; }

private:
  AdmittanceConfig cfg_;
  Vector6d q_eq_;
  Vector6d q_c_;
  Vector6d dq_c_{Vector6d::Zero()};
};

}  // namespace piper_control
