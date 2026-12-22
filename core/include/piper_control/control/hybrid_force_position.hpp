#ifndef PIPER_CONTROL_CONTROL_HYBRID_FORCE_POSITION_HPP
#define PIPER_CONTROL_CONTROL_HYBRID_FORCE_POSITION_HPP

#include <Eigen/Dense>

namespace piper_control::control
{

struct ZForceAdmittanceConfig
{
  double f_des_n{5.0};
  double m_z{12.0};
  double d_z{95.0};
  double k_pf{1.0};
  double k_if{0.65};
  double deadband_n{0.35};
  double max_vz_m_s{0.045};
  double z_min_m{0.04};
  double z_max_m{0.32};
  double int_limit_n_s{8.0};
};

struct ClikConfig
{
  double kp_pos{8.0};
  double kp_ori{5.0};
  double damping{0.035};
  double max_dq_rad_s{0.9};
  Eigen::Matrix<double, 6, 1> lower_limits{
      (Eigen::Matrix<double, 6, 1>() << -2.55, 0.05, -2.90, -1.70, -1.18, -2.05).finished()};
  Eigen::Matrix<double, 6, 1> upper_limits{
      (Eigen::Matrix<double, 6, 1>() << 2.55, 3.08, -0.05, 1.70, 1.18, 2.05).finished()};
};

/**
 * @brief 零堆分配 Z 轴无传感器恒力导纳调节器（200 Hz 实时可用）
 */
class ZForceAdmittanceController
{
public:
  explicit ZForceAdmittanceController(
      double z_init = 0.15,
      const ZForceAdmittanceConfig& cfg = ZForceAdmittanceConfig{});

  void reset(double z_init, double f_des_n = -1.0);

  /// 单拍更新，返回期望法向位置 z_c [m]，并写出 vz_c [m/s] 与力误差 f_err [N]
  double step(double f_z_meas, double dt, double& vz_out, double& f_err_out);

  double z() const { return z_c_; }
  double vz() const { return vz_c_; }
  const ZForceAdmittanceConfig& config() const { return cfg_; }

private:
  ZForceAdmittanceConfig cfg_;
  double z_c_{0.15};
  double vz_c_{0.0};
  double int_err_{0.0};
};

/**
 * @brief 零堆分配 6-DOF 阻尼最小二乘闭环逆运动学（DLS-CLIK）单步求解器
 */
class DlsClikSolver
{
public:
  using Vec3 = Eigen::Vector3d;
  using Mat3 = Eigen::Matrix3d;
  using Vec6 = Eigen::Matrix<double, 6, 1>;
  using Mat6 = Eigen::Matrix<double, 6, 6>;

  explicit DlsClikSolver(const ClikConfig& cfg = ClikConfig{});

  static Vec3 rotationErrorWorld(const Mat3& R_cur, const Mat3& R_des);

  /// 单拍 6-DOF DLS-CLIK 更新，输出安全限幅后的 q_next 与 dq_out（全程栈分配，零堆分配）
  void step(const Vec6& q_cur,
            const Vec3& p_cur,
            const Mat3& R_cur,
            const Mat6& J6,
            const Vec3& p_des,
            const Mat3& R_des,
            const Vec3& v_des,
            const Vec3& w_des,
            double dt,
            Vec6& q_next_out,
            Vec6& dq_out) const;

private:
  ClikConfig cfg_;
};

}  // namespace piper_control::control

#endif  // PIPER_CONTROL_CONTROL_HYBRID_FORCE_POSITION_HPP
