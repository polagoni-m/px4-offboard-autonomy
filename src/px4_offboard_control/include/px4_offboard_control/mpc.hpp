// Linear MPC that outputs velocity setpoints for PX4's velocity controller.
//
// Prediction model (per axis, axes decoupled):
//   p' = v
//   v' = (u - v) / tau
// i.e. PX4's closed velocity loop is approximated as a first-order lag from the
// velocity setpoint u to the vehicle velocity v. tau is a tuning value: a
// closed-loop fit to SITL data (px4_offboard_eval/fit_velocity_lag.py) is
// ill-conditioned, so it is not used directly. The model is discretised
// exactly (zero-order hold) with step dt.
//
// Cost over a horizon of N steps:
//   sum_k  q_pos (p_k - p_ref,k)^2 + q_vel (v_k - v_ref,k)^2      (k = 1..N, k = N weighted by terminal_scale)
//        + r_u (u_k - u_ref,k)^2 + r_du (u_k - u_{k-1})^2          (k = 0..N-1)
// with feed-forward input u_ref = v_ref + tau * a_ref (the input that keeps the
// lag model on the reference).
//
// Constraints (hard):
//   |u_k| <= v_max                       (input box)
//   |u_k - v_k| <= tau * a_max           (initial acceleration of each step)
// Because v_{k+1} is a convex combination of v_k and u_k, the input box also
// bounds every predicted velocity once |v_0| <= v_max, so no separate state
// constraint is needed. The QP is condensed (states eliminated), giving N
// decision variables per axis, and is solved with OSQP 0.6 (warm started).
#pragma once

#include <array>
#include <memory>
#include <vector>

#include <Eigen/Core>

namespace px4_offboard_control
{

struct MpcConfig
{
  int horizon{20};               ///< N
  double dt{0.1};                ///< prediction step [s]
  double tau_xy{0.3};            ///< velocity-loop time constant, horizontal [s]
  double tau_z{0.3};             ///< velocity-loop time constant, vertical [s]
  double q_pos{10.0};
  double q_vel{1.0};
  double r_u{0.5};
  double r_du{2.0};
  double terminal_scale{5.0};    ///< multiplies q_pos and q_vel at k = N
  double v_max_xy{3.0};          ///< per-axis velocity bound [m/s]
  double v_max_z{1.5};
  double a_max_xy{3.0};          ///< per-axis acceleration bound [m/s^2]
  double a_max_z{2.0};
  int max_iterations{4000};
  double eps{1e-4};
};

/// Reference over the horizon: index k = 0..N, element k at time t0 + k*dt.
struct MpcReference
{
  std::vector<Eigen::Vector3d> position;
  std::vector<Eigen::Vector3d> velocity;
  std::vector<Eigen::Vector3d> acceleration;
};

struct MpcResult
{
  Eigen::Vector3d velocity_command{Eigen::Vector3d::Zero()};
  /// Model-predicted acceleration over the first step (for logging / feed-forward).
  Eigen::Vector3d acceleration_command{Eigen::Vector3d::Zero()};
  std::vector<Eigen::Vector3d> predicted_position;  ///< k = 1..N
  bool solved{false};       ///< all three axis QPs reached OSQP_SOLVED
  int max_iterations{0};    ///< worst-case OSQP iterations over the axes
  double solve_time_s{0.0}; ///< wall-clock time of the three solves
};

/// Discrete lag model for one axis: x = [p, v], x+ = A x + B u.
struct AxisModel
{
  Eigen::Matrix2d a;
  Eigen::Vector2d b;
  static AxisModel discretise(double tau, double dt);
};

class AxisQp;  // OSQP wrapper, defined in mpc.cpp

class LinearMpc
{
public:
  explicit LinearMpc(const MpcConfig & config);
  ~LinearMpc();
  LinearMpc(const LinearMpc &) = delete;
  LinearMpc & operator=(const LinearMpc &) = delete;

  /// position/velocity: current estimate. reference must hold N+1 samples.
  /// previous_command: last applied velocity setpoint (for the rate penalty).
  MpcResult solve(
    const Eigen::Vector3d & position, const Eigen::Vector3d & velocity,
    const MpcReference & reference, const Eigen::Vector3d & previous_command);

  const MpcConfig & config() const {return config_;}

private:
  MpcConfig config_;
  std::array<std::unique_ptr<AxisQp>, 3> axes_;
};

}  // namespace px4_offboard_control
