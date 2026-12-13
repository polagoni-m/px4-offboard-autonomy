#include "px4_offboard_control/mpc.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include <osqp.h>

namespace px4_offboard_control
{

AxisModel AxisModel::discretise(double tau, double dt)
{
  if (!(tau > 0.0) || !(dt > 0.0)) {
    throw std::invalid_argument("tau and dt must be positive");
  }
  // Exact ZOH discretisation of p' = v, v' = (u - v)/tau.
  const double e = std::exp(-dt / tau);
  AxisModel m;
  m.a << 1.0, tau * (1.0 - e),
    0.0, e;
  m.b << dt - tau * (1.0 - e),
    1.0 - e;
  return m;
}

namespace
{

/// Compressed-sparse-column storage that owns its arrays.
struct CscStorage
{
  std::vector<c_float> x;
  std::vector<c_int> i;
  std::vector<c_int> p;
  csc mat{};

  CscStorage(const Eigen::MatrixXd & dense, bool upper_triangular)
  {
    const auto rows = dense.rows();
    const auto cols = dense.cols();
    p.push_back(0);
    for (Eigen::Index c = 0; c < cols; ++c) {
      for (Eigen::Index r = 0; r < rows; ++r) {
        if (upper_triangular && r > c) {
          continue;
        }
        const double v = dense(r, c);
        // Keep the diagonal even if zero so OSQP can update it later.
        if (v != 0.0 || (upper_triangular && r == c)) {
          x.push_back(static_cast<c_float>(v));
          i.push_back(static_cast<c_int>(r));
        }
      }
      p.push_back(static_cast<c_int>(x.size()));
    }
    mat.m = static_cast<c_int>(rows);
    mat.n = static_cast<c_int>(cols);
    mat.nzmax = static_cast<c_int>(x.size());
    mat.nz = -1;
    mat.x = x.data();
    mat.i = i.data();
    mat.p = p.data();
  }
};

}  // namespace

/// One condensed QP (N variables, 2N constraints) for a single axis.
class AxisQp
{
public:
  AxisQp(const AxisModel & model, const MpcConfig & cfg, double tau, double v_max, double a_max)
  : n_(cfg.horizon), tau_(tau), v_max_(v_max), a_max_(a_max), cfg_(cfg)
  {
    if (n_ < 2) {
      throw std::invalid_argument("MPC horizon must be >= 2");
    }
    // Prediction matrices: X = Sx x0 + Su U, X = [p1 v1 p2 v2 ... pN vN].
    sx_ = Eigen::MatrixXd::Zero(2 * n_, 2);
    su_ = Eigen::MatrixXd::Zero(2 * n_, n_);
    Eigen::Matrix2d a_pow = Eigen::Matrix2d::Identity();
    for (int k = 1; k <= n_; ++k) {
      a_pow = model.a * a_pow;  // A^k
      sx_.block(2 * (k - 1), 0, 2, 2) = a_pow;
      Eigen::Matrix2d a_j = Eigen::Matrix2d::Identity();
      for (int j = k - 1; j >= 0; --j) {  // A^(k-1-j) B
        su_.block(2 * (k - 1), j, 2, 1) = a_j * model.b;
        a_j = model.a * a_j;
      }
    }
    // State weights.
    q_diag_ = Eigen::VectorXd::Zero(2 * n_);
    for (int k = 1; k <= n_; ++k) {
      const double s = (k == n_) ? cfg.terminal_scale : 1.0;
      q_diag_(2 * (k - 1)) = s * cfg.q_pos;
      q_diag_(2 * (k - 1) + 1) = s * cfg.q_vel;
    }
    // First-difference operator for the input-rate penalty.
    d_ = Eigen::MatrixXd::Identity(n_, n_);
    for (int k = 1; k < n_; ++k) {
      d_(k, k - 1) = -1.0;
    }
    const Eigen::MatrixXd h = su_.transpose() * q_diag_.asDiagonal() * su_ +
      cfg.r_u * Eigen::MatrixXd::Identity(n_, n_) + cfg.r_du * d_.transpose() * d_;

    // Constraints: rows 0..N-1 input box, rows N..2N-1 acceleration |u_k - v_k|.
    ac_ = Eigen::MatrixXd::Zero(2 * n_, n_);
    ac_.topRows(n_) = Eigen::MatrixXd::Identity(n_, n_);
    for (int k = 0; k < n_; ++k) {
      ac_(n_ + k, k) = 1.0;
      if (k >= 1) {
        ac_.row(n_ + k) -= su_.row(2 * (k - 1) + 1);
      }
    }

    CscStorage p_csc(h, true);
    CscStorage a_csc(ac_, false);
    std::vector<c_float> q(n_, 0.0);
    std::vector<c_float> l(2 * n_, -1.0);
    std::vector<c_float> u(2 * n_, 1.0);

    OSQPData data{};
    data.n = n_;
    data.m = 2 * n_;
    data.P = &p_csc.mat;
    data.A = &a_csc.mat;
    data.q = q.data();
    data.l = l.data();
    data.u = u.data();

    OSQPSettings settings{};
    osqp_set_default_settings(&settings);
    settings.verbose = 0;
    settings.warm_start = 1;
    settings.polish = 0;
    settings.eps_abs = cfg.eps;
    settings.eps_rel = cfg.eps;
    settings.max_iter = cfg.max_iterations;
    // osqp_setup copies P and A, so the local storage may go out of scope.
    if (osqp_setup(&work_, &data, &settings) != 0 || work_ == nullptr) {
      throw std::runtime_error("OSQP setup failed");
    }
  }

  ~AxisQp()
  {
    if (work_ != nullptr) {
      osqp_cleanup(work_);
    }
  }

  AxisQp(const AxisQp &) = delete;
  AxisQp & operator=(const AxisQp &) = delete;

  struct Solution
  {
    double u0{0.0};
    double accel0{0.0};
    Eigen::VectorXd predicted_position;
    bool solved{false};
    int iterations{0};
  };

  Solution solve(
    double p0, double v0, const Eigen::VectorXd & p_ref, const Eigen::VectorXd & v_ref,
    const Eigen::VectorXd & u_ref, double u_prev)
  {
    const Eigen::Vector2d x0(p0, v0);
    Eigen::VectorXd x_ref(2 * n_);
    for (int k = 1; k <= n_; ++k) {
      x_ref(2 * (k - 1)) = p_ref(k);
      x_ref(2 * (k - 1) + 1) = v_ref(k);
    }
    Eigen::VectorXd e0 = Eigen::VectorXd::Zero(n_);
    e0(0) = 1.0;
    const Eigen::VectorXd f = su_.transpose() * q_diag_.asDiagonal() * (sx_ * x0 - x_ref) -
      cfg_.r_u * u_ref - cfg_.r_du * d_.transpose() * e0 * u_prev;

    std::vector<c_float> q(f.data(), f.data() + n_);
    std::vector<c_float> l(2 * n_);
    std::vector<c_float> u(2 * n_);
    const double da = tau_ * a_max_;
    for (int k = 0; k < n_; ++k) {
      l[k] = -v_max_;
      u[k] = v_max_;
      // v_k as an affine function of x0 (the U-dependent part lives in A).
      const double v_free = (k == 0) ? v0 : sx_.row(2 * (k - 1) + 1).dot(x0);
      l[n_ + k] = v_free - da;
      u[n_ + k] = v_free + da;
    }
    osqp_update_lin_cost(work_, q.data());
    osqp_update_bounds(work_, l.data(), u.data());
    osqp_solve(work_);

    Solution sol;
    const c_int status = work_->info->status_val;
    sol.iterations = static_cast<int>(work_->info->iter);
    sol.solved = (status == OSQP_SOLVED);
    const bool usable = sol.solved || status == OSQP_SOLVED_INACCURATE ||
      status == OSQP_MAX_ITER_REACHED;
    Eigen::VectorXd u_opt(n_);
    if (usable) {
      for (int k = 0; k < n_; ++k) {
        u_opt(k) = work_->solution->x[k];
      }
    } else {
      // Infeasible (e.g. |v0| far beyond the bound): fall back to the
      // feed-forward input, saturated, and let the caller flag it.
      u_opt = u_ref.head(n_);
    }
    // Enforce the hard bounds exactly on the applied input (OSQP tolerance).
    // The velocity box is applied last so it wins if the two conflict, which
    // only happens when |v0| > v_max + tau * a_max (infeasible problem).
    u_opt(0) = std::clamp(u_opt(0), v0 - da, v0 + da);
    u_opt(0) = std::clamp(u_opt(0), -v_max_, v_max_);
    sol.u0 = u_opt(0);
    sol.accel0 = (sol.u0 - v0) / tau_;
    const Eigen::VectorXd x_pred = sx_ * x0 + su_ * u_opt;
    sol.predicted_position.resize(n_);
    for (int k = 0; k < n_; ++k) {
      sol.predicted_position(k) = x_pred(2 * k);
    }
    return sol;
  }

private:
  int n_;
  double tau_;
  double v_max_;
  double a_max_;
  MpcConfig cfg_;
  Eigen::MatrixXd sx_;
  Eigen::MatrixXd su_;
  Eigen::VectorXd q_diag_;
  Eigen::MatrixXd d_;
  Eigen::MatrixXd ac_;
  OSQPWorkspace * work_{nullptr};
};

LinearMpc::LinearMpc(const MpcConfig & config)
: config_(config)
{
  const AxisModel m_xy = AxisModel::discretise(config.tau_xy, config.dt);
  const AxisModel m_z = AxisModel::discretise(config.tau_z, config.dt);
  axes_[0] = std::make_unique<AxisQp>(m_xy, config, config.tau_xy, config.v_max_xy,
      config.a_max_xy);
  axes_[1] = std::make_unique<AxisQp>(m_xy, config, config.tau_xy, config.v_max_xy,
      config.a_max_xy);
  axes_[2] = std::make_unique<AxisQp>(m_z, config, config.tau_z, config.v_max_z, config.a_max_z);
}

LinearMpc::~LinearMpc() = default;

MpcResult LinearMpc::solve(
  const Eigen::Vector3d & position, const Eigen::Vector3d & velocity,
  const MpcReference & reference, const Eigen::Vector3d & previous_command)
{
  const int n = config_.horizon;
  if (static_cast<int>(reference.position.size()) < n + 1 ||
    static_cast<int>(reference.velocity.size()) < n + 1 ||
    static_cast<int>(reference.acceleration.size()) < n + 1)
  {
    throw std::invalid_argument("MPC reference must contain horizon + 1 samples");
  }
  const auto t_start = std::chrono::steady_clock::now();
  MpcResult result;
  result.solved = true;
  result.predicted_position.assign(n, Eigen::Vector3d::Zero());
  for (int axis = 0; axis < 3; ++axis) {
    const double tau = axis < 2 ? config_.tau_xy : config_.tau_z;
    Eigen::VectorXd p_ref(n + 1);
    Eigen::VectorXd v_ref(n + 1);
    Eigen::VectorXd u_ref(n);
    for (int k = 0; k <= n; ++k) {
      p_ref(k) = reference.position[k](axis);
      v_ref(k) = reference.velocity[k](axis);
    }
    for (int k = 0; k < n; ++k) {
      u_ref(k) = reference.velocity[k](axis) + tau * reference.acceleration[k](axis);
    }
    const auto sol = axes_[axis]->solve(
      position(axis), velocity(axis), p_ref, v_ref, u_ref, previous_command(axis));
    result.velocity_command(axis) = sol.u0;
    result.acceleration_command(axis) = sol.accel0;
    result.solved = result.solved && sol.solved;
    result.max_iterations = std::max(result.max_iterations, sol.iterations);
    for (int k = 0; k < n; ++k) {
      result.predicted_position[k](axis) = sol.predicted_position(k);
    }
  }
  result.solve_time_s =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
  return result;
}

}  // namespace px4_offboard_control
