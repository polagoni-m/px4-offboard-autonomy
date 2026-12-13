#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "px4_offboard_control/mpc.hpp"

using px4_offboard_control::AxisModel;
using px4_offboard_control::LinearMpc;
using px4_offboard_control::MpcConfig;
using px4_offboard_control::MpcReference;

namespace
{

/// Continuous-time first-order-lag plant integrated with small Euler steps.
struct LagPlant
{
  Eigen::Vector3d p{Eigen::Vector3d::Zero()};
  Eigen::Vector3d v{Eigen::Vector3d::Zero()};
  double tau_xy;
  double tau_z;
  int substeps{100};

  void step(const Eigen::Vector3d & u, double dt)
  {
    const int n = substeps;
    const double h = dt / n;
    for (int i = 0; i < n; ++i) {
      const Eigen::Vector3d a((u.x() - v.x()) / tau_xy, (u.y() - v.y()) / tau_xy,
        (u.z() - v.z()) / tau_z);
      p += v * h;
      v += a * h;
    }
  }
};

MpcReference constantReference(const Eigen::Vector3d & p, int horizon)
{
  MpcReference ref;
  for (int k = 0; k <= horizon; ++k) {
    ref.position.push_back(p);
    ref.velocity.push_back(Eigen::Vector3d::Zero());
    ref.acceleration.push_back(Eigen::Vector3d::Zero());
  }
  return ref;
}

}  // namespace

TEST(Mpc, ExactDiscretisationMatchesFineIntegration)
{
  const double tau = 0.4;
  const double dt = 0.1;
  const auto m = AxisModel::discretise(tau, dt);
  LagPlant plant{Eigen::Vector3d::Zero(), Eigen::Vector3d(0.5, 0, 0), tau, tau, 20000};
  plant.step(Eigen::Vector3d(2.0, 0, 0), dt);
  const Eigen::Vector2d x_next = m.a * Eigen::Vector2d(0.0, 0.5) + m.b * 2.0;
  EXPECT_NEAR(x_next(0), plant.p.x(), 1e-4);
  EXPECT_NEAR(x_next(1), plant.v.x(), 1e-4);
}

TEST(Mpc, ConvergesToSetpointOnMatchingModel)
{
  MpcConfig cfg;
  LinearMpc mpc(cfg);
  LagPlant plant{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), cfg.tau_xy, cfg.tau_z};
  const Eigen::Vector3d target(5.0, -3.0, 2.0);
  const auto ref = constantReference(target, cfg.horizon);
  Eigen::Vector3d u_prev = Eigen::Vector3d::Zero();
  const double control_dt = 0.02;
  for (int i = 0; i < 500; ++i) {  // 10 s
    const auto res = mpc.solve(plant.p, plant.v, ref, u_prev);
    ASSERT_TRUE(res.velocity_command.allFinite());
    plant.step(res.velocity_command, control_dt);
    u_prev = res.velocity_command;
  }
  EXPECT_LT((plant.p - target).norm(), 0.02);
  EXPECT_LT(plant.v.norm(), 0.02);
}

TEST(Mpc, SatisfiesInputAndAccelerationConstraints)
{
  MpcConfig cfg;
  cfg.v_max_xy = 2.0;
  cfg.v_max_z = 1.0;
  cfg.a_max_xy = 1.5;
  cfg.a_max_z = 1.0;
  LinearMpc mpc(cfg);
  LagPlant plant{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), cfg.tau_xy, cfg.tau_z};
  // A far-away target saturates every constraint.
  const auto ref = constantReference(Eigen::Vector3d(100.0, -100.0, 50.0), cfg.horizon);
  Eigen::Vector3d u_prev = Eigen::Vector3d::Zero();
  int solved = 0;
  for (int i = 0; i < 300; ++i) {
    const auto res = mpc.solve(plant.p, plant.v, ref, u_prev);
    const Eigen::Vector3d & u = res.velocity_command;
    EXPECT_LE(std::abs(u.x()), cfg.v_max_xy + 1e-9);
    EXPECT_LE(std::abs(u.y()), cfg.v_max_xy + 1e-9);
    EXPECT_LE(std::abs(u.z()), cfg.v_max_z + 1e-9);
    // Model acceleration at the start of the step: (u - v) / tau.
    EXPECT_LE(std::abs(u.x() - plant.v.x()) / cfg.tau_xy, cfg.a_max_xy + 1e-6);
    EXPECT_LE(std::abs(u.y() - plant.v.y()) / cfg.tau_xy, cfg.a_max_xy + 1e-6);
    EXPECT_LE(std::abs(u.z() - plant.v.z()) / cfg.tau_z, cfg.a_max_z + 1e-6);
    solved += res.solved ? 1 : 0;
    plant.step(u, 0.02);
    u_prev = u;
    // The plant velocity never exceeds the input bound (convex-combination property).
    EXPECT_LE(std::abs(plant.v.x()), cfg.v_max_xy + 1e-6);
    EXPECT_LE(std::abs(plant.v.z()), cfg.v_max_z + 1e-6);
  }
  EXPECT_EQ(solved, 300);
  // After 6 s the vehicle should be cruising at the velocity limit.
  EXPECT_NEAR(plant.v.x(), cfg.v_max_xy, 1e-2);
  EXPECT_NEAR(plant.v.z(), cfg.v_max_z, 1e-2);
}

TEST(Mpc, TracksRampWithFeedForwardWithoutSteadyStateLag)
{
  MpcConfig cfg;
  LinearMpc mpc(cfg);
  LagPlant plant{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), cfg.tau_xy, cfg.tau_z};
  const Eigen::Vector3d vel(1.0, 0.5, 0.2);
  Eigen::Vector3d u_prev = Eigen::Vector3d::Zero();
  const double control_dt = 0.02;
  double t = 0.0;
  double err = 0.0;
  for (int i = 0; i < 750; ++i) {  // 15 s
    MpcReference ref;
    for (int k = 0; k <= cfg.horizon; ++k) {
      ref.position.push_back(vel * (t + k * cfg.dt));
      ref.velocity.push_back(vel);
      ref.acceleration.push_back(Eigen::Vector3d::Zero());
    }
    const auto res = mpc.solve(plant.p, plant.v, ref, u_prev);
    plant.step(res.velocity_command, control_dt);
    u_prev = res.velocity_command;
    t += control_dt;
    err = (plant.p - vel * t).norm();
  }
  EXPECT_LT(err, 0.01);
}

TEST(Mpc, InfeasibleInitialVelocityFallsBackSafely)
{
  MpcConfig cfg;
  cfg.v_max_xy = 1.0;
  cfg.a_max_xy = 1.0;
  LinearMpc mpc(cfg);
  // |v0| = 10 m/s is far beyond v_max + tau * a_max: the hard constraints
  // cannot all hold, so the solver must not return garbage.
  const Eigen::Vector3d v0(10.0, 0.0, 0.0);
  const auto res = mpc.solve(
    Eigen::Vector3d::Zero(), v0, constantReference(Eigen::Vector3d::Zero(), cfg.horizon), v0);
  EXPECT_TRUE(res.velocity_command.allFinite());
  EXPECT_LE(std::abs(res.velocity_command.x()), cfg.v_max_xy + 1e-9);
}

TEST(Mpc, RejectsShortReference)
{
  MpcConfig cfg;
  LinearMpc mpc(cfg);
  MpcReference ref = constantReference(Eigen::Vector3d::Zero(), cfg.horizon - 1);
  EXPECT_THROW(
    mpc.solve(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), ref, Eigen::Vector3d::Zero()),
    std::invalid_argument);
}
