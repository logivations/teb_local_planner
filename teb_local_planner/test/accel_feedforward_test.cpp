// Acceleration feed-forward (accel_feedforward.h): while the plan accelerates, the forward command leads
// with the planned speed control_accel_feedforward_s ahead, because the tricycle's traction drive follows
// speed steps with a ~1.2 s lag while accelerating (kauf-amr3 2026-12-10: 0.18-0.19 m/s^2 against the
// planned 0.4 m/s^2).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

#include "teb_local_planner/accel_feedforward.h"
#include "teb_local_planner/field_speed_limit.h"

using teb_local_planner::FieldSpeedLimitConfig;
namespace aff = teb_local_planner::accel_feedforward;
namespace fsl = teb_local_planner::field_speed_limit;

namespace
{

constexpr double kWheelbase = 1.2526;
constexpr double kHorizon = 1.2;  // s, control_accel_feedforward_s

FieldSpeedLimitConfig defaultLadder()
{
  FieldSpeedLimitConfig cfg;
  cfg.enabled = true;
  cfg.steering_edges = {0.1745, 0.2967, 0.5934, 1.5708};
  cfg.wheel_speeds = {1.479, 1.182, 0.984, 0.489};
  cfg.backward_wheel_speed = 0.489;
  cfg.angle_margin = 0.02;
  cfg.ramp = 0.03;
  return cfg;
}

// Planned speed profile sampled the way TebLocalPlannerROS samples the planner.
std::vector<aff::PlannedSpeed> sample(const std::function<double(double)>& v_of_t, double horizon = kHorizon)
{
  std::vector<aff::PlannedSpeed> plan;
  auto at = [&](double t, double& v, double& omega) {
    v = v_of_t(t);
    omega = 0.0;
    return true;
  };
  EXPECT_TRUE(aff::samplePlan(at, horizon, plan));
  return plan;
}

// TEB plan accelerating with acc_lim_x 0.4 m/s^2 from the commanded 0.4 m/s
double ramp(double t) { return 0.4 + 0.4 * t; }

double steering(double v, double omega) { return fsl::steeringAngle(v, omega, kWheelbase); }

}  // namespace

// Regression: the command was the speed of the first plan segment, so the lagging drive made half the
// planned acceleration. Accelerating plan -> the command is the planned speed at the look-ahead time.
TEST(AccelFeedforward, acceleratingPlanCommandsThePlannedSpeedAhead)
{
  const auto plan = sample(ramp);
  ASSERT_DOUBLE_EQ(plan.back().t, kHorizon);
  double v = 0.4, omega = 0.05;
  const double steering_before = steering(v, omega);
  ASSERT_TRUE(aff::apply(v, omega, plan, plan.front().v, aff::Limits{}));
  EXPECT_NEAR(v, ramp(kHorizon), 1e-12);
  // the curve the plan drives stays the same: omega scaled with v, steering angle unchanged
  EXPECT_NEAR(omega, 0.05 * ramp(kHorizon) / 0.4, 1e-12);
  EXPECT_NEAR(steering(v, omega), steering_before, 1e-9);
}

// Regression (closed-loop simulation, control_latency_test): TEB's first plan segment already leads the
// plan's start speed (~0.25 m/s); the planned speed at the look-ahead time on top of that made the drive
// accelerate twice as hard as planned. Only the plan's increase after the first segment is added to the
// start speed; a first segment below the start speed does not add anything.
TEST(AccelFeedforward, firstSegmentLeadOverTheStartSpeedIsNotAddedTwice)
{
  const double v_start = 0.3;
  const auto plan = sample(ramp);  // first segment 0.4 m/s, 0.1 m/s above the start speed
  double v = 0.4, omega = 0.05;
  const double steering_before = steering(v, omega);
  ASSERT_TRUE(aff::apply(v, omega, plan, v_start, aff::Limits{}));
  EXPECT_NEAR(v, v_start + (ramp(kHorizon) - ramp(0.0)), 1e-12);
  EXPECT_NEAR(steering(v, omega), steering_before, 1e-9);

  // first segment below the start speed (TEB brakes the start a little): target is the planned speed
  v = 0.4;
  omega = 0.05;
  ASSERT_TRUE(aff::apply(v, omega, plan, 0.45, aff::Limits{}));
  EXPECT_NEAR(v, ramp(kHorizon), 1e-12);

  // the lead eats the whole planned increase: nothing to raise
  v = 0.4;
  omega = 0.05;
  EXPECT_FALSE(aff::apply(v, omega, plan, 0.4 - 0.4 * kHorizon, aff::Limits{}));
  EXPECT_DOUBLE_EQ(v, 0.4);
}

// Regression guard against overshoot: a plan that levels off within the look-ahead must not be
// extrapolated past its plateau (the first-order drive approaches the plateau without overshoot).
TEST(AccelFeedforward, planLevellingOffCommandsThePlateau)
{
  const auto plan = sample([](double t) { return std::min(ramp(t), 0.6); });
  double v = 0.4, omega = -0.1;
  const double steering_before = steering(v, omega);
  ASSERT_TRUE(aff::apply(v, omega, plan, plan.front().v, aff::Limits{}));
  EXPECT_NEAR(v, 0.6, 1e-12);
  EXPECT_NEAR(steering(v, omega), steering_before, 1e-9);
}

// The feed-forward must not force an acceleration the plan does not want: a plan that brakes within the
// look-ahead (curve, obstacle, goal) keeps its command, also when the speed at the look-ahead time is
// still above the command.
TEST(AccelFeedforward, planSlowingWithinTheLookAheadKeepsTheCommand)
{
  const std::vector<std::function<double(double)>> slowing = {
      [](double t) { return 0.6 - 0.4 * t; },  // braking
      [](double t) { return t < 0.6 ? ramp(t) : ramp(0.6) - 0.4 * (t - 0.6); },  // up, then braking (ends at 0.4)
      [](double t) { return t < 0.4 ? ramp(t) : (t < 0.8 ? 0.45 : ramp(t)); },  // dip below its own speed, ends at 0.88
  };
  for (const auto& profile : slowing)
  {
    const auto plan = sample(profile);
    double v = 0.4, omega = 0.05;
    EXPECT_FALSE(aff::apply(v, omega, plan, plan.front().v, aff::Limits{}));
    EXPECT_DOUBLE_EQ(v, 0.4);
    EXPECT_DOUBLE_EQ(omega, 0.05);
  }
}

// The raised command must stay within max_vel_x (as reduced this cycle, e.g. by the feasibility check)
// and max_vel_theta, else the feed-forward bypasses saturateVelocity.
TEST(AccelFeedforward, raisedCommandStaysWithinTheSpeedLimits)
{
  const auto plan = sample(ramp);
  aff::Limits limits;
  limits.vmax = 0.55;
  double v = 0.4, omega = 0.0;
  ASSERT_TRUE(aff::apply(v, omega, plan, plan.front().v, limits));
  EXPECT_DOUBLE_EQ(v, 0.55);

  limits.max_omega = 0.3;
  v = 0.4;
  omega = 0.25;
  const double steering_before = steering(v, omega);
  ASSERT_TRUE(aff::apply(v, omega, plan, plan.front().v, limits));
  EXPECT_NEAR(omega, 0.3, 1e-12);
  EXPECT_NEAR(v, 0.4 * 0.3 / 0.25, 1e-12);
  EXPECT_NEAR(steering(v, omega), steering_before, 1e-9);

  // already at the limit: nothing to raise
  v = 0.55;
  omega = 0.0;
  EXPECT_FALSE(aff::apply(v, omega, plan, plan.front().v, limits));
}

// With the field speed limit the lead must not push the drive-wheel speed above the collision monitor's
// cap of the command's steering angle (the collision monitor would cut it hard), and must not lower a
// command that is already above it (that is TEB's soft constraint's business, not the feed-forward's).
TEST(AccelFeedforward, fieldCapLimitsTheDriveWheelSpeedAtTheSameSteeringAngle)
{
  const FieldSpeedLimitConfig field = defaultLadder();
  aff::Limits limits;
  limits.field = &field;
  limits.wheelbase = kWheelbase;
  const auto plan = sample([](double t) { return 0.5 + 0.5 * t; });  // ends at 1.1 m/s

  // steering angle 0.4 rad: bucket (0.2967, 0.5934], cap 0.984 m/s
  const double angle = 0.4;
  double v = 0.5, omega = 0.5 * std::tan(angle) / kWheelbase;
  const double cap = fsl::wheelSpeedLimit(field, v, omega, kWheelbase);
  ASSERT_NEAR(cap, 0.984, 1e-9);
  ASSERT_TRUE(aff::apply(v, omega, plan, plan.front().v, limits));
  EXPECT_NEAR(fsl::wheelSpeed(v, omega, kWheelbase), cap, 1e-9);
  EXPECT_GT(v, 0.5);
  EXPECT_NEAR(steering(v, omega), angle, 1e-9);

  // already above the cap at this angle: unchanged, not lowered
  v = 0.95;
  omega = 0.95 * std::tan(angle) / kWheelbase;
  const auto fast_plan = sample([](double t) { return 0.95 + 0.5 * t; });
  EXPECT_FALSE(aff::apply(v, omega, fast_plan, fast_plan.front().v, limits));
  EXPECT_DOUBLE_EQ(v, 0.95);
}

// Near standstill the curvature omega / v is not defined (turn on the spot, flickering protection holds
// -0.01 m/s) and reverse commands are not fed forward: scaling them would change the steering angle or
// the direction.
TEST(AccelFeedforward, noFeedforwardNearStandstillOrInReverse)
{
  const auto plan = sample(ramp);
  for (double v0 : {0.0, 0.03, -0.01, -0.3})
  {
    double v = v0, omega = 0.2;
    EXPECT_FALSE(aff::apply(v, omega, plan, plan.front().v, aff::Limits{}));
    EXPECT_DOUBLE_EQ(v, v0);
    EXPECT_DOUBLE_EQ(omega, 0.2);
  }
}
