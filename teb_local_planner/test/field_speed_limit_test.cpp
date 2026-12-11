// Field speed limit ladder (field_speed_limit.h): the drive-wheel speed cap per steering angle of the
// collision monitor's safety fields and the continuous version EdgeFieldSpeedLimit optimizes against.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>

#include "teb_local_planner/field_speed_limit.h"

using teb_local_planner::FieldSpeedLimitConfig;
namespace fsl = teb_local_planner::field_speed_limit;

namespace
{

constexpr double kWheelbase = 1.2526;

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

}  // namespace

TEST(FieldSpeedLimit, DefaultLadderIsValid)
{
  std::string error;
  EXPECT_TRUE(fsl::validate(defaultLadder(), &error)) << error;
  EXPECT_TRUE(error.empty());
}

TEST(FieldSpeedLimit, InvalidLadders)
{
  FieldSpeedLimitConfig cfg = defaultLadder();
  cfg.wheel_speeds.pop_back();
  EXPECT_FALSE(fsl::validate(cfg));

  cfg = defaultLadder();
  cfg.steering_edges.clear();
  cfg.wheel_speeds.clear();
  EXPECT_FALSE(fsl::validate(cfg));

  cfg = defaultLadder();
  cfg.steering_edges[2] = cfg.steering_edges[1];  // not strictly increasing
  EXPECT_FALSE(fsl::validate(cfg));

  cfg = defaultLadder();
  cfg.wheel_speeds[2] = 1.3;  // faster than the bucket before
  EXPECT_FALSE(fsl::validate(cfg));

  cfg = defaultLadder();
  cfg.wheel_speeds[0] = 0.0;
  EXPECT_FALSE(fsl::validate(cfg));

  cfg = defaultLadder();
  cfg.backward_wheel_speed = -0.1;
  EXPECT_FALSE(fsl::validate(cfg));

  cfg = defaultLadder();
  cfg.angle_margin = -0.01;
  EXPECT_FALSE(fsl::validate(cfg));

  cfg = defaultLadder();
  cfg.anticipation_s = -0.4;  // a negative window would silently turn the anticipation off
  EXPECT_FALSE(fsl::validate(cfg));

  cfg = defaultLadder();
  cfg.ramp = 0.2;  // wider than bucket (0.1745, 0.2967]
  std::string error;
  EXPECT_FALSE(fsl::validate(cfg, &error));
  EXPECT_FALSE(error.empty());
}

TEST(FieldSpeedLimit, StepLimitMatchesCollisionMonitorBuckets)
{
  const FieldSpeedLimitConfig cfg = defaultLadder();
  EXPECT_DOUBLE_EQ(fsl::stepForwardLimit(cfg, 0.0), 1.479);
  EXPECT_DOUBLE_EQ(fsl::stepForwardLimit(cfg, 0.1745), 1.479);
  EXPECT_DOUBLE_EQ(fsl::stepForwardLimit(cfg, 0.1746), 1.182);
  EXPECT_DOUBLE_EQ(fsl::stepForwardLimit(cfg, -0.25), 1.182);
  EXPECT_DOUBLE_EQ(fsl::stepForwardLimit(cfg, 0.4), 0.984);
  EXPECT_DOUBLE_EQ(fsl::stepForwardLimit(cfg, 0.7), 0.489);
  EXPECT_DOUBLE_EQ(fsl::stepForwardLimit(cfg, M_PI_2), 0.489);
}

TEST(FieldSpeedLimit, ContinuousLimitShape)
{
  const FieldSpeedLimitConfig cfg = defaultLadder();
  // flat inside the bucket up to edge - margin - ramp
  EXPECT_DOUBLE_EQ(fsl::forwardLimit(cfg, 0.0), 1.479);
  EXPECT_DOUBLE_EQ(fsl::forwardLimit(cfg, 0.1745 - 0.05), 1.479);
  // halfway down the ramp
  EXPECT_NEAR(fsl::forwardLimit(cfg, 0.1745 - 0.035), 0.5 * (1.479 + 1.182), 1e-9);
  // the next cap is reached at edge - margin, where the collision monitor holds the steering
  EXPECT_NEAR(fsl::forwardLimit(cfg, 0.1745 - 0.02), 1.182, 1e-9);
  EXPECT_NEAR(fsl::forwardLimit(cfg, 0.2967 - 0.02), 0.984, 1e-9);
  EXPECT_NEAR(fsl::forwardLimit(cfg, 0.5934 - 0.02), 0.489, 1e-9);
  // symmetric
  EXPECT_DOUBLE_EQ(fsl::forwardLimit(cfg, -0.4), fsl::forwardLimit(cfg, 0.4));
  // beyond the last edge the last cap is kept
  EXPECT_DOUBLE_EQ(fsl::forwardLimit(cfg, 2.0), 0.489);
}

TEST(FieldSpeedLimit, ContinuousLimitBelowStepAndContinuous)
{
  const FieldSpeedLimitConfig cfg = defaultLadder();
  const double step = 1e-5;
  double max_slope = 0.0;  // steepest ramp of the ladder
  for (std::size_t i = 0; i + 1 < cfg.wheel_speeds.size(); ++i)
    max_slope = std::max(max_slope, (cfg.wheel_speeds[i] - cfg.wheel_speeds[i + 1]) / cfg.ramp);
  double prev = fsl::forwardLimit(cfg, 0.0);
  for (double a = 0.0; a <= M_PI_2; a += step)
  {
    const double c = fsl::forwardLimit(cfg, a);
    ASSERT_LE(c, fsl::stepForwardLimit(cfg, a) + 1e-12) << "a=" << a;
    ASSERT_LE(c, prev + 1e-12) << "not non-increasing at a=" << a;
    ASSERT_LE(prev - c, max_slope * step * 1.001 + 1e-12) << "jump at a=" << a;
    prev = c;
  }
}

TEST(FieldSpeedLimit, ZeroRampIsStepShiftedByMargin)
{
  FieldSpeedLimitConfig cfg = defaultLadder();
  cfg.ramp = 0.0;
  ASSERT_TRUE(fsl::validate(cfg));
  EXPECT_DOUBLE_EQ(fsl::forwardLimit(cfg, 0.1545), 1.479);
  EXPECT_DOUBLE_EQ(fsl::forwardLimit(cfg, 0.1546), 1.182);
}

TEST(FieldSpeedLimit, Kinematics)
{
  // straight
  EXPECT_DOUBLE_EQ(fsl::steeringAngle(1.0, 0.0, kWheelbase), 0.0);
  EXPECT_DOUBLE_EQ(fsl::wheelSpeed(1.0, 0.0, kWheelbase), 1.0);
  // turning on the spot = 90 deg
  EXPECT_NEAR(fsl::steeringAngle(0.0, 0.3, kWheelbase), M_PI_2, 1e-12);
  EXPECT_NEAR(fsl::steeringAngle(0.0, -0.3, kWheelbase), -M_PI_2, 1e-12);
  EXPECT_NEAR(fsl::wheelSpeed(0.0, 0.3, kWheelbase), 0.3 * kWheelbase, 1e-12);
  // L*omega == |v| -> 45 deg, sign by turn direction, same magnitude backward
  const double omega = 0.5 / kWheelbase;
  EXPECT_NEAR(fsl::steeringAngle(0.5, omega, kWheelbase), M_PI_4, 1e-12);
  EXPECT_NEAR(fsl::steeringAngle(0.5, -omega, kWheelbase), -M_PI_4, 1e-12);
  EXPECT_NEAR(fsl::steeringAngle(-0.5, omega, kWheelbase), M_PI_4, 1e-12);
  EXPECT_NEAR(fsl::wheelSpeed(-0.5, omega, kWheelbase), 0.5 * std::sqrt(2.0), 1e-12);
  // standstill
  EXPECT_DOUBLE_EQ(fsl::steeringAngle(0.0, 0.0, kWheelbase), 0.0);
  EXPECT_DOUBLE_EQ(fsl::wheelSpeed(0.0, 0.0, kWheelbase), 0.0);
}

TEST(FieldSpeedLimit, Penalty)
{
  const FieldSpeedLimitConfig cfg = defaultLadder();
  const double eps = 0.05;
  // straight at 1.3 m/s: inside the first bucket
  EXPECT_DOUBLE_EQ(fsl::penalty(cfg, 1.3, 0.0, kWheelbase, eps), 0.0);
  // straight at 1.5 m/s: above 1.479 - eps
  EXPECT_NEAR(fsl::penalty(cfg, 1.5, 0.0, kWheelbase, eps), 1.5 - (1.479 - eps), 1e-12);
  // 1.3 m/s with 0.4 rad/s (max_vel_theta): 21 deg -> third bucket, wheel 1.39 m/s > 0.984
  const double sa = fsl::steeringAngle(1.3, 0.4, kWheelbase);
  EXPECT_GT(sa, 0.2967);
  EXPECT_LT(sa, 0.5934 - 0.02 - 0.03);
  const double sw = fsl::wheelSpeed(1.3, 0.4, kWheelbase);
  EXPECT_NEAR(fsl::penalty(cfg, 1.3, 0.4, kWheelbase, eps), sw - (0.984 - eps), 1e-12);
  // 1.3 m/s with 0.1 rad/s: 5.5 deg, wheel 1.306 m/s, flat part of the first bucket
  EXPECT_DOUBLE_EQ(fsl::penalty(cfg, 1.3, 0.1, kWheelbase, eps), 0.0);
  // 1.3 m/s with 0.15 rad/s: 8.2 deg is on the ramp to the second bucket, wheel 1.314 m/s is too fast
  EXPECT_GT(fsl::penalty(cfg, 1.3, 0.15, kWheelbase, eps), 0.0);
  // 0.41 m/s wheel at 40 deg is fine, 0.6 is not
  const double v_ok = 0.41 * std::cos(0.7);
  const double w_ok = 0.41 * std::sin(0.7) / kWheelbase;
  EXPECT_DOUBLE_EQ(fsl::penalty(cfg, v_ok, w_ok, kWheelbase, eps), 0.0);
  EXPECT_GT(fsl::penalty(cfg, 0.6 * std::cos(0.7), 0.6 * std::sin(0.7) / kWheelbase, kWheelbase, eps), 0.0);
  // backward: single cap at all angles
  EXPECT_DOUBLE_EQ(fsl::penalty(cfg, -0.4, 0.0, kWheelbase, eps), 0.0);
  EXPECT_NEAR(fsl::penalty(cfg, -0.6, 0.0, kWheelbase, eps), 0.6 - (0.489 - eps), 1e-12);
  // standstill never penalized
  EXPECT_DOUBLE_EQ(fsl::penalty(cfg, 0.0, 0.0, kWheelbase, eps), 0.0);
}

TEST(FieldSpeedLimit, EmptyLadderDoesNotLimit)
{
  FieldSpeedLimitConfig cfg;
  EXPECT_TRUE(std::isinf(fsl::forwardLimit(cfg, 0.3)));
  EXPECT_DOUBLE_EQ(fsl::penalty(cfg, 5.0, 1.0, kWheelbase, 0.05), 0.0);
}

// kauf-amr3 2026-12-11 06:17:47: TEB kept 1.44 m/s on the segment before the turn-in and only slowed the
// turning segment, the monitor then held the wheel against the measured speed. The anticipation penalty
// charges the earlier segment's speed at the later segment's steering angle.
TEST(FieldSpeedLimit, AnticipatedPenaltyChargesTheSpeedAtTheLaterSteering)
{
  const FieldSpeedLimitConfig cfg = defaultLadder();
  const double eps = 0.05;
  // later segment at 0.89 m/s steering 0.22 rad (12.6 deg, second bucket, cap 1.182)
  const double delta = 0.22;
  const double v_j = 0.89;
  const double omega_j = v_j * std::tan(delta) / kWheelbase;
  ASSERT_NEAR(fsl::forwardLimit(cfg, delta), 1.182, 1e-12);
  // the turning segment itself fits its cap ...
  EXPECT_DOUBLE_EQ(fsl::penalty(cfg, v_j, omega_j, kWheelbase, eps), 0.0);
  // ... but 1.44 m/s on the straight segment before it does not fit that steering
  EXPECT_NEAR(fsl::anticipatedPenalty(cfg, 1.44, v_j, omega_j, kWheelbase, eps),
              1.44 / std::cos(delta) - (1.182 - eps), 1e-12);
  // a straight later segment does not charge anything
  EXPECT_DOUBLE_EQ(fsl::anticipatedPenalty(cfg, 1.40, 1.40, 0.0, kWheelbase, eps), 0.0);
  // a speed that fits: 1.0 m/s at 0.22 rad = 1.025 m/s wheel < 1.132
  EXPECT_DOUBLE_EQ(fsl::anticipatedPenalty(cfg, 1.0, v_j, omega_j, kWheelbase, eps), 0.0);
}

// The pair penalty must reduce to the per-segment penalty for the same motion, else the two edges pull the
// optimizer to different speeds on a constant curve.
TEST(FieldSpeedLimit, AnticipatedPenaltyOfTheSameMotionIsThePenalty)
{
  const FieldSpeedLimitConfig cfg = defaultLadder();
  const double eps = 0.05;
  for (double v : {1.3, 0.9, -0.6, 0.3})
    for (double omega : {0.0, 0.1, 0.4, -0.25})
      EXPECT_NEAR(fsl::anticipatedPenalty(cfg, v, v, omega, kWheelbase, eps),
                  fsl::penalty(cfg, v, omega, kWheelbase, eps), 1e-12)
          << "v " << v << " omega " << omega;
}

// Direction change between the segments (the wheel turns over standstill): nothing to anticipate. Turning
// on the spot later (v_j = 0) asks the earlier segment to be slow, with a finite penalty for the optimizer.
TEST(FieldSpeedLimit, AnticipatedPenaltyDirectionChangeAndTurnOnTheSpot)
{
  const FieldSpeedLimitConfig cfg = defaultLadder();
  const double eps = 0.05;
  EXPECT_DOUBLE_EQ(fsl::anticipatedPenalty(cfg, 0.5, -0.3, 0.3, kWheelbase, eps), 0.0);
  EXPECT_DOUBLE_EQ(fsl::anticipatedPenalty(cfg, -0.5, 0.3, 0.3, kWheelbase, eps), 0.0);
  const double pivot = fsl::anticipatedPenalty(cfg, 0.5, 0.0, 0.3, kWheelbase, eps);
  EXPECT_TRUE(std::isfinite(pivot));
  EXPECT_NEAR(pivot, 0.5 / fsl::kMinAnticipationCos - (0.489 - eps), 1e-12);
  // backward: the backward cap at the later steering
  EXPECT_NEAR(fsl::anticipatedPenalty(cfg, -0.45, -0.3, 0.2, kWheelbase, eps),
              0.45 / std::cos(fsl::steeringAngle(-0.3, 0.2, kWheelbase)) - (0.489 - eps), 1e-12);
}
