/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, Logivations GmbH.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the conditions of the
 *  BSD license of this package are met.
 *
 *********************************************************************/

#ifndef ACCEL_FEEDFORWARD_H_
#define ACCEL_FEEDFORWARD_H_

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "teb_local_planner/field_speed_limit.h"

namespace teb_local_planner
{

/**
 * @brief Acceleration feed-forward of the forward speed command (control_accel_feedforward_s).
 *
 * The tricycle's traction drive (Curtis F2-A speed loop) follows a speed step like a first-order lag
 * of ~1.2 s while it accelerates (kauf-amr3 2026-12-10: a lead of 0.24-0.31 m/s of the command over
 * the measured speed gives only 0.18-0.19 m/s^2). TEB plans acc_lim_x 0.4 m/s^2 but commands the
 * speed of its first plan segment, so the drive makes about half the planned acceleration. Instead of
 * raising acc_lim_x (TEB would plan accelerations and braking the robot cannot do) the command leads:
 * while the plan keeps accelerating, the command is the plan's start speed plus the speed increase the
 * plan has over the next feedforward_time, so a first-order drive with that time constant follows the
 * planned ramp (command c = v + tau * a).
 *
 * The increase is counted from the first plan segment, not from the start speed: TEB's first segment
 * already leads the start speed (soft acceleration constraint at the start, ~0.25 m/s in simulation),
 * and the planned speed at feedforward_time on top of that lead made the simulated drive accelerate
 * twice as hard as planned. A first segment below the start speed adds nothing.
 *
 * Only forward commands at or above kMinSpeed are raised, and only when the plan does not slow down
 * within the look-ahead (each sampled speed at least the previous one, within kSpeedTolerance) and
 * the target is above the command. Where the plan levels off within the look-ahead the increase ends
 * at the plateau, which the first-order drive approaches without overshoot. The raised speed is capped
 * by vmax, by max_omega and, with a field speed limit, by the
 * drive-wheel speed cap at the command's steering angle; it is never below the original command.
 *
 * The steering angle is kept exactly: omega is scaled with the same factor as v (omega / v constant).
 *
 * Pure, ROS-free (unit-tested in test/accel_feedforward_test.cpp).
 */
namespace accel_feedforward
{

constexpr double kMinSpeed = 0.05;  //!< [m/s] below this the curvature omega / v is not well defined
constexpr double kSpeedTolerance = 0.01;  //!< [m/s] optimizer wobble of the planned segment speeds still counted as "not slowing"
constexpr double kSampleStep = 0.05;  //!< [s] plan sampling step, well below dt_ref so that every segment is seen

//! Planned forward speed of the trajectory at time t after the plan start.
struct PlannedSpeed
{
  double t;
  double v;
};

struct Limits
{
  double vmax = std::numeric_limits<double>::infinity();  //!< [m/s] forward speed cap of this cycle (as in saturateVelocity)
  double max_omega = std::numeric_limits<double>::infinity();  //!< [rad/s] turn rate cap
  const FieldSpeedLimitConfig* field = nullptr;  //!< field speed limit ladder (car-like), nullptr = none
  double wheelbase = 0.0;  //!< [m] for the field speed limit
};

/**
 * @brief Sample the planned forward speed over [0, horizon] every kSampleStep, the last sample at horizon.
 * @param planned_velocity_at callable bool(double t, double& v, double& omega), e.g. a
 *        PlannerInterface::getPlannedVelocityAt
 * @return false if the plan could not be sampled (plan is then incomplete)
 */
template <typename PlannedVelocityAt>
inline bool samplePlan(const PlannedVelocityAt& planned_velocity_at, double horizon, std::vector<PlannedSpeed>& plan)
{
  plan.clear();
  if (!(horizon > 0.0))
    return false;
  const int n = static_cast<int>(std::ceil(horizon / kSampleStep - 1e-9));
  plan.reserve(n + 1);
  for (int i = 0; i <= n; ++i)
  {
    const double t = std::min(i * kSampleStep, horizon);
    double v, omega;
    if (!planned_velocity_at(t, v, omega))
      return false;
    plan.push_back({t, v});
  }
  return true;
}

/**
 * @brief Raise the forward command to the plan's start speed plus its speed increase over the look-ahead.
 * @param v [in,out] forward speed command [m/s]
 * @param omega [in,out] turn rate command [rad/s], scaled with v
 * @param plan planned speeds sampled over [0, feedforward_time] in increasing t, the first one at 0
 *             (first plan segment), the last one at feedforward_time
 * @param v_start start velocity of the plan [m/s] (the predicted or measured speed TEB planned from)
 * @param limits caps of the raised command
 * @return true if the command was raised
 */
inline bool apply(double& v, double& omega, const std::vector<PlannedSpeed>& plan, double v_start,
                  const Limits& limits)
{
  if (plan.empty() || !std::isfinite(v) || !std::isfinite(omega) || v < kMinSpeed)
    return false;

  // the plan must not slow down within the look-ahead (no acceleration the plan does not want)
  for (std::size_t i = 1; i < plan.size(); ++i)
  {
    if (plan[i].v < plan[i - 1].v - kSpeedTolerance)
      return false;
  }
  // planned speed at the end of the look-ahead without the first segment's lead over the start speed
  const double first_segment_lead = std::max(0.0, plan.front().v - v_start);
  const double v_ahead = plan.back().v - first_segment_lead;
  if (!std::isfinite(v_ahead) || !(v_ahead > v))
    return false;

  double v_new = std::min(v_ahead, limits.vmax);
  if (omega != 0.0 && std::isfinite(limits.max_omega))
    v_new = std::min(v_new, v * limits.max_omega / std::fabs(omega));
  if (limits.field)
  {
    // same steering angle at every speed: the cap of that angle over the wheel speed per unit of v
    const double cap = field_speed_limit::wheelSpeedLimit(*limits.field, v, omega, limits.wheelbase);
    const double wheel_per_v = field_speed_limit::wheelSpeed(v, omega, limits.wheelbase) / v;
    if (std::isfinite(cap) && wheel_per_v > 0.0)
      v_new = std::min(v_new, cap / wheel_per_v);
  }
  if (!(v_new > v))
    return false;

  omega *= v_new / v;
  v = v_new;
  return true;
}

}  // namespace accel_feedforward

}  // namespace teb_local_planner

#endif  // ACCEL_FEEDFORWARD_H_
