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

#ifndef FIELD_SPEED_LIMIT_H_
#define FIELD_SPEED_LIMIT_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace teb_local_planner
{

/**
 * @brief Wheel speed caps of the collision monitor's safety fields per steering angle (car-like robot).
 *
 * Tricycle: one steered drive wheel at distance wheelbase L from base_link (fixed axle). The safety
 * lidar fields exist only up to a certain drive-wheel speed per steering angle bucket, so the collision
 * monitor caps the wheel speed by |steering angle|: bucket i covers (steering_edges[i-1], steering_edges[i]]
 * and allows wheel_speeds[i]. When the speed is too high for the next bucket, the collision monitor
 * holds the steering at (edge - angle_margin), so the slower cap is already reached at that angle.
 *
 * Backward motion has a single cap (backward_wheel_speed) for all angles.
 *
 * Pure math, no ROS / g2o dependencies (unit-tested in test/field_speed_limit_test.cpp).
 */
struct FieldSpeedLimitConfig
{
  bool enabled = false; //!< Add the EdgeFieldSpeedLimit soft constraint (car-like robots only)
  std::vector<double> steering_edges; //!< Upper |steering angle| edge [rad] of each bucket, strictly increasing
  std::vector<double> wheel_speeds; //!< Forward wheel speed cap [m/s] of each bucket, same length, non-increasing
  double backward_wheel_speed = 0.0; //!< Wheel speed cap [m/s] when driving backward (all angles)
  double angle_margin = 0.0; //!< [rad] the slower cap applies from (edge - angle_margin)
  double ramp = 0.0; //!< [rad] width of the linear ramp ending at (edge - angle_margin), keeps the limit continuous
  //! [s] anticipation: the speed of a segment must also fit the steering of the segments that start within
  //! this time after it (the drive brakes and the wheel turns late); 0 = each segment against its own steering
  double anticipation_s = 0.0;
};

namespace field_speed_limit
{

/**
 * @brief Check the ladder.
 * @param cfg ladder to check
 * @param error if not null, receives the reason when the ladder is invalid
 * @return true if the ladder can be used
 */
inline bool validate(const FieldSpeedLimitConfig& cfg, std::string* error = nullptr)
{
  std::ostringstream reason;
  const std::size_t n = cfg.steering_edges.size();
  if (n == 0)
    reason << "steering_edges is empty";
  else if (cfg.wheel_speeds.size() != n)
    reason << "steering_edges has " << n << " entries but wheel_speeds has " << cfg.wheel_speeds.size();
  else if (!std::isfinite(cfg.angle_margin) || cfg.angle_margin < 0.0)
    reason << "angle_margin must be >= 0 (is " << cfg.angle_margin << ")";
  else if (!std::isfinite(cfg.ramp) || cfg.ramp < 0.0)
    reason << "ramp must be >= 0 (is " << cfg.ramp << ")";
  else if (!std::isfinite(cfg.anticipation_s) || cfg.anticipation_s < 0.0)
    reason << "anticipation_s must be >= 0 (is " << cfg.anticipation_s << ")";
  else if (!std::isfinite(cfg.backward_wheel_speed) || cfg.backward_wheel_speed <= 0.0)
    reason << "backward_wheel_speed must be > 0 (is " << cfg.backward_wheel_speed << ")";
  else
  {
    for (std::size_t i = 0; i < n; ++i)
    {
      if (!std::isfinite(cfg.steering_edges[i]) || cfg.steering_edges[i] <= 0.0)
      {
        reason << "steering_edges[" << i << "] must be > 0 (is " << cfg.steering_edges[i] << ")";
        break;
      }
      if (!std::isfinite(cfg.wheel_speeds[i]) || cfg.wheel_speeds[i] <= 0.0)
      {
        reason << "wheel_speeds[" << i << "] must be > 0 (is " << cfg.wheel_speeds[i] << ")";
        break;
      }
      if (i == 0)
        continue;
      if (cfg.steering_edges[i] <= cfg.steering_edges[i - 1])
      {
        reason << "steering_edges must be strictly increasing (" << cfg.steering_edges[i - 1] << " >= "
               << cfg.steering_edges[i] << ")";
        break;
      }
      if (cfg.wheel_speeds[i] > cfg.wheel_speeds[i - 1])
      {
        reason << "wheel_speeds must not increase with the steering angle (" << cfg.wheel_speeds[i - 1] << " < "
               << cfg.wheel_speeds[i] << ")";
        break;
      }
      if (cfg.steering_edges[i] - cfg.steering_edges[i - 1] < cfg.ramp)
      {
        reason << "bucket (" << cfg.steering_edges[i - 1] << ", " << cfg.steering_edges[i]
               << "] is narrower than ramp " << cfg.ramp;
        break;
      }
    }
  }

  const std::string text = reason.str();
  if (error)
    *error = text;
  return text.empty();
}

/**
 * @brief Forward wheel speed cap the collision monitor applies at this steering angle (step function).
 *
 * Beyond the last edge the last cap is kept. Returns +inf for an empty ladder.
 */
inline double stepForwardLimit(const FieldSpeedLimitConfig& cfg, double steering_angle)
{
  const double a = std::fabs(steering_angle);
  const std::size_t n = std::min(cfg.steering_edges.size(), cfg.wheel_speeds.size());
  if (n == 0)
    return std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < n; ++i)
  {
    if (a <= cfg.steering_edges[i])
      return cfg.wheel_speeds[i];
  }
  return cfg.wheel_speeds[n - 1];
}

/**
 * @brief Continuous forward wheel speed limit for the optimizer.
 *
 * Flat cap inside each bucket, then a linear ramp of width cfg.ramp ending at (edge - angle_margin), where
 * it reaches the next (slower) cap. For a valid ladder it is <= stepForwardLimit() at every angle.
 * Beyond the last edge the last cap is kept. Returns +inf for an empty ladder.
 */
inline double forwardLimit(const FieldSpeedLimitConfig& cfg, double steering_angle)
{
  const double a = std::fabs(steering_angle);
  const std::size_t n = std::min(cfg.steering_edges.size(), cfg.wheel_speeds.size());
  if (n == 0)
    return std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i + 1 < n; ++i)
  {
    const double ramp_end = cfg.steering_edges[i] - cfg.angle_margin;
    const double ramp_start = ramp_end - cfg.ramp;
    if (a <= ramp_start)
      return cfg.wheel_speeds[i];
    if (a < ramp_end) // only reached with ramp > 0
    {
      const double t = (a - ramp_start) / cfg.ramp;
      return cfg.wheel_speeds[i] + t * (cfg.wheel_speeds[i + 1] - cfg.wheel_speeds[i]);
    }
  }
  return cfg.wheel_speeds[n - 1];
}

/**
 * @brief Steering angle [rad] of the drive wheel: atan2(L*omega, |v|).
 *
 * In [-pi/2, pi/2], sign by turn direction (sign of omega); turning on the spot (v = 0) is +-pi/2.
 * When reversing, the physical wheel angle has the opposite sign, which does not matter for the
 * symmetric ladder (only |angle| is used). A negative wheelbase (steered wheel behind) gives the same
 * magnitude.
 * @param v base_link linear speed [m/s] (signed)
 * @param omega base_link turn rate [rad/s]
 * @param wheelbase distance base_link -> steered drive wheel [m]
 */
inline double steeringAngle(double v, double omega, double wheelbase)
{
  return std::atan2(std::fabs(wheelbase) * omega, std::fabs(v));
}

/**
 * @brief Speed [m/s] of the steered drive wheel: sqrt(v^2 + (L*omega)^2).
 */
inline double wheelSpeed(double v, double omega, double wheelbase)
{
  return std::hypot(v, wheelbase * omega);
}

/**
 * @brief Continuous wheel speed limit for the motion (v, omega): forward ladder for v >= 0, backward cap else.
 */
inline double wheelSpeedLimit(const FieldSpeedLimitConfig& cfg, double v, double omega, double wheelbase)
{
  if (v < 0.0)
    return cfg.backward_wheel_speed;
  return forwardLimit(cfg, steeringAngle(v, omega, wheelbase));
}

/**
 * @brief One-sided linear penalty of the wheel speed above the limit, with the TEB penalty_epsilon margin.
 *
 * Same convention as the upper side of penaltyBoundToInterval(): zero while
 * wheel speed <= limit - epsilon, then (wheel speed - (limit - epsilon)).
 */
inline double penalty(const FieldSpeedLimitConfig& cfg, double v, double omega, double wheelbase, double epsilon)
{
  const double bound = wheelSpeedLimit(cfg, v, omega, wheelbase) - epsilon;
  const double sw = wheelSpeed(v, omega, wheelbase);
  return sw > bound ? sw - bound : 0.0;
}

/**
 * @brief Penalty of a segment's speed against the steering of a later segment (anticipation_s).
 *
 * The drive follows the speed command late (dead time + lag) and the wheel turns at a limited rate, while
 * the collision monitor checks the commanded steering against the MEASURED drive-wheel speed. A segment
 * that brakes only when its own steering needs it is still too fast when the wheel reaches that angle
 * (kauf-amr3 2026-12-11 06:17:47: braking and turning in at the same moment, the monitor held the wheel
 * at -8.9 deg and cut the speed). So the speed v_i must already fit the steering angle delta_j of a later
 * segment j: drive-wheel speed |v_i| / cos(delta_j) against the cap at delta_j (backward cap when
 * reversing), same epsilon convention as penalty(). No penalty when i and j move in opposite directions
 * (the wheel turns over standstill). cos(delta_j) is floored at kMinAnticipationCos (turning on the spot
 * gives a large, finite penalty).
 * @param v_i base_link speed of the earlier segment [m/s] (signed)
 * @param v_j base_link speed of the later segment [m/s] (signed)
 * @param omega_j turn rate of the later segment [rad/s]
 */
constexpr double kMinAnticipationCos = 0.1;

inline double anticipatedPenalty(const FieldSpeedLimitConfig& cfg, double v_i, double v_j, double omega_j,
                                 double wheelbase, double epsilon)
{
  if (v_i * v_j < 0.0)
    return 0.0;
  const double delta = steeringAngle(v_j, omega_j, wheelbase);
  const double sw = std::fabs(v_i) / std::max(std::cos(delta), kMinAnticipationCos);
  const double bound = (v_i < 0.0 ? cfg.backward_wheel_speed : forwardLimit(cfg, delta)) - epsilon;
  return sw > bound ? sw - bound : 0.0;
}

} // namespace field_speed_limit

} // namespace teb_local_planner

#endif // FIELD_SPEED_LIMIT_H_
