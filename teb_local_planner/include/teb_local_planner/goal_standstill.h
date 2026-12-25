/*********************************************************************
 * (C) Copyright Logivations GmbH, Munich 2010-2026
 *********************************************************************/
#ifndef TEB_LOCAL_PLANNER__GOAL_STANDSTILL_H_
#define TEB_LOCAL_PLANNER__GOAL_STANDSTILL_H_

#include <cmath>

namespace teb_local_planner
{

/**
 * @brief Tells whether the robot is stuck right in front of its goal: it stood there for \c stand_time while the
 *        controller kept planning. Stays true until the robot is away from the goal or reset().
 */
class GoalStandstill
{
public:
  static constexpr double kGoalDist = 0.5;  //!< in front of the goal: up to this far away [m]
  static constexpr double kReleaseDist = 0.6;  //!< away from it [m]
  static constexpr double kStandingLinear = 0.02;  //!< [m/s]
  static constexpr double kStandingAngular = 0.02;  //!< [rad/s]
  static constexpr double kMaxGap = 0.5;  //!< a longer pause between two cycles starts the time again [s]

  /**
   * @param now time [s]
   * @param goal_dist distance of the robot to the end of the plan [m]
   * @param v, omega measured velocity
   * @param stand_time time to stand [s], 0: never
   */
  bool update(double now, double goal_dist, double v, double omega, double stand_time)
  {
    const bool paused = now < last_cycle_ || now - last_cycle_ > kMaxGap;
    last_cycle_ = now;
    if (stand_time <= 0.0 || goal_dist > (active_ ? kReleaseDist : kGoalDist))
    {
      reset();
      return false;
    }
    if (active_)
      return true;
    if (!standing_ || paused || std::abs(v) > kStandingLinear || std::abs(omega) > kStandingAngular)
    {
      standing_ = std::abs(v) <= kStandingLinear && std::abs(omega) <= kStandingAngular;
      since_ = now;
    }
    active_ = standing_ && now - since_ >= stand_time;
    return active_;
  }

  bool active() const {return active_;}
  void reset() {active_ = standing_ = false;}

private:
  bool active_{false};
  bool standing_{false};
  double since_{0.0};
  double last_cycle_{0.0};
};

}  // namespace teb_local_planner

#endif  // TEB_LOCAL_PLANNER__GOAL_STANDSTILL_H_
