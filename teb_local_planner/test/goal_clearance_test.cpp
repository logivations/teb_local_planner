// A goal with an obstacle closer to it than min_obstacle_dist (recorded in a simulation run: standing 0.22 m in front of the
// goal, 12 deg off, an obstacle 0.19 m beside the goal pose). Every band into the goal violates the distance, so the
// poses in between gather at the robot and the command, read from the first two of them, changes its direction and
// steering angle from cycle to cycle. The drive waits for a steady steering angle, the robot stands, TEB sees the
// same state again: five commands repeated for minutes. obstacle_goal_clearance_stand_time ends that.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include <nav2_ros_common/lifecycle_node.hpp>
#include <rclcpp/rclcpp.hpp>

#include "teb_local_planner/goal_standstill.h"
#include "teb_local_planner/obstacles.h"
#include "teb_local_planner/optimal_planner.h"
#include "teb_local_planner/robot_footprint_model.h"
#include "teb_local_planner/teb_config.h"

using namespace teb_local_planner;

namespace
{

constexpr double kWheelbase = 1.2526;

void configure(TebConfig& cfg)
{
  cfg.trajectory.dt_ref = 0.4;
  cfg.trajectory.global_plan_overwrite_orientation = false;
  cfg.trajectory.allow_init_with_backwards_motion = true;
  cfg.robot.max_vel_x = cfg.robot.base_max_vel_x = 1.3;
  cfg.robot.max_vel_x_backwards = cfg.robot.base_max_vel_x_backwards = 0.5;
  cfg.robot.max_vel_theta = cfg.robot.base_max_vel_theta = 0.4;
  cfg.robot.max_vel_y = 0;
  cfg.robot.base_acc_lim_x = 0.6;
  cfg.robot.base_dec_lim_x = 0.5;
  cfg.updateAccLimX();
  cfg.robot.acc_lim_theta = 0.4;
  cfg.robot.min_turning_radius = 0.3;
  cfg.obstacles.min_obstacle_dist = 0.25;
  cfg.obstacles.inflation_dist = 0.9;
  cfg.obstacles.include_dynamic_obstacles = false;
  cfg.obstacles.obstacle_association_force_inclusion_factor = 9.0;
  cfg.obstacles.obstacle_association_cutoff_factor = 15.0;
  cfg.optim.no_outer_iterations = 4;
  cfg.optim.weight_kinematics_forward_drive = 0.0;
  cfg.optim.weight_inflation = 0.3;
  cfg.hcp.enable_homotopy_class_planning = false;
  cfg.robot_model = std::make_shared<PolygonRobotFootprint>(
    Point2dContainer{{1.613, 0.4}, {1.613, -0.4}, {-0.347, -0.4}, {-0.347, 0.4}});
}

ObstaclePtr polygon(const std::vector<std::pair<double, double>>& vertices)
{
  auto* obstacle = new PolygonObstacle;
  for (const auto& v : vertices)
    obstacle->pushBackVertex(v.first, v.second);
  obstacle->finalizePolygon();
  return ObstaclePtr(obstacle);
}

class GoalClearance : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

}  // namespace

TEST_F(GoalClearance, standing_robot_gets_a_steady_command_into_the_goal)
{
  TebConfig cfg;
  configure(cfg);
  // recorded, in the frame of the goal
  const PoseSE2 robot(-0.2232, 0.0240, -0.20861);
  ObstContainer obstacles{
    polygon({{-1.598, 0.220}, {-1.468, 0.604}, {-1.327, 0.758}, {-1.419, 0.218}, {-1.556, 0.081}}),
    polygon({{0.738, 0.834}, {0.476, 0.587}, {0.166, 0.825}, {0.166, 0.963}, {0.354, 1.150}, {0.491, 1.150},
      {0.690, 0.951}}),
    polygon({{-0.738, -2.934}, {-0.567, -2.798}, {-0.349, -3.016}}),
    polygon({{3.452, 0.879}, {3.390, 0.905}, {3.366, 0.967}, {3.429, 0.942}})};
  ViaPointContainer via_points;
  auto node = std::make_shared<nav2::LifecycleNode>("goal_clearance_test");
  TebOptimalPlanner planner(node, cfg, &obstacles, TebVisualizationPtr(), &via_points);
  const geometry_msgs::msg::Twist standing;

  GoalStandstill standstill;
  std::vector<double> steering, speed;
  for (double t = 0.0; t < 4.0; t += 0.05)
  {
    const bool stuck = standstill.update(t, robot.position().norm(), 0.0, 0.0, 2.0);
    EXPECT_EQ(stuck, t >= 2.0 - 1e-6) << t;
    planner.setObstacleGoalClearance(stuck);
    ASSERT_TRUE(planner.plan(robot, PoseSE2(0, 0, 0), &standing));
    double vx, vy, omega;
    ASSERT_TRUE(planner.getVelocityCommand(vx, vy, omega, 2));
    if (t > 2.5)
    {
      speed.push_back(vx);
      steering.push_back(std::atan(omega * kWheelbase / vx));
    }
  }
  // 0.22 m straight ahead with 12 deg to turn: forward, one wheel angle
  EXPECT_GT(*std::min_element(speed.begin(), speed.end()), 0.1);
  EXPECT_LT(*std::max_element(steering.begin(), steering.end()) - *std::min_element(steering.begin(), steering.end()), 0.1);
  EXPECT_NEAR(steering.back(), 0.8, 0.15);
}

TEST(GoalStandstill, needs_an_unbroken_stand_in_front_of_the_goal)
{
  const double stand = 2.0;
  const auto active_after = [stand](double goal_dist, double pause_at, double twitch_at) {
    GoalStandstill s;
    bool active = false;
    double t = 0.0;
    for (int i = 0; i < 60; ++i, t += 0.05)  // 3 s
    {
      if (std::abs(t - pause_at) < 0.01)
        t += 1.0;
      active = s.update(t, goal_dist, std::abs(t - twitch_at) < 0.01 ? 0.05 : 0.0, 0.0, stand);
    }
    return active;
  };
  EXPECT_TRUE(active_after(0.3, -1, -1));
  EXPECT_FALSE(active_after(0.8, -1, -1));  // on the way, not at the goal
  EXPECT_FALSE(active_after(0.3, -1, 1.5));  // moved in between
  EXPECT_FALSE(active_after(0.3, 1.5, -1));  // no goal in between: a new drive that starts here

  // it stays while the robot drives the rest of the way, and ends with the goal
  GoalStandstill s;
  for (double t = 0.0; t < 2.2; t += 0.05)
    s.update(t, 0.3, 0.0, 0.0, stand);
  EXPECT_TRUE(s.update(2.2, 0.1, 0.2, 0.2, stand));
  EXPECT_FALSE(s.update(2.25, 0.7, 0.0, 0.0, stand));
  EXPECT_FALSE(s.update(2.3, 0.3, 0.0, 0.0, stand));
}
