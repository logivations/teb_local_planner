// Separate translational braking limit (dec_lim_x): TebConfig::updateAccLimX,
// penaltyBoundAccelerationX and the acceleration edge braking into the goal.
#include <gtest/gtest.h>

#include <geometry_msgs/msg/twist.hpp>

#include "teb_local_planner/g2o_types/edge_acceleration.h"
#include "teb_local_planner/g2o_types/penalties.h"
#include "teb_local_planner/g2o_types/vertex_pose.h"
#include "teb_local_planner/g2o_types/vertex_timediff.h"
#include "teb_local_planner/teb_config.h"

using teb_local_planner::EdgeAccelerationGoal;
using teb_local_planner::TebConfig;
using teb_local_planner::VertexPose;
using teb_local_planner::VertexTimeDiff;
using teb_local_planner::penaltyBoundAccelerationX;

TEST(DecLimit, zero_brakes_with_acc_lim_x)
{
  TebConfig cfg;
  cfg.robot.base_acc_lim_x = 1.0;
  cfg.robot.base_dec_lim_x = 0.0;
  cfg.updateAccLimX();
  EXPECT_DOUBLE_EQ(cfg.decLimX(), 1.0);
  cfg.robot.acc_lim_x = 0.4;  // set directly (tests, old callers): braking follows it
  EXPECT_DOUBLE_EQ(cfg.decLimX(), 0.4);
  cfg.robot.loaded = true;
  cfg.robot.loaded_acc_lim_x = 0.3;
  cfg.updateAccLimX();
  EXPECT_DOUBLE_EQ(cfg.decLimX(), 0.3);  // the loaded acc_lim_x
}

TEST(DecLimit, separate_limit_and_loaded_minimum)
{
  TebConfig cfg;
  cfg.robot.base_acc_lim_x = 1.0;
  cfg.robot.base_dec_lim_x = 0.5;
  cfg.robot.loaded_acc_lim_x = 0.6;
  cfg.updateAccLimX();
  EXPECT_DOUBLE_EQ(cfg.robot.acc_lim_x, 1.0);
  EXPECT_DOUBLE_EQ(cfg.decLimX(), 0.5);
  cfg.robot.loaded = true;
  cfg.updateAccLimX();
  EXPECT_DOUBLE_EQ(cfg.robot.acc_lim_x, 0.6);
  EXPECT_DOUBLE_EQ(cfg.decLimX(), 0.5);  // 0.5 stays below the loaded 0.6
  cfg.robot.loaded_acc_lim_x = 0.3;
  cfg.updateAccLimX();
  EXPECT_DOUBLE_EQ(cfg.decLimX(), 0.3);  // the loaded limit caps braking too
}

TEST(DecLimit, penalty_uses_the_braking_bound_in_both_directions)
{
  const double eps = 0.0;
  // forward: speeding up within acc_lim 1.0 is free, braking at 0.7 exceeds dec_lim 0.5
  EXPECT_DOUBLE_EQ(penaltyBoundAccelerationX(0.7, 1.0, 1.0, 0.5, eps), 0.0);
  EXPECT_NEAR(penaltyBoundAccelerationX(-0.7, 1.0, 1.0, 0.5, eps), 0.2, 1e-12);
  // backward: a positive acceleration shrinks |v| (braking), a negative one speeds up
  EXPECT_NEAR(penaltyBoundAccelerationX(0.7, -1.0, 1.0, 0.5, eps), 0.2, 1e-12);
  EXPECT_DOUBLE_EQ(penaltyBoundAccelerationX(-0.7, -1.0, 1.0, 0.5, eps), 0.0);
  // from standstill forward counts as speeding up
  EXPECT_DOUBLE_EQ(penaltyBoundAccelerationX(0.9, 0.0, 1.0, 0.5, eps), 0.0);
}

TEST(DecLimit, goal_edge_penalises_braking_above_dec_lim_x)
{
  TebConfig cfg;
  cfg.optim.penalty_epsilon = 0.0;
  cfg.trajectory.exact_arc_length = false;
  cfg.robot.base_acc_lim_x = 1.0;
  cfg.robot.acc_lim_theta = 1.0;

  // last segment 0.4 m in 0.5 s (~0.8 m/s; the edge scales by fast_sigmoid(40) = 0.976) braking to a
  // standstill at the goal: ~1.56 m/s^2, above both braking bounds
  VertexPose pre_goal(0.0, 0.0, 0.0);
  VertexPose goal(0.4, 0.0, 0.0);
  VertexTimeDiff dt(0.5);
  geometry_msgs::msg::Twist goal_vel;  // zero

  auto error_with = [&](double dec_lim) {
      cfg.robot.base_dec_lim_x = dec_lim;
      cfg.updateAccLimX();
      EdgeAccelerationGoal edge;
      edge.setVertex(0, &pre_goal);
      edge.setVertex(1, &goal);
      edge.setVertex(2, &dt);
      edge.setTebConfig(cfg);
      edge.setGoalVelocity(goal_vel);
      edge.computeError();
      const double e = edge.error()[0];
      for (int i = 0; i < 3; ++i) {edge.setVertex(i, nullptr);}  // the vertices live on the stack
      return e;
    };
  const double with_acc_lim = error_with(0.0);  // braking bound = acc_lim_x 1.0
  EXPECT_GT(with_acc_lim, 0.0);
  EXPECT_NEAR(error_with(0.5) - with_acc_lim, 0.5, 1e-9);  // bound 0.5: penalty 0.5 higher
}
