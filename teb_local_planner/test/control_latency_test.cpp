// Control latency compensation (ControlLatencyPredictor) with the real TEB optimizer in a closed loop
// against a drive whose measured motion follows the command ~0.45 s late (amr47 traction, 2026-10-10).

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <memory>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_core/goal_checker.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_ros_common/lifecycle_node.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>

#include "teb_local_planner/accel_feedforward.h"
#include "teb_local_planner/control_latency_predictor.h"
#include "teb_local_planner/optimal_planner.h"
#include "teb_local_planner/robot_footprint_model.h"
#include "teb_local_planner/teb_config.h"
#include "teb_local_planner/teb_local_planner_ros.h"

using teb_local_planner::ControlLatencyPredictor;

namespace
{

constexpr double kControlPeriod = 0.05;  // controller_frequency 20 Hz
constexpr double kPlantStep = 0.005;
constexpr double kDeadTime = 0.25;  // s, command -> drive reacts
constexpr double kLag = 0.2;  // s, first-order lag of the drive; with the dead time ~0.45 s as on amr47
constexpr double kPlantMaxAccel = 1.5;  // the drive brakes harder than TEB asks for
constexpr double kGoalTolerance = 0.16;  // general_goal_checker xy_goal_tolerance

// GeneralFollowPath (amr_bringup navigation/params.yaml) as far as it matters without obstacles.
void configureGeneralFollowPath(teb_local_planner::TebConfig& cfg)
{
  cfg.trajectory.dt_ref = 0.4;
  cfg.trajectory.dt_hysteresis = 0.1;
  cfg.trajectory.allow_init_with_backwards_motion = true;
  cfg.trajectory.control_look_ahead_poses = 2;
  cfg.robot.max_vel_x = cfg.robot.base_max_vel_x = 1.3;
  cfg.robot.max_vel_x_backwards = cfg.robot.base_max_vel_x_backwards = 0.5;
  cfg.robot.max_vel_theta = cfg.robot.base_max_vel_theta = 0.4;
  cfg.robot.acc_lim_x = 0.4;
  cfg.robot.acc_lim_theta = 0.4;
  cfg.robot.min_turning_radius = 0.3;
  cfg.robot.use_proportional_saturation = true;
  cfg.obstacles.min_obstacle_dist = 0.25;
  cfg.optim.no_inner_iterations = 5;
  cfg.optim.no_outer_iterations = 4;
  cfg.optim.weight_kinematics_forward_drive = 0.7;
  cfg.optim.weight_obstacle = 50.0;
  cfg.optim.weight_inflation = 0.3;
  cfg.optim.weight_viapoint = 0.5;
  cfg.goal_tolerance.free_goal_vel = false;
  teb_local_planner::Point2dContainer footprint;
  footprint.emplace_back(1.613, 0.4);
  footprint.emplace_back(1.613, -0.4);
  footprint.emplace_back(-0.347, -0.4);
  footprint.emplace_back(-0.347, 0.4);
  cfg.robot_model = std::make_shared<teb_local_planner::PolygonRobotFootprint>(footprint);
}

struct ApproachResult
{
  double max_commanded_decel = 0.0;  // m/s^2 over 0.25 s
  double speed_at_tolerance = -1.0;  // m/s when the robot first is within kGoalTolerance (SimpleGoalChecker end)
  double overshoot = 0.0;  // m past the goal (StoppedGoalChecker keeps controlling)
  double final_error = 0.0;  // m to the goal at the end
};

// Robot at the origin reversing at 0.5 m/s, goal 1.5 m behind it. TEB plans every 50 ms, the drive
// follows each command kDeadTime later with a first-order lag kLag (rate limited). The predictor is
// fed with TEB's commands: nothing downstream changes them here.
ApproachResult reverseApproach(const nav2::LifecycleNode::SharedPtr& node, double compensated_latency,
                               double compensated_lag = 0.0)
{
  teb_local_planner::TebConfig cfg;
  configureGeneralFollowPath(cfg);
  teb_local_planner::ObstContainer obstacles;
  teb_local_planner::ViaPointContainer via_points;
  teb_local_planner::TebOptimalPlanner planner(node, cfg, &obstacles, nullptr, &via_points);

  ControlLatencyPredictor predictor;
  ControlLatencyPredictor::Params params;
  params.latency = compensated_latency;
  params.lag = compensated_lag;
  predictor.setParams(params);

  const teb_local_planner::PoseSE2 goal(-1.5, 0.0, 0.0);
  ControlLatencyPredictor::State robot;
  robot.v = -0.5;
  // commands in flight: the robot was told to reverse at 0.5 m/s before the approach started
  std::deque<std::pair<double, double>> in_flight{{-kDeadTime, -0.5}};

  ApproachResult result;
  std::vector<double> commands;
  const int plant_steps_per_cycle = static_cast<int>(std::lround(kControlPeriod / kPlantStep));
  for (int cycle = 0; cycle * kControlPeriod < 10.0; ++cycle)
  {
    const double t = cycle * kControlPeriod;
    ControlLatencyPredictor::State start;
    predictor.predict(t, robot, start);
    geometry_msgs::msg::Twist start_vel;
    start_vel.linear.x = start.v;
    start_vel.angular.z = start.omega;
    double vx = 0.0, vy = 0.0, omega = 0.0;
    if (planner.plan(teb_local_planner::PoseSE2(start.x, start.y, start.theta), goal, &start_vel, false))
      planner.getVelocityCommand(vx, vy, omega, cfg.trajectory.control_look_ahead_poses);
    else
      planner.clearPlanner();
    vx = std::clamp(vx, -cfg.robot.max_vel_x_backwards, cfg.robot.max_vel_x);
    predictor.addCommand(t, vx, omega);
    commands.push_back(vx);
    in_flight.emplace_back(t, vx);

    for (int i = 0; i < plant_steps_per_cycle; ++i)
    {
      const double ts = t + i * kPlantStep;
      while (in_flight.size() > 1 && in_flight[1].first + kDeadTime <= ts)
        in_flight.pop_front();
      const double max_dv = kPlantMaxAccel * kPlantStep;
      robot.v += std::clamp((in_flight.front().second - robot.v) * kPlantStep / kLag, -max_dv, max_dv);
      robot.x += robot.v * kPlantStep;  // straight approach, no turn commanded
      const double dist = std::fabs(robot.x - goal.x());
      if (result.speed_at_tolerance < 0.0 && dist < kGoalTolerance)
        result.speed_at_tolerance = std::fabs(robot.v);
      result.overshoot = std::max(result.overshoot, goal.x() - robot.x);
    }
  }
  const int window = static_cast<int>(std::lround(0.25 / kControlPeriod));
  for (size_t k = 0; k + window < commands.size(); ++k)
    result.max_commanded_decel =
        std::max(result.max_commanded_decel, (std::fabs(commands[k]) - std::fabs(commands[k + window])) / 0.25);
  result.final_error = std::fabs(robot.x - goal.x());
  return result;
}

// ---------------------------------------------------------------------------------------------
// Tricycle drive with TEB's downstream as in deep_cv: the flickering protection turns on the spot
// (v = 0) instead of flipping the wheel by ~180 deg, and the drive only drives once its wheel has
// reached the commanded angle (rate limited). At low speed many commands TEB sends are not executed
// as sent.

constexpr double kWheelbase = 1.2526;
constexpr double kWheelRate = 0.35;  // rad/s, steering wheel rate of the drive
constexpr double kSteeringDeadTime = 0.3;  // s, command -> wheel starts turning

double impliedWheelAngle(double v, double omega, double fallback)
{
  if (std::fabs(v) < 1e-3)
    return omega == 0.0 ? fallback : std::copysign(M_PI_2, omega);
  return std::atan(kWheelbase * omega / v);
}

// teb_flickering_protection.cpp (deep_cv) prevent_flickering(): a wheel demand that flips between the
// two sides (both beyond 1.2 rad) becomes a turn on the spot until the demand is below 1.0 rad.
struct FlickerFilter
{
  bool turning_on_spot = false;
  double last_angle = 0.0;
  double last_v = 0.0;

  void apply(double& v, double& omega)
  {
    const double angle = impliedWheelAngle(v, omega, 0.0);
    if (turning_on_spot)
    {
      if (std::fabs(angle) <= 1.0)
      {
        turning_on_spot = false;
        return;
      }
      v = last_v < 0.0 ? -0.01 : 0.0;
      return;
    }
    if ((last_angle < 0) != (angle < 0) && std::fabs(angle) >= 1.2 && std::fabs(last_angle) >= 1.2 &&
        std::fabs(omega) >= 0.2)
    {
      turning_on_spot = true;
      v = last_v < 0.0 ? -0.01 : 0.0;
      return;
    }
    last_angle = angle;
    last_v = v;
  }
};

enum class Feed
{
  kOwnCommands,  // predictor fed with TEB's own commands (control_latency_executed_cmd_topic empty)
  kExecutedCommands,  // predictor fed with the commands after the flickering protection
};

struct ManeuverResult
{
  int direction_flips = 0;  // sign changes of TEB's linear command (|v| >= 0.02 m/s)
  int wheel_flips = 0;  // wheel demand of TEB's command jumping by more than 90 deg
  double max_start_offset = 0.0;  // m, plan start vs. measured pose while the robot stands
  double time_to_goal = -1.0;  // s until within 5 cm / 0.1 rad (the goal checker ends the run), -1 = never
};

// Robot standing at the origin with the wheel straight, goal 1 m ahead and 0.4 m to the side: TEB
// has to steer hard at low speed. 20 s at most.
ManeuverResult tricycleManeuver(const nav2::LifecycleNode::SharedPtr& node, Feed feed,
                                const ControlLatencyPredictor::Params& params)
{
  const teb_local_planner::PoseSE2 goal(1.0, 0.4, 0.0);
  teb_local_planner::TebConfig cfg;
  configureGeneralFollowPath(cfg);
  cfg.robot.wheelbase = kWheelbase;
  teb_local_planner::ObstContainer obstacles;
  teb_local_planner::ViaPointContainer via_points;
  teb_local_planner::TebOptimalPlanner planner(node, cfg, &obstacles, nullptr, &via_points);

  ControlLatencyPredictor predictor;
  predictor.setParams(params);
  FlickerFilter flicker;

  struct
  {
    double x = 0.0, y = 0.0, theta = 0.0;
    double delta = 0.0;  // wheel angle
    double s = 0.0;  // wheel speed
  } robot;
  struct Sent
  {
    double t, v, omega;
  };
  std::deque<Sent> in_flight{{-1.0, 0.0, 0.0}};
  auto commandAt = [&in_flight](double t) {
    Sent c = in_flight.front();
    for (const Sent& s : in_flight)
      if (s.t <= t)
        c = s;
    return c;
  };
  double wheel_target = 0.0;

  ManeuverResult result;
  double last_dir = 0.0, last_wheel = 0.0;
  bool have_wheel = false;
  const int plant_steps_per_cycle = static_cast<int>(std::lround(kControlPeriod / kPlantStep));
  for (int cycle = 0; cycle * kControlPeriod < 20.0; ++cycle)
  {
    const double t = cycle * kControlPeriod;
    if (std::hypot(robot.x - goal.x(), robot.y - goal.y()) < 0.05 &&
        std::fabs(std::remainder(robot.theta - goal.theta(), 2 * M_PI)) < 0.1)
    {
      result.time_to_goal = t;
      break;
    }
    const ControlLatencyPredictor::State measured{robot.x, robot.y, robot.theta, robot.s * std::cos(robot.delta),
                                                  robot.s * std::sin(robot.delta) / kWheelbase};
    ControlLatencyPredictor::State start;
    predictor.predict(t, measured, start);
    if (std::fabs(measured.v) < 0.02)
      result.max_start_offset = std::max(result.max_start_offset, std::hypot(start.x - robot.x, start.y - robot.y));
    geometry_msgs::msg::Twist start_vel;
    start_vel.linear.x = start.v;
    start_vel.angular.z = start.omega;
    double vx = 0.0, vy = 0.0, omega = 0.0;
    if (planner.plan(teb_local_planner::PoseSE2(start.x, start.y, start.theta), goal, &start_vel, false))
      planner.getVelocityCommand(vx, vy, omega, cfg.trajectory.control_look_ahead_poses);
    else
      planner.clearPlanner();
    vx = std::clamp(vx, -cfg.robot.max_vel_x_backwards, cfg.robot.max_vel_x);

    if (std::fabs(vx) >= 0.02)
    {
      const double dir = vx > 0.0 ? 1.0 : -1.0;
      result.direction_flips += last_dir != 0.0 && dir != last_dir;
      last_dir = dir;
    }
    if (std::fabs(vx) >= 1e-3 || std::fabs(omega) >= 1e-3)
    {
      const double wheel = impliedWheelAngle(vx, omega, last_wheel);
      result.wheel_flips += have_wheel && std::fabs(wheel - last_wheel) > M_PI_2;
      last_wheel = wheel;
      have_wheel = true;
    }

    double executed_v = vx, executed_omega = omega;
    flicker.apply(executed_v, executed_omega);
    if (feed == Feed::kExecutedCommands)
      predictor.addCommand(t, executed_v, executed_omega);
    else
      predictor.addCommand(t, vx, omega);
    in_flight.push_back({t, executed_v, executed_omega});
    while (in_flight.size() > 2 && in_flight[1].t < t - 1.0)
      in_flight.pop_front();

    for (int i = 0; i < plant_steps_per_cycle; ++i)
    {
      const double ts = t + i * kPlantStep;
      const Sent steering = commandAt(ts - kSteeringDeadTime);
      wheel_target = impliedWheelAngle(steering.v, steering.omega, wheel_target);
      robot.delta += std::clamp(wheel_target - robot.delta, -kWheelRate * kPlantStep, kWheelRate * kPlantStep);
      // wheel speed of the traction command; the drive waits until the wheel has the commanded angle
      const Sent traction = commandAt(ts - kDeadTime);
      const double traction_angle = impliedWheelAngle(traction.v, traction.omega, robot.delta);
      double s_cmd = std::fabs(std::cos(traction_angle)) > 0.05
                         ? traction.v / std::cos(traction_angle)
                         : traction.omega * kWheelbase / std::sin(traction_angle);
      if (std::fabs(robot.delta - traction_angle) > 0.15)
        s_cmd = 0.0;
      const double max_ds = kPlantMaxAccel * kPlantStep;
      robot.s += std::clamp((s_cmd - robot.s) * kPlantStep / kLag, -max_ds, max_ds);
      const double v = robot.s * std::cos(robot.delta);
      const double w = robot.s * std::sin(robot.delta) / kWheelbase;
      const double theta_mid = robot.theta + 0.5 * w * kPlantStep;
      robot.x += v * std::cos(theta_mid) * kPlantStep;
      robot.y += v * std::sin(theta_mid) * kPlantStep;
      robot.theta += w * kPlantStep;
    }
  }
  return result;
}

class ControlLatencyTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  nav2::LifecycleNode::SharedPtr node_ = std::make_shared<nav2::LifecycleNode>("control_latency_test");
};

TEST_F(ControlLatencyTest, compensationKeepsTheDecelerationAndStopsAtTheGoal)
{
  const ApproachResult plain = reverseApproach(node_, 0.0);
  const ApproachResult compensated = reverseApproach(node_, kDeadTime + kLag);
  const ApproachResult with_lag = reverseApproach(node_, kDeadTime, kLag);
  RCLCPP_INFO(node_->get_logger(),
              "plain: decel %.2f m/s^2, %.2f m/s at tolerance, overshoot %.3f m, final error %.3f m | "
              "compensated: decel %.2f m/s^2, %.2f m/s at tolerance, overshoot %.3f m, final error %.3f m | "
              "dead time + lag model: decel %.2f m/s^2, %.2f m/s at tolerance, overshoot %.3f m, final error %.3f m",
              plain.max_commanded_decel, plain.speed_at_tolerance, plain.overshoot, plain.final_error,
              compensated.max_commanded_decel, compensated.speed_at_tolerance, compensated.overshoot,
              compensated.final_error, with_lag.max_commanded_decel, with_lag.speed_at_tolerance, with_lag.overshoot,
              with_lag.final_error);

  // the incident: TEB brakes late and hard against acc_lim_x 0.4 and the robot rolls past the goal
  EXPECT_GT(plain.max_commanded_decel, 0.56);
  EXPECT_GT(plain.overshoot, 0.05);

  for (const ApproachResult& r : {compensated, with_lag})
  {
    EXPECT_LT(r.overshoot, 0.02);
    EXPECT_LT(r.final_error, 0.01);
    EXPECT_LT(r.speed_at_tolerance, plain.speed_at_tolerance);
  }
  EXPECT_LT(compensated.max_commanded_decel, 0.44);
  // the lag model starts the plan with the speed the lagging drive will still have, TEB asks for more
  // deceleration than with the newest command as start velocity (the drive delivers less of it)
  EXPECT_LT(with_lag.max_commanded_decel, 0.56);
}

// amr47 2026-10-10 (put 55198): near standstill the drive did not execute what TEB sent (flickering
// protection, wheel still turning), the predictor integrated TEB's own commands anyway, the plan start
// ran up to 12 cm away from the standing robot and TEB flipped its wheel demand -86 <-> +89 deg until
// the progress checker gave up. With the executed commands, the dead time + lag model and the
// standstill / direction gates TEB steers like without compensation.
TEST_F(ControlLatencyTest, standstillManeuverDoesNotChurn)
{
  ControlLatencyPredictor::Params uncompensated;  // latency 0
  const ManeuverResult plain = tricycleManeuver(node_, Feed::kExecutedCommands, uncompensated);

  ControlLatencyPredictor::Params live_test;  // amr47 2026-10-10 19:06
  live_test.latency = 0.4;
  live_test.steering_latency = kSteeringDeadTime;
  live_test.steering_rate_limit = kWheelRate;
  live_test.wheelbase = kWheelbase;
  const ManeuverResult own = tricycleManeuver(node_, Feed::kOwnCommands, live_test);

  ControlLatencyPredictor::Params fixed = live_test;
  fixed.latency = kDeadTime;
  fixed.lag = kLag;
  fixed.min_speed = 0.05;
  const ManeuverResult executed = tricycleManeuver(node_, Feed::kExecutedCommands, fixed);

  for (const auto& [name, r] : {std::pair{"plain", plain}, {"own commands", own}, {"executed commands", executed}})
    RCLCPP_INFO(node_->get_logger(),
                "%s: %d direction flips, %d wheel flips, plan start up to %.3f m off the standing robot, goal after "
                "%.2f s",
                name, r.direction_flips, r.wheel_flips, r.max_start_offset, r.time_to_goal);

  ASSERT_GT(plain.time_to_goal, 0.0);
  // the incident: the plan starts far from the standing robot and the goal takes long. (How often the
  // direction flips on the way is not asserted: the wheel-flip gate also acts on TEB's own commands and
  // leaves one flip here; it left one or three while it picked its window by the addresses of the queue's
  // elements, see wheelFlipGateSeesTheWindowAcrossTheBlocksOfTheCommandQueue.)
  EXPECT_GT(own.max_start_offset, 0.1);
  EXPECT_TRUE(own.time_to_goal < 0.0 || own.time_to_goal > plain.time_to_goal + 4.0);

  EXPECT_LT(executed.max_start_offset, 0.05);
  EXPECT_LE(executed.wheel_flips, 1);
  EXPECT_LE(executed.direction_flips, 1);
  ASSERT_GT(executed.time_to_goal, 0.0);
  EXPECT_LT(executed.time_to_goal, plain.time_to_goal + 1.0);
}

// The plugin with control_latency_executed_cmd_topic: the robot drives 0.15 m/s because the collision
// monitor caps TEB's 0.5 m/s. The prediction integrates (and starts the plan with) the 0.15 m/s the
// drive receives. With TEB's own commands the start velocity is TEB's last output, every plan
// accelerates from there and the commands run away from the robot until the mismatch gate drops the
// prediction, then start over (command steps 4x larger on amr47 2026-10-10).
class GoalCheckerStub : public nav2_core::GoalChecker
{
public:
  void initialize(const nav2::LifecycleNode::WeakPtr&, const std::string&,
                  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override
  {
  }
  void reset() override {}
  bool isGoalReached(const geometry_msgs::msg::Pose&, const geometry_msgs::msg::Pose&, const geometry_msgs::msg::Twist&,
                     const nav_msgs::msg::Path&) override
  {
    return false;
  }
  bool isGoalXYReached(const geometry_msgs::msg::Pose&, const geometry_msgs::msg::Pose&,
                       const geometry_msgs::msg::Twist&, const nav_msgs::msg::Path&) override
  {
    return false;
  }
  bool getTolerances(geometry_msgs::msg::Pose& pose_tolerance, geometry_msgs::msg::Twist&, double&) override
  {
    pose_tolerance.position.x = pose_tolerance.position.y = 0.16;
    return true;
  }
};

struct CappedDriveResult
{
  std::vector<double> commands;  // TEB's linear commands
  std::vector<double> start_offsets;  // m, start of TEB's local plan ahead of the measured pose
};

CappedDriveResult commandsWithCappedDrive(const std::string& executed_cmd_topic)
{
  constexpr double kCap = 0.15;  // collision monitor limit
  const std::string name = "FollowPath";
  auto options = rclcpp::NodeOptions().use_intra_process_comms(true).parameter_overrides({
      {name + ".control_latency_s", 0.4},
      {name + ".control_latency_min_speed", 0.05},
      {name + ".control_latency_executed_cmd_topic", executed_cmd_topic},
      {name + ".enable_homotopy_class_planning", false},
      {name + ".max_vel_x", 0.5},
      {name + ".acc_lim_x", 0.4},
      {name + ".dt_ref", 0.4},
      {name + ".allow_init_with_backwards_motion", false},
  });
  auto node = std::make_shared<nav2::LifecycleNode>("controller_server", options);
  auto drive = std::make_shared<rclcpp::Node>("collision_monitor", rclcpp::NodeOptions().use_intra_process_comms(true));
  auto executed_pub = drive->create_publisher<geometry_msgs::msg::TwistStamped>("collision_monitor/cmd_vel", 10);
  double plan_start_x = std::nan("");
  auto local_plan_sub = drive->create_subscription<nav_msgs::msg::Path>(
      "local_plan", 10, [&plan_start_x](nav_msgs::msg::Path::ConstSharedPtr msg) {
        if (!msg->poses.empty())
          plan_start_x = msg->poses.front().pose.position.x;
      });

  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  geometry_msgs::msg::TransformStamped map_to_base;
  map_to_base.header.frame_id = "map";
  map_to_base.child_frame_id = "base_link";
  map_to_base.transform.rotation.w = 1.0;
  tf->setTransform(map_to_base, "test", true);
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("local_costmap");
  costmap->on_configure(rclcpp_lifecycle::State());

  teb_local_planner::TebLocalPlannerROS teb;
  teb.configure(node, name, tf, costmap);
  teb.activate();

  // straight 4 m along x at y = 2.5 (inside the 5 x 5 m costmap)
  nav_msgs::msg::Path plan;
  plan.header.frame_id = "map";
  for (double x = 0.5; x <= 4.5; x += 0.05)
  {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "map";
    p.pose.position.x = x;
    p.pose.position.y = 2.5;
    p.pose.orientation.w = 1.0;
    plan.poses.push_back(p);
  }
  teb.newPathReceived(plan);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(drive);
  GoalCheckerStub goal_checker;
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.position.x = 1.0;
  pose.pose.position.y = 2.5;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist velocity;
  velocity.linear.x = kCap;

  CappedDriveResult result;
  auto next = std::chrono::steady_clock::now();
  for (int cycle = 0; cycle < 40; ++cycle)
  {
    executor.spin_some();
    pose.header.stamp = node->now();
    pose.pose.position.x += kCap * kControlPeriod;
    double v = 0.0;
    try
    {
      v = teb.computeVelocityCommands(pose, velocity, &goal_checker, nav_msgs::msg::Path(), pose).twist.linear.x;
    }
    catch (const std::exception& e)
    {
      ADD_FAILURE() << e.what();
    }
    result.commands.push_back(v);
    auto executed = std::make_unique<geometry_msgs::msg::TwistStamped>();
    executed->header.stamp = node->now();
    executed->twist.linear.x = std::min(v, kCap);
    executed_pub->publish(std::move(executed));
    plan_start_x = std::nan("");
    executor.spin_some();
    result.start_offsets.push_back(plan_start_x - pose.pose.position.x);
    next += std::chrono::milliseconds(50);
    std::this_thread::sleep_until(next);
  }
  teb.deactivate();
  teb.cleanup();
  return result;
}

TEST_F(ControlLatencyTest, predictionUsesTheExecutedCommands)
{
  const CappedDriveResult executed = commandsWithCappedDrive("collision_monitor/cmd_vel");
  const CappedDriveResult own = commandsWithCappedDrive("");
  // after the first 0.5 s (buffer filled)
  auto maxStep = [](const std::vector<double>& c) {
    double step = 0.0;
    for (size_t k = 11; k < c.size(); ++k)
      step = std::max(step, std::fabs(c[k] - c[k - 1]));
    return step;
  };
  auto range = [](const std::vector<double>& c) {
    const auto [lo, hi] = std::minmax_element(c.begin() + 10, c.end());
    return std::pair{*lo, *hi};
  };
  RCLCPP_INFO(node_->get_logger(),
              "drive capped at 0.15 m/s | executed commands: plan start %.3f..%.3f m ahead, command steps up to %.3f "
              "m/s | own commands: plan start %.3f..%.3f m ahead, command steps up to %.3f m/s",
              range(executed.start_offsets).first, range(executed.start_offsets).second, maxStep(executed.commands),
              range(own.start_offsets).first, range(own.start_offsets).second, maxStep(own.commands));

  // executed commands: the plan starts where 0.15 m/s for control_latency_s takes the robot
  EXPECT_NEAR(range(executed.start_offsets).first, 0.15 * 0.4, 0.015);
  EXPECT_NEAR(range(executed.start_offsets).second, 0.15 * 0.4, 0.015);
  EXPECT_LT(maxStep(executed.commands), 0.05);
  // own commands: TEB believes it drives what it commanded, the start runs ahead of the robot until
  // the mismatch gate drops the prediction, and the commands jump
  EXPECT_GT(range(own.start_offsets).second, 0.1);
  EXPECT_GT(maxStep(own.commands), 0.08);
}

// The plant does not follow (collision monitor stop): TEB must plan from the measured standstill,
// not from the motion its own commands would have caused.
TEST(ControlLatencyPredictor, plantNotFollowingFallsBackToTheMeasuredState)
{
  ControlLatencyPredictor predictor;
  ControlLatencyPredictor::Params params;
  params.latency = 0.45;
  predictor.setParams(params);
  for (int k = 0; k < 20; ++k)
    predictor.addCommand(k * kControlPeriod, 0.5, 0.0);

  ControlLatencyPredictor::State held;  // standing although 0.5 m/s was commanded for 1 s
  ControlLatencyPredictor::State start;
  EXPECT_FALSE(predictor.predict(1.0, held, start));
  EXPECT_DOUBLE_EQ(start.x, 0.0);
  EXPECT_DOUBLE_EQ(start.v, 0.0);

  ControlLatencyPredictor::State following;
  following.v = 0.5;
  ASSERT_TRUE(predictor.predict(1.0, following, start));
  EXPECT_NEAR(start.x, 0.5 * 0.45, 1e-6);
  EXPECT_NEAR(start.v, 0.5, 1e-9);
}

// The wheel-flip gate looks at the commands of the last window (latency). They sit in a std::deque, whose
// blocks (16 commands each) lie wherever the allocator puts them: here each new block lands below the
// one before, as it does after same-sized memory was freed. Told apart by element address, the commands
// of the newest block are not part of the window: the reversal with the wheel turned in goes unnoticed and
// the prediction rolls the pose forward through it (the gate's verdict then depends on the heap, which made
// standstillManeuverDoesNotChurn count 1 or 3 direction flips depending on the tests run before it).
TEST(ControlLatencyPredictor, wheelFlipGateSeesTheWindowAcrossTheBlocksOfTheCommandQueue)
{
  ControlLatencyPredictor predictor;  // allocates the first block of its queue
  ControlLatencyPredictor::Params params;
  params.latency = 0.4;
  params.steering_latency = kSteeringDeadTime;
  params.steering_rate_limit = kWheelRate;
  params.wheelbase = kWheelbase;
  predictor.setParams(params);

  // free blocks of the queue's block size, lowest address first: the allocator hands out the one freed
  // last, so the queue's next blocks come at falling addresses
  std::vector<void*> blocks;
  for (int i = 0; i < 7; ++i)
    blocks.push_back(::operator new(512));
  std::sort(blocks.begin(), blocks.end());
  for (void* block : blocks)
    ::operator delete(block);

  // forward in a left turn (wheel at 51 deg) up to the end of the second block, then three commands in
  // reverse with the same turn rate, which are the first ones of the third block
  for (int k = 0; k < 32; ++k)
    predictor.addCommand(k * kControlPeriod, 0.3, 0.3);
  for (int k = 32; k < 35; ++k)
    predictor.addCommand(k * kControlPeriod, -0.3, 0.3);

  ControlLatencyPredictor::State rolling_forward;
  rolling_forward.v = 0.3;
  rolling_forward.omega = 0.3;
  ControlLatencyPredictor::State start;
  EXPECT_FALSE(predictor.predict(34 * kControlPeriod, rolling_forward, start));
  EXPECT_STREQ(predictor.skipReason(), "wheel flips");
}

// Steering model: a turn commanded just now has not reached the wheel within the window (dead time),
// so the predicted heading and start turn rate follow the slow wheel, not the command.
TEST(ControlLatencyPredictor, steeringModelFollowsTheWheelNotTheCommand)
{
  ControlLatencyPredictor predictor;
  ControlLatencyPredictor::Params params;
  params.latency = 0.45;
  params.steering_latency = 0.3;
  params.steering_rate_limit = 0.35;  // ~20 deg/s
  params.wheelbase = 1.2526;
  predictor.setParams(params);
  // straight at 0.5 m/s, then a turn with a wheel angle of ~0.5 rad from t = 0.8 s
  const double omega_turn = 0.5 * std::tan(0.5) / params.wheelbase;
  for (int k = 0; k <= 20; ++k)
    predictor.addCommand(k * kControlPeriod, 0.5, k >= 16 ? omega_turn : 0.0);

  ControlLatencyPredictor::State measured;
  measured.v = 0.5;
  ControlLatencyPredictor::State start;
  ASSERT_TRUE(predictor.predict(1.0, measured, start));
  // the wheel starts moving at 1.1 s and reaches 0.35 * 0.35 rad at 1.45 s
  const double wheel = 0.35 * 0.35;
  EXPECT_NEAR(start.omega, 0.5 * std::tan(wheel) / params.wheelbase, 1e-3);
  EXPECT_LT(start.omega, 0.5 * omega_turn);
  EXPECT_GT(start.theta, 0.0);
  EXPECT_LT(start.theta, 0.02);
}

// ---------------------------------------------------------------------------------------------
// Slow acceleration of the traction drive (kauf-amr3 2026-12-10, Curtis F2-A speed loop): after the dead
// time the speed follows a command step with a ~1.2 s first-order lag while it speeds up, but brakes with
// the fast lag the braking fit on amr47 gave (kLag).

constexpr double kAccelLag = 1.2;  // s

// Speed of the first-order model after `duration` towards a constant command.
double firstOrder(double v0, double v_cmd, double duration, double lag)
{
  return v_cmd + (v0 - v_cmd) * std::exp(-duration / lag);
}

// The predictor has to know the drive speeds up slowly, else with leading (feed-forward) commands it
// expects the robot to reach them within control_lag_s and TEB plans from an inflated start speed.
// Speeding up follows accel_lag, braking still lag; without accel_lag speeding up follows lag as before.
TEST(ControlLatencyPredictor, accelLagFollowsTheSlowSpeedUpAndTheFastBraking)
{
  ControlLatencyPredictor::Params params;
  params.latency = kDeadTime;
  params.lag = kLag;
  params.accel_lag = kAccelLag;
  auto predictSpeed = [](const ControlLatencyPredictor::Params& p, double v_cmd, double v_measured) {
    ControlLatencyPredictor predictor;
    predictor.setParams(p);
    for (int k = 0; k <= 40; ++k)
      predictor.addCommand(k * kControlPeriod, v_cmd, 0.0);
    ControlLatencyPredictor::State measured;
    measured.v = v_measured;
    ControlLatencyPredictor::State start;
    EXPECT_TRUE(predictor.predict(2.0, measured, start)) << predictor.skipReason();
    return start.v;
  };

  EXPECT_NEAR(predictSpeed(params, 0.7, 0.45), firstOrder(0.45, 0.7, kDeadTime, kAccelLag), 1e-9);
  EXPECT_NEAR(predictSpeed(params, 0.3, 0.5), firstOrder(0.5, 0.3, kDeadTime, kLag), 1e-9);
  // reverse: speeding up backwards is also the slow direction
  EXPECT_NEAR(predictSpeed(params, -0.5, -0.3), firstOrder(-0.3, -0.5, kDeadTime, kAccelLag), 1e-9);

  ControlLatencyPredictor::Params without = params;
  without.accel_lag = 0.0;
  EXPECT_NEAR(predictSpeed(without, 0.7, 0.45), firstOrder(0.45, 0.7, kDeadTime, kLag), 1e-9);
}

// While the drive accelerates slowly towards a leading command, the measured speed is far below the
// command of one latency + lag ago. That is expected and must not drop the prediction ("drive does not
// follow") when accel_lag describes it; a drive that does not follow at all (collision monitor stop)
// still drops it.
TEST(ControlLatencyPredictor, leadWithinTheAccelLagCountsAsFollowing)
{
  ControlLatencyPredictor::Params params;
  params.latency = kDeadTime;
  params.lag = kLag;
  params.accel_lag = kAccelLag;
  params.max_velocity_error = 0.3;

  // 0.3 m/s, at t = 2 s a step to 0.9 m/s; at t = 3 s the slow drive is at ~0.58 m/s
  auto stepHistory = [](ControlLatencyPredictor& predictor) {
    for (int k = 0; k <= 60; ++k)
      predictor.addCommand(k * kControlPeriod, k * kControlPeriod < 2.0 - 1e-9 ? 0.3 : 0.9, 0.0);
  };
  ControlLatencyPredictor::State measured;
  measured.v = firstOrder(0.3, 0.9, 3.0 - 2.0 - kDeadTime, kAccelLag);
  ASSERT_GT(0.9 - measured.v, params.max_velocity_error);
  ControlLatencyPredictor::State start;

  ControlLatencyPredictor with_accel_lag;
  with_accel_lag.setParams(params);
  stepHistory(with_accel_lag);
  EXPECT_TRUE(with_accel_lag.predict(3.0, measured, start)) << with_accel_lag.skipReason();
  EXPECT_NEAR(start.v, firstOrder(measured.v, 0.9, kDeadTime, kAccelLag), 1e-9);

  ControlLatencyPredictor::Params without = params;
  without.accel_lag = 0.0;
  ControlLatencyPredictor only_lag;
  only_lag.setParams(without);
  stepHistory(only_lag);
  EXPECT_FALSE(only_lag.predict(3.0, measured, start));
  EXPECT_STREQ(only_lag.skipReason(), "drive does not follow");

  // collision monitor holds the robot although 0.5 m/s was commanded for 2 s
  ControlLatencyPredictor held;
  held.setParams(params);
  for (int k = 0; k <= 40; ++k)
    held.addCommand(k * kControlPeriod, 0.5, 0.0);
  EXPECT_FALSE(held.predict(2.0, ControlLatencyPredictor::State{}, start));
  EXPECT_STREQ(held.skipReason(), "drive does not follow");
}

struct ForwardStartResult
{
  double drive_accel = 0.0;  // m/s^2, mean acceleration of the robot from kLowSpeed to kHighSpeed
  double planned_accel = 0.0;  // m/s^2, mean acceleration the plans ask for meanwhile (first second of each plan)
  double max_speed = 0.0;  // m/s
  double overshoot = 0.0;  // m past the goal
  double final_error = 0.0;  // m to the goal at the end
  double final_speed = 0.0;  // m/s at the end
};

constexpr double kLowSpeed = 0.2;  // m/s
constexpr double kHighSpeed = 0.6;  // m/s, well below max_vel_x: the plans still accelerate

// Robot standing at the origin, goal 6 m straight ahead, the slowly accelerating drive. TEB with the
// latency compensation (dead time + braking lag, accel_lag as given); with feed-forward the command leads
// by the plan's speed increase over control_accel_feedforward_s (sampled from the plan as
// TebLocalPlannerROS does).
ForwardStartResult forwardStart(const nav2::LifecycleNode::SharedPtr& node, double feedforward, double accel_lag)
{
  teb_local_planner::TebConfig cfg;
  configureGeneralFollowPath(cfg);
  teb_local_planner::ObstContainer obstacles;
  teb_local_planner::ViaPointContainer via_points;
  teb_local_planner::TebOptimalPlanner planner(node, cfg, &obstacles, nullptr, &via_points);

  ControlLatencyPredictor predictor;
  ControlLatencyPredictor::Params params;
  params.latency = kDeadTime;
  params.lag = kLag;
  params.accel_lag = accel_lag;
  params.min_speed = 0.05;
  predictor.setParams(params);

  const teb_local_planner::PoseSE2 goal(6.0, 0.0, 0.0);
  ControlLatencyPredictor::State robot;
  std::deque<std::pair<double, double>> in_flight{{-kDeadTime, 0.0}};

  ForwardStartResult result;
  double t_low = -1.0, t_high = -1.0, planned_accel_sum = 0.0;
  int planned_accel_count = 0;
  const int plant_steps_per_cycle = static_cast<int>(std::lround(kControlPeriod / kPlantStep));
  for (int cycle = 0; cycle * kControlPeriod < 16.0; ++cycle)
  {
    const double t = cycle * kControlPeriod;
    ControlLatencyPredictor::State start;
    predictor.predict(t, robot, start);
    geometry_msgs::msg::Twist start_vel;
    start_vel.linear.x = start.v;
    start_vel.angular.z = start.omega;
    double vx = 0.0, vy = 0.0, omega = 0.0;
    if (planner.plan(teb_local_planner::PoseSE2(start.x, start.y, start.theta), goal, &start_vel, false))
      planner.getVelocityCommand(vx, vy, omega, cfg.trajectory.control_look_ahead_poses);
    else
      planner.clearPlanner();
    vx = std::clamp(vx, -cfg.robot.max_vel_x_backwards, cfg.robot.max_vel_x);
    double v_plan_0, v_plan_1, w_plan;
    if (t_low >= 0.0 && t_high < 0.0 && planner.getPlannedVelocityAt(0.0, v_plan_0, w_plan) &&
        planner.getPlannedVelocityAt(1.0, v_plan_1, w_plan))
    {
      planned_accel_sum += v_plan_1 - v_plan_0;
      ++planned_accel_count;
    }
    if (feedforward > 0.0)
    {
      std::vector<teb_local_planner::accel_feedforward::PlannedSpeed> plan;
      auto at = [&planner](double tp, double& v, double& w) { return planner.getPlannedVelocityAt(tp, v, w); };
      teb_local_planner::accel_feedforward::Limits limits;
      limits.vmax = cfg.robot.max_vel_x;
      limits.max_omega = cfg.robot.max_vel_theta;
      if (teb_local_planner::accel_feedforward::samplePlan(at, feedforward, plan))
        teb_local_planner::accel_feedforward::apply(vx, omega, plan, start.v, limits);
    }
    predictor.addCommand(t, vx, omega);
    in_flight.emplace_back(t, vx);

    for (int i = 0; i < plant_steps_per_cycle; ++i)
    {
      const double ts = t + i * kPlantStep;
      while (in_flight.size() > 1 && in_flight[1].first + kDeadTime <= ts)
        in_flight.pop_front();
      const double v_cmd = in_flight.front().second;
      const bool speeds_up = std::fabs(v_cmd) > std::fabs(robot.v) && v_cmd * robot.v >= 0.0;
      const double max_dv = kPlantMaxAccel * kPlantStep;
      robot.v += std::clamp((v_cmd - robot.v) * kPlantStep / (speeds_up ? kAccelLag : kLag), -max_dv, max_dv);
      robot.x += robot.v * kPlantStep;
      result.max_speed = std::max(result.max_speed, robot.v);
      if (t_low < 0.0 && robot.v >= kLowSpeed)
        t_low = ts;
      if (t_high < 0.0 && robot.v >= kHighSpeed)
        t_high = ts;
      result.overshoot = std::max(result.overshoot, robot.x - goal.x());
    }
  }
  result.final_error = std::fabs(robot.x - goal.x());
  result.final_speed = robot.v;
  if (t_low >= 0.0 && t_high > t_low)
    result.drive_accel = (kHighSpeed - kLowSpeed) / (t_high - t_low);
  if (planned_accel_count > 0)
    result.planned_accel = planned_accel_sum / planned_accel_count;
  return result;
}

// kauf-amr3 2026-12-10: TEB plans acc_lim_x 0.4 m/s^2 but the drive made only ~0.2 m/s^2. With the
// predictor knowing the acceleration lag, TEB plans from the speed the slow drive really reaches, and
// without a lead the drive makes less than planned (in this simulation ~0.9x: TEB's own command already
// leads its start speed). With the feed-forward (look-ahead = the drive's time constant) it accelerates
// clearly harder and makes the planned acceleration: not much less, and not twice as much as with the
// planned speed on top of the first segment's lead. The leading commands must not run away above
// max_vel_x, and the robot still stops at the goal.
TEST_F(ControlLatencyTest, accelFeedforwardMakesTheSlowDriveFollowThePlannedAcceleration)
{
  auto log = [this](const char* name, const ForwardStartResult& r) {
    RCLCPP_INFO(node_->get_logger(),
                "FORWARD START %s: drive %.3f m/s^2, planned %.3f m/s^2, max %.3f m/s, overshoot %.3f m, "
                "final error %.3f m, final speed %.3f m/s",
                name, r.drive_accel, r.planned_accel, r.max_speed, r.overshoot, r.final_error, r.final_speed);
  };
  log("lag only, no feed-forward (robot config before)", forwardStart(node_, 0.0, 0.0));
  const ForwardStartResult no_lead = forwardStart(node_, 0.0, kAccelLag);
  log("accel_lag 1.2, no feed-forward", no_lead);
  log("accel_lag 1.2, feed-forward 0.8 s", forwardStart(node_, 0.8, kAccelLag));
  const ForwardStartResult fed = forwardStart(node_, kAccelLag, kAccelLag);
  log("accel_lag 1.2, feed-forward 1.2 s", fed);
  log("accel_lag 1.2, feed-forward 1.6 s", forwardStart(node_, 1.6, kAccelLag));

  ASSERT_GT(no_lead.drive_accel, 0.0);
  ASSERT_GT(fed.planned_accel, 0.0);
  // the lead makes the slow drive accelerate clearly harder, as planned
  EXPECT_GT(fed.drive_accel, 1.15 * no_lead.drive_accel);
  EXPECT_NEAR(fed.drive_accel, fed.planned_accel, 0.25 * fed.planned_accel);
  // no runaway: the lead never drives the robot above the speed limit, and it still stops at the goal
  EXPECT_LT(fed.max_speed, 1.3 + 0.01);
  EXPECT_LT(fed.overshoot, 0.05);
  EXPECT_LT(fed.final_error, 0.05);
  EXPECT_LT(std::fabs(fed.final_speed), 0.03);
}

// ---------------------------------------------------------------------------------------------
// Field speed limit in a corner: the drive brakes and steers late and the collision monitor validates the
// commanded steering against the MEASURED drive-wheel speed (kauf-amr3 2026-12-11 06:17:47, LaneFollowPath:
// TEB braked and turned in at the same moment, the monitor held the wheel at -8.9 deg at a measured
// 1.39 m/s and later cut the speed to 0.66 m/s).

namespace fsl = teb_local_planner::field_speed_limit;

constexpr double kCornerRadius = 2.7;  // m, ~25 deg steering, the plan allows ~0.89 m/s in it
constexpr double kCornerAngle = 62.0 * M_PI / 180.0;
constexpr double kCornerStart = 14.0;  // m of straight before the arc
constexpr double kCornerExit = 12.0;  // m of straight after it
constexpr double kEntrySpeed = 1.44;  // m/s
constexpr double kBrakeLag = 0.28;  // s, drive speed lag when braking (0.25-0.3)
constexpr double kDriveSteeringDeadTime = 0.4;  // s
constexpr double kDriveSteeringRate = 0.31;  // rad/s (18 deg/s)

struct PathPoint
{
  double x, y, theta, s;
};

// straight, left arc, straight; a point every 5 cm with the tangent as orientation
std::vector<PathPoint> cornerPath()
{
  std::vector<PathPoint> path;
  const double arc = kCornerRadius * kCornerAngle;
  const double total = kCornerStart + arc + kCornerExit;
  for (double s = 0.0; s <= total + 1e-9; s += 0.05)
  {
    PathPoint p{0.0, 0.0, 0.0, s};
    if (s <= kCornerStart)
    {
      p.x = s;
    }
    else if (s <= kCornerStart + arc)
    {
      const double phi = (s - kCornerStart) / kCornerRadius;
      p.x = kCornerStart + kCornerRadius * std::sin(phi);
      p.y = kCornerRadius * (1.0 - std::cos(phi));
      p.theta = phi;
    }
    else
    {
      const double d = s - kCornerStart - arc;
      p.x = kCornerStart + kCornerRadius * std::sin(kCornerAngle) + d * std::cos(kCornerAngle);
      p.y = kCornerRadius * (1.0 - std::cos(kCornerAngle)) + d * std::sin(kCornerAngle);
      p.theta = kCornerAngle;
    }
    path.push_back(p);
  }
  return path;
}

teb_local_planner::FieldSpeedLimitConfig kauflandLadder()
{
  teb_local_planner::FieldSpeedLimitConfig f;
  f.enabled = true;
  f.steering_edges = {0.1745, 0.2967, 0.5934, 1.5708};
  f.wheel_speeds = {1.479, 1.182, 0.984, 0.489};
  f.backward_wheel_speed = 0.489;
  f.angle_margin = 0.02;
  f.ramp = 0.03;
  return f;
}

struct MonitorOutput
{
  double wheel_speed;
  double steering;
  bool held;  // steering held at a bucket edge
  bool cut;  // wheel speed cut to the commanded bucket's cap by more than 0.05 m/s
};

// Collision monitor steering validation: the commanded wheel speed is capped to the cap of the commanded
// steering's bucket; while the MEASURED wheel speed is above that bucket's field speed (the cap plus the
// monitor's speed margin), the steering is held at the edge (minus angle_margin) of the
// last bucket whose field the measured speed still fits.
MonitorOutput collisionMonitor(const teb_local_planner::FieldSpeedLimitConfig& f, double wheel_speed, double steering,
                               double measured_wheel_speed)
{
  const double cap = fsl::stepForwardLimit(f, steering);
  MonitorOutput out{std::min(wheel_speed, cap), steering, false, false};
  out.cut = out.wheel_speed < wheel_speed - 0.05;  // TEB's soft constraint leaves a few cm/s
  // the ladder caps are the fields' linear_max minus the monitor's speed margin (0.00625 + 1 %)
  auto field_speed = [](double ladder_cap) { return (ladder_cap + 0.00625) * 1.01; };
  if (measured_wheel_speed > field_speed(cap))
  {
    double allowed = f.steering_edges.front() - f.angle_margin;
    for (std::size_t k = 0; k < f.steering_edges.size(); ++k)
      if (field_speed(f.wheel_speeds[k]) >= measured_wheel_speed)
        allowed = f.steering_edges[k] - f.angle_margin;
    if (std::fabs(steering) > allowed)
    {
      out.steering = std::copysign(allowed, steering);
      out.held = true;
    }
  }
  return out;
}

struct CornerResult
{
  double min_speed = 1e9;  // m/s, base_link speed from 3 m before the arc to 2 m after it
  double hold_time = 0.0;  // s the monitor held the steering
  double cut_time = 0.0;  // s the monitor cut the speed by more than 0.05 m/s
  double corner_time = -1.0;  // s from 6 m before the arc to 4 m after it
  double max_cross_track = 0.0;  // m
  double brake_point = -1.0;  // m before the arc where TEB's command first dropped below 1.38 m/s
};

// The robot drives the corner path at kEntrySpeed with LaneFollowPath, the latency compensation, the
// acceleration feed-forward and the field speed limit as on kauf-amr3 (anticipation as given), the drive
// model (speed: dead time, fast braking / slow speed-up lag; steering: dead time + rate limit) and the
// collision monitor's steering validation between TEB and the drive.
CornerResult cornerRun(const nav2::LifecycleNode::SharedPtr& node, double anticipation, double steering_latency)
{
  teb_local_planner::TebConfig cfg;
  configureGeneralFollowPath(cfg);
  cfg.robot.max_vel_x = cfg.robot.base_max_vel_x = 1.5;  // LaneFollowPath
  cfg.robot.wheelbase = kWheelbase;
  cfg.trajectory.max_global_plan_lookahead_dist = 4.0;
  cfg.trajectory.global_plan_viapoint_sep = 0.4;
  cfg.field_speed_limit = kauflandLadder();
  cfg.field_speed_limit.anticipation_s = anticipation;
  cfg.optim.weight_field_speed_limit = 10.0;
  teb_local_planner::ObstContainer obstacles;
  teb_local_planner::ViaPointContainer via_points;
  teb_local_planner::TebOptimalPlanner planner(node, cfg, &obstacles, nullptr, &via_points);

  ControlLatencyPredictor predictor;
  ControlLatencyPredictor::Params params;
  params.latency = kDeadTime;
  params.lag = kLag;
  params.accel_lag = kAccelLag;
  params.steering_latency = steering_latency;
  params.steering_rate_limit = 0.35;
  params.wheelbase = kWheelbase;
  params.min_speed = 0.05;
  predictor.setParams(params);
  constexpr double kFeedforward = 1.2;

  const std::vector<PathPoint> path = cornerPath();
  const double arc_start = kCornerStart;
  const double arc_end = kCornerStart + kCornerRadius * kCornerAngle;

  struct
  {
    double x = 0.0, y = 0.0, theta = 0.0;
    double s = kEntrySpeed;  // drive-wheel speed
    double delta = 0.0;  // wheel angle
  } robot;
  struct Sent
  {
    double t, s, delta;
  };
  std::deque<Sent> in_flight{{-1.0, kEntrySpeed, 0.0}};
  auto sentAt = [&in_flight](double t) {
    Sent c = in_flight.front();
    for (const Sent& sent : in_flight)
      if (sent.t <= t)
        c = sent;
    return c;
  };
  for (int k = -20; k < 0; ++k)
    predictor.addCommand(k * kControlPeriod, kEntrySpeed, 0.0);

  std::size_t closest = 0;
  auto progress = [&](double x, double y, double& cross_track) {
    // nearest path point, searched forward from the last one
    std::size_t best = closest;
    double best_d = 1e9;
    for (std::size_t i = closest; i < std::min(path.size(), closest + 200); ++i)
    {
      const double d = std::hypot(path[i].x - x, path[i].y - y);
      if (d < best_d)
      {
        best_d = d;
        best = i;
      }
    }
    closest = best;
    cross_track = best_d;
    return path[best].s;
  };

  CornerResult result;
  double t_enter = -1.0;
  const int plant_steps_per_cycle = static_cast<int>(std::lround(kControlPeriod / kPlantStep));
  for (int cycle = 0; cycle * kControlPeriod < 30.0; ++cycle)
  {
    const double t = cycle * kControlPeriod;
    const ControlLatencyPredictor::State measured{robot.x, robot.y, robot.theta, robot.s * std::cos(robot.delta),
                                                  robot.s * std::sin(robot.delta) / kWheelbase};
    double cross_track;
    const double p = progress(robot.x, robot.y, cross_track);
    result.max_cross_track = std::max(result.max_cross_track, cross_track);
    if (t_enter < 0.0 && p >= arc_start - 6.0)
      t_enter = t;
    if (p >= arc_end + 4.0)
    {
      result.corner_time = t - t_enter;
      break;
    }

    ControlLatencyPredictor::State start;
    predictor.predict(t, measured, start);

    // local plan as TebLocalPlannerROS: the plan start at the (predicted) robot pose, then the global
    // path up to max_global_plan_lookahead_dist, via-points every global_plan_viapoint_sep
    std::vector<geometry_msgs::msg::PoseStamped> window(1);
    teb_local_planner::PoseSE2(start.x, start.y, start.theta).toPoseMsg(window.front().pose);
    for (std::size_t i = closest + 1; i < path.size() && path[i].s - path[closest].s <= 4.0; ++i)
    {
      geometry_msgs::msg::PoseStamped ps;
      teb_local_planner::PoseSE2(path[i].x, path[i].y, path[i].theta).toPoseMsg(ps.pose);
      window.push_back(ps);
    }
    via_points.clear();
    std::size_t prev = 0;
    for (std::size_t i = 1; i < window.size(); ++i)
    {
      if (std::hypot(window[i].pose.position.x - window[prev].pose.position.x,
                     window[i].pose.position.y - window[prev].pose.position.y) < 0.4)
        continue;
      via_points.emplace_back(window[i].pose.position.x, window[i].pose.position.y);
      prev = i;
    }

    geometry_msgs::msg::Twist start_vel;
    start_vel.linear.x = start.v;
    start_vel.angular.z = start.omega;
    double vx = 0.0, vy = 0.0, omega = 0.0;
    if (planner.plan(window, &start_vel, false))
      planner.getVelocityCommand(vx, vy, omega, cfg.trajectory.control_look_ahead_poses);
    else
      planner.clearPlanner();
    // saturateVelocity (use_proportional_saturation)
    double ratio = 1.0;
    if (vx > cfg.robot.max_vel_x)
      ratio = std::min(ratio, cfg.robot.max_vel_x / vx);
    if (std::fabs(omega) > cfg.robot.max_vel_theta)
      ratio = std::min(ratio, cfg.robot.max_vel_theta / std::fabs(omega));
    vx *= ratio;
    omega *= ratio;
    {
      std::vector<teb_local_planner::accel_feedforward::PlannedSpeed> plan;
      auto at = [&planner](double tp, double& v, double& w) { return planner.getPlannedVelocityAt(tp, v, w); };
      teb_local_planner::accel_feedforward::Limits limits;
      limits.vmax = cfg.robot.max_vel_x;
      limits.max_omega = cfg.robot.max_vel_theta;
      limits.field = &cfg.field_speed_limit;
      limits.wheelbase = kWheelbase;
      if (teb_local_planner::accel_feedforward::samplePlan(at, kFeedforward, plan))
        teb_local_planner::accel_feedforward::apply(vx, omega, plan, start.v, limits);
    }
    if (result.brake_point < 0.0 && vx < 1.38 && p > arc_start - 9.0 && p < arc_start)  // after the start-up
      result.brake_point = arc_start - p;

    // TEB's twist as drive-wheel speed and steering, through the collision monitor
    const double wheel_cmd = fsl::wheelSpeed(vx, omega, kWheelbase) * (vx < 0.0 ? -1.0 : 1.0);
    const double steer_cmd = fsl::steeringAngle(vx, omega, kWheelbase);
    const MonitorOutput out = collisionMonitor(cfg.field_speed_limit, wheel_cmd, steer_cmd, std::fabs(robot.s));
    result.hold_time += out.held ? kControlPeriod : 0.0;
    result.cut_time += out.cut ? kControlPeriod : 0.0;
    predictor.addCommand(t, out.wheel_speed * std::cos(out.steering),
                         out.wheel_speed * std::sin(out.steering) / kWheelbase);
    in_flight.push_back({t, out.wheel_speed, out.steering});
    while (in_flight.size() > 2 && in_flight[1].t < t - 1.0)
      in_flight.pop_front();

    for (int i = 0; i < plant_steps_per_cycle; ++i)
    {
      const double ts = t + i * kPlantStep;
      const double s_cmd = sentAt(ts - kDeadTime).s;
      const bool speeds_up = std::fabs(s_cmd) > std::fabs(robot.s) && s_cmd * robot.s >= 0.0;
      robot.s += (s_cmd - robot.s) * kPlantStep / (speeds_up ? kAccelLag : kBrakeLag);
      const double delta_cmd = sentAt(ts - kDriveSteeringDeadTime).delta;
      robot.delta += std::clamp(delta_cmd - robot.delta, -kDriveSteeringRate * kPlantStep,
                                kDriveSteeringRate * kPlantStep);
      const double v = robot.s * std::cos(robot.delta);
      const double w = robot.s * std::sin(robot.delta) / kWheelbase;
      const double theta_mid = robot.theta + 0.5 * w * kPlantStep;
      robot.x += v * std::cos(theta_mid) * kPlantStep;
      robot.y += v * std::sin(theta_mid) * kPlantStep;
      robot.theta += w * kPlantStep;
      if (p >= arc_start - 3.0 && p <= arc_end + 2.0)
        result.min_speed = std::min(result.min_speed, v);
    }
  }
  return result;
}

// kauf-amr3 2026-12-11 06:17:47: each segment's speed only fitted its own steering, TEB braked and turned in
// at the same moment, the late drive was still fast when the commanded steering arrived and the monitor held
// the wheel (at the 10 deg edge) and cut the speed. With anticipation the speed fits the steering coming within
// anticipation_s: TEB brakes before it turns in, the monitor holds the steering much less, the minimum speed in
// the corner is not lower and the corner not slower. The window has to cover the drive's speed delay (dead
// time + braking lag, ~0.5-0.8 s), i.e. two to three plan segments at dt_ref 0.4: 0.6 s only reaches the next
// segment. Logged for both predictor steering latencies (0.3 s as configured, 0.6 s ~ the drive's dead time +
// rate limit).
TEST_F(ControlLatencyTest, fieldSpeedLimitAnticipationBrakesBeforeTheTurnIn)
{
  std::vector<std::pair<double, double>> variants;
  for (double steering_latency : {0.3, 0.6})
    for (double anticipation : {0.0, 0.4, 0.6, 0.8, 1.0, 1.2})
      variants.emplace_back(anticipation, steering_latency);
  std::vector<CornerResult> results;
  for (const auto& [anticipation, steering_latency] : variants)
  {
    results.push_back(cornerRun(node_, anticipation, steering_latency));
    const CornerResult& r = results.back();
    RCLCPP_INFO(node_->get_logger(),
                "CORNER anticipation %.1f s, steering_latency %.1f s: min speed %.3f m/s, monitor hold %.2f s, cut "
                "%.2f s, corner time %.2f s, max cross-track %.3f m, braking %.2f m before the arc",
                anticipation, steering_latency, r.min_speed, r.hold_time, r.cut_time, r.corner_time,
                r.max_cross_track, r.brake_point);
  }
  for (const CornerResult& r : results)
    ASSERT_GT(r.corner_time, 0.0);

  // recommended anticipation_s 1.2 against 0, for each steering latency
  for (std::size_t k = 0; k < variants.size(); ++k)
  {
    if (variants[k].first != 1.2)
      continue;
    const CornerResult& with = results[k];
    const CornerResult& without = results[k - 5];  // same steering latency, anticipation 0
    ASSERT_EQ(variants[k - 5].first, 0.0);
    EXPECT_GT(without.hold_time, 0.8);  // the incident: the monitor holds the wheel for about a second
    EXPECT_LT(with.hold_time + with.cut_time, 0.6 * (without.hold_time + without.cut_time));
    EXPECT_GE(with.min_speed, without.min_speed - 0.005);
    EXPECT_LT(with.corner_time, without.corner_time + 0.3);
    EXPECT_GT(with.brake_point, without.brake_point + 0.5);  // brakes before it turns in
    EXPECT_LT(with.max_cross_track, 0.25);
  }
}

}  // namespace
