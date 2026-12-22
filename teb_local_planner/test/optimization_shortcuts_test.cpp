// The control cycle is the g2o optimization, and the optimization is evaluations of the cost functions (up to
// 22 per edge and step for the numeric Jacobians). What makes them cheap must not change their value:
// - distance_polygon_to_polygon_2d() skips obstacle edges that cannot be the closest ones (whole runs of them
//   by their common box, starting with the edge that was closest in the last query), and the obstacle edges
//   skip their numeric Jacobian where the obstacle is out of reach. A shortcut that skips too much gives a too
//   large distance or a zero gradient, and the band no longer avoids the obstacle.
// - VertexPose keeps cos and sin of its orientation. A value kept too long turns the direction terms of the
//   velocity, acceleration and kinematics edges towards the old heading.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>

#include <nav2_ros_common/lifecycle_node.hpp>
#include <rclcpp/rclcpp.hpp>

#include "teb_local_planner/distance_calculations.h"
#include "teb_local_planner/g2o_types/vertex_pose.h"
#include "teb_local_planner/obstacles.h"
#include "teb_local_planner/optimal_planner.h"
#include "teb_local_planner/robot_footprint_model.h"
#include "teb_local_planner/teb_config.h"

namespace
{

using teb_local_planner::Point2dContainer;

// The pruned distance is the minimum of the same point to segment distances as the definition below. Built
// without fused multiply-adds (x86-64) the two are equal to the last bit; where the compiler contracts
// a*b+c (aarch64) it may do so differently in the two places.
constexpr double kRounding = 1e-12;

// The definition of the polygon distance: the smallest distance over all pairs of edges.
double pairwiseEdgeDistance(const Point2dContainer& a, const Point2dContainer& b)
{
  const std::size_t edges_a = a.size() > 2 ? a.size() : 1;
  const std::size_t edges_b = b.size() > 2 ? b.size() : 1;
  double dist = HUGE_VAL;
  for (std::size_t i = 0; i < edges_a; ++i)
    for (std::size_t j = 0; j < edges_b; ++j)
      dist = std::min(dist, teb_local_planner::distance_segment_to_segment_2d(a[i], a[(i + 1) % a.size()], b[j],
                                                                             b[(j + 1) % b.size()]));
  return dist;
}

// AMR body at a random pose
Point2dContainer randomFootprint(std::mt19937& rng)
{
  std::uniform_real_distribution<double> position(-3.0, 3.0), heading(-M_PI, M_PI);
  const double x = position(rng), y = position(rng), th = heading(rng);
  Point2dContainer polygon;
  for (const auto& v : {std::pair<double, double>{1.613, 0.4}, {1.613, -0.4}, {-0.347, -0.4}, {-0.347, 0.4}})
    polygon.emplace_back(x + std::cos(th) * v.first - std::sin(th) * v.second,
                         y + std::sin(th) * v.first + std::cos(th) * v.second);
  return polygon;
}

// Obstacle outline as the costmap converter delivers them: a ring of 2..40 vertices with a ragged radius,
// somewhere around the robot (overlapping it, beside it or metres away).
Point2dContainer randomObstacle(std::mt19937& rng)
{
  std::uniform_real_distribution<double> center(-6.0, 6.0), size(0.2, 3.0), ragged(0.3, 1.0);
  std::uniform_int_distribution<int> vertices(2, 40);
  const double cx = center(rng), cy = center(rng), radius = size(rng);
  const int n = vertices(rng);
  Point2dContainer polygon;
  for (int i = 0; i < n; ++i)
  {
    const double r = radius * ragged(rng);
    polygon.emplace_back(cx + r * std::cos(2 * M_PI * i / n), cy + r * std::sin(2 * M_PI * i / n));
  }
  return polygon;
}

TEST(PolygonDistance, prunedDistanceIsThePairwiseEdgeDistance)
{
  std::mt19937 rng(42);
  int apart = 0, touching = 0;
  for (int i = 0; i < 20000; ++i)
  {
    const Point2dContainer robot = randomFootprint(rng);
    const Point2dContainer obstacle = randomObstacle(rng);
    const double expected = pairwiseEdgeDistance(robot, obstacle);
    (expected > 0 ? apart : touching)++;
    ASSERT_NEAR(teb_local_planner::distance_polygon_to_polygon_2d(robot, obstacle), expected, kRounding) << "scene " << i;
  }
  // the scenes cover both outcomes
  EXPECT_GT(apart, 1000);
  EXPECT_GT(touching, 1000);
}

TEST(PolygonDistance, boundedDistanceIsExactBelowTheBound)
{
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> bound(0.05, 4.0);
  int below = 0, beyond = 0;
  // the edge to start with is a hint only: here the closest edge of the previous, unrelated obstacle
  int closest_edge = -1;
  for (int i = 0; i < 20000; ++i)
  {
    const Point2dContainer robot = randomFootprint(rng);
    const Point2dContainer obstacle = randomObstacle(rng);
    const double max_dist = bound(rng);
    const double expected = pairwiseEdgeDistance(robot, obstacle);
    // every second scene with the boxes of runs of obstacle edges, as PolygonObstacle asks
    teb_local_planner::PolygonEdgeBoxes edge_boxes;
    edge_boxes.update(obstacle);
    const double dist = teb_local_planner::distance_polygon_to_polygon_2d(robot, obstacle, max_dist, &closest_edge,
                                                                         i % 2 ? &edge_boxes : nullptr);
    if (expected < max_dist)
    {
      ++below;
      ASSERT_NEAR(dist, expected, kRounding) << "scene " << i;
    }
    else
    {
      ++beyond;
      ASSERT_GE(dist, max_dist - kRounding) << "scene " << i;
    }
  }
  EXPECT_GT(below, 1000);
  EXPECT_GT(beyond, 1000);
}

// The footprint model and the obstacle answer through their bounding shapes first (PolygonRobotFootprint,
// PolygonObstacle::getMinimumDistanceLowerBound): same contract as the plain distance.
TEST(PolygonDistance, footprintModelDistanceIsExactBelowTheBound)
{
  Point2dContainer body;
  body.emplace_back(1.613, 0.4);
  body.emplace_back(1.613, -0.4);
  body.emplace_back(-0.347, -0.4);
  body.emplace_back(-0.347, 0.4);
  const teb_local_planner::PolygonRobotFootprint footprint(body);
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> position(-3.0, 3.0), heading(-M_PI, M_PI), bound(0.05, 4.0);
  int below = 0, beyond = 0;
  for (int i = 0; i < 20000; ++i)
  {
    const teb_local_planner::PoseSE2 pose(position(rng), position(rng), heading(rng));
    const teb_local_planner::PolygonObstacle obstacle(randomObstacle(rng));
    const double max_dist = bound(rng);
    const double expected = footprint.calculateDistance(pose, &obstacle);
    const double dist = footprint.calculateDistanceUpTo(pose, &obstacle, max_dist);
    if (expected < max_dist)
    {
      ++below;
      ASSERT_NEAR(dist, expected, kRounding) << "scene " << i;
    }
    else
    {
      ++beyond;
      ASSERT_GE(dist, max_dist - kRounding) << "scene " << i;
    }
  }
  EXPECT_GT(below, 1000);
  EXPECT_GT(beyond, 1000);
}

// The orientation of a pose vertex changes through g2o (oplus of an optimization step or of the numeric
// differentiation, push / pop around it, setEstimate) and through the references TEB writes to.
TEST(VertexPose, cosAndSinFollowTheOrientation)
{
  teb_local_planner::VertexPose vertex(1.0, 2.0, 0.3);
  const auto expectCurrent = [&vertex](const char* after) {
    EXPECT_EQ(vertex.cosTheta(), std::cos(vertex.theta())) << after;
    EXPECT_EQ(vertex.sinTheta(), std::sin(vertex.theta())) << after;
  };
  expectCurrent("construction");
  const double step[3] = {0.0, 0.0, 1e-9};
  vertex.push();
  vertex.oplus(step);
  expectCurrent("oplus by the step of the numeric differentiation");
  vertex.pop();
  expectCurrent("pop");
  EXPECT_EQ(vertex.theta(), 0.3);
  vertex.setEstimate(teb_local_planner::PoseSE2(0.0, 0.0, -2.0));
  expectCurrent("setEstimate");
  vertex.theta() = 1.2;
  expectCurrent("write through theta()");
  vertex.pose().theta() = -0.0;
  EXPECT_TRUE(std::signbit(vertex.sinTheta()));  // sin(-0) is -0: the value of exactly this orientation
  vertex.pose() = teb_local_planner::PoseSE2(3.0, 4.0, 2.5);
  expectCurrent("write through pose()");
}

// GeneralFollowPath (amr_bringup navigation/params.yaml) as far as the obstacle penalties go
void configureGeneralFollowPath(teb_local_planner::TebConfig& cfg)
{
  cfg.trajectory.dt_ref = 0.4;
  cfg.trajectory.dt_hysteresis = 0.1;
  cfg.robot.max_vel_x = cfg.robot.base_max_vel_x = 1.3;
  cfg.robot.max_vel_x_backwards = cfg.robot.base_max_vel_x_backwards = 0.5;
  cfg.robot.max_vel_theta = cfg.robot.base_max_vel_theta = 0.4;
  cfg.robot.acc_lim_x = 0.4;
  cfg.robot.acc_lim_theta = 0.4;
  cfg.robot.min_turning_radius = 0.3;
  cfg.obstacles.min_obstacle_dist = 0.25;
  cfg.obstacles.inflation_dist = 0.9;
  cfg.obstacles.obstacle_association_force_inclusion_factor = 9.0;
  cfg.obstacles.obstacle_association_cutoff_factor = 15.0;
  cfg.optim.no_inner_iterations = 5;
  cfg.optim.no_outer_iterations = 4;
  cfg.optim.weight_kinematics_forward_drive = 0.7;
  cfg.optim.weight_obstacle = 50.0;
  cfg.optim.weight_inflation = 0.3;
  Point2dContainer footprint;
  footprint.emplace_back(1.613, 0.4);
  footprint.emplace_back(1.613, -0.4);
  footprint.emplace_back(-0.347, -0.4);
  footprint.emplace_back(-0.347, 0.4);
  cfg.robot_model = std::make_shared<teb_local_planner::PolygonRobotFootprint>(footprint);
}

// Smallest distance of the body to the obstacle along the band TEB plans for a straight 8 m drive along x
// with the obstacle's near side at the given y.
double clearanceOfThePlannedBand(const nav2::LifecycleNode::SharedPtr& node, double obstacle_near_side_y)
{
  teb_local_planner::TebConfig cfg;
  configureGeneralFollowPath(cfg);
  // a pallet row beside the path: 1 m long, its side towards the path in 10 cm steps (costmap outline)
  Point2dContainer outline;
  for (int i = 0; i <= 10; ++i)
    outline.emplace_back(3.5 + 0.1 * i, obstacle_near_side_y);
  outline.emplace_back(4.5, obstacle_near_side_y + 1.2);
  outline.emplace_back(3.5, obstacle_near_side_y + 1.2);
  teb_local_planner::ObstContainer obstacles;
  obstacles.push_back(std::make_shared<teb_local_planner::PolygonObstacle>(outline));
  teb_local_planner::ViaPointContainer via_points;
  teb_local_planner::TebOptimalPlanner planner(node, cfg, &obstacles, nullptr, &via_points);

  geometry_msgs::msg::Twist start_vel;
  // a few control cycles from the same pose: the band converges as while driving
  for (int cycle = 0; cycle < 5; ++cycle)
    if (!planner.plan(teb_local_planner::PoseSE2(0, 0, 0), teb_local_planner::PoseSE2(8, 0, 0), &start_vel, false))
      return -1.0;
  double clearance = HUGE_VAL;
  for (int i = 0; i < planner.teb().sizePoses(); ++i)
    clearance = std::min(clearance, cfg.robot_model->calculateDistance(planner.teb().Pose(i), obstacles.front().get()));
  return clearance;
}

class ObstacleEdges : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  nav2::LifecycleNode::SharedPtr node_ = std::make_shared<nav2::LifecycleNode>("obstacle_distance_test");
};

// The straight band passes the row at 0.15 m (body side at y 0.4, row at y 0.55): within min_obstacle_dist
// (0.25 m), so the band has to give way. With a zero gradient of the obstacle edges it stays straight.
TEST_F(ObstacleEdges, bandGivesWayToAPolygonWithinMinObstacleDist)
{
  const double clearance = clearanceOfThePlannedBand(node_, 0.55);
  EXPECT_GT(clearance, 0.23);
}

// The row 1.5 m beside the body is out of reach of both penalties (inflation_dist 0.9 m): the band stays on the
// straight line, 1.5 m from it.
TEST_F(ObstacleEdges, bandIgnoresAPolygonBeyondTheInflationDistance)
{
  const double clearance = clearanceOfThePlannedBand(node_, 1.9);
  EXPECT_NEAR(clearance, 1.5, 1e-3);
}

// The divergence check compares the chi2 of the optimized band with divergence_detection_max_chi_squared. It no
// longer comes from g2o's batch statistics (switched off, TebLevenberg keeps the chi2): without it the check
// would never fire.
using DivergenceCheck = ObstacleEdges;
TEST_F(DivergenceCheck, seesTheChi2OfTheOptimizedBand)
{
  teb_local_planner::TebConfig cfg;
  configureGeneralFollowPath(cfg);
  cfg.recovery.divergence_detection_enable = true;
  teb_local_planner::ObstContainer obstacles;
  teb_local_planner::ViaPointContainer via_points;
  auto visualization = std::make_shared<teb_local_planner::TebVisualization>(node_, cfg);
  visualization->on_configure();
  teb_local_planner::TebOptimalPlanner planner(node_, cfg, &obstacles, visualization, &via_points);
  geometry_msgs::msg::Twist start_vel;
  ASSERT_TRUE(planner.plan(teb_local_planner::PoseSE2(0, 0, 0), teb_local_planner::PoseSE2(8, 0, 0), &start_vel, false));

  // the time-optimal edges alone give a chi2 above zero
  cfg.recovery.divergence_detection_max_chi_squared = 1e-9;
  EXPECT_TRUE(planner.hasDiverged());
  cfg.recovery.divergence_detection_max_chi_squared = 1e9;
  EXPECT_FALSE(planner.hasDiverged());
}

// Distance the band drives backwards, for a goal behind a carlike robot (min_turning_radius > 0): 2 m back, same heading.
double plannedReverseDistance(const nav2::LifecycleNode::SharedPtr& node, double forward_drive_weight)
{
  teb_local_planner::TebConfig cfg;
  configureGeneralFollowPath(cfg);
  cfg.robot.min_turning_radius = 0.05;  // FoilDriving
  cfg.robot.max_vel_x_backwards = cfg.robot.base_max_vel_x_backwards = 0.1;
  cfg.optim.weight_kinematics_forward_drive = forward_drive_weight;
  teb_local_planner::ObstContainer obstacles;
  teb_local_planner::ViaPointContainer via_points;
  teb_local_planner::TebOptimalPlanner planner(node, cfg, &obstacles, nullptr, &via_points);
  // Out 1.5 m, turn round on the spot, back past the start, as the forward-only foil plans do (br.amr12 2026-12-18)
  std::vector<geometry_msgs::msg::PoseStamped> plan;
  const auto add = [&plan](double x, double y, double theta) {
      geometry_msgs::msg::PoseStamped pose;
      teb_local_planner::PoseSE2(x, y, theta).toPoseMsg(pose.pose);
      plan.push_back(pose);
    };
  for (int i = 0; i <= 10; ++i)
    add(0.15 * i, 0.0, 0.0);
  for (int i = 0; i <= 16; ++i)
    add(1.5 - 0.15 * i, 0.1, M_PI);
  geometry_msgs::msg::Twist start_vel;
  for (int cycle = 0; cycle < 5; ++cycle)
    if (!planner.plan(plan, &start_vel, false))
      return -1.0;
  double reverse = 0.0;
  for (int i = 0; i + 1 < planner.teb().sizePoses(); ++i)
  {
    const auto& from = planner.teb().Pose(i);
    const Eigen::Vector2d step = planner.teb().Pose(i + 1).position() - from.position();
    reverse += std::max(0.0, -step.dot(from.orientationUnitVec()));
  }
  return reverse;
}

// weight_kinematics_forward_drive had no effect with a min_turning_radius: 0 and 10000 planned the same band
using CarlikeForwardDrive = ObstacleEdges;
TEST_F(CarlikeForwardDrive, weightKeepsTheBandFromReversing)
{
  const double free = plannedReverseDistance(node_, 0.0);
  const double penalized = plannedReverseDistance(node_, 10000.0);
  EXPECT_GT(free, 0.1);
  ASSERT_GE(penalized, 0.0);
  EXPECT_LT(penalized, 0.05);
}

}  // namespace
