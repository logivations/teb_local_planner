// Offline timing of TebLocalPlannerROS::computeVelocityCommands on recorded drive cycles.
//
// Replays the cycles of a scenario file (benchmark/extract_scenario.py, from an AMR rosbag) through
// the plugin: per cycle the recorded robot pose, twist, map->odom, pruned global plan and custom
// obstacles. The robot does not follow the commands (open loop), so two builds get the same inputs
// and their commands can be compared cycle by cycle. Nothing is published on a command topic.
//
// Usage: teb_bench <scenario.scn> [--plugin GeneralFollowPath] [--repeat 3] [--out cycles.csv]
//                  --ros-args --params-file <params.yaml>
// See benchmark/README.md.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <costmap_converter_msgs/msg/obstacle_array_msg.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav2_core/goal_checker.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_ros_common/lifecycle_node.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>

#include "teb_local_planner/profiling.h"
#include "teb_local_planner/teb_local_planner_ros.h"

namespace
{

struct Pose2D
{
  double x{0}, y{0}, yaw{0};
};

struct Cycle
{
  double stamp{0};
  Pose2D map_odom;
  Pose2D pose;  // base_link in odom
  double v{0}, omega{0};
  int plan{-1};       // index into Scenario::plans, -1: unchanged
  int obstacles{-1};  // index into Scenario::obstacles, -1: unchanged
};

struct Scenario
{
  std::vector<Cycle> cycles;
  std::vector<nav_msgs::msg::Path> plans;
  std::vector<costmap_converter_msgs::msg::ObstacleArrayMsg> obstacles;
};

geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0, 0, yaw);
  return tf2::toMsg(q);
}

bool readScenario(const std::string& file, Scenario& scenario)
{
  std::ifstream in(file);
  if (!in)
    return false;
  std::string line;
  while (std::getline(in, line))
  {
    std::istringstream is(line);
    std::string key;
    is >> key;
    if (key == "CYCLE")
    {
      scenario.cycles.emplace_back();
      is >> scenario.cycles.back().stamp;
    }
    else if (scenario.cycles.empty())
    {
      continue;
    }
    else if (key == "MAP_ODOM")
    {
      Pose2D& p = scenario.cycles.back().map_odom;
      is >> p.x >> p.y >> p.yaw;
    }
    else if (key == "POSE")
    {
      Pose2D& p = scenario.cycles.back().pose;
      is >> p.x >> p.y >> p.yaw;
    }
    else if (key == "VEL")
    {
      is >> scenario.cycles.back().v >> scenario.cycles.back().omega;
    }
    else if (key == "PLAN")
    {
      nav_msgs::msg::Path path;
      int n = 0;
      is >> path.header.frame_id >> n;
      for (int i = 0; i < n && std::getline(in, line); ++i)
      {
        std::istringstream ps(line);
        double x, y, yaw;
        ps >> x >> y >> yaw;
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = path.header.frame_id;
        pose.pose.position.x = x;
        pose.pose.position.y = y;
        pose.pose.orientation = quaternionFromYaw(yaw);
        path.poses.push_back(pose);
      }
      scenario.cycles.back().plan = static_cast<int>(scenario.plans.size());
      scenario.plans.push_back(path);
    }
    else if (key == "OBST")
    {
      costmap_converter_msgs::msg::ObstacleArrayMsg msg;
      int n = 0;
      is >> msg.header.frame_id >> n;
      for (int i = 0; i < n && std::getline(in, line); ++i)
      {
        std::istringstream os(line);
        int points = 0;
        costmap_converter_msgs::msg::ObstacleMsg obstacle;
        os >> points >> obstacle.radius;
        obstacle.header.frame_id = msg.header.frame_id;
        for (int k = 0; k < points; ++k)
        {
          geometry_msgs::msg::Point32 point;
          os >> point.x >> point.y;
          obstacle.polygon.points.push_back(point);
        }
        msg.obstacles.push_back(obstacle);
      }
      scenario.cycles.back().obstacles = static_cast<int>(scenario.obstacles.size());
      scenario.obstacles.push_back(msg);
    }
  }
  return !scenario.cycles.empty();
}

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
    pose_tolerance.position.x = pose_tolerance.position.y = 0.1;
    return true;
  }
};

geometry_msgs::msg::TransformStamped transform(const std::string& parent, const std::string& child, const Pose2D& p,
                                               const rclcpp::Time& stamp)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.frame_id = parent;
  t.header.stamp = stamp;
  t.child_frame_id = child;
  t.transform.translation.x = p.x;
  t.transform.translation.y = p.y;
  t.transform.rotation = quaternionFromYaw(p.yaw);
  return t;
}

double percentile(std::vector<double> values, double p)
{
  if (values.empty())
    return 0.0;
  std::sort(values.begin(), values.end());
  const double idx = p * (values.size() - 1);
  const std::size_t lo = static_cast<std::size_t>(idx);
  const std::size_t hi = std::min(lo + 1, values.size() - 1);
  return values[lo] + (values[hi] - values[lo]) * (idx - lo);
}

}  // namespace

int main(int argc, char** argv)
{
  const std::vector<std::string> args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  std::string scenario_file, plugin = "GeneralFollowPath", out_file;
  int repeat = 3;
  for (std::size_t i = 1; i < args.size(); ++i)
  {
    if (args[i] == "--plugin" && i + 1 < args.size())
      plugin = args[++i];
    else if (args[i] == "--repeat" && i + 1 < args.size())
      repeat = std::stoi(args[++i]);
    else if (args[i] == "--out" && i + 1 < args.size())
      out_file = args[++i];
    else
      scenario_file = args[i];
  }
  Scenario scenario;
  if (scenario_file.empty() || !readScenario(scenario_file, scenario))
  {
    std::cerr << "usage: teb_bench <scenario.scn> [--plugin GeneralFollowPath] [--repeat 3] [--out cycles.csv] "
                 "--ros-args --params-file <params.yaml>\n";
    return 2;
  }

  auto options = rclcpp::NodeOptions().use_intra_process_comms(true);
  auto node = std::make_shared<nav2::LifecycleNode>("controller_server", options);
  if (!node->has_parameter("controller_frequency"))
    node->declare_parameter("controller_frequency", 20.0);
  auto feeder = std::make_shared<rclcpp::Node>("teb_bench_feeder", rclcpp::NodeOptions().use_intra_process_comms(true));
  auto obstacle_pub = feeder->create_publisher<costmap_converter_msgs::msg::ObstacleArrayMsg>(
      "obstacles", rclcpp::SystemDefaultsQoS());

  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("local_costmap");
  costmap->on_configure(rclcpp_lifecycle::State());
  const std::string odom_frame = costmap->getGlobalFrameID();
  const std::string base_frame = costmap->getBaseFrameID();
  tf->setTransform(transform("map", odom_frame, scenario.cycles.front().map_odom, node->now()), "teb_bench", true);
  tf->setTransform(transform(odom_frame, base_frame, scenario.cycles.front().pose, node->now()), "teb_bench", true);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(feeder);
  GoalCheckerStub goal_checker;

  struct Sample
  {
    double ms{0}, v{0}, omega{0};
    bool ok{false};
  };
  std::vector<std::vector<Sample>> runs;
  for (int run = 0; run < repeat; ++run)
  {
    // a fresh plugin per run: every run starts cold like the first one
    teb_local_planner::TebLocalPlannerROS teb;
    teb.configure(node, plugin, tf, costmap);
    teb.activate();
#ifdef TEB_PROFILING
    if (run == repeat - 1)
      teb_local_planner::profiling::stages().clear();  // stage shares of the last (warm caches) run
#endif
    std::vector<Sample> samples;
    samples.reserve(scenario.cycles.size());
    for (const Cycle& cycle : scenario.cycles)
    {
      const rclcpp::Time now = node->now();
      tf->setTransform(transform("map", odom_frame, cycle.map_odom, now), "teb_bench", true);
      tf->setTransform(transform(odom_frame, base_frame, cycle.pose, now), "teb_bench", true);
      if (cycle.plan >= 0)
        teb.newPathReceived(scenario.plans[cycle.plan]);
      if (cycle.obstacles >= 0)
      {
        obstacle_pub->publish(scenario.obstacles[cycle.obstacles]);
        executor.spin_some();
      }
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = odom_frame;
      pose.header.stamp = now;
      pose.pose.position.x = cycle.pose.x;
      pose.pose.position.y = cycle.pose.y;
      pose.pose.orientation = quaternionFromYaw(cycle.pose.yaw);
      geometry_msgs::msg::Twist velocity;
      velocity.linear.x = cycle.v;
      velocity.angular.z = cycle.omega;

      Sample sample;
      const auto start = std::chrono::steady_clock::now();
      try
      {
        const auto cmd = teb.computeVelocityCommands(pose, velocity, &goal_checker, nav_msgs::msg::Path(), pose);
        sample.v = cmd.twist.linear.x;
        sample.omega = cmd.twist.angular.z;
        sample.ok = true;
      }
      catch (const std::exception&)
      {
      }
      sample.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
      samples.push_back(sample);
    }
    teb.deactivate();
    teb.cleanup();
    runs.push_back(samples);
  }

  // per cycle the fastest of the runs: the other processes of the machine only add time
  const std::size_t n = scenario.cycles.size();
  std::vector<double> best(n), all;
  std::size_t failed = 0;
  double sum_v = 0, sum_omega = 0;
  for (std::size_t i = 0; i < n; ++i)
  {
    best[i] = runs[0][i].ms;
    for (const auto& run : runs)
    {
      best[i] = std::min(best[i], run[i].ms);
      all.push_back(run[i].ms);
    }
    failed += runs.back()[i].ok ? 0 : 1;
    sum_v += std::fabs(runs.back()[i].v);
    sum_omega += std::fabs(runs.back()[i].omega);
  }
  double total = 0;
  for (double ms : best)
    total += ms;
  std::printf("scenario %s: %zu cycles, plugin %s, %d runs, %zu cycles without a command\n", scenario_file.c_str(), n,
              plugin.c_str(), repeat, failed);
  std::printf("computeVelocityCommands [ms], best of runs: mean %.3f  p50 %.3f  p90 %.3f  p99 %.3f  max %.3f\n",
              total / n, percentile(best, 0.5), percentile(best, 0.9), percentile(best, 0.99), percentile(best, 1.0));
  std::printf("computeVelocityCommands [ms], all runs:     mean %.3f  p50 %.3f  p90 %.3f  p99 %.3f  max %.3f\n",
              [&] { double s = 0; for (double ms : all) s += ms; return s / all.size(); }(), percentile(all, 0.5),
              percentile(all, 0.9), percentile(all, 0.99), percentile(all, 1.0));
  std::printf("commands of the last run: sum|v| %.6f  sum|omega| %.6f\n", sum_v, sum_omega);
  // every run starts with a fresh plugin and gets the same inputs: the same commands are expected
  for (std::size_t r = 1; r < runs.size(); ++r)
  {
    std::size_t differing = 0, first = n;
    for (std::size_t i = 0; i < n; ++i)
      if (runs[r][i].v != runs[0][i].v || runs[r][i].omega != runs[0][i].omega)
      {
        ++differing;
        first = std::min(first, i);
      }
    if (differing > 0)
      std::printf("run %zu differs from run 1 in %zu cycles, first in cycle %zu: v %.17g vs %.17g, omega %.17g vs %.17g\n",
                  r + 1, differing, first, runs[r][first].v, runs[0][first].v, runs[r][first].omega, runs[0][first].omega);
    else
      std::printf("run %zu: commands identical to run 1\n", r + 1);
  }
#ifdef TEB_PROFILING
  std::printf("stages of the last run [ms per cycle] (nested: ros.plan > plan.* > build.* / optimize.*):\n");
  for (const auto& stage : teb_local_planner::profiling::stages())
    std::printf("  %-28s %8.3f  (%lld calls)\n", stage.first.c_str(), stage.second.total_ns * 1e-6 / n,
                static_cast<long long>(stage.second.calls));
#endif
  if (!out_file.empty())
  {
    std::ofstream out(out_file);
    out << "stamp,ms_best,ms_last,ok,v,omega\n";
    out.precision(9);
    for (std::size_t i = 0; i < n; ++i)
      out << std::fixed << scenario.cycles[i].stamp << ',' << best[i] << ',' << runs.back()[i].ms << ','
          << runs.back()[i].ok << ',' << runs.back()[i].v << ',' << runs.back()[i].omega << '\n';
  }
  rclcpp::shutdown();
  return 0;
}
