cmake_minimum_required(VERSION 3.5)
project(teb_local_planner)

# Set to Release in order to speed up the program significantly
set(CMAKE_BUILD_TYPE Release) #None, Debug, Release, RelWithDebInfo, MinSizeRel

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

#if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#  add_compile_options(-Wall -Wextra -Wpedantic)
#endif()

## Find catkin macros and libraries
find_package(ament_cmake REQUIRED)
find_package(costmap_converter REQUIRED)
find_package(dwb_critics REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_ros_common REQUIRED)
#find_package(interactive_markers REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(teb_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

message(STATUS "System: ${CMAKE_SYSTEM}")
## System dependencies are found with CMake's conventions
SET(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${PROJECT_SOURCE_DIR}/cmake_modules)
message(STATUS "${CMAKE_MODULE_PATH}")
find_package(SUITESPARSE REQUIRED)
find_package(G2O REQUIRED)
find_package(Boost REQUIRED)

# Eigen3 FindScript Backward compatibility (ubuntu saucy)
# Since FindEigen.cmake is deprecated starting from jade.
if (EXISTS "FindEigen3.cmake")
  find_package(Eigen3 REQUIRED)
  set(Eigen_INCLUDE_DIRS ${Eigen3_INCLUDE_DIRS})
elseif (EXISTS "FindEigen.cmake")
  find_package(Eigen REQUIRED)
elseif (EXISTS "FindEigen.cmake")
  message(WARNING "No findEigen cmake script found. You must provde one of them,
  e.g. by adding it to ${PROJECT_SOURCE_DIR}/cmake_modules.")
endif (EXISTS "FindEigen3.cmake")

set(EXTERNAL_INCLUDE_DIRS ${Eigen_INCLUDE_DIRS} ${SUITESPARSE_INCLUDE_DIRS} ${G2O_INCLUDE_DIR})
set(EXTERNAL_LIBS ${Boost_LIBRARIES} ${SUITESPARSE_LIBRARIES} ${G2O_LIBRARIES})

###########
## Build ##
###########

include_directories(
  include
  ${Boost_INCLUDE_DIRS}
  ${EXTERNAL_INCLUDE_DIRS}
)

## Build the teb_local_planner library

add_library(teb_local_planner SHARED
   src/timed_elastic_band.cpp
   src/optimal_planner.cpp
   src/teb_levenberg.cpp
   src/linear_solver_teb.cpp
   src/teb_block_solver.cpp
   src/teb_sparse_optimizer.cpp
   src/obstacles.cpp
   src/visualization.cpp
   src/recovery_behaviors.cpp
   src/teb_config.cpp
   src/homotopy_class_planner.cpp
   src/teb_local_planner_ros.cpp
   src/graph_search.cpp
   src/control_latency_predictor.cpp
)

set(ament_dependencies
    costmap_converter
    dwb_critics
    nav2_core
    nav2_costmap_2d
    nav2_util
    nav2_ros_common
    geometry_msgs
    nav_msgs
    rclcpp
    rclcpp_action
    rclcpp_lifecycle
    std_msgs
    pluginlib
    teb_msgs
    tf2
    tf2_eigen
    tf2_geometry_msgs
    tf2_ros
    visualization_msgs
    builtin_interfaces
)
ament_target_dependencies(teb_local_planner
   ${ament_dependencies}
)
target_link_libraries(teb_local_planner
   ${EXTERNAL_LIBS}
)

target_compile_definitions(teb_local_planner PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")

# Offline benchmark of the control loop on recorded drive cycles (benchmark/README.md).
# TEB_PROFILING adds stage timers to the library: for benchmark builds only.
option(TEB_BUILD_BENCHMARK "Build the teb_bench executable" OFF)
option(TEB_PROFILING "Compile stage timers into the library (benchmark builds)" OFF)
if(TEB_PROFILING)
  target_compile_definitions(teb_local_planner PUBLIC "TEB_PROFILING")
endif()
if(TEB_BUILD_BENCHMARK)
  find_package(fmt REQUIRED)  # used by the nav2_ros_common headers
  add_executable(teb_bench benchmark/teb_bench.cpp)
  target_link_libraries(teb_bench teb_local_planner ${EXTERNAL_LIBS} fmt::fmt)
  ament_target_dependencies(teb_bench ${ament_dependencies})
  install(TARGETS teb_bench DESTINATION lib/${PROJECT_NAME})
endif()


#############
## Install ##
#############

## Mark executables and/or libraries for installation
install(TARGETS teb_local_planner
   DESTINATION lib
)

## Mark cpp header files for installation
install(DIRECTORY include/
   DESTINATION include/
)

## Mark other files for installation (e.g. launch and bag files, etc.)
install(FILES
  teb_local_planner_plugin.xml
  DESTINATION share
  )

install(PROGRAMS scripts/cmd_vel_to_ackermann_drive.py DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY params DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(teb_local_planner)
ament_export_dependencies(${ament_dependencies})
pluginlib_export_plugin_description_file(nav2_core teb_local_planner_plugin.xml)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(control_latency_test test/control_latency_test.cpp TIMEOUT 120)
  find_package(fmt REQUIRED)  # used by the nav2_ros_common headers
  target_link_libraries(control_latency_test teb_local_planner ${EXTERNAL_LIBS} fmt::fmt)
  ament_target_dependencies(control_latency_test ${ament_dependencies})
  # what makes the cost evaluations cheap: pruned polygon distance, Jacobian skipped out of reach, kept cos / sin
  ament_add_gtest(optimization_shortcuts_test test/optimization_shortcuts_test.cpp TIMEOUT 120)
  target_link_libraries(optimization_shortcuts_test teb_local_planner ${EXTERNAL_LIBS} fmt::fmt)
  ament_target_dependencies(optimization_shortcuts_test ${ament_dependencies})
  # header-only ladder math of the field speed limit (field_speed_limit.h), no ROS / g2o needed
  ament_add_gtest(field_speed_limit_test test/field_speed_limit_test.cpp)
  # header-only acceleration feed-forward decision (accel_feedforward.h), no ROS / g2o needed
  ament_add_gtest(accel_feedforward_test test/accel_feedforward_test.cpp)
  # acc_lim_x while loaded (TebConfig::updateAccLimX)
  ament_add_gtest(loaded_acc_limit_test test/loaded_acc_limit_test.cpp)
  target_link_libraries(loaded_acc_limit_test teb_local_planner ${EXTERNAL_LIBS} fmt::fmt)
  ament_target_dependencies(loaded_acc_limit_test ${ament_dependencies})
  # separate braking limit (dec_lim_x): config, penalty and the goal acceleration edge
  ament_add_gtest(dec_lim_test test/dec_lim_test.cpp)
  target_link_libraries(dec_lim_test teb_local_planner ${EXTERNAL_LIBS} fmt::fmt)
  ament_target_dependencies(dec_lim_test ${ament_dependencies})
  # obstacle closer to the goal than min_obstacle_dist (setObstacleGoalClearance, GoalStandstill)
  ament_add_gtest(goal_clearance_test test/goal_clearance_test.cpp)
  target_link_libraries(goal_clearance_test teb_local_planner ${EXTERNAL_LIBS} fmt::fmt)
  ament_target_dependencies(goal_clearance_test ${ament_dependencies})
  #ament_add_gtest(homotopy_class_planner_test
  #    test/homotopy_class_planner_test.cpp
  #)
  #target_link_libraries(homotopy_class_planner_test
  #    teb_local_planner
  #)
endif()

ament_package()
