# Timing the control cycle on recorded drives

`teb_bench` replays the control cycles of a recorded drive through `TebLocalPlannerROS::computeVelocityCommands`
and reports how long they take. Use it to compare two builds, or to measure TEB on a robot's CPU.

- **Input per cycle:** the recorded robot pose (`/tf`), twist (`/odometry/filtered`), `map -> odom`, the newest
  `/global_plan` (TEB's own pruned plan) and `/obstacles`. One cycle per recorded `/cmd_vel`.
- **Open loop:** the replayed robot does not follow the commands, so two builds get the same inputs and their
  commands can be compared cycle by cycle (`--out`). A change that only saves time gives identical commands.
- **Nothing reaches a drive:** `teb_bench` creates the plugin in its own process and calls it directly. It publishes
  TEB's visualization topics and `obstacles`, so run it in a ROS domain no robot stack uses (`ROS_DOMAIN_ID`).
- **Not replayed:** control latency compensation and acceleration feed-forward (they work on the wall clock of the
  drive, `make_params.py` switches them off), the local costmap content (production runs TEB on `/obstacles`).

## Steps

```bash
# 1. scenario from a rosbag (needs the mcap-ros2-support python package, no ROS)
python3 benchmark/extract_scenario.py rosbags_20261219_133853_115.mcap drive.scn

# 2. parameters the controller runs with
ros2 param dump /controller_server > controller_server.yaml      # on the AMR or in a simulation
python3 benchmark/make_params.py controller_server.yaml bench_params.yaml

# 3. build (side workspace; TEB_PROFILING adds the stage timers to the library, never install that build on a robot)
colcon build --base-paths src --build-base $PWD/build --install-base $PWD/install --packages-select teb_local_planner \
  --cmake-args -DBUILD_TESTING=OFF -DTEB_BUILD_BENCHMARK=ON -DTEB_PROFILING=ON

# 4. run
source install/local_setup.bash
ROS_DOMAIN_ID=213 install/teb_local_planner/lib/teb_local_planner/teb_bench drive.scn \
  --plugin GeneralFollowPath --repeat 3 --out cycles.csv --ros-args --params-file bench_params.yaml --log-level fatal
```

Output: mean / p50 / p90 / p99 / max of the cycle time (per cycle the fastest of the runs, and all runs), the stage
timers (`ros.*` plugin, `plan.*` outer loop, `build.*` / `optimize.*` inside it) and with `--out` one line per cycle
(`stamp, ms_best, ms_last, ok, v, omega`).

On a robot: build in a directory of your own with the lowest priority (`nice -n 19`, `MAKEFLAGS=-j2`), and run only
while the robot stands without a goal. The run takes one core.

## Reference: amr4 drive of 2026-12-19, GeneralFollowPath

1611 cycles of a 107 s drive (up to 25 band poses, 2-6 obstacle polygons with 25-84 vertices in total).

| CPU | before | after | commands |
| --- | --- | --- | --- |
| preview host (Ryzen 9 7950X3D) | mean 11.3 ms, p90 18.9 ms, max 23.3 ms | mean 3.2 ms, p90 5.3 ms, max 6.5 ms | identical in all cycles |
| amr4 (Jetson AGX Xavier, 4 cores online, stack running) | mean 73 ms, p50 96 ms, p90 123 ms, max 157 ms | not measured yet | |

"Before" is lv/main at #50, "after" the obstacle distance shortcuts and fixed-size edges (see the main README,
"Compute time of the control cycle"). The controller runs at 20 Hz: 50 ms per cycle.
