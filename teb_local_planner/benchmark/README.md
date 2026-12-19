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

1611 cycles of a 107 s drive (up to 25 band poses, 2-6 obstacle polygons with 25-84 vertices in total). The
controller runs at 20 Hz: 50 ms per cycle.

| CPU | lv/main at #52 | with the obstacle distance shortcuts and fixed-size edges | |
| --- | --- | --- | --- |
| preview host (Ryzen 9 7950X3D) | mean 11.3 ms, p90 18.8 ms, max 23.3 ms | mean 3.2 ms, p90 5.2 ms, max 6.4 ms | 3.6x |
| amr4 (Jetson AGX Xavier, stack running, robot standing) | mean 75 ms, p50 99 ms, p90 127 ms, max 162 ms | mean 22 ms, p50 29 ms, p90 37 ms, max 46 ms | 3.4x |

What they are and why: main README, "Compute time of the control cycle".

## Comparing the commands of two builds

On x86-64 two builds that compute the same thing give the same commands to the last bit (the series above: all
1611 cycles, four parameter sets, two drives).

On aarch64 the compiler fuses `a*b+c` into one instruction and rounds once instead of twice, and it does so
differently when the same formula is inlined into other code. The optimization amplifies such last-bit
differences: the baseline built for x86-64 and for aarch64 already differs in all but 14 of the 1611 cycles
(|dv| median 0.007, p90 0.07, max 0.45 m/s in this open-loop replay), and two aarch64 builds of different
revisions differ by as much. To compare commands on a robot, build both with
`--cmake-args -DCMAKE_CXX_FLAGS=-ffp-contract=off` (amr4: identical in all 1611 cycles, the times above).
