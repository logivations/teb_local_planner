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

## Reference: recorded drives, before and after the compute time measures

`computeVelocityCommands` per cycle, mean / p90 / max in ms. Before = lv/main at #52, after = with the measures of
the main README ("Compute time of the control cycle"). The controller runs at 20 Hz: 50 ms per cycle. Commands
identical in every cycle of every row (on amr4 with both builds at `-ffp-contract=off`, see below).

Each controller gets the stretches it drove: `extract_scenario.py --window` with the times the BT chose it
(`behavior_tree_log` of `navigate_with_replanning_v2.xml`: node "use fast TEB" = LaneFollowPath, "use TEB" =
GeneralFollowPath; every TEB controller publishes the same topics).

On amr4 (Jetson AGX Xavier, stack running, robot standing). "Cost functions" = bounded distance, Jacobian out
of reach, fixed-size edges, kept cos / sin; "+ g2o" = on top of that the g2o machinery without repeated work:

| drive | controller | cycles | before | cost functions | + g2o | |
| --- | --- | --- | --- | --- | --- | --- |
| Kaufland kauf-amr3 2026-12-18 07:03 UTC, W2MO paths up to 1.5 m/s | LaneFollowPath | 2823 | 15.0 / 26.0 / 42.7 | 5.9 / 8.1 / 13.6 | 4.5 / 6.4 / 10.9 | 3.4x |
| Kaufland kauf-amr3 2026-12-18 07:27 UTC | GeneralFollowPath | 1401 | 35.1 / 58.8 / 108.1 | 10.2 / 16.7 / 31.6 | not measured | 3.4x |
| Brummer amr24 2026-12-18 06:52 UTC, up to 10 obstacle outlines | GeneralFollowPath | 3304 | 32.8 / 74.8 / 136.6 | 10.4 / 21.3 / 48.1 | 8.1 / 16.5 / 41.0 | 4.1x |
| test hall amr4 2026-12-19 13:39, manoeuvres between pallets | GeneralFollowPath | 1611 | 74.6 / 123.7 / 154.4 | 18.1 / 30.3 / 39.2 | 14.8 / 25.1 / 33.6 | 5.0x |

On the preview host (Ryzen 9 7950X3D):

| drive | controller (parameters) | cycles | before | after | |
| --- | --- | --- | --- | --- | --- |
| Kaufland kauf-amr3 07:03 | LaneFollowPath | 2823 | 2.68 / 4.49 / 7.33 | 1.14 / 1.47 / 2.45 | 2.4x |
| Kaufland kauf-amr3 07:27 | LaneFollowPath | 2143 | 3.02 / 5.99 / 9.48 | 1.28 / 1.90 / 4.17 | 2.4x |
| Brummer amr24 06:52 | LaneFollowPath | 1871 | 3.50 / 5.15 / 7.92 | 1.41 / 1.79 / 2.26 | 2.5x |
| Brummer amr14 2026-12-18 11:36 UTC | LaneFollowPath | 4806 | 3.01 / 5.03 / 10.44 | 1.28 / 1.84 / 2.72 | 2.4x |
| Kaufland kauf-amr3 07:03 | GeneralFollowPath | 1542 | 3.42 / 6.50 / 9.40 | 1.42 / 2.32 / 4.76 | 2.4x |
| Kaufland kauf-amr3 07:27 | GeneralFollowPath | 1401 | 5.70 / 9.01 / 16.28 | 1.80 / 3.04 / 4.37 | 3.2x |
| Brummer amr24 06:52 | GeneralFollowPath | 3304 | 5.28 / 12.01 / 21.05 | 1.84 / 3.61 / 6.65 | 2.9x |
| Brummer amr14 11:36 | GeneralFollowPath | 3805 | 6.29 / 11.79 / 19.64 | 2.09 / 3.63 / 5.55 | 3.0x |
| test hall amr4 | GeneralFollowPath | 1611 | 11.36 / 19.00 / 23.52 | 2.96 / 4.90 / 6.20 | 3.8x |
| test hall amr47 2026-12-19 13:42 | GeneralFollowPath | 1849 | 2.50 / 5.82 / 23.24 | 0.66 / 1.60 / 5.04 | 3.8x |
| Brummer amr14, general stretches | SingleLaneFollowPath | 3805 | 2.63 / 4.89 / 7.13 | 1.73 / 2.98 / 3.95 | 1.5x |
| Brummer amr24, general stretches | ForkDownDriving | 3304 | 5.51 / 16.10 / 34.62 | 1.70 / 4.41 / 8.96 | 3.2x |
| test hall amr4 | NarrowFollowPath | 1611 | 7.75 / 12.85 / 14.75 | 1.63 / 2.87 / 3.28 | 4.7x |
| test hall amr4 | NarrowLaneFollowPath | 1611 | 6.14 / 10.23 / 12.30 | 1.59 / 2.58 / 3.20 | 3.9x |
| test hall amr4 | LiftRepositionFollowPath | 1611 | 1.70 / 3.03 / 3.91 | 0.70 / 1.43 / 1.73 | 2.4x |
| test hall amr4 | FoilDriving | 1611 | 8.89 / 17.26 / 21.90 | 2.42 / 4.50 / 6.46 | 3.7x |

The last six rows replay a drive with the parameters of a controller that did not drive it: same inputs, other
weights, footprint and limits. The table is the state with the cost function measures; the g2o measures take
another 1.25-1.37x off the rows measured with them (12 of the 16, same commands).

## Comparing the commands of two builds

On x86-64 two builds that compute the same thing give the same commands to the last bit (the table above: all
38708 cycles). `teb_bench` also compares the runs of one call with each other.

On aarch64 the compiler fuses `a*b+c` into one instruction and rounds once instead of twice, and it does so
differently when the same formula is inlined into other code. The optimization amplifies such last-bit
differences: the baseline built for x86-64 and for aarch64 already differs in all but 14 of the 1611 cycles
(|dv| median 0.007, p90 0.07, max 0.45 m/s in this open-loop replay), and two aarch64 builds of different
revisions differ by as much. To compare commands on a robot, build both with
`--cmake-args -DCMAKE_CXX_FLAGS=-ffp-contract=off` (amr4: identical in all cycles of the four drives above; the
times with and without the flag differ by about 2 %).

That flag reaches TEB only. Code that restates library arithmetic (`linear_solver_teb.cpp`: the Cholesky of
libg2o / CSparse, `teb_levenberg.cpp`) has to be compiled as the libraries on the robot are, with contraction,
to be compared with a build that still calls them: add
`set_source_files_properties(src/linear_solver_teb.cpp src/teb_levenberg.cpp PROPERTIES COMPILE_OPTIONS -ffp-contract=fast)`
for the comparison. amr4: identical in all 7738 cycles of three drives that way, 40 of 2823 in lane following
without it.
