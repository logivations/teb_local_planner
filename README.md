teb_local_planner ROS Package
=============================

The teb_local_planner package implements a plugin to the base_local_planner of the 2D navigation stack. 
The underlying method called Timed Elastic Band locally optimizes the robot's trajectory with respect to trajectory execution time, 
separation from obstacles and compliance with kinodynamic constraints at runtime.

Refer to http://wiki.ros.org/teb_local_planner for more information and tutorials.

Build status of the *melodic-devel* branch:
- ROS Buildfarm (Melodic): [![Melodic Status](http://build.ros.org/buildStatus/icon?job=Mdev__teb_local_planner__ubuntu_bionic_amd64)](http://build.ros.org/job/Mdev__teb_local_planner__ubuntu_bionic_amd64/)

### Port to ROS2
This branch is the teb_local_planner package ported to ROS2(Dashing Diademata). Currently, it is currently compatible with [Navigation2(master branch)](https://github.com/ros-planning/navigation2/tree/master)([226f06c](https://github.com/ros-planning/navigation2/commit/226f06ce282c727ca240ce8be0cb4b093e26343b)). You can test teb_local_planner with Navigation2 and TurtleBot3 simulation by launching the following command.
```
ros2 launch teb_local_planner teb_tb3_simulation_launch.py
```

## Control latency compensation (Logivations)

TEB plans every cycle from the measured pose and velocity. If the drive needs some time until a
command shows up in the measured motion, the robot keeps executing the commands of that time while
TEB already plans the next one. Near a goal it keeps rolling while TEB brakes, the remaining distance
shrinks faster than planned and every cycle asks for a harder deceleration than `acc_lim_x` (a soft
constraint), so the robot reaches the goal fast or overshoots and oscillates around it.

With `control_latency_s > 0` TEB keeps the commands the drive received and plans from the state
predicted for the moment the new command takes effect (`ControlLatencyPredictor`, a Smith predictor
with a dead-time model): the measured pose is integrated over `control_latency_s` with the commands
of the last `control_latency_s`. With `control_lag_s = 0` the newest command is the start velocity
of the plan; with `control_lag_s > 0` the speed follows the commands with that first-order lag after
the dead time, starting from the measured speed, and the plan starts with the speed the model reaches.
The predicted pose is used for everything inside TEB (plan matching, via-points, obstacles, the plan
start); the goal and progress checkers of the controller server keep using the measured pose.

Which commands: set `control_latency_executed_cmd_topic` to the TwistStamped topic the drive gets
(after the smoother / collision monitor and every other filter between TEB and the drive). Without
it TEB predicts with its own commands, which is only right if nothing downstream changes them: when
the downstream zeroes or caps them, the prediction runs away from the robot and TEB's own last
command becomes its next start velocity (amr47 2026-10-10: plan start up to 12 cm off the standing
robot, TEB flipping forward/reverse every cycle, wheel demand -86 <-> +89 deg, 17 s without traction;
while driving 4x larger command steps).

| Parameter | Default | Meaning |
|---|---|---|
| `control_latency_s` | 0.0 | dead time [s] from a command to the drive's reaction (with `control_lag_s` 0: to the measured motion); 0 disables the compensation |
| `control_lag_s` | 0.0 | time constant [s] of the drive's first-order speed response after the dead time; 0 = pure dead time |
| `control_accel_lag_s` | 0.0 | time constant [s] of the first-order speed response while the drive speeds up in the same direction; 0 = `control_lag_s` |
| `control_accel_feedforward_s` | 0.0 | acceleration feed-forward: while the plan accelerates, add the plan's speed increase over this look-ahead [s] (the drive's acceleration time constant) to its start speed; 0 = off (see below) |
| `control_latency_executed_cmd_topic` | "" | TwistStamped topic of the commands the drive executes; empty = TEB's own commands. Read at startup |
| `control_latency_min_speed` | 0.05 | no prediction while the measured speed and the newest command are below this [m/s] |
| `steering_latency_s` | 0.0 | car-like steering model: dead time [s] from a command to the wheel angle |
| `steering_rate_limit` | 0.0 | car-like steering model: max. wheel angle rate [rad/s], 0 = unlimited |
| `control_latency_max_velocity_error` | 0.3 | if the measured speed differs from the command sent `control_latency_s` ago by more than this [m/s], the prediction is skipped for that cycle |

The steering model (tricycle, `omega = v * tan(delta) / wheelbase`) is active when `wheelbase > 0`
and `steering_latency_s` or `steering_rate_limit` is set: the wheel angle follows the commanded one
with the dead time and the rate limit, and the predicted turn rate follows the wheel. Without it the
predicted turn rate keeps the commanded curvature.

The prediction is skipped (measured state, as without compensation) when no command was sent within
the last 0.5 s (controller idle, another controller drove), after `reset()`, when the robot does
not follow the commands (collision monitor stop, speed limits downstream of TEB, traction stuck), see
`control_latency_max_velocity_error`, at standstill (`control_latency_min_speed`), and, with a
wheelbase, when the commands or the measured motion of the window change between forward and reverse
at a wheel angle beyond 45 deg (the wheel turns to the other side before the drive moves).

Drives that accelerate much slower than they brake (the tricycle's F2-A speed loop: ~1.2 s time
constant while speeding up, kauf-amr3 2026-12-10) get `control_accel_lag_s`: the model speed follows
the commands with it whenever the command is further from zero than the model speed in the same
direction, and with `control_lag_s` otherwise. A measured speed that is still at the command of
`control_latency_s + control_accel_lag_s` ago then also counts as following.

### Acceleration feed-forward

TEB commands the speed of the first plan segment, the speed the robot should have now. A drive that
follows speed steps with a slow first-order lag while it accelerates reaches only a fraction of the
planned acceleration (kauf-amr3: 0.18-0.19 m/s^2 against `acc_lim_x` 0.4). Raising `acc_lim_x` would
make TEB plan accelerations and braking the robot cannot do. With `control_accel_feedforward_s > 0`
the forward command leads instead: when the plan keeps accelerating (its speed does not drop within
the next `control_accel_feedforward_s`), the command is raised to the plan's start speed plus the
speed increase the plan has from its first segment to `control_accel_feedforward_s` (a first-order
drive with time constant tau follows a ramp of acceleration a with the command v + tau * a, so set it
to the drive's acceleration time constant). The increase is counted from the first segment, not from
the start speed, because TEB's first segment already leads the start speed (~0.25 m/s in simulation;
counting it again made the drive accelerate twice as hard as planned). Where the plan levels off
within the look-ahead the increase ends at the plateau, which a first-order drive approaches without
overshoot; where the plan slows down the command stays as planned. The raised speed is capped by `max_vel_x`
(as reduced this cycle), `max_vel_theta` and, with `field_speed_limit.enabled`, the drive-wheel speed
cap at the command's steering angle, and is never below the original command. The turn rate is scaled
with the speed, so the steering angle stays the same. Only forward commands of at least 0.05 m/s are
raised.

Set `control_accel_lag_s` together with it (with `control_latency_s > 0`): otherwise the predictor
expects the drive to reach the leading commands within `control_lag_s`, TEB plans from an inflated
start speed and leads even further.

## Separate braking limit (Logivations)

Upstream TEB bounds speeding up and braking with the same `acc_lim_x`. A drive that may accelerate
hard from standstill then also plans equally hard braking into every goal. `dec_lim_x` bounds the
translational acceleration while the speed magnitude decreases (braking forward or backward,
including the last segment into the goal; `penaltyBoundAccelerationX` in `penalties.h`, used by all
acceleration edges, via `TebConfig::decLimX()`). `0` (default) brakes with `acc_lim_x`, as upstream. While loaded
(`loaded_topic`), braking is capped by `loaded_acc_lim_x` as well: the bound in force is
`min(dec_lim_x, loaded_acc_lim_x)`. It only shapes the planned profile: a velocity smoother or
collision monitor after TEB still brakes as hard as it is allowed to.

## Obstacle beside the goal (Logivations)

With an obstacle closer to the goal than `min_obstacle_dist`, every trajectory into the goal violates that distance. A
robot that arrives at speed usually gets there anyway. A robot that stands (it overshot the goal, or missed its heading)
may not start again: the obstacle cost pushes the poses in between back to where the distance is kept, only the goal is
fixed. The first poses gather at the robot, millimetres apart, and the last one covers the whole way:

```
time to the next pose   0.05 s   0.08 s   0.18 s   0.60 s
distance from the robot -0.005   -0.005   +0.018   +0.223 m (goal)
```

The command is read from the first `control_look_ahead_poses` poses, so it is a creep whose direction and steering angle
change from cycle to cycle (`teb_autosize` adds and removes such poses). A drive that waits for a steady steering angle
does not move, the planner sees the same state again, and the same few commands repeat for good.

| parameter | default | |
| --- | --- | --- |
| `obstacle_goal_clearance_stand_time` | 0 | s, 0 = off. After standing for this long within 0.5 m of the end of the plan, an obstacle closer to the goal than `min_obstacle_dist` only has to be as far away as it is from the goal, until the goal ends or the robot is 0.6 m away |
| `obstacle_goal_clearance_min` | 0.15 | m. An obstacle closer to the goal than this stays at `min_obstacle_dist`, as without the feature |

Driving is unchanged, only a stand in front of the goal is affected. The distances are those of the `footprint_model`.

## Field speed limit (Logivations)

The tricycle AMRs (one steered drive wheel at `wheelbase` from base_link) have a collision monitor
that caps the drive-wheel speed by steering angle, because the safety lidar fields only exist up to a
certain wheel speed per steering angle bucket (e.g. 1.5 m/s straight, 0.49 m/s beyond 34 deg). Without
knowing this, TEB plans sharp curves at speeds that the collision monitor then cuts hard. With
`field_speed_limit.enabled` TEB adds a soft constraint (`EdgeFieldSpeedLimit`) on the wheel speed
`sqrt(v^2 + (wheelbase*omega)^2)` against the cap at the steering angle `atan2(wheelbase*omega, |v|)`,
so it slows down just enough before a curve and prefers a wider curve that stays in a faster bucket.

The cap the optimizer sees is continuous: flat inside each bucket, then a linear ramp of width
`field_speed_limit.ramp` that reaches the next (slower) cap at `edge - angle_margin`, where the
collision monitor holds the steering when the speed is too high for the next bucket. It is never above
the real step cap. Backward motion has a single cap for all angles. The constraint is only added for
non-holonomic robots with `wheelbase != 0` and a valid ladder; an invalid ladder is reported as an error
and the limit stays off.

Anticipation (`field_speed_limit.anticipation_s > 0`): the drive follows the speed command late (dead
time + lag) and the wheel turns at a limited rate, while the collision monitor checks the commanded
steering against the *measured* drive-wheel speed. Capping each segment only by its own steering lets TEB
brake and turn in at the same moment; the measured speed is then still above the cap of the new steering
and the monitor holds the wheel at the bucket edge and cuts the speed (kauf-amr3 2026-12-11 06:17:47:
wheel held at -8.9 deg at a measured 1.39 m/s against the 1.18 m/s cap of the 17 deg bucket, later cut
to 0.66 m/s). With anticipation the speed `v_i` of each segment also has to fit the steering `delta_j`
of every later segment that starts within `anticipation_s` after it (`EdgeFieldSpeedLimitAnticipation`,
drive-wheel speed `|v_i| / cos(delta_j)` against the cap at `delta_j`, same weight), so TEB brakes
before it turns in. The window is taken from the time differences when the graph is built (pairs fixed
within one optimizer run), so it is time based, not a fixed number of segments. It has to cover the
drive's speed delay (dead time + braking lag, ~0.5-0.8 s on the tricycle), which at `dt_ref` 0.4 means
two to three segments: in the closed-loop corner test (`control_latency_test`, 62 deg corner entered at
1.44 m/s with the drive, steering and collision monitor models) 0.6 s barely changes anything, 1.2 s
cuts the time the monitor holds the steering from ~1.1 s to ~0.5 s at the same corner time.

| Parameter | Default | Meaning |
|---|---|---|
| `field_speed_limit.enabled` | false | add the wheel speed constraint (off: planner unchanged) |
| `field_speed_limit.steering_edges` | [0.1745, 0.2967, 0.5934, 1.5708] | upper \|steering angle\| edge [rad] of each bucket, strictly increasing |
| `field_speed_limit.wheel_speeds` | [1.479, 1.182, 0.984, 0.489] | forward wheel speed cap [m/s] of each bucket, same length, non-increasing |
| `field_speed_limit.backward_wheel_speed` | 0.489 | wheel speed cap [m/s] when driving backward, all angles |
| `field_speed_limit.angle_margin` | 0.02 | [rad] the slower cap applies from `edge - angle_margin` |
| `field_speed_limit.ramp` | 0.03 | [rad] width of the ramp to the slower cap (each bucket must be at least this wide) |
| `field_speed_limit.anticipation_s` | 0.0 | [s] the speed of a segment must also fit the steering of the segments that start within this time after it; 0 = off |
| `weight_field_speed_limit` | 10.0 | optimization weight of the constraint |

## Compute time of the control cycle (Logivations)

Nearly all of a control cycle is the g2o optimization (`no_outer_iterations` x `no_inner_iterations`
Levenberg-Marquardt steps), and most of that was the distance between the footprint polygon and the
obstacle polygons: g2o differentiates the obstacle penalties numerically, so every obstacle edge
asks for seven distances per step. On an AMR's Jetson a cycle of a normal drive took longer than the
50 ms of the 20 Hz control loop (amr4, 2026-12-19: mean 75 ms, median 99 ms; 15 ms and 20 ms with
the measures below; lane following on W2MO paths 15 ms -> 4.5 ms).

What keeps it short without changing what is computed (same commands to the last bit, see
`teb_local_planner/benchmark/README.md`):

- **Bounded distance.** The obstacle penalties are zero from `inflation_dist` (and
  `min_obstacle_dist + penalty_epsilon`) on, so they ask for the distance "exact below that bound"
  (`BaseRobotFootprintModel::calculateDistanceUpTo`, `Obstacle::getMinimumDistanceUpTo`). An obstacle
  whose bounding box is beyond the bound is answered without looking at its vertices, and inside
  `distance_polygon_to_polygon_2d` an obstacle edge that is farther from the footprint's bounding box
  than the smallest distance found so far is skipped (runs of eight consecutive edges at once by
  their common box), starting with the edge that was closest in the previous query.
- **No Jacobian out of reach.** An obstacle edge whose obstacle is farther away than the bound plus
  what the 1e-9 steps of the numeric differentiation can change has a zero Jacobian: one distance
  instead of six.
- **No allocation per distance**, and fixed-size g2o edges (`BaseTebFixedSizedEdge`) for the
  penalties over two or three poses and their time differences.
- **cos / sin of a pose kept** between the evaluations of its edges (`VertexPose::cosTheta()`,
  `sinTheta()`): the numeric Jacobians evaluate an edge up to 22 times per step, and a pose's
  orientation changes in two of them. This is what counts where few obstacles are around (lane
  following).
- **g2o's machinery without repeated work.** g2o is made for large graphs that are built once; TEB
  builds a graph of about 100 unknowns four times per cycle and takes 20 steps on it. `TebLevenberg`
  evaluates the edge errors of a trial step once (g2o: two to three times, one of them for its batch
  statistics, which are off now: the divergence check reads the chi2 from `TebLevenberg`).
  `LinearSolverTeb` does the ordering and the symbolic analysis of the sparse Cholesky once per
  Hessian pattern instead of in every solve, `TebBlockSolver` keeps the Hessian blocks while the
  graph structure stays the same, `TebSparseOptimizer` collects the active edges without temporary
  sets, and the numeric differentiation (`TebNumericDiffEdge`) steps without g2o's stack of
  estimates. Same arithmetic in the same order as libg2o, checked against both g2o snapshots our
  images carry (2020.5.29 on the AMR images, 2024-04 on x86). `TebLevenberg` and `LinearSolverTeb`
  restate libg2o code (`OptimizationAlgorithmLevenberg::solve`, `cs_chol` and the triangular
  solves): a change of those in a newer g2o does not reach TEB by itself.

A new obstacle type or footprint model works without these (the defaults fall back to the plain
distance); it is fast once it implements `getMinimumDistanceUpTo` / `calculateDistanceUpTo`.
To check a change of the cost functions or of the distance code for its compute time, replay a
recorded drive with `teb_bench` before and after.

## Citing the Software

*Since a lot of time and effort has gone into the development, please cite at least one of the following publications if you are using the planner for your own research:*

- C. Rösmann, F. Hoffmann and T. Bertram: Integrated online trajectory planning and optimization in distinctive topologies, Robotics and Autonomous Systems, Vol. 88, 2017, pp. 142–153.
- C. Rösmann, W. Feiten, T. Wösch, F. Hoffmann and T. Bertram: Trajectory modification considering dynamic constraints of autonomous robots. Proc. 7th German Conference on Robotics, Germany, Munich, May 2012, pp 74–79.
- C. Rösmann, W. Feiten, T. Wösch, F. Hoffmann and T. Bertram: Efficient trajectory optimization using a sparse model. Proc. IEEE European Conference on Mobile Robots, Spain, Barcelona, Sept. 2013, pp. 138–143.
- C. Rösmann, F. Hoffmann and T. Bertram: Planning of Multiple Robot Trajectories in Distinctive Topologies, Proc. IEEE European Conference on Mobile Robots, UK, Lincoln, Sept. 2015.
- C. Rösmann, F. Hoffmann and T. Bertram: Kinodynamic Trajectory Optimization and Control for Car-Like Robots, IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), Vancouver, BC, Canada, Sept. 2017.

<a href="https://www.buymeacoffee.com/croesmann" target="_blank"><img src="https://cdn.buymeacoffee.com/buttons/lato-black.png" alt="Buy Me A Coffee" height="31px" width="132px" ></a>

## Videos

The left of the following videos presents features of the package and shows examples from simulation and real robot situations.
Some spoken explanations are included in the audio track of the video. 
The right one demonstrates features introduced in version 0.2 (supporting car-like robots and costmap conversion). Please watch the left one first.

<a href="http://www.youtube.com/watch?feature=player_embedded&v=e1Bw6JOgHME" target="_blank"><img src="http://img.youtube.com/vi/e1Bw6JOgHME/0.jpg" 
alt="teb_local_planner - An Optimal Trajectory Planner for Mobile Robots" width="240" height="180" border="10" /></a>
<a href="http://www.youtube.com/watch?feature=player_embedded&v=o5wnRCzdUMo" target="_blank"><img src="http://img.youtube.com/vi/o5wnRCzdUMo/0.jpg" 
alt="teb_local_planner - Car-like Robots and Costmap Conversion" width="240" height="180" border="10" /></a>

## License

The *teb_local_planner* package is licensed under the BSD license.
It depends on other ROS packages, which are listed in the package.xml. They are also BSD licensed.

Some third-party dependencies are included that are licensed under different terms:
 - *Eigen*, MPL2 license, http://eigen.tuxfamily.org
 - *libg2o* / *g2o* itself is licensed under BSD, but the enabled *csparse_extension* is licensed under LGPL3+, 
   https://github.com/RainerKuemmerle/g2o. [*CSparse*](http://www.cise.ufl.edu/research/sparse/CSparse/) is included as part of the *SuiteSparse* collection, http://www.suitesparse.com. 
 - *Boost*, Boost Software License, http://www.boost.org

All packages included are distributed in the hope that they will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the licenses for more details.

## Requirements

Install dependencies (listed in the *package.xml* and *CMakeLists.txt* file) using *rosdep*:

    rosdep install teb_local_planner


