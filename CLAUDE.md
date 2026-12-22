# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

ROS 1 Noetic / Gazebo 11 catkin workspace for the IROS 2024 paper "Switching Sampling Space of Model Predictive
Path-Integral Controller to Balance Efficiency and Safety in 4WIDS Vehicle Navigation". A swerve-drive (4WIDS) vehicle
follows a `move_base` global path with an MPPI local controller. MPPI-3D samples (vx, vy, omega), MPPI-4D samples two
wheel steering angles and two wheel speeds, and MPPI-H switches between them online. No tests, no CI.

## Build and run

```bash
make setup_docker / make run_docker    # upstream image (docker/Dockerfile) and shell through rocker
make build                             # catkin build with clang-11, Release, -O2
source devel/setup.bash
roslaunch launch/navigation.launch local_planner:=mppi_h gazebo_world_name:=maze   # GUI; set goals in RViz
#   local_planner: mppi_3d_a | mppi_3d_b | mppi_4d | mppi_h ; world: empty | empty_garden | cylinder_garden | maze
```
Launch files assume the workspace is `~/mppi_swerve_drive_ros` (argument `workspace`).

## Architecture

- `src/control/mppi_{3d,4d,h}`: controllers. `*_core.cpp` holds the solver (K=3000 samples, T=30 steps, OpenMP),
  `include/*/…_setting.hpp` the motion model and the stage/terminal costs, `config/*.yaml` the parameters. `mppi_h` keeps
  its own copies of both solvers (`mode1_mppi_3d`, `mode2_mppi_4d`); `mppi_h_core.cpp:selectMode` picks one from the
  distance and yaw error to the path, and passes the optimal sequence to the other one as a warm start.
- Data flow: `/move_base/NavfnROS/plan` -> `reference_costmap_generator` (distance-error and reference-yaw grid maps) ->
  MPPI (also uses the `move_base` local costmap and `/groundtruth_odom`) -> `/cmd_vel` -> `vel_driver` -> 8 joint
  controllers. The `move_base` local planner's own output is discarded (`/no_use/cmd_vel`).
- `/mppi/eval_info` (`mppi_eval_msgs/MPPIEval`) carries cost, pose, commands, solve time and `goal_reached` at 20 Hz.
- `scripts/generate_scenarios.py` writes random goal sequences. There is no evaluator here; the authors' one is in
  https://github.com/MizuhoAOKI/nullspace_mpc (`src/evaluation/mpc_nav_evaluator`).

## Things to know

- The released `mppi_h.yaml` is not the paper's MPPI-H: mode 1 uses the MPPI-3D(b) variance (paper: 3D(a)), thresholds
  are 0.5 (paper: 0.3), lambda is 200/100 (paper: 250).
- `generateNoiseMatrix` shares one `std::mt19937` between OpenMP threads without a lock (data race; runs are not repeatable).
- `move_base` runs its controller at 2 Hz and its planner at 0.5 Hz. A goal that arrives while it replans the previous
  one can wait 2 s or be reported "Goal reached" without a plan.

## Docker (replication)

`docker/Dockerfile` is upstream's and only holds the dependencies. `docker/Dockerfile.demo` adds the built workspace and a
headless evaluation in `docker/demo/`:
- `run_demo.py`: runs METHODS x FIELDS x EPISODES, computes the Table I metrics, prints `[demo] RESULT: PASS|FAIL`.
- `episode_node.py`: sends the goals of one scenario, records `/mppi/eval_info` and obstacle contacts.
- `headless.launch`, `fwids_contact.xacro`: `navigation.launch` without GUI/joystick; vehicle plus contact sensors.

See the header of `docker/Dockerfile.demo` for the commands and environment variables. CPU only.
