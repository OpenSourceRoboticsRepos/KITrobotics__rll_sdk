# CLAUDE.md

## What this is

Robot Learning Lab (RLL) SDK from KIT: ROS 1 (catkin) packages for the RLL KUKA iiwa 7 work cell (description,
Gazebo, ros_control, MoveIt config, the `move_iface` service interface and Python/C++ move clients) plus
`rll_kinematics`, the closed-form FK/IK library of Wiedmeyer et al., "A real-time-capable closed-form
multi-objective redundancy resolution scheme for seven-DoF serial manipulators", IEEE RA-L 6(2), 2021.
`rll_kinematics` solves 7-DoF S-R-S arms (iiwa, LWR IV) with an arm-angle parameterisation and resolves the
redundancy by a closed-form multi-objective optimisation (minimise joint velocities/accelerations, maximise
distance to joint limits). Targets ROS Kinetic/Melodic (CI: industrial_ci, Melodic default).

## Layout

- `kinematics/rll_kinematics/` - the paper's library (Eigen + Boost only, no ROS): `forward_kinematics`,
  `inverse_kinematics(_coefficients)`, `arm_angle_intervals` (feasible/blocked arm-angle intervals from joint
  limits and singularities), `redundancy_resolution` (`RLLRedundancyResolution::ik`, options in
  `RLLInvKinOptions`: `RESOLUTION_MULTI_OBJECTIVE` (default), `POSITION_RESOLUTION_EXP` (Faria et al.
  baseline), `ARM_ANGLE_FIXED`; global-config modes), `src/example_usage.cpp` -> `rll_kinematics_example`.
- `kinematics/rll_moveit_kinematics_plugin/` - MoveIt plugin `rll_moveit_kinematics/RLLMoveItKinematicsPlugin`
  (used in `rll_moveit_config/config/kinematics.yaml`).
- `rll_move/` - `move_iface` (services `/iiwa/move_ptp`, `move_lin`, `move_joints`, `pick_place`, ...),
  state machine/permissions; tests in `rll_move/tests/` (gtest `unit_tests_cpp`, Python `movement_tests`,
  `demo_tests`).
- `rll_move_client/`, `rll_tools/` (project runner), `rll_msgs/`, `rll_description/`, `rll_moveit_config/`,
  `rll_gazebo/`, `rll_control/`, `gazebo_pgks/` (vendored gazebo_grasp_plugin), `rll_sdk/` (metapackage), `docs/`.

## Build / run (upstream)

```bash
catkin build                                              # in a workspace with this repo in src/
roslaunch rll_moveit_config moveit_planning_execution.launch   # Gazebo + MoveIt + RViz
roslaunch rll_move move_iface.launch
rosrun rll_kinematics rll_kinematics_example
rostest rll_move movement_tests.test use_sim:=false --text
```

## Docker (replication)

- `Dockerfile` (`osrf/ros:melodic-desktop-full`, apt via snapshots.ros.org): installs MoveIt, moveit_visual_tools,
  ros_controllers, gazebo_ros_control, libfcl-dev, `readchar<3`; builds the workspace as non-root user `rll` in
  `/home/rll/ws` with `catkin build -j3 -p1` (Release) plus the `rll_move` test targets; compiles
  `docker/kin_benchmark.cpp` against `librll_kinematics`.
- `docker/run_demo.bash` (default CMD): upstream example, kinematics benchmark, then `rostest rll_move
  unit_tests_cpp.test` and `movement_tests.test use_sim:=false` (MoveIt with fake execution, no Gazebo); prints
  `[demo] RESULT: PASS|FAIL`. Env: `BENCH_N`, `BENCH_PATHS`, `SKIP_ROSTEST=1`, `OUT_DIR`.
- `docker/kin_benchmark.cpp`: FK->IK round trip on random iiwa7 configurations, IK time per resolution method,
  and 1 mm Cartesian straight-line following (completion rate, joint jumps, distance to limits).

```bash
docker build --progress=plain -t osrr/kitrobotics__rll_sdk:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=26 -e NVIDIA_VISIBLE_DEVICES=void osrr/kitrobotics__rll_sdk:demo
```
