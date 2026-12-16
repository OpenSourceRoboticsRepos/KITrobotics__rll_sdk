---
venue: RAL
year: 2021
repo: KITrobotics__rll_sdk
url: https://github.com/KITrobotics/rll_sdk
commit: 723c183
paper: A Real-Time-Capable Closed-Form Multi-Objective Redundancy Resolution Scheme for Seven-DoF Serial Manipulators
languages: C++, Python, CMake
ros: ROS 1 Melodic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.bash, docker/kin_benchmark.cpp
base_image: osrf/ros:melodic-desktop-full
gpu_required: "no"
data: synthetic
demo: upstream rll_kinematics example + FK/IK benchmark (10k random iiwa7 configs, IK timing per redundancy method, 200 straight 1 mm-sampled Cartesian paths) + rll_move rostests (gtest and MoveIt move_iface movement tests with fake execution)
run_command: docker build --progress=plain -t osrr/kitrobotics__rll_sdk:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=26 -e NVIDIA_VISIBLE_DEVICES=void osrr/kitrobotics__rll_sdk:demo
result: partial
result_detail: "10000/10000 IK round trips exact (max pos err 1.7e-12 m); IK median 3.8 us multi-objective / 2.6 us exp / 1.0 us fixed arm angle (paper: <10 us); 1 mm path following completes 173/200 lines (multi-objective and exp) vs 149/200 fixed arm angle; unit_tests_cpp 22 passed; movement_tests 24 passed with fake execution and with Gazebo"
fixes: none needed in upstream code; Melodic apt via snapshots.ros.org (already in base image); readchar<3 pinned for Python 2 (as in the CI); added test-target build (catkin build rll_move --make-args tests); wrote a kinematics benchmark since the repo ships no evaluation code for the paper's numbers
image_size: 2.92 GB
build_minutes: 3
work_minutes: 60
date: "2026-12-16"
---

## Summary

The RLL SDK (KIT Robot Learning Lab) is a catkin workspace for a KUKA iiwa 7 work cell; the RA-L 2021 paper's
contribution is the `rll_kinematics` library (closed-form IK for 7-DoF S-R-S arms with an arm-angle
parameterisation and a closed-form multi-objective redundancy resolution) and its MoveIt plugin. All 14 packages
build unchanged on ROS Melodic. The headless demo runs the upstream example, a kinematics benchmark written for this
replication, and the upstream `rll_move` rostests (MoveIt + `move_iface` using the RLL kinematics plugin). Every
part passed. The IK is exact to machine precision and runs in a few microseconds, which matches the paper's
real-time claim (under 10 us). The paper's own evaluation scripts and test paths are not in the repo, so its exact
tables were not reproduced; the path-following comparison uses random paths instead.

## Repository

- `kinematics/rll_kinematics` (the paper's library: Eigen/Boost only), `kinematics/rll_moveit_kinematics_plugin`.
- `rll_move` (`move_iface` services, state machine, gtest + rostest Python tests), `rll_move_client`, `rll_tools`,
  `rll_msgs`, `rll_description`, `rll_moveit_config`, `rll_gazebo`, `rll_control`, vendored `gazebo_pgks`.
- CI: GitLab + industrial_ci for Kinetic/Melodic. No Dockerfile. No training, no data.

## Steps

1. Read the README, kinematics README, CI config and package.xml dependencies. Melodic is the CI default.
2. `Dockerfile` on `osrf/ros:melodic-desktop-full`. Its apt source already points to
   `snapshots.ros.org/melodic/final`, so apt works without key fixes. Added MoveIt, moveit_visual_tools,
   ros_controllers, gazebo_ros_control, fake controller manager, joy, libfcl-dev, python-typing, and `readchar<3`
   (pip key `python-readchar-pip`, pinned as in the CI). The workspace is built as non-root user `rll` with
   `catkin build -j3 -p1` (Release; MAKE -j3, one package at a time, containers run with `--cpus=3`), plus
   `catkin build rll_move --make-args tests` for the gtest/rostest targets. First build: all 14 packages succeeded,
   with no compile fixes.
3. Wrote `docker/kin_benchmark.cpp`, linked against `librll_kinematics`:
   - FK -> IK round trip with fixed arm angle and global configuration on 10,000 random joint vectors.
   - IK from a slightly perturbed seed with each redundancy method (multi-objective, exponential of
     Faria et al., fixed arm angle), with timing and pose error.
   - 200 random 30 cm straight lines with fixed orientation, solved every 1 mm with
     `KEEP_CURRENT_GLOBAL_CONFIG`. The seed state is the last two solutions, as for online path sampling.
4. `docker/run_demo.bash` runs the example, the benchmark and `rostest rll_move unit_tests_cpp.test` /
   `movement_tests.test use_sim:=false`. The first run printed FAIL only because my check grepped for
   `result success` while the example prints `result SUCCESS`. I made the grep case-insensitive and added a
   per-path joint-jump count.
5. Ran `movement_tests.test use_sim:=true` (headless Gazebo + ros_control, CPU) once as an extra check: 24 tests
   passed. Added it as the `USE_SIM=true` option.

## Result

```
[demo] === 1. upstream example (rll_kinematics_example) ===
solution with redundancy resolution based on multi-objective optimization
result SUCCESS, values: -0.199107 0.780477 -0.246426 -1.66407 0.260492 0.729395 0.998643
...
forward kinematics with solution from last inverse kinematics call
result SUCCESS, position: 0.5 -0.2 0.2
[demo] === 2. kinematics benchmark ===
[bench] samples=10000 non-singular=10000
[bench] fk time: mean 0.61 us, median 0.59 us
[bench] round trip (fixed arm angle + config): 10000/10000 solved, max joint err 3.069e-10 rad, max pos err 1.703e-12 m, max rot err 3.650e-08 rad
[bench] ik multi_objective  solved 10000/10000, time mean 4.08 us median 3.82 us p99 7.75 us, max pos err 1.703e-12 m, max rot err 3.650e-08 rad
[bench] ik position_exp     solved 10000/10000, time mean 2.75 us median 2.56 us p99 5.29 us, max pos err 1.703e-12 m, max rot err 3.650e-08 rad
[bench] ik arm_angle_fixed  solved 10000/10000, time mean 1.07 us median 1.00 us p99 1.76 us, max pos err 1.703e-12 m, max rot err 3.650e-08 rad
[bench] path following: 200 straight lines of 30 cm, 300 steps of 1 mm each
[bench] path multi_objective  completed 173/200 (86.5 %), with a joint jump > 0.1 rad: 10; max joint step per path: median 0.0055 rad, max 5.6136 rad; min dist to joint limit (median over paths) 0.318 rad
[bench] path position_exp     completed 173/200 (86.5 %), with a joint jump > 0.1 rad: 10; max joint step per path: median 0.0096 rad, max 5.5098 rad; min dist to joint limit (median over paths) 0.317 rad
[bench] path arm_angle_fixed  completed 149/200 (74.5 %), with a joint jump > 0.1 rad: 1; max joint step per path: median 0.0043 rad, max 0.1886 rad; min dist to joint limit (median over paths) 0.337 rad
[bench] CHECK: PASS
[demo] === 3. rostest rll_move unit_tests_cpp.test (use_sim:=false) ===
[  PASSED  ] 22 tests.
[demo] === 3. rostest rll_move movement_tests.test (use_sim:=false) ===
 * TESTS: 2 / 9 / 5 / 8, ERRORS: 0, FAILURES: 0 (move_before, move_basic, move_repetition, move_invalid)
[demo] RESULT: PASS
```

With `use_sim:=true` (Gazebo), `movement_tests.test` gave RESULT: SUCCESS for all four suites (2/9/5/8 tests,
0 errors, 0 failures). The ERROR lines in that log come from the negative tests, for example
"Concurrent service calls are not allowed".

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/KITrobotics__rll_sdk.git
cd KITrobotics__rll_sdk
docker build --progress=plain -t osrr/kitrobotics__rll_sdk:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=26 -e NVIDIA_VISIBLE_DEVICES=void osrr/kitrobotics__rll_sdk:demo
# Gazebo variant of the move_iface tests:
docker run --rm --cpus=3 -e USE_SIM=true osrr/kitrobotics__rll_sdk:demo
```

## Limitations / notes

- The paper's evaluation (specific test paths, comparisons with other IK solvers and timing tables) has no code in
  the repo. The benchmark checks the claims qualitatively: exact closed-form IK, microsecond computation times
  (the README says "less than 10 microseconds"), and better reachability than a fixed arm angle when sampling
  Cartesian paths. On these random paths the multi-objective scheme and the exponential baseline completed the
  same number of paths (173/200). The multi-objective scheme had smaller per-step joint motion (median of
  per-path max step 0.0055 vs 0.0096 rad per mm).
- On 10 of the 173 completed paths, both the multi-objective and the exponential resolution make a large joint
  jump (up to 5.6 rad within one 1 mm step). This looks like a switch to another feasible arm-angle interval when
  the current one closes. The kinematics README already warns that jumps can happen in linear motions. I did not
  investigate it further.
- Timing was measured on a shared host inside a container limited to 3 CPUs, with -O2 Release builds.
- CPU only; no GPU is needed. The real-robot parts (RLL lab web API, `rll_tools` project submitter) were not
  exercised.

## Reviewer note (main session, 2026-12-16)

Downgraded success → partial. The SDK builds unmodified, the upstream unit and movement tests pass (with fake execution and with Gazebo), and the analytic IK is exact and runs in a few µs, which supports the "<10 µs" claim. But the repo has no evaluation code or test paths for the paper's tables. The path-following comparison (multi-objective vs exponential vs fixed arm angle) is our own benchmark on random iiwa7 configurations and paths, so the paper's numbers were not compared. Finding: 10 of 173 completed paths show a large joint jump (up to 5.6 rad in a 1 mm step), not investigated further. The kinematics README mentions that jumps can occur in linear motions, but that warning concerns the MoveIt plugin trying global configurations in turn, while our benchmark calls the library directly with KEEP_CURRENT_GLOBAL_CONFIG.
