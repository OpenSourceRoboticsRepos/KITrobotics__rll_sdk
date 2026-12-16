# Robot Learning Lab SDK (KITrobotics/rll_sdk) + rll_kinematics
# RA-L 2021: "A real-time-capable closed-form multi-objective redundancy resolution
# scheme for seven-DoF serial manipulators" (Wiedmeyer et al.).
#
# ROS Melodic / Ubuntu 18.04 (the CI target of the repo; Kinetic was also supported).
# The base image already points apt at snapshots.ros.org (melodic/final), so apt works.
#
# Build (from the repo root, at most 3 parallel jobs):
#   docker build --progress=plain -t osrr/kitrobotics__rll_sdk:demo .
# Run the headless demo (CPU only):
#   docker run --rm --cpus=3 --name osrr_rll_sdk -e ROS_DOMAIN_ID=26 \
#       -e NVIDIA_VISIBLE_DEVICES=void osrr/kitrobotics__rll_sdk:demo
#   1. rll_kinematics_example (the upstream example app)
#   2. docker/kin_benchmark: FK/IK round trip on random iiwa7 configurations, IK
#      computation time per method, and 1 mm Cartesian path following with the
#      multi-objective resolution vs. the exponential (Faria et al.) one and a fixed arm angle
#   3. rostest rll_move unit_tests_cpp.test (gtest) and movement_tests.test with
#      use_sim:=false (MoveIt + move_iface with the RLL kinematics plugin, fake execution)
#   -> ends with "[demo] RESULT: PASS" (exit code 0) or "[demo] RESULT: FAIL".
# Options (env): BENCH_N=10000 (random samples), BENCH_PATHS=200, USE_SIM=true (rostests with headless
#   Gazebo + ros_control instead of MoveIt fake execution), SKIP_ROSTEST=1, OUT_DIR=<dir for logs>
# Interactive shell: docker run --rm -it osrr/kitrobotics__rll_sdk:demo bash
FROM osrf/ros:melodic-desktop-full

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      python-catkin-tools python-pip python-requests python-typing \
      ros-melodic-moveit \
      ros-melodic-moveit-visual-tools \
      ros-melodic-moveit-ros-benchmarks \
      ros-melodic-moveit-fake-controller-manager \
      ros-melodic-gazebo-ros-control \
      ros-melodic-ros-controllers \
      ros-melodic-joy \
      libfcl-dev \
 && rm -rf /var/lib/apt/lists/*

# rll_move_client depends on readchar (pip key python-readchar-pip); the CI pins <3 for Python 2.
RUN pip install --no-cache-dir 'readchar<3'

RUN useradd -m -s /bin/bash rll
ENV WS=/home/rll/ws
COPY --chown=rll:rll . ${WS}/src/rll_sdk
USER rll
WORKDIR ${WS}

RUN source /opt/ros/melodic/setup.bash \
 && catkin init \
 && catkin config --extend /opt/ros/melodic --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && catkin build -j3 -p1 --no-status --summarize \
 && catkin build -j3 -p1 --no-status rll_move --make-args tests

# Kinematics benchmark (docker/kin_benchmark.cpp) linked against the built library.
RUN g++ -O2 -std=c++14 -o ${WS}/kin_benchmark ${WS}/src/rll_sdk/docker/kin_benchmark.cpp \
      -I${WS}/src/rll_sdk/kinematics/rll_kinematics/include -I/usr/include/eigen3 \
      -L${WS}/devel/lib -lrll_kinematics -Wl,-rpath,${WS}/devel/lib

CMD ["bash", "/home/rll/ws/src/rll_sdk/docker/run_demo.bash"]
