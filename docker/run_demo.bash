#!/bin/bash
# Headless demo for rll_sdk / rll_kinematics (see the Dockerfile header).
# Env: BENCH_N (random samples, default 10000), BENCH_PATHS (default 200), USE_SIM=true (Gazebo instead of fake execution),
#      SKIP_ROSTEST=1 to run only the kinematics part, OUT_DIR (default: a new temp dir).
set -u
WS=${WS:-/home/rll/ws}
# shellcheck disable=SC1090,SC1091
source "${WS}/devel/setup.bash"

OUT_DIR=${OUT_DIR:-$(mktemp -d)}
mkdir -p "${OUT_DIR}"
export ROS_HOME="${OUT_DIR}/ros"
export ROS_LOG_DIR="${ROS_HOME}/log"
# ROS 1 has no domain id: derive a unique master port from ROS_DOMAIN_ID (rostest picks its own port).
export ROS_MASTER_URI="http://localhost:$((11300 + ${ROS_DOMAIN_ID:-0}))"
echo "[demo] output dir: ${OUT_DIR}"

status=0

echo "[demo] === 1. upstream example (rll_kinematics_example) ==="
if rosrun rll_kinematics rll_kinematics_example | tee "${OUT_DIR}/example.txt"; then
  grep -qi "result success" "${OUT_DIR}/example.txt" || status=1
else
  status=1
fi

echo "[demo] === 2. kinematics benchmark ==="
"${WS}/kin_benchmark" "${BENCH_N:-10000}" "${BENCH_PATHS:-200}" | tee "${OUT_DIR}/benchmark.txt"
[ "${PIPESTATUS[0]}" -eq 0 ] || status=1

if [ "${SKIP_ROSTEST:-0}" != "1" ]; then
  for t in unit_tests_cpp.test movement_tests.test; do
    echo "[demo] === 3. rostest rll_move ${t} (use_sim:=${USE_SIM:-false}) ==="
    timeout 900 rostest rll_move "${t}" use_sim:="${USE_SIM:-false}" --text > "${OUT_DIR}/rostest_${t%.test}.txt" 2>&1
    rc=$?
    grep -E "^\[ROSTEST\]|^SUMMARY|^ \* RESULT|^ \* TESTS|^ \* ERRORS|^ \* FAILURES|test_[0-9a-z_]+ \.\.\. |\[ *(OK|FAILED|PASSED) *\]" \
      "${OUT_DIR}/rostest_${t%.test}.txt" | grep -v "^\[ RUN" | tail -40
    echo "[demo] rostest ${t} exit code ${rc}"
    [ "${rc}" -eq 0 ] || status=1
  done
fi

if [ "${status}" -eq 0 ]; then
  echo "[demo] RESULT: PASS"
else
  echo "[demo] RESULT: FAIL"
fi
exit "${status}"
