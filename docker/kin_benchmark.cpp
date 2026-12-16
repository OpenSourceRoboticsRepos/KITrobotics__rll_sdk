// Kinematics benchmark for rll_kinematics (replication helper, not part of upstream).
//
// 1. Round trip: random joint configurations of a KUKA iiwa 7 -> fk() -> ik() with the
//    fixed arm angle / global configuration returned by fk(); joint and pose errors.
// 2. Pose accuracy and computation time of ik() for the three redundancy resolution
//    methods (multi-objective, exponential of Faria et al., fixed arm angle).
// 3. Cartesian path following: straight lines sampled every 1 mm, solved step by step
//    with KEEP_CURRENT_GLOBAL_CONFIG; reachability (fraction of paths completed) and
//    the largest joint step per method.
//
// Usage: kin_benchmark [num_samples] [num_paths]
// Prints "[bench] CHECK: PASS|FAIL" as the last line.

#include <rll_kinematics/redundancy_resolution.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

namespace
{
const RLLKinLimbs LIMBS = { 0.34, 0.4, 0.4, 0.126 };

double poseError(const RLLKinFrame& a, const RLLKinFrame& b, double* rot_err)
{
  Eigen::Matrix3d r = a.ori().transpose() * b.ori();
  double c = std::max(-1.0, std::min(1.0, (r.trace() - 1.0) / 2.0));
  *rot_err = std::acos(c);
  return (a.pos() - b.pos()).norm();
}

double percentile(std::vector<double> v, double p)
{
  if (v.empty())
  {
    return 0.0;
  }
  std::sort(v.begin(), v.end());
  size_t idx = static_cast<size_t>(p * static_cast<double>(v.size() - 1));
  return v[idx];
}

double mean(const std::vector<double>& v)
{
  double s = 0.0;
  for (double x : v)
  {
    s += x;
  }
  return v.empty() ? 0.0 : s / static_cast<double>(v.size());
}

struct MethodSpec
{
  std::string name;
  RLLInvKinOptions::Method method;
};
}  // namespace

int main(int argc, char** argv)
{
  const int n_samples = argc > 1 ? std::atoi(argv[1]) : 10000;
  const int n_paths = argc > 2 ? std::atoi(argv[2]) : 200;

  RLLRedundancyResolution solver;
  RLLKinJointLimits pos_limits;
  pos_limits.lower = { -2.93215, -2.05949, -2.93215, -2.05949, -2.93215, -2.05949, -3.01942 };
  pos_limits.upper = { 2.93215, 2.05949, 2.93215, 2.05949, 2.93215, 2.05949, 3.01942 };
  RLLKinJoints vel_limits = { 1.7104, 1.7104, 1.7453, 2.2689, 2.4434, 3.1415, 3.1415 };
  RLLKinJoints acc_limits = { 5.4444, 5.4444, 5.5555, 7.2222, 7.7777, 10.0, 10.0 };
  if (solver.initialize(LIMBS, pos_limits, vel_limits, acc_limits).error())
  {
    std::printf("[bench] initialize failed\n[bench] CHECK: FAIL\n");
    return 1;
  }

  std::mt19937 rng(42);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  auto random_joints = [&]() {
    RLLKinJoints q;
    for (int j = 0; j < RLL_NUM_JOINTS; ++j)
    {
      q[j] = pos_limits.lower(j) + unit(rng) * (pos_limits.upper(j) - pos_limits.lower(j));
    }
    return q;
  };

  // ---------------- 1 + 2: random samples ----------------
  const std::vector<MethodSpec> methods = { { "multi_objective", RLLInvKinOptions::RESOLUTION_MULTI_OBJECTIVE },
                                            { "position_exp", RLLInvKinOptions::POSITION_RESOLUTION_EXP },
                                            { "arm_angle_fixed", RLLInvKinOptions::ARM_ANGLE_FIXED } };

  int fk_ok = 0;
  int rt_ok = 0;
  std::vector<double> rt_joint_err, rt_pos_err, rt_rot_err;
  std::vector<std::vector<double>> times(methods.size()), pos_err(methods.size()), rot_err(methods.size());
  std::vector<int> ok(methods.size(), 0);
  std::vector<double> fk_times;

  for (int i = 0; i < n_samples; ++i)
  {
    RLLKinJoints q = random_joints();
    RLLKinPoseConfig target;
    auto t0 = std::chrono::steady_clock::now();
    RLLKinMsg r = solver.fk(q, &target);
    auto t1 = std::chrono::steady_clock::now();
    if (r.error())
    {
      continue;  // singular sample
    }
    fk_times.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    ++fk_ok;

    RLLKinSeedState seed;
    seed.push_back(q);
    seed.push_back(q);

    // round trip with the arm angle and global config of the sample
    {
      RLLInvKinOptions opt;
      opt.method = RLLInvKinOptions::ARM_ANGLE_FIXED;
      opt.global_configuration_mode = RLLInvKinOptions::KEEP_CURRENT_GLOBAL_CONFIG;
      RLLKinPoseConfig p = target;
      RLLKinSolutions sol;
      if (solver.ik(seed, &p, &sol, opt).success() && !sol.empty())
      {
        double e = 0.0;
        for (int j = 0; j < RLL_NUM_JOINTS; ++j)
        {
          e = std::max(e, std::fabs(sol.front()(j) - q(j)));
        }
        RLLKinPoseConfig chk;
        solver.fk(sol.front(), &chk);
        double re;
        rt_pos_err.push_back(poseError(chk.pose, target.pose, &re));
        rt_rot_err.push_back(re);
        rt_joint_err.push_back(e);
        ++rt_ok;
      }
    }

    // IK from a perturbed seed (as from the previous control cycle), all methods
    RLLKinJoints seed_q = q;
    for (int j = 0; j < RLL_NUM_JOINTS; ++j)
    {
      seed_q[j] = std::max(pos_limits.lower(j), std::min(pos_limits.upper(j), q(j) + 0.02 * (unit(rng) - 0.5)));
    }
    RLLKinSeedState seed2;
    seed2.push_back(seed_q);
    seed2.push_back(seed_q);
    for (size_t m = 0; m < methods.size(); ++m)
    {
      RLLInvKinOptions opt;
      opt.method = methods[m].method;
      opt.delta_t_desired = 0.04;
      RLLKinPoseConfig p = target;
      RLLKinSolutions sol;
      auto s0 = std::chrono::steady_clock::now();
      RLLKinMsg res = solver.ik(seed2, &p, &sol, opt);
      auto s1 = std::chrono::steady_clock::now();
      times[m].push_back(std::chrono::duration<double, std::micro>(s1 - s0).count());
      if (res.success() && !sol.empty())
      {
        RLLKinPoseConfig chk;
        solver.fk(sol.front(), &chk);
        double re;
        pos_err[m].push_back(poseError(chk.pose, target.pose, &re));
        rot_err[m].push_back(re);
        ++ok[m];
      }
    }
  }

  std::printf("[bench] samples=%d non-singular=%d\n", n_samples, fk_ok);
  std::printf("[bench] fk time: mean %.2f us, median %.2f us\n", mean(fk_times), percentile(fk_times, 0.5));
  std::printf("[bench] round trip (fixed arm angle + config): %d/%d solved, max joint err %.3e rad, "
              "max pos err %.3e m, max rot err %.3e rad\n",
              rt_ok, fk_ok, percentile(rt_joint_err, 1.0), percentile(rt_pos_err, 1.0),
              percentile(rt_rot_err, 1.0));
  for (size_t m = 0; m < methods.size(); ++m)
  {
    std::printf("[bench] ik %-16s solved %d/%d, time mean %.2f us median %.2f us p99 %.2f us, "
                "max pos err %.3e m, max rot err %.3e rad\n",
                methods[m].name.c_str(), ok[m], fk_ok, mean(times[m]), percentile(times[m], 0.5),
                percentile(times[m], 0.99), percentile(pos_err[m], 1.0), percentile(rot_err[m], 1.0));
  }

  // ---------------- 3: Cartesian path following ----------------
  const double step = 0.001;  // 1 mm
  const double length = 0.3;  // 30 cm straight lines
  const int n_steps = static_cast<int>(length / step);
  std::vector<int> path_ok(methods.size(), 0);
  std::vector<std::vector<double>> max_step(methods.size());
  std::vector<std::vector<double>> min_limit_dist(methods.size());
  std::vector<int> path_jumps(methods.size(), 0);  // completed paths with a joint step > 0.1 rad per 1 mm
  int paths_done = 0;
  int attempts = 0;
  while (paths_done < n_paths && attempts < 100 * n_paths)
  {
    ++attempts;
    // start in the inner 80 % of the joint range and away from singularities
    RLLKinJoints q0;
    for (int j = 0; j < RLL_NUM_JOINTS; ++j)
    {
      q0[j] = 0.8 * (pos_limits.lower(j) + unit(rng) * (pos_limits.upper(j) - pos_limits.lower(j)));
    }
    if (std::fabs(q0(1)) < 0.2 || std::fabs(q0(3)) < 0.2 || std::fabs(q0(5)) < 0.2)
    {
      continue;
    }
    RLLKinPoseConfig start;
    if (solver.fk(q0, &start).error())
    {
      continue;
    }
    Eigen::Vector3d dir(unit(rng) - 0.5, unit(rng) - 0.5, unit(rng) - 0.5);
    dir.normalize();
    // the whole line has to stay inside the workspace sphere around the shoulder
    Eigen::Vector3d shoulder(0.0, 0.0, LIMBS[0]);
    Eigen::Vector3d end = start.pose.pos() + length * dir;
    if ((end - shoulder).norm() > 0.75 || (end - shoulder).norm() < 0.3 || end.z() < 0.05)
    {
      continue;
    }
    ++paths_done;
    for (size_t m = 0; m < methods.size(); ++m)
    {
      RLLInvKinOptions opt;
      opt.method = methods[m].method;
      opt.global_configuration_mode = RLLInvKinOptions::KEEP_CURRENT_GLOBAL_CONFIG;
      opt.delta_t_desired = 0.04;
      RLLKinSeedState seed;
      seed.push_back(q0);
      seed.push_back(q0);
      double path_max_step = 0.0;
      double path_min_dist = 1e9;
      bool success = true;
      for (int k = 1; k <= n_steps; ++k)
      {
        RLLKinPoseConfig p = start;
        Eigen::Vector3d pos = start.pose.pos() + (k * step) * dir;
        p.pose.setPosition(pos.x(), pos.y(), pos.z());
        RLLKinSolutions sol;
        if (solver.ik(seed, &p, &sol, opt).error() || sol.empty())
        {
          success = false;
          break;
        }
        const RLLKinJoints& qn = sol.front();
        for (int j = 0; j < RLL_NUM_JOINTS; ++j)
        {
          path_max_step = std::max(path_max_step, std::fabs(qn(j) - seed.front()(j)));
          path_min_dist =
              std::min(path_min_dist, std::min(qn(j) - pos_limits.lower(j), pos_limits.upper(j) - qn(j)));
        }
        RLLKinJoints prev = seed.front();
        seed.clear();
        seed.push_back(qn);
        seed.push_back(prev);
      }
      if (success)
      {
        ++path_ok[m];
        if (path_max_step > 0.1)
        {
          ++path_jumps[m];
        }
        max_step[m].push_back(path_max_step);
        min_limit_dist[m].push_back(path_min_dist);
      }
    }
  }
  std::printf("[bench] path following: %d straight lines of %.0f cm, %d steps of 1 mm each\n", paths_done,
              length * 100, n_steps);
  for (size_t m = 0; m < methods.size(); ++m)
  {
    std::printf("[bench] path %-16s completed %d/%d (%.1f %%), with a joint jump > 0.1 rad: %d; max joint step "
                "per path: median %.4f rad, max %.4f rad; min dist to joint limit (median over paths) %.3f rad\n",
                methods[m].name.c_str(), path_ok[m], paths_done, 100.0 * path_ok[m] / std::max(1, paths_done),
                path_jumps[m], percentile(max_step[m], 0.5), percentile(max_step[m], 1.0),
                percentile(min_limit_dist[m], 0.5));
  }

  // acceptance: exact round trip, accurate IK, multi-objective completes at least as many paths as fixed arm angle
  bool pass = fk_ok > 0 && rt_ok >= 0.99 * fk_ok && percentile(rt_pos_err, 1.0) < 1e-6 &&
              ok[0] >= 0.99 * fk_ok && percentile(pos_err[0], 1.0) < 1e-6 && paths_done > 0 && path_ok[0] >= path_ok[2];
  std::printf("[bench] CHECK: %s\n", pass ? "PASS" : "FAIL");
  return pass ? 0 : 1;
}
