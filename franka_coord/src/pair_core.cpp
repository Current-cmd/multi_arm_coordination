#include "franka_coord/pair_core.hpp"

#include <algorithm>
#include <cmath>

#include "franka_coord/motion_generation.hpp"

namespace franka_coord::pair
{
namespace
{
RobotTraj sampleTrajectory(const RobotQuery& rq, double tf, double sample_time)
{
  RobotTraj traj;
  traj.tf = tf;
  MotionGeneration mg(rq.speed_factor, rq.q_init, rq.q_goal, rq.dq_init);
  // Same sampling as ROS 1: repeated generateMotion(sample_time) until finished. The cap only
  // guards against a non-terminating profile; ceil(tf/st)+2 samples are expected.
  const int cap = static_cast<int>(std::ceil(tf / sample_time)) + 10;
  bool finished = false;
  while (!finished && traj.n < cap)
  {
    finished = mg.generateMotion(sample_time);
    traj.q.push_back(mg.q_current);
    ++traj.n;
  }
  return traj;
}

void computeBoundary(const Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& cm, bool rows_are_r1,
                     Boundary& b)
{
  const int n_self = rows_are_r1 ? cm.rows() : cm.cols();
  const int n_other = rows_are_r1 ? cm.cols() : cm.rows();
  b.resize(3, n_self);
  for (int i = 0; i < n_self; ++i)
  {
    b(0, i) = 0;
    b(1, i) = n_other - 1;
    b(2, i) = 0;
    for (int j = 0; j < n_other; ++j)
    {
      const int c = rows_are_r1 ? cm(i, j) : cm(j, i);
      if (c == 1)
      {
        b(0, i) = 1;
        b(1, i) = std::min(b(1, i), j);
        b(2, i) = std::max(b(2, i), j);
      }
    }
  }
}
}  // namespace

PairAnalysis analyzePair(geom::MeshCollisionChecker& checker, const RobotQuery& q1, const RobotQuery& q2,
                         int sample_size_max)
{
  PairAnalysis pa;

  MotionGeneration mg1(q1.speed_factor, q1.q_init, q1.q_goal, q1.dq_init);
  MotionGeneration mg2(q2.speed_factor, q2.q_init, q2.q_goal, q2.dq_init);
  mg1.motionInitialize();
  mg2.motionInitialize();
  const double tf1 = mg1.traj_para[7];
  const double tf2 = mg2.traj_para[7];
  // Guard: both robots already at their goals -> tf = 0 -> sample_time 0 -> NaN sizes in ROS 1.
  pa.sample_time = std::max({tf1, tf2, 1e-3}) / std::max(1, sample_size_max);

  pa.r1 = sampleTrajectory(q1, tf1, pa.sample_time);
  pa.r2 = sampleTrajectory(q2, tf2, pa.sample_time);
  const int n1 = pa.r1.n;
  const int n2 = pa.r2.n;

  pa.cm.resize(n1, n2);
  for (int i = 0; i < n1; ++i)
  {
    for (int j = 0; j < n2; ++j)
    {
      pa.cm(i, j) = checker.collide(pa.r1.q[i], q1.base, pa.r2.q[j], q2.base) ? 1 : 0;
    }
  }
  computeBoundary(pa.cm, true, pa.b1);
  computeBoundary(pa.cm, false, pa.b2);

  pa.prior1 = (pa.b1(0, n1 - 1) == 0) && (pa.b2(0, 0) == 0);
  pa.prior2 = (pa.b2(0, n2 - 1) == 0) && (pa.b1(0, 0) == 0);

  // Real timeline when both start together: the shorter robot parks at its final sample.
  pa.num_collision_diag = 0;
  for (int k = 0; k < std::max(n1, n2); ++k)
  {
    pa.num_collision_diag += pa.cm(std::min(k, n1 - 1), std::min(k, n2 - 1));
  }
  return pa;
}

Exceed maxExceed(const Boundary& bp)
{
  Exceed ex;
  for (int i = 0; i < bp.cols(); ++i)
  {
    if (bp(0, i) == 1 && i - bp(1, i) > ex.exceed)
    {
      ex.exceed = i - bp(1, i);
      ex.i_self = i;
      ex.i_other = bp(1, i);
    }
  }
  return ex;
}

int tempGoalIndex(const Boundary& bp, int from, int n_other)
{
  int goal = n_other - 1;
  for (int i = std::max(0, from); i < bp.cols(); ++i)
  {
    if (bp(0, i) == 1)
    {
      goal = std::min(goal, bp(1, i) - 1);
    }
  }
  return std::max(0, goal);
}

}  // namespace franka_coord::pair
