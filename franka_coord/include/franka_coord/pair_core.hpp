// Pairwise trajectory analysis shared by coord_offline_two_simu and coord_online_two_simu.
//
// Ported from the duplicated ROS 1 code in coord_{offline,online}_two_simu.cpp:
//   1. sample both time-optimal joint trajectories with a common sample_time,
//   2. build the collision matrix CM(i1, i2) with exact mesh checks (MeshCollisionChecker; the
//      original line model let the real arms touch) and its per-row boundaries,
//   4. determine priorities (prior1: R1 may go first, prior2: R2 may go first).
#pragma once

#include <array>
#include <vector>

#include <Eigen/Core>

#include "franka_coord/coord_geometry.hpp"
#include "franka_coord/mesh_collision.hpp"

namespace franka_coord::pair
{
struct RobotTraj
{
  int n = 0;                                // number of samples
  double tf = 0.0;                          // time-optimal duration [s]
  std::vector<std::array<double, 7>> q;     // joint samples
};

// Boundary matrix of robot A w.r.t. robot B: 3 x n_A
//   (0, i) = 1 if sample i of A collides with any sample of B
//   (1, i) = lowest  B sample index colliding with A's sample i (n_B - 1 if none)
//   (2, i) = highest B sample index colliding with A's sample i (0 if none)
using Boundary = Eigen::Matrix<int, 3, Eigen::Dynamic>;

struct PairAnalysis
{
  double sample_time = 0.0;
  RobotTraj r1;
  RobotTraj r2;
  Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic> cm;  // n1 x n2
  Boundary b1;                                            // R1 rows vs R2
  Boundary b2;                                            // R2 rows vs R1
  bool prior1 = false;  // R1 final pose free vs all R2 samples, and R2 start free vs all R1 samples
  bool prior2 = false;
  int num_collision_diag = 0;  // collisions on the clamped diagonal (both start together)
};

struct RobotQuery
{
  double speed_factor;
  std::array<double, 7> q_init;
  std::array<double, 7> q_goal;
  std::array<double, 7> dq_init;
  geom::Vec3 base;
};

PairAnalysis analyzePair(geom::MeshCollisionChecker& checker, const RobotQuery& q1, const RobotQuery& q2,
                         int sample_size_max);

// For the prior robot P (boundary bp, rows = P samples): over colliding rows i,
// exceed = max(i - lb(i)); i_self / i_other are the P / other indices at the maximum.
// exceed < 0 means the other robot never needs to wait.
struct Exceed
{
  int exceed = -1;
  int i_self = -1;
  int i_other = -1;
};
Exceed maxExceed(const Boundary& bp);

// Online temporary goal of the yielding robot: the last sample that is collision-free with every
// remaining (index >= from) sample of the prior robot, i.e. min over colliding rows of lb(i) - 1.
// Returns n_other - 1 (the final sample) if no remaining row collides.
int tempGoalIndex(const Boundary& bp, int from, int n_other);

}  // namespace franka_coord::pair
