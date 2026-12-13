// Shared arm geometry for the pairwise coordinators and the visualizer.
//
// Each Panda arm is approximated by a polyline through the origins of panda_link1..panda_link8.
// Two arms "collide" when the axis-to-axis distance between any pair of their segments is
// <= kCollisionThreshold (equivalently: two capsules of radius 0.09 m touch).
//
// Segment set (same as the original ROS 1 loop `i in {1,2,4,5,6}`):
//   link8-link7, link7-link6, link5-link4, link4-link3, link3-link2
// link6-link5 is skipped because those origins coincide in the Panda URDF, and the old
// zero-length "link8-link8" segment is dropped (link8 is still an endpoint of link8-link7).
#pragma once

#include <array>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace moveit::core
{
class RobotState;
class JointModelGroup;
}  // namespace moveit::core

namespace franka_coord::geom
{
using Vec3 = Eigen::Vector3d;

struct SegSegResult
{
  double dist_sq;
  double s;  // parameter on segment 1, in [0,1]
  double t;  // parameter on segment 2, in [0,1]
  Vec3 c1;   // closest point on segment 1
  Vec3 c2;   // closest point on segment 2
};

// Closest points between segments S1(s)=p1+s(q1-p1) and S2(t)=p2+t(q2-p2), s,t in [0,1].
// Ericson, Real-Time Collision Detection, 5.1.9. Handles degenerate (point) segments.
SegSegResult closestPtSegmentSegment(const Vec3& p1, const Vec3& q1, const Vec3& p2,
                                     const Vec3& q2, double eps = 1e-12) noexcept;

// Legacy early-out: true iff on some axis the gap between the two AABBs is > thr.
bool aabbSeparated(const Vec3& p1, const Vec3& q1, const Vec3& p2, const Vec3& q2,
                   double thr) noexcept;

// Collision iff distance <= thr (legacy semantics).
bool segmentsCollide(const Vec3& p1, const Vec3& q1, const Vec3& p2, const Vec3& q2,
                     double thr) noexcept;

// [k-1] = world position of the origin of panda_link{k}, k = 1..8 (base offset included).
using ArmPoints = std::array<Vec3, 8>;

struct SegmentDef
{
  int link_a;
  int link_b;
};
inline constexpr std::array<SegmentDef, 5> kArmSegments{{{8, 7}, {7, 6}, {5, 4}, {4, 3}, {3, 2}}};
inline constexpr double kCollisionThreshold = 0.18;  // 2 x 0.09 m capsule radius

inline const Vec3& segStart(const ArmPoints& a, int seg) { return a[kArmSegments[seg].link_a - 1]; }
inline const Vec3& segEnd(const ArmPoints& a, int seg) { return a[kArmSegments[seg].link_b - 1]; }

// 25 segment pairs, AABB prefilter, early exit.
bool armsCollide(const ArmPoints& a, const ArmPoints& b, double thr = kCollisionThreshold) noexcept;

struct ArmDistance
{
  double dist;
  int seg_a;
  int seg_b;
  Vec3 ca;
  Vec3 cb;
};
// Exact minimum axis-to-axis distance over the 25 segment pairs (no prefilter).
ArmDistance armMinDistance(const ArmPoints& a, const ArmPoints& b) noexcept;

// Robot i stands at (0, -robot_distance * (i - 1), 0), all with identity orientation.
inline Vec3 basePosition(int robot_id, double robot_distance)
{
  return Vec3(0.0, -robot_distance * (robot_id - 1), 0.0);
}

// FK: set q on the "panda_arm" group of `state`, then read the panda_link1..8 origins and add
// `base`. `state` must have had setToDefaultValues() called once (SRDF virtual joint).
ArmPoints linkOrigins(moveit::core::RobotState& state, const moveit::core::JointModelGroup* jmg,
                      const std::array<double, 7>& q, const Vec3& base);

}  // namespace franka_coord::geom
