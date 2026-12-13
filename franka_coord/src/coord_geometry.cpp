#include "franka_coord/coord_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <moveit/robot_state/robot_state.hpp>

namespace franka_coord::geom
{
namespace
{
inline double clamp01(double v) { return std::min(1.0, std::max(0.0, v)); }
}  // namespace

SegSegResult closestPtSegmentSegment(const Vec3& p1, const Vec3& q1, const Vec3& p2,
                                     const Vec3& q2, double eps) noexcept
{
  const Vec3 d1 = q1 - p1;
  const Vec3 d2 = q2 - p2;
  const Vec3 r = p1 - p2;
  const double a = d1.dot(d1);
  const double e = d2.dot(d2);
  const double f = d2.dot(r);
  double s = 0.0;
  double t = 0.0;

  if (a <= eps && e <= eps)
  {
    s = t = 0.0;  // both segments degenerate to points
  }
  else if (a <= eps)
  {
    s = 0.0;  // first segment is a point
    t = clamp01(f / e);
  }
  else
  {
    const double c = d1.dot(r);
    if (e <= eps)
    {
      t = 0.0;  // second segment is a point
      s = clamp01(-c / a);
    }
    else
    {
      const double b = d1.dot(d2);
      const double denom = a * e - b * b;  // >= 0
      // Non-parallel: closest point on infinite line 1 to line 2, clamped. Parallel: pick s=0.
      s = (denom > eps * a * e) ? clamp01((b * f - c * e) / denom) : 0.0;
      t = (b * s + f) / e;
      // If t is outside [0,1], clamp it and re-project s (the step the ROS 1 code missed).
      if (t < 0.0)
      {
        t = 0.0;
        s = clamp01(-c / a);
      }
      else if (t > 1.0)
      {
        t = 1.0;
        s = clamp01((b - c) / a);
      }
    }
  }

  SegSegResult res;
  res.s = s;
  res.t = t;
  res.c1 = p1 + d1 * s;
  res.c2 = p2 + d2 * t;
  res.dist_sq = (res.c1 - res.c2).squaredNorm();
  return res;
}

bool aabbSeparated(const Vec3& p1, const Vec3& q1, const Vec3& p2, const Vec3& q2,
                   double thr) noexcept
{
  for (int k = 0; k < 3; ++k)
  {
    const double lo1 = std::min(p1[k], q1[k]);
    const double hi1 = std::max(p1[k], q1[k]);
    const double lo2 = std::min(p2[k], q2[k]);
    const double hi2 = std::max(p2[k], q2[k]);
    if (lo1 - hi2 > thr || lo2 - hi1 > thr)
    {
      return true;
    }
  }
  return false;
}

bool segmentsCollide(const Vec3& p1, const Vec3& q1, const Vec3& p2, const Vec3& q2,
                     double thr) noexcept
{
  if (aabbSeparated(p1, q1, p2, q2, thr))
  {
    return false;
  }
  return closestPtSegmentSegment(p1, q1, p2, q2).dist_sq <= thr * thr;
}

bool armsCollide(const ArmPoints& a, const ArmPoints& b, double thr) noexcept
{
  for (int i = 0; i < static_cast<int>(kArmSegments.size()); ++i)
  {
    for (int j = 0; j < static_cast<int>(kArmSegments.size()); ++j)
    {
      if (segmentsCollide(segStart(a, i), segEnd(a, i), segStart(b, j), segEnd(b, j), thr))
      {
        return true;
      }
    }
  }
  return false;
}

ArmDistance armMinDistance(const ArmPoints& a, const ArmPoints& b) noexcept
{
  ArmDistance best{std::numeric_limits<double>::infinity(), -1, -1, Vec3::Zero(), Vec3::Zero()};
  double best_sq = std::numeric_limits<double>::infinity();
  for (int i = 0; i < static_cast<int>(kArmSegments.size()); ++i)
  {
    for (int j = 0; j < static_cast<int>(kArmSegments.size()); ++j)
    {
      const auto r = closestPtSegmentSegment(segStart(a, i), segEnd(a, i), segStart(b, j), segEnd(b, j));
      if (r.dist_sq < best_sq)
      {
        best_sq = r.dist_sq;
        best = ArmDistance{0.0, i, j, r.c1, r.c2};
      }
    }
  }
  best.dist = std::sqrt(best_sq);
  return best;
}

ArmPoints linkOrigins(moveit::core::RobotState& state, const moveit::core::JointModelGroup* jmg,
                      const std::array<double, 7>& q, const Vec3& base)
{
  static const std::array<std::string, 8> kLinks{"panda_link1", "panda_link2", "panda_link3",
                                                 "panda_link4", "panda_link5", "panda_link6",
                                                 "panda_link7", "panda_link8"};
  const std::vector<double> values(q.begin(), q.end());
  state.setJointGroupPositions(jmg, values);
  state.update();
  ArmPoints pts;
  for (size_t k = 0; k < kLinks.size(); ++k)
  {
    pts[k] = state.getGlobalLinkTransform(kLinks[k]).translation() + base;
  }
  return pts;
}

}  // namespace franka_coord::geom
