#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "franka_coord/coord_geometry.hpp"

using franka_coord::geom::closestPtSegmentSegment;
using franka_coord::geom::segmentsCollide;
using franka_coord::geom::Vec3;

static double dist(const Vec3& p1, const Vec3& q1, const Vec3& p2, const Vec3& q2)
{
  return std::sqrt(closestPtSegmentSegment(p1, q1, p2, q2).dist_sq);
}

TEST(SegSeg, ParallelOffset) { EXPECT_NEAR(dist({0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}), 1.0, 1e-12); }
TEST(SegSeg, ParallelDisjoint) { EXPECT_NEAR(dist({0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}), 1.0, 1e-12); }
TEST(SegSeg, CollinearOverlap) { EXPECT_NEAR(dist({0, 0, 0}, {2, 0, 0}, {1, 0, 0}, {3, 0, 0}), 0.0, 1e-12); }
TEST(SegSeg, Crossing) { EXPECT_NEAR(dist({-1, 0, 0}, {1, 0, 0}, {0, -1, 0.5}, {0, 1, 0.5}), 0.5, 1e-12); }
TEST(SegSeg, ClampedEndpoints) { EXPECT_NEAR(dist({0, 0, 0}, {1, 0, 0}, {2, 1, 0}, {3, 1, 0}), std::sqrt(2.0), 1e-12); }
TEST(SegSeg, TJunction) { EXPECT_NEAR(dist({0, 0, 0}, {2, 0, 0}, {1, 0, 0}, {1, 1, 0}), 0.0, 1e-12); }
TEST(SegSeg, PointSegment) { EXPECT_NEAR(dist({1, 1, 0}, {1, 1, 0}, {0, 0, 0}, {2, 0, 0}), 1.0, 1e-12); }
TEST(SegSeg, PointPoint)
{
  const double d = dist({0, 0, 0}, {0, 0, 0}, {0, 3, 4}, {0, 3, 4});
  EXPECT_FALSE(std::isnan(d));
  EXPECT_NEAR(d, 5.0, 1e-12);
}
TEST(SegSeg, Symmetry)
{
  EXPECT_NEAR(dist({0, 0, 0}, {1, 2, 3}, {3, -1, 0}, {-1, 1, 2}), dist({3, -1, 0}, {-1, 1, 2}, {0, 0, 0}, {1, 2, 3}), 1e-12);
}
TEST(SegSeg, ThresholdInclusive)
{
  EXPECT_TRUE(segmentsCollide({0, 0, 0}, {1, 0, 0}, {0, 0.18, 0}, {1, 0.18, 0}, 0.18));
  EXPECT_FALSE(segmentsCollide({0, 0, 0}, {1, 0, 0}, {0, 0.1801, 0}, {1, 0.1801, 0}, 0.18));
}
// Regression for the ROS 1 routine: one parameter out of range must re-project the other.
TEST(SegSeg, ReprojectionRegression)
{
  // Segment 2 lies beyond the end of segment 1 at an angle; true distance is to endpoint (1,0,0).
  EXPECT_NEAR(dist({0, 0, 0}, {1, 0, 0}, {2, -1, 0}, {2, 1, 0}), 1.0, 1e-12);
}
TEST(SegSeg, RandomVsGrid)
{
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  for (int k = 0; k < 2000; ++k)
  {
    const Vec3 p1(u(rng), u(rng), u(rng)), q1(u(rng), u(rng), u(rng)), p2(u(rng), u(rng), u(rng)),
        q2(u(rng), u(rng), u(rng));
    double best = 1e9;
    const int N = 200;
    for (int i = 0; i <= N; ++i)
    {
      const Vec3 a = p1 + (q1 - p1) * (double(i) / N);
      // exact point-to-segment for the inner loop
      const Vec3 d = q2 - p2;
      const double t = std::clamp((a - p2).dot(d) / d.squaredNorm(), 0.0, 1.0);
      best = std::min(best, (a - (p2 + d * t)).norm());
    }
    const double exact = dist(p1, q1, p2, q2);
    EXPECT_LE(exact, best + 1e-9);
    EXPECT_NEAR(exact, best, 2.0 * (q1 - p1).norm() / N + 1e-9);
  }
}
