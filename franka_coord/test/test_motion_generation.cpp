#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include "franka_coord/motion_generation.hpp"

namespace
{
const std::array<double, 7> kHome{0, 0, 0, -1.5, 0, 1.5, 0};
const std::array<std::array<double, 7>, 4> kGoals{{
    {0.645868, 0.943308, 0.0717049, -0.307394, 0.000934956, 2.88331, -0.759619},       // 1
    {-0.190987, 0.373458, -0.0470603, -1.62236, -0.000378385, 3.61493, -0.785169},     // 6
    {0.911586, 0.468886, 0.661534, -0.682394, -0.0239772, 2.65923, -1.02752},          // 9
    {-0.911586, 0.468886, -0.661534, -0.682394, 0.0239772, 2.65923, -1.02752},         // 10
}};
const std::array<double, 7> kDqMax{2.0, 2.0, 2.0, 2.0, 2.5, 2.5, 2.5};
}  // namespace

TEST(MotionGeneration, ReachesGoalMonotonically)
{
  const double speed = 0.05;
  for (const auto& goal : kGoals)
  {
    MotionGeneration mg(speed, kHome, goal, std::array<double, 7>{});
    mg.motionInitialize();
    const double tf = mg.traj_para[7];
    ASSERT_GT(tf, 0.0);
    std::array<double, 7> prev = kHome;
    double t = 0.0;
    bool done = false;
    int steps = 0;
    while (!done && steps < 100000)
    {
      done = mg.generateMotion(0.01);
      t += 0.01;
      ++steps;
      for (size_t i = 0; i < 7; ++i)
      {
        const double sign = goal[i] >= kHome[i] ? 1.0 : -1.0;
        EXPECT_GE(sign * (mg.q_current[i] - prev[i]), -1e-12) << "joint " << i << " moved backwards";
        EXPECT_LE(std::abs(mg.dq_current[i]), speed * kDqMax[i] + 1e-6);
      }
      prev = mg.q_current;
    }
    ASSERT_TRUE(done);
    EXPECT_NEAR(t, tf, 0.011);
    for (size_t i = 0; i < 7; ++i)
    {
      EXPECT_NEAR(mg.q_current[i], goal[i], 1e-9);
    }
  }
}

TEST(MotionGeneration, VariableStepGivesSameEndpoint)
{
  MotionGeneration mg(0.05, kHome, kGoals[1], std::array<double, 7>{});
  bool done = false;
  int k = 0;
  while (!done && k < 100000)
  {
    done = mg.generateMotion((k % 3 == 0) ? 0.013 : 0.007);  // jittery timer
    ++k;
  }
  ASSERT_TRUE(done);
  for (size_t i = 0; i < 7; ++i)
  {
    EXPECT_NEAR(mg.q_current[i], kGoals[1][i], 1e-9);
  }
}

// Regression: online replanning towards a temporary goal that is raised by small steps while the
// robot is moving (it cannot stop in time). The ROS 1 profile diverged (a joint spun off to
// hundreds of radians); positions must stay bounded and within the velocity limits.
TEST(MotionGeneration, OnlineGoalRaisedWhileMovingStaysBounded)
{
  const double speed = 0.05, dt = 0.01;
  const auto goal = kGoals[2];  // goal 9
  auto lerp = [&](double s) {
    std::array<double, 7> q;
    for (size_t i = 0; i < 7; ++i) q[i] = kHome[i] + s * (goal[i] - kHome[i]);
    return q;
  };
  MotionGeneration mg(speed, kHome, lerp(0.51), std::array<double, 7>{});
  const std::array<double, 3> raises{0.60, 0.6545, 1.0};
  size_t next = 0;
  bool done = false;
  for (int k = 0; k < 6000 && !(done && next == raises.size()); ++k)
  {
    // raise the temp goal every 0.3 s once moving, mimicking the coordinator
    if (k > 300 && next < raises.size() && k % 30 == 0)
    {
      mg.ReInitialize(speed, lerp(raises[next++]), 1.0);
    }
    done = mg.generateMotionOnline(dt);
    for (size_t i = 0; i < 7; ++i)
    {
      ASSERT_TRUE(std::isfinite(mg.q_current[i]));
      ASSERT_LE(std::abs(mg.dq_current[i]), 1.05 * speed * kDqMax[i] + 1e-6) << "joint " << i << " step " << k;
      ASSERT_LT(std::abs(mg.q_current[i] - kHome[i]), std::abs(goal[i] - kHome[i]) + 0.05) << "joint " << i;
    }
  }
  ASSERT_TRUE(done);
  for (size_t i = 0; i < 7; ++i)
  {
    EXPECT_NEAR(mg.q_current[i], goal[i], 1e-6);
  }
}
