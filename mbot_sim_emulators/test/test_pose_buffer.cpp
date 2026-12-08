#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "mbot_sim_emulators/geometry.hpp"
#include "mbot_sim_emulators/pose_buffer.hpp"

using namespace mbot_sim_emulators;

namespace
{
constexpr int64_t kSecond = 1'000'000'000;
}  // namespace

TEST(Geometry, YawFromQuaternion)
{
  const double yaw = 2.5;
  EXPECT_NEAR(yawFromQuaternion(std::cos(yaw / 2), 0.0, 0.0, std::sin(yaw / 2)), yaw, 1e-12);
  EXPECT_NEAR(yawFromQuaternion(1.0, 0.0, 0.0, 0.0), 0.0, 1e-12);
}

TEST(Geometry, ComposeAppliesParentRotation)
{
  const Pose2D spawn{1.0, 2.0, kPi / 2};
  const Pose2D p = compose(spawn, {1.0, 0.0, 0.5});
  EXPECT_NEAR(p.x, 1.0, 1e-12);
  EXPECT_NEAR(p.y, 3.0, 1e-12);
  EXPECT_NEAR(p.yaw, kPi / 2 + 0.5, 1e-12);

  // Backward lidar mount 0.1 m ahead of the base at yaw 3.14.
  const Pose2D lidar = compose({0.0, 0.0, 0.0}, {0.1, 0.0, 3.14});
  EXPECT_NEAR(lidar.yaw, 3.14, 1e-12);
}

TEST(Geometry, InterpolationTakesShortestArc)
{
  const Pose2D a{0.0, 0.0, 3.0};
  const Pose2D b{1.0, -2.0, -3.0};  // 0.283 rad counter-clockwise from a
  const Pose2D mid = interpolate(a, b, 0.5);
  EXPECT_NEAR(mid.x, 0.5, 1e-12);
  EXPECT_NEAR(mid.y, -1.0, 1e-12);
  EXPECT_NEAR(std::abs(mid.yaw), kPi, 1e-12);

  const Pose2D quarter = interpolate(a, b, 0.25);
  EXPECT_NEAR(quarter.yaw, 3.0 + 0.25 * (kTwoPi - 6.0), 1e-12);

  const Pose2D back = interpolate(b, a, 0.25);
  EXPECT_NEAR(back.yaw, -3.0 - 0.25 * (kTwoPi - 6.0), 1e-12);
}

TEST(PoseBuffer, InterpolatesBetweenSamples)
{
  PoseBuffer buffer(2 * kSecond);
  EXPECT_FALSE(buffer.at(0).has_value());
  buffer.add(10 * kSecond, {0.0, 0.0, 0.0});
  buffer.add(10 * kSecond + 5'000'000, {0.01, 0.02, 0.1});

  const auto exact = buffer.at(10 * kSecond);
  ASSERT_TRUE(exact.has_value());
  EXPECT_DOUBLE_EQ(exact->x, 0.0);

  const auto p = buffer.at(10 * kSecond + 1'000'000);
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(p->x, 0.002, 1e-12);
  EXPECT_NEAR(p->y, 0.004, 1e-12);
  EXPECT_NEAR(p->yaw, 0.02, 1e-12);

  EXPECT_FALSE(buffer.at(10 * kSecond - 1).has_value());
  EXPECT_FALSE(buffer.at(10 * kSecond + 5'000'001).has_value());
  EXPECT_TRUE(buffer.covers(10 * kSecond, 10 * kSecond + 5'000'000));
  EXPECT_FALSE(buffer.covers(10 * kSecond, 10 * kSecond + 5'000'001));
}

TEST(PoseBuffer, YawWrapsAcrossPi)
{
  PoseBuffer buffer(2 * kSecond);
  buffer.add(0, {0.0, 0.0, kPi - 0.05});
  buffer.add(10'000'000, {0.0, 0.0, -kPi + 0.05});
  const auto p = buffer.at(5'000'000);
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(std::abs(p->yaw), kPi, 1e-12);
}

TEST(PoseBuffer, RejectsOutOfOrderAndTrimsWindow)
{
  PoseBuffer buffer(2 * kSecond);
  for (int i = 0; i <= 600; ++i) {  // 3 s at 200 Hz
    EXPECT_TRUE(buffer.add(i * 5'000'000LL, {i * 0.001, 0.0, 0.0}));
  }
  EXPECT_EQ(buffer.newestStamp(), 3 * kSecond);
  EXPECT_GE(buffer.oldestStamp(), kSecond);
  EXPECT_EQ(buffer.size(), 401u);

  EXPECT_FALSE(buffer.add(2 * kSecond, {}));
  EXPECT_TRUE(buffer.add(3 * kSecond, {9.0, 0.0, 0.0}));  // same stamp replaces
  EXPECT_EQ(buffer.size(), 401u);
  EXPECT_DOUBLE_EQ(buffer.at(3 * kSecond)->x, 9.0);
}
