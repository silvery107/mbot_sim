#include <gtest/gtest.h>

#include <cmath>

#include "mbot_sim_emulators/geometry.hpp"
#include "mbot_sim_emulators/kinematics.hpp"

using namespace mbot_sim_emulators;

namespace
{
const DiffDriveGeometry kNominal{0.04183, 0.085};
constexpr int kTicksPerRev = 3744;
}  // namespace

TEST(WrapAngle, StaysInHalfOpenInterval)
{
  EXPECT_DOUBLE_EQ(wrapAngle(0.0), 0.0);
  EXPECT_DOUBLE_EQ(wrapAngle(kPi), kPi);
  EXPECT_DOUBLE_EQ(wrapAngle(-kPi), kPi);
  EXPECT_NEAR(wrapAngle(1.5 * kPi), -0.5 * kPi, 1e-12);
  EXPECT_NEAR(wrapAngle(-1.5 * kPi), 0.5 * kPi, 1e-12);
  EXPECT_NEAR(wrapAngle(7.0 * kTwoPi + 0.25), 0.25, 1e-9);
}

TEST(Kinematics, ForwardMotionMirrorsRightWheel)
{
  const WheelSpeeds w = inverseKinematics({0.3, 0.0}, kNominal);
  EXPECT_GT(w.left, 0.0);
  EXPECT_LT(w.right, 0.0);
  EXPECT_NEAR(w.left, 0.3 / kNominal.wheel_radius, 1e-12);
  EXPECT_NEAR(w.right, -0.3 / kNominal.wheel_radius, 1e-12);
}

TEST(Kinematics, CounterClockwiseTurnSpinsBothWheelsNegative)
{
  const WheelSpeeds w = inverseKinematics({0.0, 1.0}, kNominal);
  const double expected = -kNominal.base_radius / kNominal.wheel_radius;
  EXPECT_NEAR(w.left, expected, 1e-12);
  EXPECT_NEAR(w.right, expected, 1e-12);
}

TEST(Kinematics, ForwardKinematicsSigns)
{
  const BodyTwist forward = forwardKinematics({10.0, -10.0}, kNominal);
  EXPECT_NEAR(forward.vx, 10.0 * kNominal.wheel_radius, 1e-12);
  EXPECT_NEAR(forward.wz, 0.0, 1e-12);

  const BodyTwist ccw = forwardKinematics({-5.0, -5.0}, kNominal);
  EXPECT_NEAR(ccw.vx, 0.0, 1e-12);
  EXPECT_GT(ccw.wz, 0.0);
}

TEST(Kinematics, RoundTrip)
{
  for (const BodyTwist twist : {BodyTwist{0.25, 0.0}, BodyTwist{0.0, -2.0},
      BodyTwist{-0.1, 0.7}, BodyTwist{0.4, -1.3}})
  {
    const BodyTwist back = forwardKinematics(inverseKinematics(twist, kNominal), kNominal);
    EXPECT_NEAR(back.vx, twist.vx, 1e-12);
    EXPECT_NEAR(back.wz, twist.wz, 1e-12);
  }
  const WheelSpeeds wheels{3.0, -7.5};
  const WheelSpeeds back = inverseKinematics(forwardKinematics(wheels, kNominal), kNominal);
  EXPECT_NEAR(back.left, wheels.left, 1e-12);
  EXPECT_NEAR(back.right, wheels.right, 1e-12);
}

TEST(Encoders, FloorQuantization)
{
  const double tick = kTwoPi / kTicksPerRev;
  EXPECT_EQ(angleToTicks(0.0, kTicksPerRev), 0);
  EXPECT_EQ(angleToTicks(0.999 * tick, kTicksPerRev), 0);
  EXPECT_EQ(angleToTicks(1.001 * tick, kTicksPerRev), 1);
  EXPECT_EQ(angleToTicks(-0.001 * tick, kTicksPerRev), -1);
  EXPECT_EQ(angleToTicks(kTwoPi + 0.5 * tick, kTicksPerRev), kTicksPerRev);
}

TEST(Encoders, RightTicksDecreaseWhenDrivingForward)
{
  // Driving forward turns both Gazebo wheel joints positive by one revolution.
  const EncoderTicks ticks = encoderTicksFromJoints(kTwoPi + 1e-6, kTwoPi + 1e-6, kTicksPerRev);
  EXPECT_EQ(ticks.left, kTicksPerRev);
  EXPECT_EQ(ticks.right, -kTicksPerRev - 1);

  const WheelSpeeds w = wheelSpeedsFromTicks({kTicksPerRev, -kTicksPerRev}, 2.0, kTicksPerRev);
  EXPECT_NEAR(w.left, kPi, 1e-12);
  EXPECT_NEAR(w.right, -kPi, 1e-12);
  const BodyTwist twist = forwardKinematics(w, kNominal);
  EXPECT_NEAR(twist.vx, kPi * kNominal.wheel_radius, 1e-12);
  EXPECT_NEAR(twist.wz, 0.0, 1e-12);

  EXPECT_DOUBLE_EQ(wheelSpeedsFromTicks({5, 5}, 0.0, kTicksPerRev).left, 0.0);
}

TEST(Odometry, FirmwareForwardEulerStep)
{
  Odometry2D odom;
  odom.theta = 0.5;
  odom.integrate({0.2, 1.0}, 0.01);
  // Position uses the heading before the update.
  EXPECT_NEAR(odom.x, 0.2 * 0.01 * std::cos(0.5), 1e-15);
  EXPECT_NEAR(odom.y, 0.2 * 0.01 * std::sin(0.5), 1e-15);
  EXPECT_NEAR(odom.theta, 0.51, 1e-15);
}

TEST(Odometry, StraightLineAndWrap)
{
  Odometry2D odom;
  for (int i = 0; i < 100; ++i) {
    odom.integrate({0.5, 0.0}, 0.01);
  }
  EXPECT_NEAR(odom.x, 0.5, 1e-12);
  EXPECT_NEAR(odom.y, 0.0, 1e-12);

  odom.reset();
  for (int i = 0; i < 300; ++i) {
    odom.integrate({0.0, kPi}, 0.01);  // 1.5 turns
  }
  EXPECT_NEAR(std::abs(odom.theta), kPi, 1e-9);
  EXPECT_GT(odom.theta, -kPi);
  EXPECT_LE(odom.theta, kPi);
}

TEST(Odometry, ArcMatchesAnalyticCircle)
{
  // vx = 0.2 m/s, wz = 0.5 rad/s for pi/wz seconds: half circle of radius 0.4 m.
  Odometry2D odom;
  const double dt = 1e-4;
  const int steps = static_cast<int>(std::round(kPi / 0.5 / dt));
  for (int i = 0; i < steps; ++i) {
    odom.integrate({0.2, 0.5}, dt);
  }
  EXPECT_NEAR(odom.x, 0.0, 1e-3);
  EXPECT_NEAR(odom.y, 0.8, 1e-3);
  EXPECT_NEAR(std::abs(odom.theta), kPi, 1e-3);
}

TEST(FirstOrderLag, StepResponseAndDiscretisation)
{
  // One time constant reaches 1 - 1/e of the step.
  double coarse = firstOrderLag(0.0, 1.0, 0.1, 0.1);
  EXPECT_NEAR(coarse, 1.0 - std::exp(-1.0), 1e-12);

  double fine = 0.0;
  for (int i = 0; i < 10; ++i) {
    fine = firstOrderLag(fine, 1.0, 0.01, 0.1);
  }
  EXPECT_NEAR(fine, coarse, 1e-12);
  EXPECT_DOUBLE_EQ(firstOrderLag(0.3, 2.0, 0.01, 0.0), 2.0);
}

TEST(RateDivider, AverageRate)
{
  const auto count = [](double rate, double loop, int ticks) {
      RateDivider divider(rate, loop);
      int n = 0;
      for (int i = 0; i < ticks; ++i) {
        n += divider.tick() ? 1 : 0;
      }
      return n;
    };
  EXPECT_EQ(count(25.0, 100.0, 1000), 250);
  EXPECT_EQ(count(50.0, 100.0, 1000), 500);
  EXPECT_EQ(count(100.0, 100.0, 1000), 1000);
  EXPECT_EQ(count(5.0, 100.0, 1000), 50);
  EXPECT_EQ(count(30.0, 100.0, 1000), 300);
  EXPECT_EQ(count(500.0, 100.0, 1000), 1000);

  RateDivider every_fourth(25.0, 100.0);
  EXPECT_FALSE(every_fourth.tick());
  EXPECT_FALSE(every_fourth.tick());
  EXPECT_FALSE(every_fourth.tick());
  EXPECT_TRUE(every_fourth.tick());
}
