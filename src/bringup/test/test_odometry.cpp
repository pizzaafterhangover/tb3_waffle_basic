#include "odometry.hpp"

#include <gtest/gtest.h>

constexpr double kTicksPerMeter = 4096.0 / (2.0 * M_PI * 0.033);
constexpr double kDt = 0.02;

struct Robot
{
  Odometry odom{0.287, 0.033};
  // Starts just below the int32 limit, so the counters wrap during the test.
  double left = INT32_MAX - 100.0;
  double right = left;
  double imu = 3.0;  // the IMU's zero is arbitrary, and it wraps too

  Robot() {step(0.0, 0.0, 0.0);}

  void step(double l, double r, double turn)
  {
    left += l * kTicksPerMeter;
    right += r * kTicksPerMeter;
    imu = std::remainder(imu + turn, 2.0 * M_PI);
    const auto wrap = [](double t) {return static_cast<int32_t>(static_cast<uint32_t>(std::llround(t)));};
    odom.update(wrap(left), wrap(right), imu, kDt);
  }
};

TEST(Odometry, DistanceFromWheelsRotationFromImu)
{
  Robot robot;
  for (int i = 0; i < 500; ++i) {robot.step(0.002, 0.002, 0.0);}
  EXPECT_NEAR(robot.odom.x, 1.0, 0.001);
  EXPECT_NEAR(robot.odom.linear, 0.1, 0.01);

  // The wheels claim more than the body turns: the IMU wins.
  const double wheel = M_PI / 2 / 0.86 * 0.287 / 2;
  for (int i = 0; i < 200; ++i) {robot.step(-wheel / 200, wheel / 200, M_PI / 2 / 200);}
  EXPECT_NEAR(robot.odom.yaw, M_PI / 2, 0.001);
  for (int i = 0; i < 500; ++i) {robot.step(0.002, 0.002, 0.0);}
  EXPECT_NEAR(robot.odom.y, 1.0, 0.002);
}

TEST(Odometry, ParkedRobotIgnoresImuDrift)
{
  Robot robot;
  for (int i = 0; i < 1000; ++i) {robot.step(0.0, 0.0, 0.0006);}  // 1.7 deg/s
  EXPECT_LT(std::abs(robot.odom.yaw), 0.02);
}

TEST(Odometry, BadImuFallsBackToWheels)
{
  Robot robot;
  robot.imu = NAN;
  for (int i = 0; i < 100; ++i) {robot.step(-0.001, 0.001, 0.0);}
  EXPECT_NEAR(robot.odom.yaw, 100 * 0.002 / 0.287, 0.01);
}

TEST(Odometry, IgnoresCounterReset)
{
  Odometry odom{0.287, 0.033};
  odom.update(500000, 500000, 0.0, kDt);
  odom.update(0, 0, 0.0, kDt);
  EXPECT_DOUBLE_EQ(odom.x, 0.0);
  odom.update(10, 10, 0.0, kDt);
  EXPECT_GT(odom.x, 0.0);
}
