#pragma once

#include <cmath>
#include <cstdint>

// Position on the floor: distance from the wheel encoders, rotation from the IMU.
// The wheels slip in turns (LogiCat measured the body turning only 86-93 % of what the
// wheels say), so they set the rotation only when the IMU reading is unusable.
struct Odometry
{
  Odometry(double separation, double radius)
  : wheel_separation(separation), wheel_radius(radius) {}

  double wheel_separation;  // [m]
  double wheel_radius;      // [m]
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double linear = 0.0;   // [m/s]
  double angular = 0.0;  // [rad/s]

  void update(int32_t left, int32_t right, double imu_yaw, double dt)
  {
    constexpr double kRadiansPerTick = 2.0 * M_PI / 4096.0;
    // Unsigned subtraction, so the counters may wrap around.
    const auto step = [&](int32_t now, int32_t before) {
        return static_cast<int32_t>(static_cast<uint32_t>(now) - static_cast<uint32_t>(before)) *
               kRadiansPerTick * wheel_radius;
      };
    const double l = step(left, left_);
    const double r = step(right, right_);
    const double imu_turn = std::remainder(imu_yaw - imu_yaw_, 2.0 * M_PI);
    left_ = left;
    right_ = right;
    imu_yaw_ = imu_yaw;
    // The first reading only sets the start. A step beyond 1 m/s is no real motion
    // (top speed is 0.26 m/s): the counters were reset, so start again from here.
    if (!started_ || dt <= 0.0 || std::fmax(std::abs(l), std::abs(r)) > 1.0 * dt) {
      started_ = true;
      linear = angular = 0.0;
      return;
    }
    const double distance = (l + r) / 2.0;

    // Parked: hold the heading, so IMU drift does not turn a standing robot.
    // The delay lets the IMU, which lags the wheels a little, finish the last turn.
    still_time_ = l == 0.0 && r == 0.0 ? still_time_ + dt : 0.0;
    double turn = still_time_ > 0.3 ? 0.0 : imu_turn;
    // NaN or faster than 5 rad/s (top speed is 1.82): not a real reading.
    if (!(std::abs(turn) <= 5.0 * dt)) {
      turn = (r - l) / wheel_separation;
    }
    x += distance * std::cos(yaw + turn / 2.0);
    y += distance * std::sin(yaw + turn / 2.0);
    yaw += turn;
    linear = distance / dt;
    angular = turn / dt;
  }

private:
  int32_t left_ = 0;
  int32_t right_ = 0;
  double imu_yaw_ = 0.0;
  double still_time_ = 0.0;  // [s]
  bool started_ = false;
};
