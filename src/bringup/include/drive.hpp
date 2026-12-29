#pragma once

#include <dynamixel_sdk/dynamixel_sdk.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "odometry.hpp"

// Takes /cmd_vel, works out left and right wheel speeds from the wheel
// geometry, and sends the resulting motion to the OpenCR board over serial.
// The stock OpenCR firmware then drives the Dynamixel wheel motors.
// Reads the wheel positions and the IMU heading back and publishes /odom and the odom -> base_footprint TF.
// At startup it brings the manipulator to the home pose, raising the wrist (joint4) first;
// on exit it folds the arm to the rest pose and turns the arm torque off.
class Drive : public rclcpp::Node
{
public:
  Drive();
  ~Drive() override;

private:
  void on_cmd_vel(const geometry_msgs::msg::TwistStamped & msg);
  bool send_velocity(double linear, double angular);
  void send_heartbeat();
  void publish_odometry();
  bool write(uint16_t address, uint16_t length, uint8_t * data);

  using Joints = std::array<double, 4>;  // joint1..joint4 [rad]
  static Joints to_joints(const std::vector<double> & values, const std::string & name);
  void start_arm(const std::vector<double> & home, double lift_pitch);
  void park_arm();
  bool move_arm(const Joints & goal);
  bool read_joints(Joints & q);
  bool write_joints(const Joints & q);

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr odom_timer_;

  dynamixel::PortHandler * port_ = nullptr;
  dynamixel::PacketHandler * packet_ = nullptr;
  uint8_t opencr_id_;
  uint8_t heartbeat_ = 0;

  // Steady clock: a jump of the wall clock must not delay the stop.
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  rclcpp::Time last_cmd_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_odom_{0, 0, RCL_STEADY_TIME};
  bool moving_ = false;

  double wheel_separation_;  // distance between the two wheel centers [m]
  double wheel_radius_;      // [m]
  double max_wheel_speed_;   // [rad/s]
  double cmd_timeout_;       // [s]
  Odometry odom_;

  Joints arm_offset_{};  // motor angle at the URDF zero [rad]
  Joints arm_home_{};
  Joints arm_rest_{};
  bool arm_on_ = false;  // torque on and at home: fold on exit
};
