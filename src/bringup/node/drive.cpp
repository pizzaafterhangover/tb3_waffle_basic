#include "drive.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <thread>

namespace
{
// Stock TurtleBot3 OpenCR firmware control table.
constexpr uint16_t kAddrHeartbeat = 19;      // 1 byte; firmware stops the motors if it goes quiet
// Read in one go: 4 x float IMU orientation w,x,y,z at 96 ... 2 x int32 wheel ticks left,right at 136.
constexpr uint16_t kAddrOrientation = 96;
constexpr uint16_t kAddrWheelPosition = 136;
constexpr uint16_t kAddrTorqueEnable = 149;  // 1 byte
constexpr uint16_t kAddrCmdVelocity = 150;   // 6 x int32: linear x,y,z, angular x,y,z
constexpr uint16_t kCmdVelocityLength = 24;

// Manipulator, turtlebot3_manipulation OpenCR firmware (same table as LogiCat_ws). Each block is
// 4 x int32 for joint1..joint4; a goal block takes effect when 1 is written to its "apply" byte.
constexpr uint16_t kAddrJointTorque = 199;       // 1 byte, all four joints together
constexpr uint16_t kAddrJointGoal = 200;
constexpr uint16_t kAddrJointGoalApply = 220;
constexpr uint16_t kAddrJointPresent = 224;
constexpr uint16_t kAddrJointProfileAcc = 284;
constexpr uint16_t kAddrJointProfileAccApply = 304;
constexpr uint16_t kAddrJointProfileVel = 308;
constexpr uint16_t kAddrJointProfileVelApply = 328;
constexpr double kTicksPerRad = 2048.0 / M_PI;   // 4096 ticks per turn, 2048 = 0 rad
// Command limits of the arm joints, URDF angles (LogiCat_ws "team" robot: measured motor range and
// the OpenManipulator-X limits overlap). joint2 down to -0.68 pi: without torque the arm settles at
// -2.09, and a tighter limit would make it jump when the torque comes on.
constexpr double kJointMin[4] = {-1.52, -0.68 * M_PI, -1.08, -0.567};
constexpr double kJointMax[4] = {1.52, 1.57, 0.5 * M_PI, 2.083};

void put_raw(uint8_t * out, int32_t value)
{
  const auto v = static_cast<uint32_t>(value);
  for (int i = 0; i < 4; ++i) {
    out[i] = static_cast<uint8_t>(v >> (8 * i));
  }
}

// Velocities go to the firmware as int32 in hundredths (cm/s, 0.01 rad/s), little endian.
void put_int32(uint8_t * out, double value)
{
  put_raw(out, static_cast<int32_t>(std::lround(value * 100.0)));
}
}  // namespace

Drive::Drive()
: Node("drive"),
  opencr_id_(static_cast<uint8_t>(declare_parameter("opencr_id", 200))),
  // Waffle Pi defaults.
  wheel_separation_(declare_parameter("wheel_separation", 0.287)),
  wheel_radius_(declare_parameter("wheel_radius", 0.033)),
  // 0.26 m/s top speed / 0.033 m radius.
  max_wheel_speed_(declare_parameter("max_wheel_speed", 7.88)),
  cmd_timeout_(declare_parameter("cmd_timeout", 0.5)),
  odom_{wheel_separation_, wheel_radius_}
{
  if (wheel_separation_ <= 0.0 || wheel_radius_ <= 0.0 || max_wheel_speed_ <= 0.0) {
    throw std::invalid_argument("wheel_separation, wheel_radius and max_wheel_speed must be > 0");
  }

  const auto port = declare_parameter("port", std::string("/dev/ttyACM0"));
  const auto baud = declare_parameter("baud_rate", 1000000);

  port_ = dynamixel::PortHandler::getPortHandler(port.c_str());
  packet_ = dynamixel::PacketHandler::getPacketHandler(2.0);
  if (!port_->openPort()) {
    throw std::runtime_error(
      "cannot open " + port + " (OpenCR plugged in? user in the dialout group? "
      "turtlebot3_node already using it?)");
  }
  if (!port_->setBaudRate(static_cast<int>(baud))) {
    throw std::runtime_error("cannot set baud rate " + std::to_string(baud) + " on " + port);
  }

  uint8_t on = 1;
  if (!write(kAddrTorqueEnable, 1, &on)) {
    throw std::runtime_error("OpenCR did not answer (wrong port, ID or firmware?)");
  }
  RCLCPP_INFO(get_logger(), "connected to OpenCR on %s", port.c_str());

  // Home = MoveIt's "home" state (turtlebot3_manipulation_moveit_config srdf). arm:=false for a robot without the arm.
  if (declare_parameter("arm", true)) {
    // Motor angle at each URDF zero (LogiCat_ws "team" robot): joint1 motor mounted turned 90 deg,
    // joint4 horn one bolt hole (42 deg) off. Without it joint1 "forward" points 90 deg to the right.
    const auto offsets = declare_parameter("arm_offsets", std::vector<double>{M_PI / 2, 0.0, 0.0, -0.733});
    if (offsets.size() != 4) {
      throw std::invalid_argument("arm_offsets needs 4 values (joint1..joint4)");
    }
    std::copy(offsets.begin(), offsets.end(), arm_offset_.begin());
    // Rest = folded just above where the arm settles without torque (LogiCat_ws).
    arm_rest_ = to_joints(declare_parameter("arm_rest", std::vector<double>{0.0, -2.05, 1.50, 0.62}), "arm_rest");
    start_arm(
      declare_parameter("arm_home", std::vector<double>{0.0, -1.0, 0.7, 0.3}),
      declare_parameter("arm_lift_pitch", -0.349));
  }

  pub_ = create_publisher<sensor_msgs::msg::JointState>("wheel_cmd", 10);
  sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
    "cmd_vel", 10,
    [this](const geometry_msgs::msg::TwistStamped & msg) {on_cmd_vel(msg);});
  heartbeat_timer_ = create_wall_timer(
    std::chrono::milliseconds(100), [this] {send_heartbeat();});

  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
  tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  // 20 ms: the firmware refreshes these values no faster than this.
  odom_timer_ = create_wall_timer(
    std::chrono::milliseconds(20), [this] {publish_odometry();});
}

Drive::~Drive()
{
  if (port_ != nullptr) {
    send_velocity(0.0, 0.0);  // never leave the robot rolling
    if (arm_on_) {
      park_arm();
    }
    port_->closePort();
  }
}

void Drive::on_cmd_vel(const geometry_msgs::msg::TwistStamped & msg)
{
  const double v = msg.twist.linear.x;   // forward [m/s]
  const double w = msg.twist.angular.z;  // turning, left positive [rad/s]

  // Each wheel's ground speed is v, plus or minus the turn at half the track width.
  // Dividing by the radius gives how fast the wheel spins.
  double left = (v - w * wheel_separation_ / 2.0) / wheel_radius_;
  double right = (v + w * wheel_separation_ / 2.0) / wheel_radius_;

  // Too fast: scale both wheels down together so the robot still follows the same curve.
  const double peak = std::max(std::abs(left), std::abs(right));
  if (peak > max_wheel_speed_) {
    left *= max_wheel_speed_ / peak;
    right *= max_wheel_speed_ / peak;
  }

  sensor_msgs::msg::JointState out;
  out.header.stamp = now();
  // Names match the joints in urdf/URDF/turtlebot3_waffle_pi.urdf.
  out.name = {"wheel_left_joint", "wheel_right_joint"};
  out.velocity = {left, right};
  pub_->publish(out);

  last_cmd_ = steady_.now();
  moving_ = left != 0.0 || right != 0.0;

  // The firmware takes body velocity, not wheel speeds, so convert the
  // (possibly scaled) wheel speeds back before sending.
  send_velocity(
    (left + right) / 2.0 * wheel_radius_,
    (right - left) * wheel_radius_ / wheel_separation_);
}

bool Drive::send_velocity(double linear, double angular)
{
  uint8_t data[kCmdVelocityLength] = {};
  put_int32(&data[0], linear);
  put_int32(&data[20], angular);
  return write(kAddrCmdVelocity, kCmdVelocityLength, data);
}

void Drive::send_heartbeat()
{
  // The heartbeat keeps the firmware driving at the last speed, so stop here
  // when the sender (teleop, Nav2) goes quiet. Retried until the stop gets through.
  if (moving_ && (steady_.now() - last_cmd_).seconds() > cmd_timeout_) {
    RCLCPP_WARN(get_logger(), "no cmd_vel for %.1f s, stopping", cmd_timeout_);
    moving_ = !send_velocity(0.0, 0.0);
  }
  write(kAddrHeartbeat, 1, &heartbeat_);
  ++heartbeat_;
}

void Drive::publish_odometry()
{
  uint8_t data[kAddrWheelPosition - kAddrOrientation + 8] = {};
  uint8_t error = 0;
  const int result = packet_->readTxRx(
    port_, opencr_id_, kAddrOrientation, sizeof(data), data, &error);
  const auto stamp = now();
  if (result != COMM_SUCCESS || error != 0) {
    // Nothing is lost: the next good reading includes the distance missed here.
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000, "OpenCR odometry read failed: %s",
      result != COMM_SUCCESS ?
      packet_->getTxRxResult(result) : packet_->getRxPacketError(error));
    return;
  }
  // The OpenCR, the Pi and the PC are all little endian.
  float q[4];  // w, x, y, z
  int32_t ticks[2];
  std::memcpy(q, data, sizeof(q));
  std::memcpy(ticks, data + kAddrWheelPosition - kAddrOrientation, sizeof(ticks));
  const double imu_yaw = std::atan2(
    2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));

  const auto steady_now = steady_.now();
  odom_.update(ticks[0], ticks[1], imu_yaw, (steady_now - last_odom_).seconds());
  last_odom_ = steady_now;

  nav_msgs::msg::Odometry msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = "odom";
  msg.child_frame_id = "base_footprint";
  msg.pose.pose.position.x = odom_.x;
  msg.pose.pose.position.y = odom_.y;
  msg.pose.pose.orientation.z = std::sin(odom_.yaw / 2.0);
  msg.pose.pose.orientation.w = std::cos(odom_.yaw / 2.0);
  msg.twist.twist.linear.x = odom_.linear;
  msg.twist.twist.angular.z = odom_.angular;
  odom_pub_->publish(msg);

  geometry_msgs::msg::TransformStamped tf;
  tf.header = msg.header;
  tf.child_frame_id = msg.child_frame_id;
  tf.transform.translation.x = odom_.x;
  tf.transform.translation.y = odom_.y;
  tf.transform.rotation = msg.pose.pose.orientation;
  tf_->sendTransform(tf);
}

Drive::Joints Drive::to_joints(const std::vector<double> & values, const std::string & name)
{
  if (values.size() != 4) {
    throw std::invalid_argument(name + " needs 4 values (joint1..joint4)");
  }
  Joints q;
  for (size_t i = 0; i < 4; ++i) {
    if (values[i] < kJointMin[i] || values[i] > kJointMax[i]) {
      throw std::invalid_argument(name + " joint" + std::to_string(i + 1) + " is outside its limits");
    }
    q[i] = values[i];
  }
  return q;
}

void Drive::start_arm(const std::vector<double> & home_param, double lift_pitch)
{
  const Joints home = to_joints(home_param, "arm_home");
  arm_home_ = home;

  Joints q;
  if (!read_joints(q)) {
    throw std::runtime_error("cannot read the arm joints (firmware without the arm? use arm:=false)");
  }
  // Goals = where the arm is now, so turning the torque on does not make it jump.
  uint8_t data[16];
  uint8_t on = 1;
  for (int i = 0; i < 4; ++i) {put_raw(&data[4 * i], 7);}    // profile acceleration, ~2.6 rad/s^2
  bool ok = write_joints(q) && write(kAddrJointProfileAcc, 16, data) &&
    write(kAddrJointProfileAccApply, 1, &on);
  for (int i = 0; i < 4; ++i) {put_raw(&data[4 * i], 80);}   // profile velocity, ~1.9 rad/s
  ok = ok && write(kAddrJointProfileVel, 16, data) && write(kAddrJointProfileVelApply, 1, &on) &&
    write(kAddrJointTorque, 1, &on);

  // Straight to home, the wrist hits the robot's body. So: raise joint4 until the tool points
  // lift_pitch (joint2+3+4), move joints 1-3 with joint4 keeping that pitch, then lower joint4.
  const auto wrist = [lift_pitch](double j2, double j3) {
      return std::clamp(lift_pitch - j2 - j3, kJointMin[3], kJointMax[3]);
    };
  const Joints lift{q[0], q[1], q[2], wrist(q[1], q[2])};
  const Joints over{home[0], home[1], home[2], wrist(home[1], home[2])};
  RCLCPP_INFO(
    get_logger(), "moving the arm home, tool raised to %.0f deg first (joint4 %.2f -> %.2f -> %.2f)",
    lift_pitch * 180.0 / M_PI, lift[3], over[3], home[3]);
  if (!ok || !move_arm(lift) || !move_arm(over) || !move_arm(home)) {
    uint8_t off = 0;
    write(kAddrJointTorque, 1, &off);
    throw std::runtime_error("lost the OpenCR while moving the arm home");
  }
  arm_on_ = true;
  RCLCPP_INFO(get_logger(), "arm at home");
}

void Drive::park_arm()
{
  // Fold before the torque goes off so the arm does not drop. Through home first, like LogiCat_ws:
  // the straight home -> rest path clears the base and the LiDAR.
  RCLCPP_INFO(get_logger(), "folding the arm to the rest pose");
  Joints q;
  bool ok = read_joints(q);
  double from_home = 0.0, from_rest = 0.0;
  for (size_t i = 0; ok && i < 4; ++i) {
    from_home = std::max(from_home, std::abs(q[i] - arm_home_[i]));
    from_rest = std::max(from_rest, std::abs(q[i] - arm_rest_[i]));
  }
  if (ok && from_home > 0.05 && from_rest > 0.05) {
    ok = move_arm(arm_home_);
  }
  if (!ok || !move_arm(arm_rest_)) {
    RCLCPP_WARN(get_logger(), "could not fold the arm; releasing torque where it is");
  }
  uint8_t off = 0;
  write(kAddrJointTorque, 1, &off);
}

bool Drive::move_arm(const Joints & goal)
{
  // Stream a cosine-eased path (same as LogiCat_ws) so the speed does not depend on the servo profile.
  // The firmware ignores joint goals unless heartbeats keep coming, so send one every step.
  constexpr double kAverageSpeed = 0.6;  // rad/s for the joint that moves furthest
  constexpr auto kStep = std::chrono::milliseconds(50);
  for (int i = 0; i < 3; ++i) {
    send_heartbeat();
    std::this_thread::sleep_for(kStep);
  }
  Joints start;
  if (!read_joints(start)) {
    return false;
  }
  double span = 0.0;
  for (size_t i = 0; i < 4; ++i) {
    span = std::max(span, std::abs(goal[i] - start[i]));
  }
  const double duration = std::max(1.0, span / kAverageSpeed);
  const auto t0 = std::chrono::steady_clock::now();
  for (double s = 0.0; s < 1.0; ) {
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    s = t >= duration ? 1.0 : 0.5 - 0.5 * std::cos(M_PI * t / duration);
    Joints q;
    for (size_t i = 0; i < 4; ++i) {
      q[i] = start[i] + (goal[i] - start[i]) * s;
    }
    send_heartbeat();
    if (!write_joints(q)) {
      return false;
    }
    std::this_thread::sleep_for(kStep);
  }
  // Let the servos catch up with the last goal (up to 1 s).
  Joints q;
  for (int k = 0; k < 20; ++k) {
    send_heartbeat();
    if (!read_joints(q)) {
      return false;
    }
    double error = 0.0;
    for (size_t i = 0; i < 4; ++i) {
      error = std::max(error, std::abs(q[i] - goal[i]));
    }
    if (error < 0.05) {
      return true;
    }
    std::this_thread::sleep_for(kStep);
  }
  RCLCPP_WARN(
    get_logger(), "arm stopped short: q - goal = [%.2f, %.2f, %.2f, %.2f] rad",
    q[0] - goal[0], q[1] - goal[1], q[2] - goal[2], q[3] - goal[3]);
  return true;
}

bool Drive::read_joints(Joints & q)
{
  uint8_t data[16] = {};
  uint8_t error = 0;
  const int result = packet_->readTxRx(port_, opencr_id_, kAddrJointPresent, 16, data, &error);
  if (result != COMM_SUCCESS || error != 0) {
    return false;
  }
  for (size_t i = 0; i < 4; ++i) {
    int32_t tick;
    std::memcpy(&tick, data + 4 * i, 4);
    q[i] = (tick - 2048) / kTicksPerRad - arm_offset_[i];
  }
  return true;
}

bool Drive::write_joints(const Joints & q)
{
  uint8_t data[16];
  for (size_t i = 0; i < 4; ++i) {
    const double rad = std::clamp(q[i], kJointMin[i], kJointMax[i]);
    put_raw(&data[4 * i], static_cast<int32_t>(std::lround((rad + arm_offset_[i]) * kTicksPerRad)) + 2048);
  }
  uint8_t apply = 1;
  return write(kAddrJointGoal, 16, data) && write(kAddrJointGoalApply, 1, &apply);
}

bool Drive::write(uint16_t address, uint16_t length, uint8_t * data)
{
  uint8_t error = 0;
  const int result = packet_->writeTxRx(port_, opencr_id_, address, length, data, &error);
  if (result != COMM_SUCCESS) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000, "OpenCR write to %u failed: %s",
      address, packet_->getTxRxResult(result));
    return false;
  }
  if (error != 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000, "OpenCR rejected write to %u: %s",
      address, packet_->getRxPacketError(error));
    return false;
  }
  return true;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Drive>());
  rclcpp::shutdown();
  return 0;
}
