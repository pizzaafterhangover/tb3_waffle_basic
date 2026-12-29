#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>

namespace
{
constexpr int kSteps = 10;  // presses from standstill to full speed

// Puts the terminal into single-key mode and restores it on exit, even after an error.
struct RawTerminal
{
  termios saved{};
  bool active = false;

  RawTerminal()
  {
    if (!isatty(STDIN_FILENO) || tcgetattr(STDIN_FILENO, &saved) != 0) {
      return;
    }
    termios raw = saved;
    // ISIG off: Ctrl+C arrives as a key, so we can send a stop before exiting.
    raw.c_lflag &= ~(ICANON | ECHO | ISIG);
    active = tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0;
  }

  ~RawTerminal()
  {
    if (active) {
      tcsetattr(STDIN_FILENO, TCSANOW, &saved);
    }
  }
};
}  // namespace

// Turns single key presses into velocity commands on /cmd_vel.
class Teleop : public rclcpp::Node
{
public:
  Teleop();

  // Returns false when the key means "quit".
  bool handle_key(char key);
  void publish();
  void stop();

private:
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_;
  double max_linear_;
  double max_angular_;
  double linear_ = 0.0;
  double angular_ = 0.0;
};

Teleop::Teleop()
: Node("teleop"),
  // Waffle Pi hardware limits.
  max_linear_(declare_parameter("max_linear", 0.26)),
  max_angular_(declare_parameter("max_angular", 1.82))
{
  pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
}

bool Teleop::handle_key(char key)
{
  const double lin_step = max_linear_ / kSteps;
  const double ang_step = max_angular_ / kSteps;

  switch (key) {
    case 'w': linear_ += lin_step; break;
    case 's': linear_ -= lin_step; break;
    case 'a': angular_ += ang_step; break;
    case 'd': angular_ -= ang_step; break;
    case ' ': linear_ = 0.0; angular_ = 0.0; break;
    case 'q':
    case 3:  // Ctrl+C
      return false;
    default: return true;
  }

  linear_ = std::clamp(linear_, -max_linear_, max_linear_);
  angular_ = std::clamp(angular_, -max_angular_, max_angular_);
  std::printf("\rlinear %+.2f m/s   angular %+.2f rad/s   ", linear_, angular_);
  std::fflush(stdout);
  return true;
}

void Teleop::publish()
{
  geometry_msgs::msg::TwistStamped msg;
  msg.header.stamp = now();
  msg.header.frame_id = "base_link";
  msg.twist.linear.x = linear_;
  msg.twist.angular.z = angular_;
  pub_->publish(msg);
}

void Teleop::stop()
{
  linear_ = 0.0;
  angular_ = 0.0;
  publish();
}

int main(int argc, char ** argv)
{
  // We handle Ctrl+C ourselves so the stop command still goes out.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  auto node = std::make_shared<Teleop>();

  {
    RawTerminal terminal;
    std::printf(
      "w/s  faster / slower (forward and back)\n"
      "a/d  turn left / right\n"
      "space  stop    q  quit\n");

    while (rclcpp::ok()) {
      pollfd pfd{STDIN_FILENO, POLLIN, 0};
      if (poll(&pfd, 1, 100) > 0) {
        char key;
        if (read(STDIN_FILENO, &key, 1) != 1 || !node->handle_key(key)) {
          break;
        }
      }
      // Publish every cycle, not just on key presses, so the robot keeps a fresh command.
      node->publish();
    }
  }

  node->stop();
  std::printf("\nstopped\n");
  rclcpp::shutdown();
  return 0;
}
