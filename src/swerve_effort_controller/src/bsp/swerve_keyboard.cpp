#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <system_error>

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

namespace
{

using Twist = geometry_msgs::msg::Twist;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

constexpr double radians_per_degree = 3.14159265358979323846 / 180.0;
constexpr auto publish_period = 50ms;
volatile std::sig_atomic_t stop_requested = 0;

struct KeyboardSteps
{
  double linear;
  double angular;
  double heading;
};

void request_stop(int)
{
  stop_requested = 1;
}

class TerminalMode
{
public:
  TerminalMode()
  {
    if (!isatty(STDIN_FILENO)) {
      throw std::runtime_error("请在终端里运行 swerve_keyboard");
    }
    if (tcgetattr(STDIN_FILENO, &original_) < 0) {
      throw std::system_error(errno, std::generic_category(), "tcgetattr");
    }

    termios settings = original_;
    settings.c_lflag &= ~(ICANON | ECHO);
    settings.c_cc[VMIN] = 1;
    settings.c_cc[VTIME] = 0;
    if (tcsetattr(STDIN_FILENO, TCSANOW, &settings) < 0) {
      throw std::system_error(errno, std::generic_category(), "tcsetattr");
    }
  }

  ~TerminalMode()
  {
    tcsetattr(STDIN_FILENO, TCSANOW, &original_);
  }

  TerminalMode(const TerminalMode &) = delete;
  TerminalMode & operator=(const TerminalMode &) = delete;

private:
  termios original_{};
};

// 速度和车头偏角按键各自调整对应的指令。
bool apply_key(
  char key, const KeyboardSteps & steps, Twist & command, std_msgs::msg::Float64 & heading_offset)
{
  const Twist previous = command;
  switch (key) {
    case '1':
      command.linear.x += steps.linear;
      break;
    case '2':
      command.linear.x -= steps.linear;
      break;
    case '3':
      command.linear.y += steps.linear;
      break;
    case '4':
      command.linear.y -= steps.linear;
      break;
    case '5':
      command.angular.z += steps.angular;
      break;
    case '6':
      command.angular.z -= steps.angular;
      break;
    case '7':
      heading_offset.data += steps.heading;
      return true;
    case '8':
      heading_offset.data -= steps.heading;
      return true;
    case '0':
      command = Twist{};
      break;
    default:
      return false;
  }
  return command.linear.x != previous.linear.x || command.linear.y != previous.linear.y ||
         command.angular.z != previous.angular.z;
}

void run_keyboard()
{
  const TerminalMode terminal;
  auto node = rclcpp::Node::make_shared("swerve_keyboard");
  // -----------------------------------Custom--------------------
  // 可通过 ROS 参数指定控制器话题和每次按键的步长。
  const auto topic = node->declare_parameter<std::string>("cmd_vel_topic", "/swerve_effort/cmd_vel");
  const auto heading_topic = node->declare_parameter<std::string>(
    "heading_offset_topic", "/dual_yaw/heading_offset");
  const KeyboardSteps steps{
    node->declare_parameter<double>("linear_step", 0.5),
    node->declare_parameter<double>("angular_step", 0.5),
    node->declare_parameter<double>("heading_step_deg", 5.0) * radians_per_degree};
  if (!std::isfinite(steps.linear) || !std::isfinite(steps.angular) ||
    !std::isfinite(steps.heading) || steps.linear < 0.0 || steps.angular < 0.0 || steps.heading < 0.0)
  {
    throw std::invalid_argument("Keyboard increments must be finite and non-negative");
  }
  auto publisher = node->create_publisher<Twist>(topic, rclcpp::QoS(1));
  auto heading_publisher =
    node->create_publisher<std_msgs::msg::Float64>(heading_topic, rclcpp::QoS(1));
  RCLCPP_INFO(node->get_logger(), "底盘速度指令发送到 %s", topic.c_str());
  RCLCPP_INFO(node->get_logger(), "1/2 调 vx，3/4 调 vy，步长 %.2f m/s", steps.linear);
  RCLCPP_INFO(node->get_logger(), "5/6 对 wz 加减 %.2f rad/s，0 清零底盘速度，q 退出",
    steps.angular);
  RCLCPP_INFO(node->get_logger(), "7/8 对车头相对偏角加减 %.1f°", steps.heading / radians_per_degree);

  Twist command;
  std_msgs::msg::Float64 heading_offset;
  bool running = true;
  auto next_publish = Clock::now();
  while (running && !stop_requested && rclcpp::ok()) {
    const auto remaining = next_publish - Clock::now();
    const int timeout_ms = remaining > Clock::duration::zero() ?
      static_cast<int>(std::chrono::ceil<std::chrono::milliseconds>(remaining).count()) : 0;
    pollfd input{STDIN_FILENO, POLLIN, 0};
    if (poll(&input, 1, timeout_ms) < 0) {
      if (errno == EINTR) {
        continue;
      }
      throw std::system_error(errno, std::generic_category(), "poll");
    }

    if (input.revents & POLLIN) {
      char keys[32];
      const auto count = read(STDIN_FILENO, keys, sizeof(keys));
      if (count < 0) {
        if (errno == EINTR) {
          continue;
        }
        throw std::system_error(errno, std::generic_category(), "read");
      }
      running = count != 0;
      for (ssize_t i = 0; i < count && running; ++i) {
        if (keys[i] == 'q' || keys[i] == 'Q') {
          running = false;
        } else if (apply_key(keys[i], steps, command, heading_offset)) {
          RCLCPP_INFO(
            node->get_logger(), "vx=%.2f m/s  vy=%.2f m/s  wz=%.2f rad/s  车头偏角=%.1f°",
            command.linear.x, command.linear.y, command.angular.z,
            heading_offset.data / radians_per_degree);
        }
      }
    } else if (input.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      running = false;
    }

    const auto now = Clock::now();
    if (running && !stop_requested && now >= next_publish) {
      publisher->publish(command);
      heading_publisher->publish(heading_offset);
      next_publish = now + publish_period;
    }
  }

  if (rclcpp::ok()) {
    publisher->publish(Twist{});
    publisher->wait_for_all_acked(100ms);
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  // 先退出终端循环并发布零速度，再关闭 ROS 上下文。
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);

  int result = 0;
  try {
    run_keyboard();
  } catch (const std::exception & error) {
    std::fprintf(stderr, "%s\n", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
