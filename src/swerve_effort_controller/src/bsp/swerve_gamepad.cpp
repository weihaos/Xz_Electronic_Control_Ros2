#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/float64.hpp"

class SwerveGamepad : public rclcpp::Node
{
public:
  SwerveGamepad() : Node("swerve_gamepad")
  {
    // -----------------------------------Custom--------------------
    // 车型的 gamepad.yaml 提供按键、摇杆、输出话题和速度限制。
    const auto joy_topic = declare_parameter<std::string>("joy_topic", "/joy");
    const auto velocity_topic = declare_parameter<std::string>(
      "cmd_vel_topic", "/swerve_effort/cmd_vel");
    const auto heading_topic = declare_parameter<std::string>(
      "heading_offset_topic", "/dual_yaw/heading_offset");
    const auto vx_axis = declare_parameter<int>("vx_axis", 3);
    const auto vy_axis = declare_parameter<int>("vy_axis", 2);
    const auto small_yaw_axis = declare_parameter<int>("small_yaw_axis", 0);
    const auto spin_button = declare_parameter<int>("spin_button", 9);
    if (std::min({vx_axis, vy_axis, small_yaw_axis, spin_button}) < 0) {
      throw std::invalid_argument("Axis and button indices must be non-negative");
    }
    vx_axis_ = static_cast<std::size_t>(vx_axis);
    vy_axis_ = static_cast<std::size_t>(vy_axis);
    small_yaw_axis_ = static_cast<std::size_t>(small_yaw_axis);
    spin_button_ = static_cast<std::size_t>(spin_button);
    last_axis_index_ = std::max({vx_axis_, vy_axis_, small_yaw_axis_});

    vx_sign_ = declare_parameter<double>("vx_sign", 1.0);
    vy_sign_ = declare_parameter<double>("vy_sign", 1.0);
    small_yaw_sign_ = declare_parameter<double>("small_yaw_sign", 1.0);
    if (std::abs(vx_sign_) != 1.0 || std::abs(vy_sign_) != 1.0 ||
      std::abs(small_yaw_sign_) != 1.0)
    {
      throw std::invalid_argument("Axis signs must be either 1.0 or -1.0");
    }

    max_linear_speed_ = declare_non_negative("max_linear_speed", 0.5);
    max_small_yaw_rate_ = declare_non_negative("max_small_yaw_rate", 1.0);
    spin_rate_ = declare_non_negative("spin_rate", 8.0);
    deadzone_ = declare_non_negative("deadzone", 0.1);
    joy_timeout_ = std::chrono::duration<double>(declare_non_negative("joy_timeout", 0.3));
    if (deadzone_ >= 1.0 || joy_timeout_.count() == 0.0) {
      throw std::invalid_argument("Deadzone must be below 1.0 and the Joy timeout must be positive");
    }

    velocity_pub_ = create_publisher<geometry_msgs::msg::Twist>(velocity_topic, 1);
    heading_pub_ = create_publisher<std_msgs::msg::Float64>(heading_topic, 1);
    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      joy_topic, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Joy & joy) {on_joy(joy);});
    publish_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {publish();});
  }

private:
  using Clock = std::chrono::steady_clock;

  double declare_non_negative(const std::string & name, double default_value)
  {
    const double value = declare_parameter<double>(name, default_value);
    if (!std::isfinite(value) || value < 0.0) {
      throw std::invalid_argument(name + " must be finite and non-negative");
    }
    return value;
  }

  double apply_deadzone(double value) const
  {
    const double magnitude = std::min(std::abs(value), 1.0);
    if (magnitude <= deadzone_) {
      return 0.0;
    }
    return std::copysign((magnitude - deadzone_) / (1.0 - deadzone_), value);
  }

  bool has_fresh_joy(Clock::time_point now) const
  {
    return have_joy_ && now - last_joy_time_ < joy_timeout_;
  }

  void on_joy(const sensor_msgs::msg::Joy & joy)
  {
    if (joy.axes.size() <= last_axis_index_ || joy.buttons.size() <= spin_button_ ||
      !std::isfinite(joy.axes[vx_axis_]) || !std::isfinite(joy.axes[vy_axis_]) ||
      !std::isfinite(joy.axes[small_yaw_axis_]))
    {
      have_joy_ = false;
      return;
    }

    const auto now = Clock::now();
    // 左摇杆给定小 yaw 平台航向变化速率，回中后保持累计的航向目标。
    if (has_fresh_joy(now)) {
      const std::chrono::duration<double> dt = now - last_joy_time_;
      heading_.data += small_yaw_rate_ * dt.count();
    }
    small_yaw_rate_ = max_small_yaw_rate_ * small_yaw_sign_ *
      apply_deadzone(joy.axes[small_yaw_axis_]);

    velocity_.linear.x = max_linear_speed_ * vx_sign_ * apply_deadzone(joy.axes[vx_axis_]);
    velocity_.linear.y = max_linear_speed_ * vy_sign_ * apply_deadzone(joy.axes[vy_axis_]);
    // L1 按住时自旋，松开后交回底盘的航向跟随。
    velocity_.angular.z = joy.buttons[spin_button_] != 0 ? spin_rate_ : 0.0;
    last_joy_time_ = now;
    have_joy_ = true;
  }

  void publish()
  {
    // Joy 断流后停止发布，由底盘控制器按自身指令超时处理。
    if (has_fresh_joy(Clock::now())) {
      velocity_pub_->publish(velocity_);
      heading_pub_->publish(heading_);
    }
  }

  std::size_t vx_axis_;
  std::size_t vy_axis_;
  std::size_t small_yaw_axis_;
  std::size_t spin_button_;
  std::size_t last_axis_index_;
  double vx_sign_;
  double vy_sign_;
  double small_yaw_sign_;
  double max_linear_speed_;
  double max_small_yaw_rate_;
  double spin_rate_;
  double deadzone_;
  std::chrono::duration<double> joy_timeout_;

  Clock::time_point last_joy_time_;
  bool have_joy_ = false;
  double small_yaw_rate_ = 0.0;
  geometry_msgs::msg::Twist velocity_;
  std_msgs::msg::Float64 heading_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr heading_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<SwerveGamepad>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("swerve_gamepad"), "%s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
