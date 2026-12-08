#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "std_msgs/msg/float64.hpp"

#include "algorithm/dual_yaw_control.hpp"
#include "algorithm/pid.hpp"
#include "algorithm/swerve_kinematics.hpp"

namespace swerve_effort_controller
{

class DualYawController final : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override
  {
    // -----------------------------------Custom--------------------
    auto_declare<std::string>("base_state_topic", "/simulator/floating_base_state");
    auto_declare<double>("base_state_timeout", 0.5);
    auto_declare<double>("small_limit_deg", 55.0);
    auto_declare<double>("small_center_tolerance_deg", 5.0);
    auto_declare<double>("head_speed_deg_s", 60.0);
    auto_declare<double>("big_plan_speed_deg_s", 45.0);
    auto_declare<double>("big_plan_accel_deg_s2", 90.0);
    auto_declare<double>("big_world_adjustment_deg_s", 52.0);
    declare_axis("big", 10.0, 2.5, {0.75, 2.0, 0.0, 2.0});
    declare_axis("small", 120.0 * radians_per_degree, 6.0, {0.32, 1.1, 0.0, 1.5});
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    std::string base_state_topic;
    try {
      base_state_topic = get_node()->get_parameter("base_state_topic").as_string();
      if (base_state_topic.empty()) {
        throw std::runtime_error("base_state_topic must not be empty");
      }
      base_state_timeout_ = read_positive("base_state_timeout");
      const double travel_deg = read_positive("small_limit_deg");
      const double center_deg = read_number("small_center_tolerance_deg");
      if (travel_deg >= 180.0 || center_deg < 0.0 || center_deg >= travel_deg) {
        throw std::runtime_error(
                "Yaw limits require 0 <= small_center_tolerance_deg < small_limit_deg < 180");
      }
      limits_ = {
        travel_deg * radians_per_degree,
        center_deg * radians_per_degree,
        read_positive("head_speed_deg_s") * radians_per_degree,
        read_positive("big_plan_speed_deg_s") * radians_per_degree,
        read_positive("big_plan_accel_deg_s2") * radians_per_degree};
      big_world_adjustment_ = read_positive("big_world_adjustment_deg_s") * radians_per_degree;
      big_yaw_ = read_axis("big");
      small_yaw_ = read_axis("small");
      if (big_yaw_.joint == small_yaw_.joint) {
        throw std::runtime_error("big_yaw_joint and small_yaw_joint must be distinct");
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_node()->get_logger(), "Invalid dual-yaw configuration: %s", error.what());
      return controller_interface::CallbackReturn::ERROR;
    }

    base_state_.writeFromNonRT(BaseState{});
    heading_offset_.writeFromNonRT(0.0);
    base_subscription_ = get_node()->create_subscription<nav_msgs::msg::Odometry>(
      base_state_topic, rclcpp::SensorDataQoS().keep_last(1),
      [this](const nav_msgs::msg::Odometry & message) {
        const auto & q = message.pose.pose.orientation;
        const double norm_squared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
        const double rate = message.twist.twist.angular.z;
        if (!std::isfinite(norm_squared) || norm_squared < 1e-12 || !std::isfinite(rate)) {
          base_state_.writeFromNonRT(BaseState{});
          return;
        }
        base_state_.writeFromNonRT({
          yaw_from_quaternion(q.x, q.y, q.z, q.w), rate,
          message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
          std::chrono::steady_clock::now()});
      });
    heading_subscription_ = get_node()->create_subscription<std_msgs::msg::Float64>(
      "~/heading_offset", rclcpp::QoS(1),
      [this](const std_msgs::msg::Float64 & message) {
        if (std::isfinite(message.data)) {
          heading_offset_.writeFromNonRT(message.data);
        }
      });
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    return {
      controller_interface::interface_configuration_type::INDIVIDUAL,
      {big_yaw_.joint + "/effort", small_yaw_.joint + "/effort"}};
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    return {
      controller_interface::interface_configuration_type::INDIVIDUAL,
      {big_yaw_.joint + "/position", big_yaw_.joint + "/velocity",
        small_yaw_.joint + "/position", small_yaw_.joint + "/velocity"}};
  }

  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    yaw_state_ = {};
    big_velocity_state_ = {};
    small_velocity_state_ = {};
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    reset_effort();
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
    const double dt = period.seconds();
    const BaseState & base = *base_state_.readFromRT();
    const std::chrono::duration<double> age =
      std::chrono::steady_clock::now() - base.received_at;
    // 将关节反馈换算到算法约定的 -Z 方向和机械零位。
    const double big_position = big_yaw_.sign * (state_interfaces_[0].get_value() - big_yaw_.zero);
    const double big_velocity = big_yaw_.sign * state_interfaces_[1].get_value();
    const double small_position = small_yaw_.sign *
      (state_interfaces_[2].get_value() - small_yaw_.zero);
    const double small_velocity = small_yaw_.sign * state_interfaces_[3].get_value();
    if (!std::isfinite(dt) || dt <= 0.0 || age.count() > base_state_timeout_ ||
      !std::isfinite(big_position) || !std::isfinite(big_velocity) ||
      !std::isfinite(small_position) || !std::isfinite(small_velocity))
    {
      reset_effort();
      return controller_interface::return_type::OK;
    }

    // 底盘姿态经话题异步到达。用角速度将姿态外推到本轮关节采样时刻。
    const double feedback_delay = std::clamp(time.seconds() - base.stamp_seconds, 0.0, 2.0 * dt);
    const DualYawFeedback feedback{
      base.yaw + base.rate * feedback_delay, base.rate, big_position, big_velocity, small_position};
    const DualYawTargets target = plan_dual_yaw(
      limits_, feedback, *heading_offset_.readFromRT(), dt, yaw_state_);
    // 大 yaw 有滑环，底盘转速前馈直接进入关节速度。限速只约束平台在世界系的调整。
    const double big_heading_adjustment = std::clamp(
      big_yaw_.position_kp * (target.big_position - big_position) - target.big_world_rate,
      -big_world_adjustment_, big_world_adjustment_);
    const double big_speed = std::clamp(
      base.rate + big_heading_adjustment, -big_yaw_.max_rate, big_yaw_.max_rate);
    const double small_speed = std::clamp(
      small_yaw_.position_kp * (target.small_position - small_position) +
      target.small_rate_feedforward, -small_yaw_.max_rate, small_yaw_.max_rate);

    command_interfaces_[0].set_value(big_yaw_.sign * pid(
      big_yaw_.velocity_gains, big_speed, big_velocity, dt, big_velocity_state_));
    command_interfaces_[1].set_value(small_yaw_.sign * pid(
      small_yaw_.velocity_gains, small_speed, small_velocity, dt, small_velocity_state_));
    return controller_interface::return_type::OK;
  }

private:
  struct YawAxis
  {
    std::string joint;
    double sign = 1.0;
    double zero = 0.0;
    double position_kp = 0.0;
    double max_rate = 0.0;
    PidGains velocity_gains{};
  };

  struct BaseState
  {
    double yaw = 0.0;
    double rate = 0.0;
    double stamp_seconds = 0.0;
    std::chrono::steady_clock::time_point received_at{};
  };

  // -----------------------------------Custom--------------------
  // 大小 yaw 共用同一组轴向、机械零位、速度和增益参数。
  void declare_axis(
    const std::string & axis, double max_rate, double position_kp, const PidGains & gains)
  {
    const std::string yaw = axis + "_yaw";
    const std::string velocity = yaw + "_velocity_pid.";
    auto_declare<std::string>(yaw + "_joint", yaw + "_joint");
    auto_declare<double>(yaw + "_sign", 1.0);
    auto_declare<double>(yaw + "_zero", 0.0);
    auto_declare<double>(axis + "_joint_max_rate", max_rate);
    auto_declare<double>(yaw + "_position_kp", position_kp);
    auto_declare<double>(velocity + "kp", gains.kp);
    auto_declare<double>(velocity + "ki", gains.ki);
    auto_declare<double>(velocity + "kd", gains.kd);
    auto_declare<double>(velocity + "output_limit", gains.output_limit);
  }

  double read_number(const std::string & parameter) const
  {
    const double value = get_node()->get_parameter(parameter).as_double();
    if (!std::isfinite(value)) {
      throw std::runtime_error(parameter + " must be finite");
    }
    return value;
  }

  double read_positive(const std::string & parameter) const
  {
    const double value = read_number(parameter);
    if (value <= 0.0) {
      throw std::runtime_error(parameter + " must be positive");
    }
    return value;
  }

  YawAxis read_axis(const std::string & axis) const
  {
    const std::string yaw = axis + "_yaw";
    const std::string velocity = yaw + "_velocity_pid.";
    YawAxis config{
      get_node()->get_parameter(yaw + "_joint").as_string(),
      read_number(yaw + "_sign"), read_number(yaw + "_zero"),
      read_positive(yaw + "_position_kp"), read_positive(axis + "_joint_max_rate"),
      {read_number(velocity + "kp"), read_number(velocity + "ki"), read_number(velocity + "kd"),
        read_positive(velocity + "output_limit")}};
    if (config.joint.empty() || std::abs(config.sign) != 1.0) {
      throw std::runtime_error(yaw + " needs a joint name and a sign of +1 or -1");
    }
    const auto & gains = config.velocity_gains;
    if (std::min({gains.kp, gains.ki, gains.kd}) < 0.0) {
      throw std::runtime_error(velocity + " gains must be nonnegative");
    }
    return config;
  }

  // 停用或缺失有效数据时清零力矩与速度环积分。
  void reset_effort()
  {
    for (auto & command : command_interfaces_) {
      command.set_value(0.0);
    }
    big_velocity_state_ = {};
    small_velocity_state_ = {};
  }

  static constexpr double radians_per_degree = 0.017453292519943295;
  DualYawLimits limits_{};
  double base_state_timeout_ = 0.0;
  double big_world_adjustment_ = 0.0;
  YawAxis big_yaw_{"big_yaw_joint"};
  YawAxis small_yaw_{"small_yaw_joint"};
  DualYawState yaw_state_{};
  PidState big_velocity_state_{};
  PidState small_velocity_state_{};
  realtime_tools::RealtimeBuffer<BaseState> base_state_;
  realtime_tools::RealtimeBuffer<double> heading_offset_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr base_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr heading_subscription_;
};

}  // namespace swerve_effort_controller

PLUGINLIB_EXPORT_CLASS(
  swerve_effort_controller::DualYawController, controller_interface::ControllerInterface)
