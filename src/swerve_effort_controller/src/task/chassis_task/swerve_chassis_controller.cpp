#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "yaml-cpp/yaml.h"

#include "algorithm/pid.hpp"
#include "algorithm/swerve_kinematics.hpp"

namespace swerve_effort_controller
{

class SwerveChassisController final : public controller_interface::ControllerInterface
{
public:
  // 声明外部指令和底盘布局参数，电机参数由 actuator_config 指向的文件加载。
  controller_interface::CallbackReturn on_init() override
  {
    // -----------------------------------Custom--------------------
    auto_declare<std::string>(
      "actuator_config",
      "package://xz_mujoco_bringup/description/swerve_vehicle_description/config/actuators.yaml");
    auto_declare<double>("command_timeout", 0.5);
    auto_declare<double>("max_wheel_speed", 15.0);
    auto_declare<std::string>("spin_feedback_topic", "");
    auto_declare<double>("spin_feedback.kp", 0.4);
    auto_declare<double>("spin_feedback.ki", 0.8);
    auto_declare<double>("spin_feedback.output_limit", 1.0);
    auto_declare<std::string>("translation_frame", "gimbal");
    auto_declare<double>("command_y_sign", -1.0);
    auto_declare<double>("command_wz_sign", -1.0);
    auto_declare<double>("steering_feedforward_limit", 0.0);
    auto_declare<std::string>("big_yaw_joint", "big_yaw_joint");
    auto_declare<std::string>("small_yaw_joint", "small_yaw_joint");
    auto_declare<double>("big_yaw_sign", 1.0);
    auto_declare<double>("small_yaw_sign", 1.0);
    auto_declare<double>("big_yaw_zero", 0.0);
    auto_declare<double>("small_yaw_zero", 0.0);
    auto_declare<bool>("yaw_follow.enabled", true);
    auto_declare<double>("yaw_follow.kp", 1.2);
    auto_declare<double>("yaw_follow.max_rate", 1.0);
    auto_declare<double>("yaw_follow.deadband", 0.035);
    auto_declare<std::vector<std::string>>("modules", {});
    return controller_interface::CallbackReturn::SUCCESS;
  }

  // 配置四个舵轮和反馈表。解析 YAML 与创建订阅都在控制周期之外完成。
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    try {
      const auto names = get_node()->get_parameter("modules").as_string_array();
      const auto config = get_node()->get_parameter("actuator_config").as_string();
      const auto motors = YAML::LoadFile(config_path(config))["motors"];
      command_timeout_ = get_node()->get_parameter("command_timeout").as_double();
      max_wheel_speed_ = get_node()->get_parameter("max_wheel_speed").as_double();
      spin_rate_gains_ = {
        get_node()->get_parameter("spin_feedback.kp").as_double(),
        get_node()->get_parameter("spin_feedback.ki").as_double(), 0.0,
        get_node()->get_parameter("spin_feedback.output_limit").as_double()};
      const auto translation_frame = get_node()->get_parameter("translation_frame").as_string();
      if (translation_frame != "gimbal" && translation_frame != "chassis") {
        throw std::runtime_error("translation_frame must be gimbal or chassis");
      }
      translate_in_gimbal_frame_ = translation_frame == "gimbal";
      command_y_sign_ = get_node()->get_parameter("command_y_sign").as_double();
      command_wz_sign_ = get_node()->get_parameter("command_wz_sign").as_double();
      steering_feedforward_limit_ =
        get_node()->get_parameter("steering_feedforward_limit").as_double();
      big_yaw_ = {
        get_node()->get_parameter("big_yaw_joint").as_string(),
        get_node()->get_parameter("big_yaw_sign").as_double(),
        get_node()->get_parameter("big_yaw_zero").as_double()};
      small_yaw_ = {
        get_node()->get_parameter("small_yaw_joint").as_string(),
        get_node()->get_parameter("small_yaw_sign").as_double(),
        get_node()->get_parameter("small_yaw_zero").as_double()};
      yaw_follow_enabled_ = get_node()->get_parameter("yaw_follow.enabled").as_bool();
      yaw_follow_kp_ = get_node()->get_parameter("yaw_follow.kp").as_double();
      yaw_follow_max_rate_ = get_node()->get_parameter("yaw_follow.max_rate").as_double();
      yaw_follow_deadband_ = get_node()->get_parameter("yaw_follow.deadband").as_double();

      if (names.size() != modules_.size() || !motors.IsMap() ||
        !positive_finite(command_timeout_) || !positive_finite(max_wheel_speed_) ||
        !std::isfinite(steering_feedforward_limit_) || steering_feedforward_limit_ < 0.0)
      {
        throw std::runtime_error("Expected four modules, a motor map and positive control limits");
      }
      if (!valid_sign(command_y_sign_) || !valid_sign(command_wz_sign_)) {
        throw std::runtime_error("command_y_sign and command_wz_sign must be +1 or -1");
      }
      if (!std::isfinite(spin_rate_gains_.kp) || spin_rate_gains_.kp < 0.0 ||
        !std::isfinite(spin_rate_gains_.ki) || spin_rate_gains_.ki < 0.0 ||
        !positive_finite(spin_rate_gains_.output_limit))
      {
        throw std::runtime_error("Spin feedback PI requires nonnegative gains and a positive limit");
      }
      if (yaw_follow_enabled_ &&
        (!positive_finite(yaw_follow_kp_) || !positive_finite(yaw_follow_max_rate_) ||
        !std::isfinite(yaw_follow_deadband_) || yaw_follow_deadband_ < 0.0))
      {
        throw std::runtime_error("Expected valid chassis-follow gains");
      }

      joint_feedback_.clear();
      for (std::size_t i = 0; i < modules_.size(); ++i) {
        modules_[i] = read_module(names[i], motors);
        if (!joint_feedback_.try_emplace(modules_[i].steering_joint).second ||
          !joint_feedback_.try_emplace(modules_[i].wheel_joint).second)
        {
          throw std::runtime_error("Duplicate joint in swerve module " + names[i]);
        }
      }
      if (uses_gimbal_feedback()) {
        for (const auto * yaw : {&big_yaw_, &small_yaw_}) {
          if (yaw->name.empty() || !valid_sign(yaw->sign) || !std::isfinite(yaw->zero)) {
            throw std::runtime_error("Expected valid yaw joint names, signs and zero positions");
          }
          if (!joint_feedback_.try_emplace(yaw->name).second) {
            throw std::runtime_error("Duplicate joint in chassis yaw feedback: " + yaw->name);
          }
        }
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_node()->get_logger(), "Cannot configure swerve chassis: %s", error.what());
      return controller_interface::CallbackReturn::ERROR;
    }

    command_buffer_.writeFromNonRT(TimedCommand{});
    command_subscription_ = get_node()->create_subscription<geometry_msgs::msg::Twist>(
      "~/cmd_vel", rclcpp::QoS(1),
      [this](const geometry_msgs::msg::Twist & message) {
        ChassisVelocity velocity;
        if (std::isfinite(message.linear.x) && std::isfinite(message.linear.y) &&
          std::isfinite(message.angular.z))
        {
          // 将 ROS 速度指令的轴方向转换到车型的运动学坐标系。
          velocity = {
            message.linear.x, command_y_sign_ * message.linear.y,
            command_wz_sign_ * message.angular.z};
        }
        command_buffer_.writeFromNonRT({velocity, std::chrono::steady_clock::now()});
      });
    base_rate_buffer_.writeFromNonRT(TimedBaseRate{});
    const auto spin_feedback_topic = get_node()->get_parameter("spin_feedback_topic").as_string();
    base_rate_subscription_.reset();
    if (!spin_feedback_topic.empty()) {
      base_rate_subscription_ = get_node()->create_subscription<nav_msgs::msg::Odometry>(
        spin_feedback_topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](const nav_msgs::msg::Odometry & message) {
          const double rate = message.twist.twist.angular.z;
          base_rate_buffer_.writeFromNonRT(std::isfinite(rate)
            ? TimedBaseRate{rate, std::chrono::steady_clock::now()}
            : TimedBaseRate{});
        });
    }
    return controller_interface::CallbackReturn::SUCCESS;
  }

  // 只领取四个转向关节和四个驱动轮的力矩命令接口。
  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    controller_interface::InterfaceConfiguration config{
      controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto & module : modules_) {
      config.names.push_back(module.steering_joint + "/effort");
      config.names.push_back(module.wheel_joint + "/effort");
    }
    return config;
  }

  // 申请关节角度与角速度，读回后按关节名填入反馈表。
  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    controller_interface::InterfaceConfiguration config{
      controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto & module : modules_) {
      config.names.push_back(module.steering_joint + "/position");
      config.names.push_back(module.steering_joint + "/velocity");
      config.names.push_back(module.wheel_joint + "/position");
      config.names.push_back(module.wheel_joint + "/velocity");
    }
    if (uses_gimbal_feedback()) {
      config.names.push_back(big_yaw_.name + "/position");
      config.names.push_back(small_yaw_.name + "/position");
      if (uses_gimbal_velocity()) {
        config.names.push_back(big_yaw_.name + "/velocity");
        config.names.push_back(small_yaw_.name + "/velocity");
      }
    }
    return config;
  }

  // 首次读到有效角度时将当前位置设为各模块的保持角度。
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    have_hold_angles_ = false;
    reset_pid_states();
    return controller_interface::CallbackReturn::SUCCESS;
  }

  // 停用时将已领取的命令值清零，同时清除本轮控制历史。
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    zero_efforts();
    reset_pid_states();
    return controller_interface::CallbackReturn::SUCCESS;
  }

  // 读反馈、计算轮组目标，再把转向双环和车轮速度环的输出写入力矩接口。
  controller_interface::return_type update(
    const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    const double dt = period.seconds();
    if (!positive_finite(dt) || !read_feedback()) {
      zero_efforts();
      reset_pid_states();
      have_hold_angles_ = false;
      return controller_interface::return_type::OK;
    }

    if (!have_hold_angles_) {
      for (auto & module : modules_) {
        module.hold_angle = joint_feedback_.at(module.steering_joint).position;
      }
      have_hold_angles_ = true;
    }

    const ChassisVelocity command = command_in_body_frame(dt);
    const double reference_yaw_rate = uses_gimbal_velocity() ? -(
      big_yaw_.sign * joint_feedback_.at(big_yaw_.name).velocity +
      small_yaw_.sign * joint_feedback_.at(small_yaw_.name).velocity) : 0.0;

    double peak_wheel_speed = 0.0;
    for (auto & module : modules_) {
      module.target = swerve_module_target(
        command, module.geometry, joint_feedback_.at(module.steering_joint).position,
        module.hold_angle, reference_yaw_rate);
      module.hold_angle = module.target.steering_angle;
      peak_wheel_speed = std::max(peak_wheel_speed, std::abs(module.target.wheel_velocity));
    }
    // 轮速超限时按同一比例缩放，保留平移与旋转的比例。
    const double speed_scale = peak_wheel_speed > max_wheel_speed_
      ? max_wheel_speed_ / peak_wheel_speed : 1.0;

    for (std::size_t i = 0; i < modules_.size(); ++i) {
      auto & module = modules_[i];
      const auto & steering = joint_feedback_.at(module.steering_joint);
      const auto & wheel = joint_feedback_.at(module.wheel_joint);
      const double steering_correction = pid(
        module.steering_position_gains, module.target.steering_angle, steering.position, dt,
        module.steering_position_state);
      const double steering_feedforward = std::clamp(
        module.target.steering_rate, -steering_feedforward_limit_, steering_feedforward_limit_);
      const double steering_speed = steering_correction + steering_feedforward;
      const double steering_effort = pid(
        module.steering_velocity_gains, steering_speed, steering.velocity, dt,
        module.steering_velocity_state);
      const double wheel_effort = pid(
        module.wheel_velocity_gains, module.target.wheel_velocity * speed_scale,
        module.wheel_sign * wheel.velocity, dt,
        module.wheel_velocity_state);

      command_interfaces_[2 * i].set_value(steering_effort);
      command_interfaces_[2 * i + 1].set_value(module.wheel_sign * wheel_effort);
    }
    return controller_interface::return_type::OK;
  }

private:
  struct JointFeedback
  {
    double position = 0.0;
    double velocity = 0.0;
  };

  struct YawJoint
  {
    std::string name;
    double sign = 1.0;
    double zero = 0.0;
  };

  struct Module
  {
    std::string steering_joint;
    std::string wheel_joint;
    double wheel_sign = 1.0;
    ModuleGeometry geometry{};
    PidGains steering_position_gains{};
    PidGains steering_velocity_gains{};
    PidGains wheel_velocity_gains{};
    PidState steering_position_state{};
    PidState steering_velocity_state{};
    PidState wheel_velocity_state{};
    ModuleTarget target{};
    double hold_angle = 0.0;
  };

  struct TimedCommand
  {
    ChassisVelocity velocity{};
    std::chrono::steady_clock::time_point received_at{};
  };

  struct TimedBaseRate
  {
    double wz = 0.0;
    std::chrono::steady_clock::time_point received_at{};
  };

  bool uses_gimbal_feedback() const
  {
    return translate_in_gimbal_frame_ || yaw_follow_enabled_;
  }

  bool uses_gimbal_velocity() const
  {
    return translate_in_gimbal_frame_ && steering_feedforward_limit_ > 0.0;
  }

  // 平移参考系由车型配置给定。手动自旋优先于底盘跟随。
  ChassisVelocity command_in_body_frame(double dt)
  {
    const auto & input = *command_buffer_.readFromRT();
    const auto now = std::chrono::steady_clock::now();
    const std::chrono::duration<double> command_age = now - input.received_at;
    if (command_age.count() > command_timeout_) {
      spin_rate_state_ = {};
      return {};
    }

    // 将两级 yaw 转到串联 -Z 约定后，求小 yaw 平台相对底盘的航向。
    const double relative_heading = uses_gimbal_feedback() ? -(
      big_yaw_.sign * (joint_feedback_.at(big_yaw_.name).position - big_yaw_.zero) +
      small_yaw_.sign * (joint_feedback_.at(small_yaw_.name).position - small_yaw_.zero)) : 0.0;
    ChassisVelocity command = translate_in_gimbal_frame_
      ? reference_to_body_velocity(input.velocity, -relative_heading) : input.velocity;
    if (std::abs(command.wz) >= 1e-6) {
      const auto & base = *base_rate_buffer_.readFromRT();
      if (now - base.received_at < std::chrono::milliseconds(250)) {
        // 角速度反馈和转换后的指令均使用 MuJoCo 轴向。PI 补偿实际旋转速度的误差。
        command.wz += pid(spin_rate_gains_, command.wz, base.wz, dt, spin_rate_state_);
        return command;
      }
    } else if (yaw_follow_enabled_) {
      command.wz = follow_yaw_velocity(
        relative_heading, yaw_follow_kp_, yaw_follow_max_rate_, yaw_follow_deadband_);
    }
    spin_rate_state_ = {};
    return command;
  }

  // 数值上限和物理尺寸都需要是有限的正数。
  static bool positive_finite(double value)
  {
    return std::isfinite(value) && value > 0.0;
  }

  static bool valid_sign(double sign)
  {
    return std::abs(sign) == 1.0;
  }

  // 将 package:// 引用解析到已安装的包 share 目录，普通路径直接使用。
  static std::string config_path(const std::string & path)
  {
    constexpr char prefix[] = "package://";
    if (path.rfind(prefix, 0) != 0) {
      return path;
    }
    const std::size_t package_start = sizeof(prefix) - 1;
    const std::size_t separator = path.find('/', package_start);
    if (separator == std::string::npos || separator == package_start || separator + 1 == path.size()) {
      throw std::runtime_error("Invalid actuator config URI: " + path);
    }
    return ament_index_cpp::get_package_share_directory(
      path.substr(package_start, separator - package_start)) + path.substr(separator);
  }

  // 加载一个环的增益，并检查 YAML 中的输出上限。
  static PidGains read_gains(const YAML::Node & node)
  {
    const PidGains gains{
      node["kp"].as<double>(), node["ki"].as<double>(), node["kd"].as<double>(),
      node["output_limit"].as<double>()};
    if (!std::isfinite(gains.kp) || !std::isfinite(gains.ki) || !std::isfinite(gains.kd) ||
      !positive_finite(gains.output_limit))
    {
      throw std::runtime_error("PID gains must be finite with a positive output_limit");
    }
    return gains;
  }

  // 力矩环使用控制器限幅和对应电机的仿真力矩上限中较小的值。
  static PidGains read_motor_velocity_gains(const YAML::Node & motor)
  {
    auto gains = read_gains(motor["velocity_pid"]);
    const double torque_limit = motor["torque_limit"].as<double>();
    if (!positive_finite(torque_limit)) {
      throw std::runtime_error("Motor torque_limit must be positive and finite");
    }
    gains.output_limit = std::min(gains.output_limit, torque_limit);
    return gains;
  }

  // 读取一个舵轮的关节名、几何配置以及对应的两种电机。
  Module read_module(const std::string & name, const YAML::Node & motors)
  {
    // -----------------------------------Custom--------------------
    const std::string prefix = "module." + name + ".";
    Module module;
    module.steering_joint = auto_declare<std::string>(prefix + "steering_joint", "");
    module.wheel_joint = auto_declare<std::string>(prefix + "wheel_joint", "");
    module.wheel_sign = auto_declare<double>(prefix + "wheel_sign", 1.0);
    module.geometry = {
      auto_declare<double>(prefix + "x", 0.0), auto_declare<double>(prefix + "y", 0.0),
      auto_declare<double>(prefix + "wheel_radius", 0.0),
      auto_declare<double>(prefix + "steering_sign", 1.0),
      auto_declare<double>(prefix + "heading_offset", 0.0)};
    if (module.steering_joint.empty() || module.wheel_joint.empty() ||
      !std::isfinite(module.geometry.x) || !std::isfinite(module.geometry.y) ||
      !positive_finite(module.geometry.wheel_radius) ||
      !valid_sign(module.geometry.steering_sign) || !valid_sign(module.wheel_sign) ||
      !std::isfinite(module.geometry.heading_offset))
    {
      throw std::runtime_error("Invalid joints or geometry for swerve module " + name);
    }

    const auto steering_motor = motors[auto_declare<std::string>(prefix + "steering_motor", "")];
    const auto wheel_motor = motors[auto_declare<std::string>(prefix + "wheel_motor", "")];
    if (!steering_motor.IsMap() || !wheel_motor.IsMap()) {
      throw std::runtime_error("Unknown motor model for swerve module " + name);
    }
    module.steering_position_gains = read_gains(steering_motor["position_pid"]);
    module.steering_velocity_gains = read_motor_velocity_gains(steering_motor);
    module.wheel_velocity_gains = read_motor_velocity_gains(wheel_motor);
    return module;
  }

  // 用 ros2_control 提供的关节名定位反馈，转向角和轮速按各自名称读取。
  bool read_feedback()
  {
    for (const auto & state : state_interfaces_) {
      const double value = state.get_value();
      if (!std::isfinite(value)) {
        return false;
      }
      auto & feedback = joint_feedback_.at(state.get_prefix_name());
      if (state.get_interface_name() == "position") {
        feedback.position = value;
      } else {
        feedback.velocity = value;
      }
    }
    return true;
  }

  // 激活、停用或遇到无效反馈时清除各环的积分和历史反馈。
  void reset_pid_states()
  {
    spin_rate_state_ = {};
    for (auto & module : modules_) {
      module.steering_position_state = {};
      module.steering_velocity_state = {};
      module.wheel_velocity_state = {};
    }
  }

  // 给当前控制器领取的所有关节写入零力矩。
  void zero_efforts()
  {
    for (auto & command : command_interfaces_) {
      command.set_value(0.0);
    }
  }

  std::array<Module, 4> modules_{};
  std::unordered_map<std::string, JointFeedback> joint_feedback_;
  YawJoint big_yaw_;
  YawJoint small_yaw_;
  realtime_tools::RealtimeBuffer<TimedCommand> command_buffer_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  realtime_tools::RealtimeBuffer<TimedBaseRate> base_rate_buffer_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr base_rate_subscription_;
  PidGains spin_rate_gains_{0.4, 0.8, 0.0, 1.0};
  PidState spin_rate_state_{};
  double command_timeout_ = 0.5;
  double max_wheel_speed_ = 15.0;
  double command_y_sign_ = -1.0;
  double command_wz_sign_ = -1.0;
  double steering_feedforward_limit_ = 0.0;
  double yaw_follow_kp_ = 1.2;
  double yaw_follow_max_rate_ = 1.0;
  double yaw_follow_deadband_ = 0.035;
  bool yaw_follow_enabled_ = true;
  bool translate_in_gimbal_frame_ = true;
  bool have_hold_angles_ = false;
};

}  // namespace swerve_effort_controller

PLUGINLIB_EXPORT_CLASS(
  swerve_effort_controller::SwerveChassisController, controller_interface::ControllerInterface)
