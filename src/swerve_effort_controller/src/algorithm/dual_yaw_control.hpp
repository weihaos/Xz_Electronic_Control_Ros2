#pragma once

namespace swerve_effort_controller
{

struct DualYawLimits
{
  double small_travel;
  double center_tolerance;
  double head_speed;
  double big_speed;
  double big_acceleration;
};

struct DualYawFeedback
{
  double base_yaw;
  double base_rate;
  double big_position;
  double big_rate;
  double small_position;
};

struct DualYawState
{
  bool initialized = false;
  bool handing_off = false;
  double base_heading = 0.0;
  double initial_head = 0.0;
  double head_reference = 0.0;
  double held_big = 0.0;
  double big_reference = 0.0;
  double big_rate = 0.0;
};

struct DualYawTargets
{
  double big_position;
  double small_position;
  double big_world_rate;
  double small_rate_feedforward;
};

// 将手动航向命令分配给各轴。角度和速度使用弧度单位，MJCF 中两轴均为 -Z。
DualYawTargets plan_dual_yaw(
  const DualYawLimits & limits, const DualYawFeedback & feedback, double heading_offset,
  double dt, DualYawState & state);

}  // namespace swerve_effort_controller
