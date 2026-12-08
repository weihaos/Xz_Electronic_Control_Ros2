#pragma once

namespace swerve_effort_controller
{

struct ChassisVelocity
{
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
};

struct ModuleGeometry
{
  double x;
  double y;
  double wheel_radius;
  double steering_sign;  // 转向关节角度相对车体平面航向的符号（+1 或 -1）。
  double heading_offset;  // 转向关节在零位时，车轮正向滚动在车体平面内的角度。
};

struct ModuleTarget
{
  double steering_angle;
  double wheel_velocity;
  double steering_rate;
};

// 从底盘相对世界的姿态四元数中提取航向角，单位为弧度。
double yaw_from_quaternion(double x, double y, double z, double w);

// 用车体相对参考方向的航向差把平移速度转到当前车体系，保留角速度。
ChassisVelocity reference_to_body_velocity(
  const ChassisVelocity & reference_velocity, double relative_yaw);

// 计算底盘对准参考朝向所需的角速度，取最短角度误差。
double follow_yaw_velocity(double relative_heading, double kp, double max_rate, double deadband);

// 将车体系下的速度转换为单个舵轮的转向角和车轮角速度。
ModuleTarget swerve_module_target(
  const ChassisVelocity & command, const ModuleGeometry & geometry, double steering_angle,
  double hold_angle, double reference_yaw_rate);

}  // namespace swerve_effort_controller
