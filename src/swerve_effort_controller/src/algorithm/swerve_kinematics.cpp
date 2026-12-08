#include "swerve_kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace swerve_effort_controller
{

double yaw_from_quaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), w * w + x * x - y * y - z * z);
}

ChassisVelocity reference_to_body_velocity(
  const ChassisVelocity & reference_velocity, double relative_yaw)
{
  const double cos_yaw = std::cos(relative_yaw);
  const double sin_yaw = std::sin(relative_yaw);
  return {
    cos_yaw * reference_velocity.vx + sin_yaw * reference_velocity.vy,
    -sin_yaw * reference_velocity.vx + cos_yaw * reference_velocity.vy,
    reference_velocity.wz};
}

double follow_yaw_velocity(double relative_heading, double kp, double max_rate, double deadband)
{
  constexpr double two_pi = 6.28318530717958647692;
  const double error = std::remainder(relative_heading, two_pi);
  if (std::abs(error) <= deadband) {
    return 0.0;
  }
  return std::clamp(kp * error, -max_rate, max_rate);
}

ModuleTarget swerve_module_target(
  const ChassisVelocity & command, const ModuleGeometry & geometry, double steering_angle,
  double hold_angle, double reference_yaw_rate)
{
  constexpr double pi = 3.14159265358979323846;
  constexpr double stationary_speed = 1e-6;  // m/s

  // 将车体绕原点的旋转速度叠加到舵轮位置的平移速度。
  const double module_vx = command.vx - command.wz * geometry.y;
  const double module_vy = command.vy + command.wz * geometry.x;
  const double speed = std::hypot(module_vx, module_vy);
  if (!std::isfinite(speed) || speed < stationary_speed) {
    return {hold_angle, 0.0, 0.0};
  }

  const double heading = geometry.heading_offset + geometry.steering_sign * steering_angle;
  const double desired_heading = std::atan2(module_vy, module_vx);
  double heading_error = std::remainder(desired_heading - heading, 2.0 * pi);
  double wheel_velocity = speed / geometry.wheel_radius;

  // 通过反转驱动轮将所需的转向角变化限制在 90 度以内。
  if (std::abs(heading_error) > pi / 2.0) {
    heading_error -= std::copysign(pi, heading_error);
    wheel_velocity = -wheel_velocity;
  }

  // 对准前按车轮滚动方向的投影降低驱动速度，减轻横向拖滑。
  wheel_velocity *= std::max(0.0, std::cos(heading_error));

  // 平移参考系相对车身转动时，车轮速度方向也随之变化。用该方向的导数前馈转向速度。
  const double translation_along_wheel =
    (module_vx / speed) * command.vx + (module_vy / speed) * command.vy;
  const double steering_rate =
    reference_yaw_rate * (translation_along_wheel / speed) / geometry.steering_sign;
  return {steering_angle + heading_error / geometry.steering_sign, wheel_velocity, steering_rate};
}

}  // namespace swerve_effort_controller
