#include "dual_yaw_control.hpp"

#include <algorithm>
#include <cmath>

namespace swerve_effort_controller
{
namespace
{

constexpr double two_pi = 6.283185307179586;
constexpr double angle_epsilon = 1e-6;

// 在大轴换向和接近目标时限制参考轨迹的加速度。
void advance_big_reference(double goal, const DualYawLimits & limits, double dt, DualYawState & state)
{
  const double error = goal - state.big_reference;
  const double step_rate = limits.big_acceleration * dt;
  if (std::abs(error) < angle_epsilon && std::abs(state.big_rate) <= step_rate) {
    state.big_reference = goal;
    state.big_rate = 0.0;
    return;
  }

  const double stopping_term = 2.0 * limits.big_acceleration * std::abs(error);
  const double braking_rate = stopping_term /
    (std::sqrt(step_rate * step_rate + stopping_term) + step_rate);
  const double desired_rate = std::copysign(std::min(limits.big_speed, braking_rate), error);
  state.big_rate += std::clamp(desired_rate - state.big_rate, -step_rate, step_rate);
  state.big_reference += state.big_rate * dt;
}

}  // namespace

DualYawTargets plan_dual_yaw(
  const DualYawLimits & limits, const DualYawFeedback & feedback, double heading_offset,
  double dt, DualYawState & state)
{
  if (!state.initialized) {
    state.base_heading = feedback.base_yaw;
    state.held_big = state.base_heading - feedback.big_position;
    state.big_reference = state.held_big;
    state.initial_head = state.held_big - feedback.small_position;
    state.head_reference = state.initial_head;
    state.initialized = true;
  } else {
    // 四元数的偏航角会越过 ±π，沿用连续的底盘航向。
    state.base_heading += std::remainder(feedback.base_yaw - state.base_heading, two_pi);
  }

  const double head_goal = state.initial_head - heading_offset;
  const double head_step = std::clamp(
    head_goal - state.head_reference, -limits.head_speed * dt, limits.head_speed * dt);
  state.head_reference += head_step;

  // 小轴先承担航向变化，越出可用行程时让大轴接管并带小轴回中。
  if (std::abs(head_goal - state.held_big) > limits.small_travel) {
    state.handing_off = true;
  }
  const double big_goal = state.handing_off ? head_goal : state.held_big;
  advance_big_reference(big_goal, limits, dt, state);
  if (state.handing_off && std::abs(state.big_reference - head_goal) < angle_epsilon &&
    std::abs(state.big_rate) < angle_epsilon &&
    std::abs(feedback.small_position) <= limits.center_tolerance)
  {
    state.handing_off = false;
    state.held_big = head_goal;
  }

  const double big_heading = state.base_heading - feedback.big_position;
  const double small_demand = state.head_reference - big_heading;
  const double small_position = -std::clamp(small_demand, -limits.small_travel, limits.small_travel);
  const double big_heading_rate = feedback.base_rate - feedback.big_rate;
  const double small_feedforward = std::abs(small_demand) < limits.small_travel
    ? big_heading_rate - head_step / dt : 0.0;

  return {
    state.base_heading - state.big_reference,
    small_position,
    state.big_rate,
    small_feedforward};
}

}  // namespace swerve_effort_controller
