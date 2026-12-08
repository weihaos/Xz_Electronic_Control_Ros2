#include "pid.hpp"

#include <algorithm>
#include <cmath>

namespace swerve_effort_controller
{

double pid(const PidGains & gains, double target, double feedback, double dt, PidState & state)
{
  if (!std::isfinite(target) || !std::isfinite(feedback) || !std::isfinite(dt) || dt <= 0.0 ||
    !std::isfinite(gains.output_limit) || gains.output_limit <= 0.0)
  {
    state = {};
    return 0.0;
  }

  const double error = target - feedback;
  const double next_integral = state.integral_term + gains.ki * error * dt;
  // 对反馈做微分，目标阶跃时避免微分项突变。
  const double derivative = state.has_previous_feedback
    ? -(feedback - state.previous_feedback) / dt
    : 0.0;
  const double raw_output = gains.kp * error + next_integral + gains.kd * derivative;
  if (!std::isfinite(raw_output)) {
    state = {};
    return 0.0;
  }

  const double output = std::clamp(raw_output, -gains.output_limit, gains.output_limit);
  // 输出饱和时，只有积分变化能把输出推回限幅范围才接受本次积分。
  if ((raw_output - output) * (next_integral - state.integral_term) <= 0.0) {
    state.integral_term = next_integral;
  }

  state.previous_feedback = feedback;
  state.has_previous_feedback = true;
  return output;
}

}  // namespace swerve_effort_controller
