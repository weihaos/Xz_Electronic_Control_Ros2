#pragma once

namespace swerve_effort_controller
{

struct PidGains
{
  double kp;
  double ki;
  double kd;
  double output_limit;
};

struct PidState
{
  double integral_term = 0.0;
  double previous_feedback = 0.0;
  bool has_previous_feedback = false;
};

// 计算一轮 PID。每个控制环保存自己的状态，dt 使用当前控制周期的秒数。
double pid(const PidGains & gains, double target, double feedback, double dt, PidState & state);

}  // namespace swerve_effort_controller
