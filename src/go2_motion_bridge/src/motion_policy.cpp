#include "go2_motion_bridge/motion_policy.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace go2_motion_bridge
{
namespace
{
double clamp_symmetric(double value, double limit)
{
  if (!std::isfinite(value)) {
    return 0.0;
  }
  return std::clamp(value, -limit, limit);
}

double slew(double target, double previous, double rate, double period)
{
  const double max_delta = rate * period;
  return previous + std::clamp(target - previous, -max_delta, max_delta);
}
}  // namespace

bool is_valid(const Limits & limits)
{
  return std::isfinite(limits.max_x) && std::isfinite(limits.max_y) &&
         std::isfinite(limits.max_yaw) && std::isfinite(limits.max_accel_x) &&
         std::isfinite(limits.max_accel_y) && std::isfinite(limits.max_accel_yaw) &&
         std::isfinite(limits.deadband) && std::isfinite(limits.min_in_place_angular_speed) &&
         limits.max_x >= 0.0 && limits.max_y >= 0.0 &&
         limits.max_yaw >= 0.0 && limits.max_accel_x >= 0.0 &&
         limits.max_accel_y >= 0.0 && limits.max_accel_yaw >= 0.0 && limits.deadband >= 0.0 &&
         limits.min_in_place_angular_speed >= 0.0;
}

Velocity sanitize_and_limit(const Velocity & requested, const Limits & limits)
{
  return {clamp_symmetric(requested.x, limits.max_x),
    clamp_symmetric(requested.y, limits.max_y),
    clamp_symmetric(requested.yaw, limits.max_yaw)};
}

Velocity apply_in_place_angular_speed_floor(const Velocity & requested, const Limits & limits)
{
  if (std::fabs(requested.x) >= kInPlaceLinearThreshold || requested.yaw == 0.0 ||
    limits.min_in_place_angular_speed <= 0.0)
  {
    return requested;
  }

  const double floor = std::min(limits.min_in_place_angular_speed, limits.max_yaw);
  if (std::fabs(requested.yaw) >= floor || floor <= 0.0) {
    return requested;
  }

  Velocity output = requested;
  output.yaw = std::copysign(floor, requested.yaw);
  return output;
}

Velocity slew_limit(const Velocity & target, const Velocity & previous,
  const Limits & limits, double period_seconds)
{
  if (!std::isfinite(period_seconds) || period_seconds <= 0.0) {
    return previous;
  }
  return {slew(target.x, previous.x, limits.max_accel_x, period_seconds),
    slew(target.y, previous.y, limits.max_accel_y, period_seconds),
    slew(target.yaw, previous.yaw, limits.max_accel_yaw, period_seconds)};
}

bool is_moving(const Velocity & velocity, double deadband)
{
  return std::fabs(velocity.x) > deadband || std::fabs(velocity.y) > deadband ||
         std::fabs(velocity.yaw) > deadband;
}

bool has_active_motion_target(const Velocity & target, const Limits & limits, bool timed_out)
{
  return !timed_out && is_moving(target, limits.deadband);
}

bool sdk_output_allowed(bool dry_run, bool enable_motion_output)
{
  return !dry_run && enable_motion_output;
}

std::string move_parameter(const Velocity & velocity)
{
  std::ostringstream json;
  json << std::fixed << std::setprecision(6)
       << "{\"x\":" << velocity.x << ",\"y\":" << velocity.y
       << ",\"z\":" << velocity.yaw << "}";
  return json.str();
}

CommandArbiter::CommandArbiter(double timeout_seconds)
: timeout_seconds_(timeout_seconds)
{
}

bool CommandArbiter::set_mode(const std::string & mode)
{
  if (mode == "autonomous" || mode == "auto") {
    mode_ = ControlMode::Autonomous;
    nav_velocity_ = {};
    nav_seen_ = false;
    return true;
  }
  if (mode == "teleop" || mode == "manual") {
    mode_ = ControlMode::Teleop;
    nav_velocity_ = {};
    nav_seen_ = false;
    teleop_velocity_ = {};
    teleop_seen_ = false;
    return true;
  }
  return false;
}

void CommandArbiter::receive_nav(const Velocity & velocity, double now_seconds)
{
  nav_velocity_ = velocity;
  nav_time_ = now_seconds;
  nav_seen_ = true;
}

bool CommandArbiter::receive_teleop(const Velocity & velocity, double now_seconds)
{
  const bool has_intent = is_moving(velocity, kTeleopActivationThreshold);
  if (mode_ == ControlMode::Autonomous) {
    if (!has_intent) {
      return false;
    }
    mode_ = ControlMode::Teleop;
    nav_velocity_ = {};
    nav_seen_ = false;
  }
  teleop_velocity_ = has_intent ? velocity : Velocity{};
  teleop_time_ = now_seconds;
  teleop_seen_ = true;
  return true;
}

void CommandArbiter::stop_teleop(double now_seconds)
{
  mode_ = ControlMode::Teleop;
  teleop_velocity_ = {};
  teleop_time_ = now_seconds;
  teleop_seen_ = true;
}

Selection CommandArbiter::select(double now_seconds) const
{
  if (mode_ == ControlMode::Teleop) {
    const bool timed_out = !teleop_seen_ || now_seconds - teleop_time_ > timeout_seconds_;
    return {timed_out ? Velocity{} : teleop_velocity_, timed_out, mode_};
  }
  const bool timed_out = !nav_seen_ || now_seconds - nav_time_ > timeout_seconds_;
  return {timed_out ? Velocity{} : nav_velocity_, timed_out, mode_};
}

ControlMode CommandArbiter::mode() const
{
  return mode_;
}

void CommandArbiter::reset_output()
{
  nav_velocity_ = {};
  teleop_velocity_ = {};
  nav_seen_ = false;
  teleop_seen_ = false;
}

}  // namespace go2_motion_bridge
