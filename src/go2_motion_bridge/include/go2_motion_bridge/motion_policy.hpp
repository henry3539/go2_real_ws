#pragma once

#include <string>

namespace go2_motion_bridge
{

inline constexpr double kTeleopActivationThreshold = 0.02;
inline constexpr double kInPlaceLinearThreshold = 0.02;

struct Velocity
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Limits
{
  double max_x{0.25};
  double max_y{0.0};
  double max_yaw{0.60};
  double max_accel_x{0.50};
  double max_accel_y{0.50};
  double max_accel_yaw{1.00};
  double deadband{0.01};
  double min_in_place_angular_speed{0.15};
};

enum class ControlMode
{
  Autonomous,
  Teleop
};

struct Selection
{
  Velocity velocity;
  bool timed_out{false};
  ControlMode mode{ControlMode::Autonomous};
};

bool is_valid(const Limits & limits);
Velocity sanitize_and_limit(const Velocity & requested, const Limits & limits);
Velocity apply_in_place_angular_speed_floor(const Velocity & requested, const Limits & limits);
Velocity slew_limit(const Velocity & target, const Velocity & previous,
  const Limits & limits, double period_seconds);
bool is_moving(const Velocity & velocity, double deadband);
bool has_active_motion_target(const Velocity & target, const Limits & limits, bool timed_out);
bool sdk_output_allowed(bool dry_run, bool enable_motion_output);
std::string move_parameter(const Velocity & velocity);

class CommandArbiter
{
public:
  explicit CommandArbiter(double timeout_seconds);

  bool set_mode(const std::string & mode);
  void receive_nav(const Velocity & velocity, double now_seconds);
  bool receive_teleop(const Velocity & velocity, double now_seconds);
  void stop_teleop(double now_seconds);
  Selection select(double now_seconds) const;
  ControlMode mode() const;
  void reset_output();

private:
  double timeout_seconds_;
  ControlMode mode_{ControlMode::Autonomous};
  Velocity nav_velocity_;
  Velocity teleop_velocity_;
  double nav_time_{0.0};
  double teleop_time_{0.0};
  bool nav_seen_{false};
  bool teleop_seen_{false};
};

}  // namespace go2_motion_bridge
