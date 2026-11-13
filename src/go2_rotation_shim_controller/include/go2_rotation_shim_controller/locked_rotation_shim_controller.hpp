// Copyright 2026
// SPDX-License-Identifier: Apache-2.0

#ifndef GO2_ROTATION_SHIM_CONTROLLER__LOCKED_ROTATION_SHIM_CONTROLLER_HPP_
#define GO2_ROTATION_SHIM_CONTROLLER__LOCKED_ROTATION_SHIM_CONTROLLER_HPP_

#include <string>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_rotation_shim_controller/nav2_rotation_shim_controller.hpp"

namespace go2_rotation_shim_controller
{

enum class RotationDirection
{
  NONE,
  CLOCKWISE,
  COUNTERCLOCKWISE
};

enum class RotationState
{
  IDLE,
  ROTATING,
  BLOCKED
};

class LockedRotationShimController
  : public nav2_rotation_shim_controller::RotationShimController
{
public:
  void activate() override;
  void deactivate() override;
  void cleanup() override;
  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  static RotationDirection directionForHeading(double angular_distance);
  static double signedAngularVelocity(RotationDirection direction, double magnitude);

protected:
  RotationDirection selectOrKeepDirection(double angular_distance);
  void clearRotationLock();
  geometry_msgs::msg::TwistStamped stopCommand(
    const geometry_msgs::msg::PoseStamped & pose) const;
  geometry_msgs::msg::TwistStamped computeLockedRotateCommand(
    const double & angular_distance_to_heading,
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity);

  RotationDirection locked_direction_{RotationDirection::NONE};
  bool rotation_locked_{false};
  RotationState rotation_state_{RotationState::IDLE};
};

}  // namespace go2_rotation_shim_controller

#endif  // GO2_ROTATION_SHIM_CONTROLLER__LOCKED_ROTATION_SHIM_CONTROLLER_HPP_
