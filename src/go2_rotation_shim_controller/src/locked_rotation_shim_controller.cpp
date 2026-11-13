// Copyright 2026
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "pluginlib/class_list_macros.hpp"
#include "go2_rotation_shim_controller/locked_rotation_shim_controller.hpp"

namespace go2_rotation_shim_controller
{

void LockedRotationShimController::activate()
{
  nav2_rotation_shim_controller::RotationShimController::activate();
  clearRotationLock();
}

void LockedRotationShimController::deactivate()
{
  clearRotationLock();
  nav2_rotation_shim_controller::RotationShimController::deactivate();
}

void LockedRotationShimController::cleanup()
{
  clearRotationLock();
  nav2_rotation_shim_controller::RotationShimController::cleanup();
}

void LockedRotationShimController::setPlan(const nav_msgs::msg::Path & path)
{
  // Humble's ControllerServer calls setPlan only for a new FollowPath action
  // or a preempted action, never for an ordinary controller cycle.
  clearRotationLock();
  nav2_rotation_shim_controller::RotationShimController::setPlan(path);
}

RotationDirection LockedRotationShimController::directionForHeading(
  const double angular_distance)
{
  return angular_distance > 0.0 ?
    RotationDirection::COUNTERCLOCKWISE : RotationDirection::CLOCKWISE;
}

double LockedRotationShimController::signedAngularVelocity(
  const RotationDirection direction, const double magnitude)
{
  if (direction == RotationDirection::CLOCKWISE) {
    return -std::abs(magnitude);
  }
  if (direction == RotationDirection::COUNTERCLOCKWISE) {
    return std::abs(magnitude);
  }
  return 0.0;
}

RotationDirection LockedRotationShimController::selectOrKeepDirection(
  const double angular_distance)
{
  if (!rotation_locked_) {
    locked_direction_ = directionForHeading(angular_distance);
    rotation_locked_ = true;
    RCLCPP_DEBUG(
      logger_, "Locked path-heading rotation direction to %s",
      locked_direction_ == RotationDirection::CLOCKWISE ? "clockwise" : "counterclockwise");
  }
  return locked_direction_;
}

void LockedRotationShimController::clearRotationLock()
{
  locked_direction_ = RotationDirection::NONE;
  rotation_locked_ = false;
  rotation_state_ = RotationState::IDLE;
}

geometry_msgs::msg::TwistStamped LockedRotationShimController::stopCommand(
  const geometry_msgs::msg::PoseStamped & pose) const
{
  geometry_msgs::msg::TwistStamped command;
  command.header = pose.header;
  return command;
}

geometry_msgs::msg::TwistStamped
LockedRotationShimController::computeLockedRotateCommand(
  const double & angular_distance_to_heading,
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity)
{
  const auto direction = selectOrKeepDirection(angular_distance_to_heading);

  const double current = closed_loop_ ? velocity.angular.z : last_angular_vel_;
  const double measured_angular_vel =
    current == std::numeric_limits<double>::max() ? 0.0 : current;
  const double target_angular_vel =
    signedAngularVelocity(direction, rotate_to_heading_angular_vel_);
  const double min_feasible_angular_speed =
    measured_angular_vel - max_angular_accel_ * control_duration_;
  const double max_feasible_angular_speed =
    measured_angular_vel + max_angular_accel_ * control_duration_;

  geometry_msgs::msg::TwistStamped command;
  command.header = pose.header;
  command.twist.angular.z = std::clamp(
    target_angular_vel, min_feasible_angular_speed, max_feasible_angular_speed);

  // Do not let acceleration limiting carry an opposite-sign command into a
  // newly locked turn. Zero is a safe neutral braking command until feedback
  // reports that the prior rotation has stopped or changed direction.
  if ((target_angular_vel > 0.0 && command.twist.angular.z < 0.0) ||
    (target_angular_vel < 0.0 && command.twist.angular.z > 0.0))
  {
    command.twist.angular.z = 0.0;
  }

  // Use the upstream footprint simulation with the locked command. It throws
  // for lethal or unknown space, which is converted to a persistent zero command.
  isCollisionFree(command, angular_distance_to_heading, pose);
  return command;
}

geometry_msgs::msg::TwistStamped LockedRotationShimController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  // The deployed configuration leaves final goal-yaw alignment to DWB.
  // Preserve the upstream implementation should that optional feature be enabled.
  if (rotate_to_goal_heading_) {
    return nav2_rotation_shim_controller::RotationShimController::computeVelocityCommands(
      pose, velocity, goal_checker);
  }

  if (rotation_state_ == RotationState::BLOCKED) {
    return stopCommand(pose);
  }

  if (path_updated_) {
    nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*(costmap->getMutex()));
    std::lock_guard<std::mutex> controller_lock(mutex_);

    try {
      const auto sampled_pt_base = transformPoseToBaseFrame(getSampledPathPt());
      const double angular_distance_to_heading =
        std::atan2(sampled_pt_base.position.y, sampled_pt_base.position.x);
      const double angular_threshold =
        in_rotation_ ? angular_disengage_threshold_ : angular_dist_threshold_;

      if (std::abs(angular_distance_to_heading) > angular_threshold) {
        in_rotation_ = true;
        rotation_state_ = RotationState::ROTATING;
        try {
          auto command = computeLockedRotateCommand(
            angular_distance_to_heading, pose, velocity);
          last_angular_vel_ = command.twist.angular.z;
          return command;
        } catch (const std::runtime_error & error) {
          rotation_state_ = RotationState::BLOCKED;
          last_angular_vel_ = 0.0;
          RCLCPP_ERROR(
            logger_,
            "Locked rotation is BLOCKED; holding zero angular velocity until a new path: %s",
            error.what());
          return stopCommand(pose);
        }
      }

      // This is the original Rotation Shim handoff condition. A completed turn
      // releases the direction before DWB resumes normal path tracking.
      path_updated_ = false;
      in_rotation_ = false;
      clearRotationLock();
    } catch (const std::runtime_error & error) {
      RCLCPP_DEBUG(
        logger_, "Unable to sample or transform path heading; passing to DWB: %s", error.what());
      path_updated_ = false;
      in_rotation_ = false;
      clearRotationLock();
    }
  }

  in_rotation_ = false;
  clearRotationLock();
  auto command = primary_controller_->computeVelocityCommands(pose, velocity, goal_checker);
  last_angular_vel_ = command.twist.angular.z;
  return command;
}

}  // namespace go2_rotation_shim_controller

PLUGINLIB_EXPORT_CLASS(
  go2_rotation_shim_controller::LockedRotationShimController,
  nav2_core::Controller)
