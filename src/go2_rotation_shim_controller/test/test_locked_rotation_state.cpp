#include <gtest/gtest.h>

#include "pluginlib/class_loader.hpp"
#include "go2_rotation_shim_controller/locked_rotation_shim_controller.hpp"

namespace controller = go2_rotation_shim_controller;

class InspectableLockedRotationShimController
  : public controller::LockedRotationShimController
{
public:
  using controller::LockedRotationShimController::clearRotationLock;
  using controller::LockedRotationShimController::locked_direction_;
  using controller::LockedRotationShimController::rotation_locked_;
  using controller::LockedRotationShimController::rotation_state_;
  using controller::LockedRotationShimController::rotate_to_goal_heading_;
  using controller::LockedRotationShimController::selectOrKeepDirection;
};

TEST(LockedRotationDirection, CounterclockwiseLockPersistsAcrossSignedErrors)
{
  InspectableLockedRotationShimController shim;
  auto direction = shim.selectOrKeepDirection(160.0);
  EXPECT_EQ(direction, controller::RotationDirection::COUNTERCLOCKWISE);

  for (const double error : {150.0, 120.0, 80.0, 30.0, -10.0, -90.0}) {
    EXPECT_EQ(shim.selectOrKeepDirection(error), controller::RotationDirection::COUNTERCLOCKWISE);
    EXPECT_GT(controller::LockedRotationShimController::signedAngularVelocity(direction, 0.60), 0.0);
  }
}

TEST(LockedRotationDirection, ClockwiseLockPersistsAcrossSignedErrors)
{
  InspectableLockedRotationShimController shim;
  auto direction = shim.selectOrKeepDirection(-160.0);
  EXPECT_EQ(direction, controller::RotationDirection::CLOCKWISE);

  for (const double error : {-150.0, -120.0, -80.0, -30.0, 10.0, 90.0}) {
    EXPECT_EQ(shim.selectOrKeepDirection(error), controller::RotationDirection::CLOCKWISE);
    EXPECT_LT(controller::LockedRotationShimController::signedAngularVelocity(direction, 0.60), 0.0);
  }
}

TEST(LockedRotationDirection, LockedDirectionNeverMapsToTheOppositeSign)
{
  const auto clockwise = controller::LockedRotationShimController::directionForHeading(-160.0);
  const auto counterclockwise = controller::LockedRotationShimController::directionForHeading(160.0);
  EXPECT_LE(
    controller::LockedRotationShimController::signedAngularVelocity(clockwise, 0.60), 0.0);
  EXPECT_GE(
    controller::LockedRotationShimController::signedAngularVelocity(counterclockwise, 0.60), 0.0);
}

TEST(LockedRotationDirection, PiBoundaryDoesNotChangeExistingLock)
{
  InspectableLockedRotationShimController shim;
  const auto clockwise = shim.selectOrKeepDirection(-179.0);
  for (const double error : {179.0, -179.0, 180.0, -180.0}) {
    EXPECT_EQ(shim.selectOrKeepDirection(error), controller::RotationDirection::CLOCKWISE);
    EXPECT_LT(controller::LockedRotationShimController::signedAngularVelocity(clockwise, 0.60), 0.0);
  }
}

TEST(LockedRotationDirection, BlockedRotationReturnsZeroWithoutCallingDwb)
{
  InspectableLockedRotationShimController shim;
  shim.rotate_to_goal_heading_ = false;
  shim.rotation_state_ = controller::RotationState::BLOCKED;
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "body";
  const auto command = shim.computeVelocityCommands(pose, geometry_msgs::msg::Twist{}, nullptr);
  EXPECT_DOUBLE_EQ(command.twist.angular.z, 0.0);
  EXPECT_DOUBLE_EQ(command.twist.linear.x, 0.0);
  EXPECT_EQ(shim.rotation_state_, controller::RotationState::BLOCKED);
}

TEST(LockedRotationDirection, NewRotationMayChooseANewDirectionAfterRelease)
{
  const auto first = controller::LockedRotationShimController::directionForHeading(160.0);
  const auto second = controller::LockedRotationShimController::directionForHeading(-160.0);
  EXPECT_EQ(first, controller::RotationDirection::COUNTERCLOCKWISE);
  EXPECT_EQ(second, controller::RotationDirection::CLOCKWISE);
}

TEST(LockedRotationDirection, ReleaseClearsDirectionAndBlockedState)
{
  InspectableLockedRotationShimController shim;
  shim.locked_direction_ = controller::RotationDirection::CLOCKWISE;
  shim.rotation_locked_ = true;
  shim.rotation_state_ = controller::RotationState::BLOCKED;
  shim.clearRotationLock();

  EXPECT_EQ(shim.locked_direction_, controller::RotationDirection::NONE);
  EXPECT_FALSE(shim.rotation_locked_);
  EXPECT_EQ(shim.rotation_state_, controller::RotationState::IDLE);
}

TEST(LockedRotationDirection, PluginlibCanCreateTheCustomPlugin)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  const auto plugin = loader.createSharedInstance(
    "go2_rotation_shim_controller::LockedRotationShimController");
  EXPECT_NE(plugin, nullptr);
}
