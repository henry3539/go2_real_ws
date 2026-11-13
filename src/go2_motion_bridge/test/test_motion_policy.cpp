#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "go2_motion_bridge/motion_policy.hpp"

namespace bridge = go2_motion_bridge;

TEST(MotionPolicy, SanitizesAndClampsEachAxis)
{
  const bridge::Limits limits{0.25, 0.10, 0.60, 0.50, 0.50, 1.00, 0.01};
  const auto output = bridge::sanitize_and_limit({1.0, -1.0, std::numeric_limits<double>::quiet_NaN()}, limits);
  EXPECT_DOUBLE_EQ(output.x, 0.25);
  EXPECT_DOUBLE_EQ(output.y, -0.10);
  EXPECT_DOUBLE_EQ(output.yaw, 0.0);
}

TEST(MotionPolicy, RaisesSmallPositiveInPlaceRotationToConfiguredFloor)
{
  bridge::Limits limits;
  const auto output = bridge::apply_in_place_angular_speed_floor({0.0, 0.0, 0.055}, limits);

  EXPECT_DOUBLE_EQ(output.x, 0.0);
  EXPECT_DOUBLE_EQ(output.yaw, 0.15);
}

TEST(MotionPolicy, RaisesSmallNegativeInPlaceRotationToConfiguredFloor)
{
  bridge::Limits limits;
  const auto output = bridge::apply_in_place_angular_speed_floor({0.0, 0.0, -0.055}, limits);

  EXPECT_DOUBLE_EQ(output.x, 0.0);
  EXPECT_DOUBLE_EQ(output.yaw, -0.15);
}

TEST(MotionPolicy, LeavesZeroRotationAtZero)
{
  bridge::Limits limits;
  const auto output = bridge::apply_in_place_angular_speed_floor({}, limits);

  EXPECT_DOUBLE_EQ(output.x, 0.0);
  EXPECT_DOUBLE_EQ(output.yaw, 0.0);
}

TEST(MotionPolicy, LeavesLowRotationUnchangedWhileTranslating)
{
  bridge::Limits limits;
  const auto output = bridge::apply_in_place_angular_speed_floor({0.10, 0.0, 0.055}, limits);

  EXPECT_DOUBLE_EQ(output.x, 0.10);
  EXPECT_DOUBLE_EQ(output.yaw, 0.055);
}

TEST(MotionPolicy, LeavesRotationAtOrAboveFloorUnchanged)
{
  bridge::Limits limits;
  const auto output = bridge::apply_in_place_angular_speed_floor({0.0, 0.0, 0.15}, limits);

  EXPECT_DOUBLE_EQ(output.yaw, 0.15);
}

TEST(MotionPolicy, InPlaceFloorCannotExceedMaximumAngularSpeed)
{
  bridge::Limits limits;
  limits.max_yaw = 0.10;
  limits.min_in_place_angular_speed = 0.15;
  const auto output = bridge::apply_in_place_angular_speed_floor({0.0, 0.0, 0.055}, limits);

  EXPECT_DOUBLE_EQ(output.yaw, 0.10);
  EXPECT_LE(std::fabs(output.yaw), limits.max_yaw);
}

TEST(MotionPolicy, EnforcesRateLimitUsingActualControlPeriod)
{
  const bridge::Limits limits{0.25, 0.0, 0.60, 0.50, 0.50, 1.00, 0.01};
  const auto output = bridge::slew_limit({0.25, 0.0, 0.60}, {0.0, 0.0, 0.0}, limits, 0.05);
  EXPECT_DOUBLE_EQ(output.x, 0.025);
  EXPECT_DOUBLE_EQ(output.y, 0.0);
  EXPECT_DOUBLE_EQ(output.yaw, 0.05);
}

TEST(MotionPolicy, KeepsLowAngularCommandsAndSlewsFromPreviousOutput)
{
  const bridge::Limits limits{0.25, 0.0, 0.50, 0.50, 0.50, 1.00, 0.01};
  EXPECT_TRUE(bridge::is_moving({0.0, 0.0, -0.055}, limits.deadband));
  EXPECT_TRUE(bridge::is_moving({0.0, 0.0, -0.164}, limits.deadband));

  const auto output = bridge::slew_limit(
    {0.0, 0.0, -0.055}, {0.0, 0.0, -0.164}, limits, 0.05);
  EXPECT_DOUBLE_EQ(output.yaw, -0.114);
}

TEST(MotionPolicy, ReversalCanTemporarilyLandInsideOutputDeadband)
{
  const bridge::Limits limits{0.25, 0.0, 0.50, 0.50, 0.50, 1.00, 0.01};
  const bridge::Velocity target{0.0, 0.0, -0.011};
  const auto output = bridge::slew_limit(
    target, {0.0, 0.0, 0.051}, limits, 0.05);

  EXPECT_TRUE(bridge::is_moving(target, limits.deadband));
  EXPECT_NEAR(output.yaw, 0.001, 1e-12);
  EXPECT_FALSE(bridge::is_moving(output, limits.deadband));
}

TEST(MotionPolicy, PositiveToNegativeTargetKeepsMoveActiveThroughDeadband)
{
  const bridge::Limits limits{0.25, 0.0, 0.50, 0.50, 0.50, 1.00, 0.01};
  const bridge::Velocity target{0.0, 0.0, -0.5};
  const auto output = bridge::slew_limit(target, {0.0, 0.0, 0.05}, limits, 0.05);

  EXPECT_NEAR(output.yaw, 0.0, 1e-12);
  EXPECT_FALSE(bridge::is_moving(output, limits.deadband));
  EXPECT_TRUE(bridge::has_active_motion_target(target, limits, false));
}

TEST(MotionPolicy, NegativeToPositiveTargetKeepsMoveActiveThroughDeadband)
{
  const bridge::Limits limits{0.25, 0.0, 0.50, 0.50, 0.50, 1.00, 0.01};
  const bridge::Velocity target{0.0, 0.0, 0.5};
  const auto output = bridge::slew_limit(target, {0.0, 0.0, -0.05}, limits, 0.05);

  EXPECT_NEAR(output.yaw, 0.0, 1e-12);
  EXPECT_FALSE(bridge::is_moving(output, limits.deadband));
  EXPECT_TRUE(bridge::has_active_motion_target(target, limits, false));
}

TEST(MotionPolicy, NonzeroTargetRemainsActiveForLoggedReversalCase)
{
  const bridge::Limits limits{0.25, 0.0, 0.50, 0.50, 0.50, 1.00, 0.01};
  const bridge::Velocity target{0.0, 0.0, -0.5};
  const auto output = bridge::slew_limit(target, {0.0, 0.0, 0.05}, limits, 0.05);

  EXPECT_DOUBLE_EQ(output.yaw, 0.0);
  EXPECT_TRUE(bridge::has_active_motion_target(target, limits, false));
  EXPECT_FALSE(bridge::has_active_motion_target(target, limits, true));
  EXPECT_FALSE(bridge::has_active_motion_target({}, limits, false));
}

TEST(MotionPolicy, ReversalPreservesAccelerationLimitWithoutJump)
{
  const bridge::Limits limits{0.25, 0.0, 0.50, 0.50, 0.50, 1.00, 0.01};
  const double period = 0.05;
  const double max_step = limits.max_accel_yaw * period;
  auto output = bridge::Velocity{0.0, 0.0, 0.5};

  for (int i = 0; i < 20; ++i) {
    const auto next = bridge::slew_limit({0.0, 0.0, -0.5}, output, limits, period);
    EXPECT_LE(std::fabs(next.yaw - output.yaw), max_step + 1e-12);
    output = next;
  }
  EXPECT_LT(output.yaw, 0.0);
}

TEST(MotionPolicy, DetectsZeroAndRejectsInvalidLimits)
{
  EXPECT_FALSE(bridge::is_moving({0.009, 0.0, 0.0}, 0.01));
  EXPECT_TRUE(bridge::is_moving({0.011, 0.0, 0.0}, 0.01));
  bridge::Limits invalid;
  invalid.max_x = -0.1;
  EXPECT_FALSE(bridge::is_valid(invalid));
}

TEST(MotionPolicy, SupportsForwardReverseRotationAndArcCommands)
{
  EXPECT_EQ(bridge::move_parameter({0.25, 0.0, 0.0}), "{\"x\":0.250000,\"y\":0.000000,\"z\":0.000000}");
  EXPECT_EQ(bridge::move_parameter({-0.25, 0.0, 0.0}), "{\"x\":-0.250000,\"y\":0.000000,\"z\":0.000000}");
  EXPECT_EQ(bridge::move_parameter({0.0, 0.0, -0.6}), "{\"x\":0.000000,\"y\":0.000000,\"z\":-0.600000}");
  EXPECT_EQ(bridge::move_parameter({0.2, 0.1, 0.3}), "{\"x\":0.200000,\"y\":0.100000,\"z\":0.300000}");
}

TEST(MotionPolicy, RequiresBothMotionOutputGates)
{
  EXPECT_FALSE(bridge::sdk_output_allowed(true, false));
  EXPECT_FALSE(bridge::sdk_output_allowed(true, true));
  EXPECT_FALSE(bridge::sdk_output_allowed(false, false));
  EXPECT_TRUE(bridge::sdk_output_allowed(false, true));
}

TEST(CommandArbiter, TeleopTakesLatchedPriorityOverNav)
{
  bridge::CommandArbiter arbiter(0.5);
  arbiter.receive_nav({0.2, 0.0, 0.0}, 1.0);
  ASSERT_DOUBLE_EQ(arbiter.select(1.1).velocity.x, 0.2);

  ASSERT_TRUE(arbiter.receive_teleop({-0.1, 0.0, 0.4}, 1.2));
  arbiter.receive_nav({0.25, 0.0, 0.0}, 1.3);
  const auto selection = arbiter.select(1.4);
  EXPECT_EQ(selection.mode, bridge::ControlMode::Teleop);
  EXPECT_DOUBLE_EQ(selection.velocity.x, -0.1);
  EXPECT_DOUBLE_EQ(selection.velocity.yaw, 0.4);
}

TEST(CommandArbiter, AutonomousTeleopZeroAndNoiseDoNotTakeOverOrStopNav)
{
  bridge::CommandArbiter arbiter(0.5);
  arbiter.receive_nav({0.2, 0.0, 0.0}, 1.0);
  EXPECT_FALSE(arbiter.receive_teleop({0.0, 0.0, 0.0}, 1.1));
  EXPECT_FALSE(arbiter.receive_teleop({0.019, -0.01, 0.015}, 1.2));
  const auto selection = arbiter.select(1.3);
  EXPECT_EQ(selection.mode, bridge::ControlMode::Autonomous);
  EXPECT_FALSE(selection.timed_out);
  EXPECT_DOUBLE_EQ(selection.velocity.x, 0.2);
}

TEST(CommandArbiter, FirstNonzeroTeleopCommandTakesOverAndIsNotLost)
{
  bridge::CommandArbiter arbiter(0.5);
  arbiter.receive_nav({0.2, 0.0, 0.0}, 1.0);
  ASSERT_TRUE(arbiter.receive_teleop({-0.1, 0.0, 0.3}, 1.1));
  const auto selection = arbiter.select(1.2);
  EXPECT_EQ(selection.mode, bridge::ControlMode::Teleop);
  EXPECT_FALSE(selection.timed_out);
  EXPECT_DOUBLE_EQ(selection.velocity.x, -0.1);
  EXPECT_DOUBLE_EQ(selection.velocity.yaw, 0.3);
}

TEST(CommandArbiter, AnyVelocityAxisCanTriggerTeleopTakeover)
{
  for (const auto & command : {
      bridge::Velocity{0.0, 0.03, 0.0}, bridge::Velocity{0.0, 0.0, -0.03}}) {
    bridge::CommandArbiter arbiter(0.5);
    EXPECT_TRUE(arbiter.receive_teleop(command, 1.0));
    EXPECT_EQ(arbiter.mode(), bridge::ControlMode::Teleop);
  }
  bridge::CommandArbiter linear_x_arbiter(0.5);
  EXPECT_TRUE(linear_x_arbiter.receive_teleop({-0.03, 0.0, 0.0}, 1.0));
}

TEST(CommandArbiter, TeleopZeroStopsAndKeepsLatchedOwnership)
{
  bridge::CommandArbiter arbiter(0.5);
  ASSERT_TRUE(arbiter.receive_teleop({0.1, 0.0, 0.0}, 1.0));
  ASSERT_TRUE(arbiter.receive_teleop({0.0, 0.0, 0.0}, 1.1));
  arbiter.receive_nav({0.2, 0.0, 0.0}, 1.2);
  const auto selection = arbiter.select(1.3);
  EXPECT_EQ(selection.mode, bridge::ControlMode::Teleop);
  EXPECT_FALSE(selection.timed_out);
  EXPECT_FALSE(bridge::is_moving(selection.velocity, 0.01));
}

TEST(CommandArbiter, TeleopTimeoutStopsWithoutAutomaticAutonomousFallback)
{
  bridge::CommandArbiter arbiter(0.5);
  ASSERT_TRUE(arbiter.receive_teleop({0.1, 0.0, 0.0}, 1.0));
  arbiter.receive_teleop({0.1, 0.0, 0.0}, 2.0);
  arbiter.receive_nav({0.2, 0.0, 0.0}, 2.1);
  const auto selection = arbiter.select(2.6);
  EXPECT_EQ(selection.mode, bridge::ControlMode::Teleop);
  EXPECT_TRUE(selection.timed_out);
  EXPECT_FALSE(bridge::is_moving(selection.velocity, 0.01));
}

TEST(CommandArbiter, RequiresExplicitFreshAutonomousCommandToResume)
{
  bridge::CommandArbiter arbiter(0.5);
  arbiter.receive_teleop({0.1, 0.0, 0.0}, 1.0);
  arbiter.receive_nav({0.2, 0.0, 0.0}, 1.1);
  ASSERT_TRUE(arbiter.set_mode("autonomous"));
  auto selection = arbiter.select(1.2);
  EXPECT_EQ(selection.mode, bridge::ControlMode::Autonomous);
  EXPECT_TRUE(selection.timed_out);

  arbiter.receive_nav({-0.2, 0.0, -0.3}, 1.3);
  selection = arbiter.select(1.4);
  EXPECT_FALSE(selection.timed_out);
  EXPECT_DOUBLE_EQ(selection.velocity.x, -0.2);
  EXPECT_DOUBLE_EQ(selection.velocity.yaw, -0.3);
  EXPECT_FALSE(arbiter.set_mode("stand"));
}

TEST(CommandArbiter, ExplicitTeleopStopRemainsLatched)
{
  bridge::CommandArbiter arbiter(0.5);
  arbiter.receive_nav({0.2, 0.0, 0.0}, 1.0);
  arbiter.stop_teleop(1.1);
  arbiter.receive_nav({0.25, 0.0, 0.0}, 1.2);
  const auto selection = arbiter.select(1.3);
  EXPECT_EQ(selection.mode, bridge::ControlMode::Teleop);
  EXPECT_FALSE(selection.timed_out);
  EXPECT_FALSE(bridge::is_moving(selection.velocity, 0.01));
}
