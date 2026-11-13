#include <algorithm>

#include <gtest/gtest.h>

#include "nav2_core/controller.hpp"
#include "pluginlib/class_loader.hpp"

TEST(PluginlibDiscovery, FindsAndLoadsLockedRotationShimWithoutLinkingIt)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  const auto declared_classes = loader.getDeclaredClasses();
  const std::string plugin_type =
    "go2_rotation_shim_controller::LockedRotationShimController";

  EXPECT_NE(
    std::find(declared_classes.begin(), declared_classes.end(), plugin_type),
    declared_classes.end());

  const auto plugin = loader.createSharedInstance(plugin_type);
  EXPECT_NE(plugin, nullptr);
}
