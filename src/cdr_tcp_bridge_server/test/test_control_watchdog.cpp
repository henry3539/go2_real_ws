#include "cdr_tcp_bridge_server/control_watchdog.hpp"

#include <gtest/gtest.h>

namespace cdr_tcp_bridge_server
{
namespace
{

TEST(ControlWatchdog, ExpiresOnceUsingReceiverMonotonicTime)
{
  ControlWatchdog watchdog(std::chrono::milliseconds(500));
  const auto start = ControlWatchdog::Clock::time_point{};
  watchdog.record(start);

  EXPECT_FALSE(watchdog.expire(start + std::chrono::milliseconds(500)));
  EXPECT_TRUE(watchdog.expire(start + std::chrono::milliseconds(501)));
  EXPECT_FALSE(watchdog.expire(start + std::chrono::milliseconds(1000)));
}

TEST(ControlWatchdog, ReconnectInvalidatesOldVelocityUntilFreshReceipt)
{
  ControlWatchdog watchdog(std::chrono::milliseconds(500));
  const auto start = ControlWatchdog::Clock::time_point{};
  watchdog.record(start);
  watchdog.invalidate();

  EXPECT_FALSE(watchdog.expire(start + std::chrono::seconds(1)));
  watchdog.record(start + std::chrono::seconds(2));
  EXPECT_FALSE(watchdog.expire(start + std::chrono::seconds(2) + std::chrono::milliseconds(499)));
  EXPECT_TRUE(watchdog.expire(start + std::chrono::seconds(2) + std::chrono::milliseconds(501)));
}

}  // namespace
}  // namespace cdr_tcp_bridge_server
