#pragma once

#include <chrono>
#include <mutex>
#include <stdexcept>

namespace cdr_tcp_bridge_server
{

// Tracks only receiver-local monotonic time. Sender wall-clock timestamps are
// intentionally not used for control expiry because the two hosts are unsynced.
class ControlWatchdog
{
public:
  using Clock = std::chrono::steady_clock;

  explicit ControlWatchdog(std::chrono::milliseconds timeout)
  : timeout_(timeout)
  {
    if (timeout_ <= std::chrono::milliseconds::zero()) {
      throw std::invalid_argument("control timeout must be positive");
    }
  }

  void record(Clock::time_point now)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_received_ = now;
    valid_ = true;
  }

  // Returns true exactly once for a valid command that has become stale.
  bool expire(Clock::time_point now)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!valid_ || now - last_received_ <= timeout_) {
      return false;
    }
    valid_ = false;
    return true;
  }

  void invalidate()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    valid_ = false;
  }

private:
  std::chrono::milliseconds timeout_;
  std::mutex mutex_;
  Clock::time_point last_received_{};
  bool valid_{false};
};

}  // namespace cdr_tcp_bridge_server
