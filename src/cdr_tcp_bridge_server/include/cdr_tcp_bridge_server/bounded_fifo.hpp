#pragma once
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <chrono>
namespace cdr_tcp_bridge_server
{
// FIFO keeps IMU order. On overflow it discards the oldest item: bounded RAM
// and bounded latency, with the loss counted and exposed in statistics.
template<class T> class BoundedFifo
{
public:
  struct Item {std::shared_ptr<T> value; uint64_t sequence = 0;};
  explicit BoundedFifo(std::size_t capacity) : capacity_(capacity) {}
  void push(std::shared_ptr<T> value) {std::lock_guard<std::mutex> l(m_); ++received_; if(q_.size()==capacity_){q_.pop_front();++overflow_;} q_.push_back({std::move(value),received_}); cv_.notify_one();}
  Item pop_for(std::chrono::milliseconds timeout) {std::unique_lock<std::mutex> l(m_); cv_.wait_for(l,timeout,[this]{return !q_.empty();}); if(q_.empty())return {}; Item item=std::move(q_.front());q_.pop_front();return item;}
  uint64_t received()const{std::lock_guard<std::mutex>l(m_);return received_;} uint64_t overflow()const{std::lock_guard<std::mutex>l(m_);return overflow_;} std::size_t size()const{std::lock_guard<std::mutex>l(m_);return q_.size();}
private: const std::size_t capacity_; mutable std::mutex m_; std::condition_variable cv_; std::deque<Item> q_; uint64_t received_=0,overflow_=0;
};
}
