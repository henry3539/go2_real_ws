#include "cdr_tcp_bridge_client/generic_compat.hpp"
#include "cdr_tcp_bridge_client/protocol.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <std_msgs/msg/string.hpp>
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace cdr_tcp_bridge_client
{
using std::placeholders::_1;
namespace
{
using namespace std::chrono_literals;
void close_fd(int & fd) {if (fd >= 0) {::close(fd); fd = -1;}}
sockaddr_in endpoint(const std::string & ip, uint16_t port) {
  sockaddr_in e{}; e.sin_family = AF_INET; e.sin_port = htons(port);
  if (::inet_pton(AF_INET, ip.c_str(), &e.sin_addr) != 1) {throw std::runtime_error("not a numeric IPv4 address: " + ip);} return e;
}
void nonblocking(int fd) {const int flags = ::fcntl(fd, F_GETFL, 0); if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {throw std::runtime_error("fcntl(O_NONBLOCK): " + std::string(std::strerror(errno)));}}
void configure(int fd, int buffer) {const int yes = 1; (void)::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes)); (void)::setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &yes, sizeof(yes)); if (buffer > 0) {(void)::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &buffer, sizeof(buffer));} nonblocking(fd);}
void check_local_address(const std::string & ip) {
  int fd = ::socket(AF_INET, SOCK_STREAM, 0); if (fd < 0) {throw std::runtime_error("socket: " + std::string(std::strerror(errno)));}
  const auto local = endpoint(ip, 0); const int rc = ::bind(fd, reinterpret_cast<const sockaddr *>(&local), sizeof(local)); const std::string error = rc == 0 ? "" : std::strerror(errno); ::close(fd);
  if (rc != 0) {throw std::runtime_error("configured local_ip '" + ip + "' is not available: " + error);}
}
int connect_one(const std::string & local_ip, const std::string & server_ip, uint16_t port, int timeout_ms, int buffer) {
  int fd = ::socket(AF_INET, SOCK_STREAM, 0); if (fd < 0) {return -1;}
  try {
    const auto local = endpoint(local_ip, 0); if (::bind(fd, reinterpret_cast<const sockaddr *>(&local), sizeof(local)) < 0) {throw std::runtime_error("local bind " + local_ip + " failed: " + std::string(std::strerror(errno)));}
    nonblocking(fd); const auto remote = endpoint(server_ip, port); const int rc = ::connect(fd, reinterpret_cast<const sockaddr *>(&remote), sizeof(remote));
    if (rc < 0 && errno != EINPROGRESS) {close_fd(fd); return -1;}
    if (rc < 0) {pollfd p{fd, POLLOUT, 0}; if (::poll(&p, 1, timeout_ms) <= 0) {close_fd(fd); return -1;} int error = 0; socklen_t n = sizeof(error); if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &n) < 0 || error != 0) {close_fd(fd); return -1;}}
    configure(fd, buffer); return fd;
  } catch (...) {close_fd(fd); throw;}
}
rclcpp::QoS qos_from(const std::string & reliability, int depth) {
  if (depth < 1) {throw std::runtime_error("qos_depth must be positive");} rclcpp::QoS q{rclcpp::KeepLast(depth)};
  if (reliability == "best_effort") {q.best_effort();} else if (reliability == "reliable") {q.reliable();} else {throw std::runtime_error("qos_reliability must be best_effort or reliable");} return q.durability_volatile();
}
struct Channel {
  uint16_t id; std::string topic; std::string type; uint16_t port; std::size_t max_payload;
  GenericPublisher::SharedPtr publisher;
#if !GO2_CDR_HAS_NATIVE_GENERIC
  std::shared_ptr<rcpputils::SharedLibrary> typesupport_library;
#endif
  std::atomic<uint64_t> received{0}, published{0}, missing{0}, invalid{0}, reconnects{0}, latency_sum_ns{0}, latency_samples{0};
  uint64_t last_sequence = 0;
  Channel(uint16_t channel_id, std::string channel_topic, std::string channel_type,
    uint16_t channel_port, std::size_t payload_limit)
  : id(channel_id), topic(std::move(channel_topic)), type(std::move(channel_type)),
    port(channel_port), max_payload(payload_limit) {}
};
struct ControlFrame {
  uint64_t order;
  std::chrono::steady_clock::time_point created_at;
  std::vector<uint8_t> payload;
};
}  // namespace

class Client final : public rclcpp::Node
{
public:
  Client() : Node("cdr_tcp_bridge_client") {
    const auto mode = declare_parameter<std::string>("mode", "wifi");
    const auto wifi_local = declare_parameter<std::string>("wifi_local_ip", "192.168.50.100");
    const auto wifi_server = declare_parameter<std::string>("wifi_server_ip", "192.168.50.101");
    const auto eth_local = declare_parameter<std::string>("ethernet_local_ip", "192.168.123.99");
    const auto eth_server = declare_parameter<std::string>("ethernet_server_ip", "192.168.123.18");
    local_ip_ = declare_parameter<std::string>("local_ip", ""); server_ip_ = declare_parameter<std::string>("server_ip", "");
    if (mode == "wifi") {if (local_ip_.empty()) {local_ip_ = wifi_local;} if (server_ip_.empty()) {server_ip_ = wifi_server;}}
    else if (mode == "ethernet") {if (local_ip_.empty()) {local_ip_ = eth_local;} if (server_ip_.empty()) {server_ip_ = eth_server;}}
    else {throw std::runtime_error("mode must be wifi or ethernet");}
    const int lidar_port = declare_parameter<int>("lidar_port", 5556), imu_port = declare_parameter<int>("imu_port", 5557), lowstate_port = declare_parameter<int>("lowstate_port", 5558), control_port = declare_parameter<int>("control_port", 5559);
    if (lidar_port < 1 || lidar_port > 65535 || imu_port < 1 || imu_port > 65535 || lowstate_port < 1 || lowstate_port > 65535 || control_port < 1 || control_port > 65535 || lidar_port == imu_port || lidar_port == lowstate_port || lidar_port == control_port || imu_port == lowstate_port || imu_port == control_port || lowstate_port == control_port) {throw std::runtime_error("lidar_port, imu_port, lowstate_port, and control_port must be distinct ports in [1,65535]");}
    const auto max_lidar = declare_parameter<int64_t>("max_lidar_payload_bytes", 16 * 1024 * 1024);
    const auto max_imu = declare_parameter<int64_t>("max_imu_payload_bytes", 65536);
    const auto max_lowstate = declare_parameter<int64_t>("max_lowstate_payload_bytes", 65536);
    if (max_lidar < 1 || max_imu < 1 || max_lowstate < 1 || max_lidar > UINT32_MAX || max_imu > UINT32_MAX || max_lowstate > UINT32_MAX) {throw std::runtime_error("payload limit outside [1, UINT32_MAX]");}
    reconnect_ms_ = declare_parameter<int>("reconnect_ms", 1000); receive_timeout_ms_ = declare_parameter<int>("receive_timeout_ms", 1000); control_send_timeout_ms_ = declare_parameter<int>("control_send_timeout_ms", 100); const int control_message_ttl_ms = declare_parameter<int>("control_message_ttl_ms", 250); const int control_max_payload = declare_parameter<int>("max_control_payload_bytes", 4096); control_port_ = static_cast<uint16_t>(control_port); socket_buffer_bytes_ = declare_parameter<int>("socket_buffer_bytes", 4 * 1024 * 1024);
    if (reconnect_ms_ < 1 || receive_timeout_ms_ < 1 || control_send_timeout_ms_ < 1 || control_message_ttl_ms < 1 || control_max_payload < 1) {throw std::runtime_error("timeouts and control payload limit must be positive");} control_message_ttl_=std::chrono::milliseconds(control_message_ttl_ms);control_max_payload_=static_cast<std::size_t>(control_max_payload);
    const int qos_depth = declare_parameter<int>("qos_depth", 50);
    const auto lidar_qos = qos_from(
      declare_parameter<std::string>("qos_reliability", "best_effort"), qos_depth);
    // FAST-LIO2 subscribes to IMU with RELIABLE. Keep the configured history
    // depth while making only this local publisher compatible.
    const auto imu_qos = qos_from("reliable", qos_depth);
    const auto lowstate_qos = qos_from(
      declare_parameter<std::string>("lowstate_qos_reliability", "reliable"),
      declare_parameter<int>("lowstate_qos_depth", qos_depth));
    rclcpp::QoS control_qos{rclcpp::KeepLast(10)};
    control_qos.reliable().durability_volatile();
    // Fail immediately rather than allowing the kernel to choose Wi-Fi/Ethernet.
    check_local_address(local_ip_);
    channels_.emplace_back(new Channel(1, declare_parameter<std::string>("lidar_topic", "/livox/lidar"), "livox_ros_driver2/msg/CustomMsg", static_cast<uint16_t>(lidar_port), static_cast<std::size_t>(max_lidar)));
    channels_.emplace_back(new Channel(2, declare_parameter<std::string>("imu_topic", "/livox/imu"), "sensor_msgs/msg/Imu", static_cast<uint16_t>(imu_port), static_cast<std::size_t>(max_imu)));
    channels_.emplace_back(new Channel(3, declare_parameter<std::string>("lowstate_topic", "/lowstate"), "unitree_go/msg/LowState", static_cast<uint16_t>(lowstate_port), static_cast<std::size_t>(max_lowstate)));
    for (auto & c : channels_) {
      const auto & channel_qos = c->id == 2 ? imu_qos : (c->id == 3 ? lowstate_qos : lidar_qos);
#if GO2_CDR_HAS_NATIVE_GENERIC
      c->publisher = create_generic_publisher(c->topic, c->type, channel_qos);
#else
      const auto ts = load_typesupport(c->type); c->typesupport_library = ts.library; c->publisher = std::make_shared<GenericPublisher>(get_node_base_interface().get(), *ts.handle, c->topic, channel_qos); get_node_topics_interface()->add_publisher(c->publisher, nullptr);
#endif
    }
    nav_command_subscription_ = create_subscription<geometry_msgs::msg::Twist>("/cmd_vel_nav", control_qos, std::bind(&Client::on_nav_command, this, _1));
    teleop_command_subscription_ = create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", control_qos, std::bind(&Client::on_teleop_command, this, _1));
    control_mode_subscription_ = create_subscription<std_msgs::msg::String>("/go2_control_mode", control_qos, std::bind(&Client::on_control_mode, this, _1));
    mode_command_subscription_ = create_subscription<std_msgs::msg::String>("/go2_mode_cmd", control_qos, std::bind(&Client::on_mode_command, this, _1));
    RCLCPP_INFO(get_logger(), "CDR client mode=%s local=%s server=%s; lidar TCP/%u, IMU TCP/%u, LowState TCP/%u, control TX TCP/%u", mode.c_str(), local_ip_.c_str(), server_ip_.c_str(), lidar_port, imu_port, lowstate_port, control_port);
    running_ = true; for (auto & c : channels_) {threads_.emplace_back(&Client::receive_loop, this, c.get());} control_thread_ = std::thread(&Client::control_send_loop, this);
    stats_timer_ = create_wall_timer(5s, std::bind(&Client::stats, this));
  }
  ~Client() override {running_ = false; control_cv_.notify_all(); if (control_thread_.joinable()) {control_thread_.join();} for (auto & t : threads_) {if (t.joinable()) {t.join();}}}
private:
  template<typename MessageT> void enqueue_control(uint16_t channel_id, const MessageT & message) {
    rclcpp::Serialization<MessageT> serializer;
    rclcpp::SerializedMessage serialized;
    serializer.serialize_message(&message, &serialized);
    const auto & raw = serialized.get_rcl_serialized_message();
    if (raw.buffer_length > control_max_payload_) {++control_oversize_; RCLCPP_ERROR(get_logger(), "dropping control channel %u: serialized payload exceeds configured limit", channel_id); return;}
    std::vector<uint8_t> payload(raw.buffer, raw.buffer + raw.buffer_length);
    std::lock_guard<std::mutex> lock(control_mutex_);
    if (!control_connected_) {++control_dropped_disconnected_; return;}
    control_pending_[channel_id] = {++control_order_, std::chrono::steady_clock::now(), std::move(payload)};
    control_cv_.notify_one();
  }
  void on_nav_command(const geometry_msgs::msg::Twist::SharedPtr message) {enqueue_control(10, *message);}
  void on_teleop_command(const geometry_msgs::msg::Twist::SharedPtr message) {enqueue_control(11, *message);}
  void on_control_mode(const std_msgs::msg::String::SharedPtr message) {enqueue_control(12, *message);}
  void on_mode_command(const std_msgs::msg::String::SharedPtr message) {enqueue_control(13, *message);}
  void clear_control_pending(bool connected) {std::lock_guard<std::mutex> lock(control_mutex_);control_pending_.clear();control_connected_=connected;}
  bool take_control_frame(uint16_t & channel_id, ControlFrame & frame) {std::unique_lock<std::mutex> lock(control_mutex_);control_cv_.wait_for(lock,100ms,[this](){return !running_||!control_pending_.empty();});if(!running_||control_pending_.empty())return false;auto selected=control_pending_.begin();for(auto it=std::next(control_pending_.begin());it!=control_pending_.end();++it)if(it->second.order<selected->second.order)selected=it;if(std::chrono::steady_clock::now()-selected->second.created_at>control_message_ttl_){control_pending_.erase(selected);++control_expired_;return false;}channel_id=selected->first;frame=std::move(selected->second);control_pending_.erase(selected);return true;}
  void control_send_loop() {
    int fd = -1;
    clear_control_pending(false);
    while (running_) {
      if (fd < 0) {
        clear_control_pending(false);
        fd = connect_one(local_ip_, server_ip_, control_port_, reconnect_ms_, socket_buffer_bytes_);
        if (fd < 0) {std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_ms_)); continue;}
        clear_control_pending(true);
        ++control_connections_;
        RCLCPP_INFO(get_logger(), "connected control TX from %s to %s:%u; waiting for fresh commands", local_ip_.c_str(), server_ip_.c_str(), control_port_);
      }
      uint16_t channel_id = 0; ControlFrame frame{0, {}, {}};
      if (!take_control_frame(channel_id, frame)) {continue;}
      FrameHeader header; header.channel_id = channel_id; header.payload_size = static_cast<uint32_t>(frame.payload.size()); header.sequence = ++control_sequence_; header.send_timestamp_ns = system_time_ns();
      const auto status = send_frame(fd, header, frame.payload.data(), std::chrono::milliseconds(control_send_timeout_ms_));
      if (status != IoStatus::kOk) {++control_send_failures_; RCLCPP_WARN(get_logger(), "control TCP send failed; dropping pending commands and reconnecting"); close_fd(fd); clear_control_pending(false); continue;}
      ++control_sent_;
    }
    close_fd(fd);
    clear_control_pending(false);
  }
  void receive_loop(Channel * c) {
    int fd = -1;
    while (running_) {
      if (fd < 0) {fd = connect_one(local_ip_, server_ip_, c->port, reconnect_ms_, socket_buffer_bytes_); if (fd < 0) {std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_ms_)); continue;} ++c->reconnects; RCLCPP_INFO(get_logger(), "connected %s from %s to %s:%u", c->topic.c_str(), local_ip_.c_str(), server_ip_.c_str(), c->port);}
      FrameHeader h; std::vector<uint8_t> payload; std::string error; const auto status = receive_frame(fd, c->max_payload, h, payload, std::chrono::milliseconds(receive_timeout_ms_), error);
      if (status == IoStatus::kTimeout) {continue;}
      if (status != IoStatus::kOk) {if (status == IoStatus::kInvalid) {++c->invalid; RCLCPP_ERROR(get_logger(), "invalid %s frame: %s", c->topic.c_str(), error.c_str());} else {RCLCPP_WARN(get_logger(), "%s TCP connection closed/error; reconnecting", c->topic.c_str());} close_fd(fd); continue;}
      if (h.channel_id != c->id) {++c->invalid; RCLCPP_ERROR(get_logger(), "%s received unexpected channel %u", c->topic.c_str(), h.channel_id); close_fd(fd); continue;}
      ++c->received; if (c->last_sequence && h.sequence > c->last_sequence + 1) {c->missing += h.sequence - c->last_sequence - 1;} c->last_sequence = h.sequence;
      const auto now = system_time_ns(); if (now >= h.send_timestamp_ns) {c->latency_sum_ns += now - h.send_timestamp_ns; ++c->latency_samples;}
      try {rclcpp::SerializedMessage message(payload.size()); auto & raw = message.get_rcl_serialized_message(); if (!payload.empty()) {std::memcpy(raw.buffer, payload.data(), payload.size());} raw.buffer_length = payload.size(); c->publisher->publish(message); ++c->published;} catch (const std::exception & e) {++c->invalid; RCLCPP_ERROR(get_logger(), "serialized publish on %s failed: %s", c->topic.c_str(), e.what());}
    }
    close_fd(fd);
  }
  void stats() {
    for (const auto & c : channels_) {const auto samples = c->latency_samples.load(); const double latency_ms = samples ? static_cast<double>(c->latency_sum_ns.load()) / samples / 1e6 : 0.0;
      RCLCPP_INFO(get_logger(), "RX %s received=%llu published=%llu sequence_missing=%llu invalid=%llu connections=%llu avg_transport_latency_ms=%.3f", c->topic.c_str(), static_cast<unsigned long long>(c->received.load()), static_cast<unsigned long long>(c->published.load()), static_cast<unsigned long long>(c->missing.load()), static_cast<unsigned long long>(c->invalid.load()), static_cast<unsigned long long>(c->reconnects.load()), latency_ms);}
    RCLCPP_INFO(get_logger(), "TX control sent=%llu connections=%llu send_failures=%llu dropped_while_disconnected=%llu expired=%llu oversize=%llu pending=%zu", static_cast<unsigned long long>(control_sent_.load()), static_cast<unsigned long long>(control_connections_.load()), static_cast<unsigned long long>(control_send_failures_.load()), static_cast<unsigned long long>(control_dropped_disconnected_.load()), static_cast<unsigned long long>(control_expired_.load()), static_cast<unsigned long long>(control_oversize_.load()), control_pending_size());
  }
  std::size_t control_pending_size() const {std::lock_guard<std::mutex> lock(control_mutex_);return control_pending_.size();}
  std::string local_ip_, server_ip_; int reconnect_ms_ = 1000, receive_timeout_ms_ = 1000, control_send_timeout_ms_ = 100, socket_buffer_bytes_ = 0; uint16_t control_port_ = 5559; std::chrono::milliseconds control_message_ttl_{250};std::size_t control_max_payload_ = 4096; std::atomic<bool> running_{false};
  std::vector<std::unique_ptr<Channel>> channels_; std::vector<std::thread> threads_; std::thread control_thread_; rclcpp::TimerBase::SharedPtr stats_timer_; rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_command_subscription_,teleop_command_subscription_;rclcpp::Subscription<std_msgs::msg::String>::SharedPtr control_mode_subscription_,mode_command_subscription_;mutable std::mutex control_mutex_;std::condition_variable control_cv_;std::map<uint16_t,ControlFrame> control_pending_;bool control_connected_{false};uint64_t control_order_{0},control_sequence_{0};std::atomic<uint64_t>control_sent_{0},control_connections_{0},control_send_failures_{0},control_dropped_disconnected_{0},control_expired_{0},control_oversize_{0};
};
}  // namespace cdr_tcp_bridge_client
int main(int argc, char ** argv) {rclcpp::init(argc, argv); try {rclcpp::spin(std::make_shared<cdr_tcp_bridge_client::Client>());} catch (const std::exception & e) {RCLCPP_FATAL(rclcpp::get_logger("cdr_tcp_bridge_client"), "%s", e.what()); rclcpp::shutdown(); return 1;} rclcpp::shutdown(); return 0;}
