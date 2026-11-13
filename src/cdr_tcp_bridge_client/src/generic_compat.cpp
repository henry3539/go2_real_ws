#include "cdr_tcp_bridge_client/generic_compat.hpp"
#if !GO2_CDR_HAS_NATIVE_GENERIC
#include <ament_index_cpp/get_package_prefix.hpp>
#include <rcl/error_handling.h>
#include <rcl/publisher.h>
#include <rcl/subscription.h>
#include <rclcpp/exceptions.hpp>
#include <stdexcept>
#include <tuple>
namespace cdr_tcp_bridge_client
{
namespace
{
rcl_subscription_options_t sub_options(const rclcpp::QoS & q) {auto o = rcl_subscription_get_default_options(); o.qos = q.get_rmw_qos_profile(); return o;}
rcl_publisher_options_t pub_options(const rclcpp::QoS & q) {auto o = rcl_publisher_get_default_options(); o.qos = q.get_rmw_qos_profile(); return o;}
std::tuple<std::string, std::string, std::string> split(const std::string & t) {
  const auto first = t.find('/'), last = t.rfind('/'); if (first == std::string::npos || last == 0 || last == t.size() - 1) {throw std::runtime_error("type must be package/msg/Type: " + t);}
  const auto pkg = t.substr(0, first), module = first == last ? "msg" : t.substr(first + 1, last - first - 1), name = t.substr(last + 1);
  if (pkg.empty() || module.empty() || name.empty()) {throw std::runtime_error("invalid type: " + t);} return {pkg, module, name};
}
}
GenericSubscription::GenericSubscription(rclcpp::node_interfaces::NodeBaseInterface * n, const rosidl_message_type_support_t & t, const std::string & name, const rclcpp::QoS & q, std::function<void(std::shared_ptr<rclcpp::SerializedMessage>)> cb)
: SubscriptionBase(n, t, name, sub_options(q), true), callback_(std::move(cb)) {}
std::shared_ptr<void> GenericSubscription::create_message() {return create_serialized_message();}
std::shared_ptr<rclcpp::SerializedMessage> GenericSubscription::create_serialized_message() {return std::make_shared<rclcpp::SerializedMessage>(0);}
void GenericSubscription::handle_message(std::shared_ptr<void> & m, const rclcpp::MessageInfo &) {callback_(std::static_pointer_cast<rclcpp::SerializedMessage>(m));}
void GenericSubscription::handle_serialized_message(const std::shared_ptr<rclcpp::SerializedMessage> & m, const rclcpp::MessageInfo &) {callback_(m);}
void GenericSubscription::handle_loaned_message(void *, const rclcpp::MessageInfo &) {}
void GenericSubscription::return_message(std::shared_ptr<void> & m) {auto s = std::static_pointer_cast<rclcpp::SerializedMessage>(m); return_serialized_message(s);}
void GenericSubscription::return_serialized_message(std::shared_ptr<rclcpp::SerializedMessage> & m) {m.reset();}
GenericPublisher::GenericPublisher(rclcpp::node_interfaces::NodeBaseInterface * n, const rosidl_message_type_support_t & t, const std::string & name, const rclcpp::QoS & q) : PublisherBase(n, name, t, pub_options(q)) {}
void GenericPublisher::publish(const rclcpp::SerializedMessage & m) {const auto r = rcl_publish_serialized_message(get_publisher_handle().get(), &m.get_rcl_serialized_message(), nullptr); if (r != RCL_RET_OK) {rclcpp::exceptions::throw_from_rcl_error(r, "serialized publish failed");}}
LoadedTypeSupport load_typesupport(const std::string & type) {
  std::string p, mod, name; std::tie(p, mod, name) = split(type); const auto path = ament_index_cpp::get_package_prefix(p) + "/lib/lib" + p + "__rosidl_typesupport_cpp.so";
  auto lib = std::make_shared<rcpputils::SharedLibrary>(path); const auto symbol = "rosidl_typesupport_cpp__get_message_type_support_handle__" + p + "__" + mod + "__" + name;
  auto raw = lib->get_symbol(symbol); if (!raw) {throw std::runtime_error("typesupport symbol not found: " + symbol);} using Get = const rosidl_message_type_support_t *(*)(); const auto * h = reinterpret_cast<Get>(raw)();
  if (!h) {throw std::runtime_error("null typesupport: " + type);} return {std::move(lib), h};
}
}
#endif
