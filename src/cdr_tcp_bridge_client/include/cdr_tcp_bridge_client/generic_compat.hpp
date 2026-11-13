#pragma once

// Humble has native generic endpoints. Foxy does not, so the server package
// contains this same small rcl/rclcpp compatibility layer.
#if __has_include(<rclcpp/generic_publisher.hpp>) && __has_include(<rclcpp/generic_subscription.hpp>)
#define GO2_CDR_HAS_NATIVE_GENERIC 1
#include <rclcpp/generic_publisher.hpp>
#include <rclcpp/generic_subscription.hpp>
namespace cdr_tcp_bridge_client
{
using GenericPublisher = rclcpp::GenericPublisher;
using GenericSubscription = rclcpp::GenericSubscription;
}
#else
#define GO2_CDR_HAS_NATIVE_GENERIC 0
#include <rclcpp/macros.hpp>
#include <rclcpp/publisher_base.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/subscription.hpp>
#include <rcpputils/shared_library.hpp>
#include <rosidl_runtime_cpp/message_type_support_decl.hpp>
#include <functional>
#include <memory>
#include <string>
namespace cdr_tcp_bridge_client
{
class GenericSubscription final : public rclcpp::SubscriptionBase
{
public:
  using SharedPtr = std::shared_ptr<GenericSubscription>;
  GenericSubscription(rclcpp::node_interfaces::NodeBaseInterface *, const rosidl_message_type_support_t &,
    const std::string &, const rclcpp::QoS &, std::function<void(std::shared_ptr<rclcpp::SerializedMessage>)>);
  std::shared_ptr<void> create_message() override;
  std::shared_ptr<rclcpp::SerializedMessage> create_serialized_message() override;
  void handle_message(std::shared_ptr<void> &, const rclcpp::MessageInfo &) override;
  void handle_serialized_message(const std::shared_ptr<rclcpp::SerializedMessage> &, const rclcpp::MessageInfo &);
  void handle_loaned_message(void *, const rclcpp::MessageInfo &) override;
  void return_message(std::shared_ptr<void> &) override;
  void return_serialized_message(std::shared_ptr<rclcpp::SerializedMessage> &) override;
private:
  RCLCPP_DISABLE_COPY(GenericSubscription)
  std::function<void(std::shared_ptr<rclcpp::SerializedMessage>)> callback_;
};
class GenericPublisher final : public rclcpp::PublisherBase
{
public:
  using SharedPtr = std::shared_ptr<GenericPublisher>;
  GenericPublisher(rclcpp::node_interfaces::NodeBaseInterface *, const rosidl_message_type_support_t &,
    const std::string &, const rclcpp::QoS &);
  void publish(const rclcpp::SerializedMessage &);
};
struct LoadedTypeSupport {std::shared_ptr<rcpputils::SharedLibrary> library; const rosidl_message_type_support_t * handle = nullptr;};
LoadedTypeSupport load_typesupport(const std::string & type);
}
#endif
