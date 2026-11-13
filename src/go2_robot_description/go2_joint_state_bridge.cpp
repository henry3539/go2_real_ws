#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "unitree_go/msg/low_state.hpp"

namespace
{
constexpr std::array<std::size_t, 12> kMotorIndices{
  0, 1, 2,   // FR: hip, thigh, calf
  3, 4, 5,   // FL: hip, thigh, calf
  6, 7, 8,   // RR: hip, thigh, calf
  9, 10, 11  // RL: hip, thigh, calf
};

const std::array<std::string, 12> kUrdfJointNames{
  "rf_hip_joint", "rf_upper_leg_joint", "rf_lower_leg_joint",
  "lf_hip_joint", "lf_upper_leg_joint", "lf_lower_leg_joint",
  "rh_hip_joint", "rh_upper_leg_joint", "rh_lower_leg_joint",
  "lh_hip_joint", "lh_upper_leg_joint", "lh_lower_leg_joint",
};
}  // namespace

class Go2JointStateBridge : public rclcpp::Node
{
public:
  Go2JointStateBridge()
  : Node("go2_joint_state_bridge")
  {
    const auto low_state_topic = declare_parameter<std::string>("low_state_topic", "/lowstate");
    const auto joint_states_topic = declare_parameter<std::string>("joint_states_topic", "/joint_states");

    joint_state_publisher_ = create_publisher<sensor_msgs::msg::JointState>(joint_states_topic, 10);
    low_state_subscription_ = create_subscription<unitree_go::msg::LowState>(
      low_state_topic, 10,
      std::bind(&Go2JointStateBridge::on_low_state, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Publishing Go2 motor feedback from %s to %s", low_state_topic.c_str(),
      joint_states_topic.c_str());
  }

private:
  void on_low_state(const unitree_go::msg::LowState::SharedPtr message)
  {
    sensor_msgs::msg::JointState joint_state;
    joint_state.header.stamp = now();
    joint_state.name.assign(kUrdfJointNames.begin(), kUrdfJointNames.end());
    joint_state.position.reserve(kMotorIndices.size());
    joint_state.velocity.reserve(kMotorIndices.size());
    joint_state.effort.reserve(kMotorIndices.size());

    for (const auto motor_index : kMotorIndices) {
      const auto & motor = message->motor_state[motor_index];
      if (!std::isfinite(motor.q) || !std::isfinite(motor.dq) || !std::isfinite(motor.tau_est)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Ignoring LowState with non-finite motor feedback at index %zu", motor_index);
        return;
      }
      joint_state.position.push_back(motor.q);
      joint_state.velocity.push_back(motor.dq);
      joint_state.effort.push_back(motor.tau_est);
    }

    joint_state_publisher_->publish(std::move(joint_state));
  }

  rclcpp::Subscription<unitree_go::msg::LowState>::SharedPtr low_state_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Go2JointStateBridge>());
  rclcpp::shutdown();
  return 0;
}
