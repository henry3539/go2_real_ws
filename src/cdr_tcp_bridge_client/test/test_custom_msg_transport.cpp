#include "cdr_tcp_bridge_client/protocol.hpp"

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <std_msgs/msg/string.hpp>
#include <unitree_go/msg/low_state.hpp>

#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace cdr_tcp_bridge_client
{
namespace
{

using CustomMsg = livox_ros_driver2::msg::CustomMsg;
using CustomPoint = livox_ros_driver2::msg::CustomPoint;
using LowState = unitree_go::msg::LowState;

std::array<int, 2> tcp_socket_pair()
{
  int listener = ::socket(AF_INET, SOCK_STREAM, 0);
  if (listener < 0) {
    throw std::runtime_error("socket failed");
  }
  sockaddr_in endpoint{};
  endpoint.sin_family = AF_INET;
  endpoint.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  endpoint.sin_port = 0;
  if (::bind(listener, reinterpret_cast<const sockaddr *>(&endpoint), sizeof(endpoint)) < 0 ||
    ::listen(listener, 1) < 0)
  {
    ::close(listener);
    throw std::runtime_error("bind/listen failed");
  }
  socklen_t endpoint_size = sizeof(endpoint);
  if (::getsockname(listener, reinterpret_cast<sockaddr *>(&endpoint), &endpoint_size) < 0) {
    ::close(listener);
    throw std::runtime_error("getsockname failed");
  }
  int client = ::socket(AF_INET, SOCK_STREAM, 0);
  if (client < 0 ||
    ::connect(client, reinterpret_cast<const sockaddr *>(&endpoint), sizeof(endpoint)) < 0)
  {
    ::close(listener);
    if (client >= 0) {
      ::close(client);
    }
    throw std::runtime_error("connect failed");
  }
  const int server = ::accept(listener, nullptr, nullptr);
  ::close(listener);
  if (server < 0) {
    ::close(client);
    throw std::runtime_error("accept failed");
  }
  return {client, server};
}

CustomMsg make_message(uint32_t point_count, uint32_t sequence_seed)
{
  CustomMsg message;
  message.header.stamp.sec = 1700000000 + static_cast<int32_t>(sequence_seed);
  message.header.stamp.nanosec = 123456789 + sequence_seed;
  message.header.frame_id = "livox_frame_" + std::to_string(sequence_seed);
  message.timebase = 1234567890123456789ULL + sequence_seed;
  message.point_num = point_count;
  message.lidar_id = static_cast<uint8_t>(sequence_seed % 255);
  message.rsvd = {{0x7a, 0x5b, 0x3c}};
  message.points.resize(point_count);
  for (uint32_t i = 0; i < point_count; ++i) {
    auto & point = message.points[i];
    point.offset_time = sequence_seed * 1000 + i;
    point.x = static_cast<float>(i) + 0.125F;
    point.y = -static_cast<float>(i) - 0.25F;
    point.z = static_cast<float>(i) * 2.0F + 0.5F;
    point.reflectivity = static_cast<uint8_t>((i + sequence_seed) % 256);
    point.tag = static_cast<uint8_t>((i * 3) % 256);
    point.line = static_cast<uint8_t>(i % 6);
  }
  return message;
}

rclcpp::SerializedMessage serialize(const CustomMsg & message)
{
  rclcpp::Serialization<CustomMsg> serializer;
  rclcpp::SerializedMessage serialized;
  serializer.serialize_message(&message, &serialized);
  return serialized;
}

CustomMsg deserialize(const std::vector<uint8_t> & payload)
{
  rclcpp::SerializedMessage serialized(payload.size());
  auto & raw = serialized.get_rcl_serialized_message();
  std::memcpy(raw.buffer, payload.data(), payload.size());
  raw.buffer_length = payload.size();
  CustomMsg message;
  rclcpp::Serialization<CustomMsg> serializer;
  serializer.deserialize_message(&serialized, &message);
  return message;
}

void expect_equal(const CustomMsg & actual, const CustomMsg & expected)
{
  EXPECT_EQ(actual.header.stamp.sec, expected.header.stamp.sec);
  EXPECT_EQ(actual.header.stamp.nanosec, expected.header.stamp.nanosec);
  EXPECT_EQ(actual.header.frame_id, expected.header.frame_id);
  EXPECT_EQ(actual.timebase, expected.timebase);
  EXPECT_EQ(actual.point_num, expected.point_num);
  EXPECT_EQ(actual.lidar_id, expected.lidar_id);
  EXPECT_EQ(actual.rsvd, expected.rsvd);
  ASSERT_EQ(actual.points.size(), expected.points.size());
  for (std::size_t i = 0; i < actual.points.size(); ++i) {
    EXPECT_EQ(actual.points[i].offset_time, expected.points[i].offset_time);
    EXPECT_FLOAT_EQ(actual.points[i].x, expected.points[i].x);
    EXPECT_FLOAT_EQ(actual.points[i].y, expected.points[i].y);
    EXPECT_FLOAT_EQ(actual.points[i].z, expected.points[i].z);
    EXPECT_EQ(actual.points[i].reflectivity, expected.points[i].reflectivity);
    EXPECT_EQ(actual.points[i].tag, expected.points[i].tag);
    EXPECT_EQ(actual.points[i].line, expected.points[i].line);
  }
}

LowState make_low_state()
{
  LowState message;
  message.head = {{0xfe, 0xef}};
  message.level_flag = 0xff;
  message.frame_reserve = 0x5a;
  message.sn = {{0x10203040U, 0x50607080U}};
  message.version = {{0x90a0b0c0U, 0xd0e0f001U}};
  message.bandwidth = 4321;
  for (std::size_t i = 0; i < message.imu_state.quaternion.size(); ++i) {
    message.imu_state.quaternion[i] = 0.1F * static_cast<float>(i + 1);
  }
  for (std::size_t i = 0; i < message.imu_state.gyroscope.size(); ++i) {
    message.imu_state.gyroscope[i] = -0.2F * static_cast<float>(i + 1);
    message.imu_state.accelerometer[i] = 0.3F * static_cast<float>(i + 1);
    message.imu_state.rpy[i] = -0.4F * static_cast<float>(i + 1);
  }
  message.imu_state.temperature = -12;
  for (std::size_t i = 0; i < message.motor_state.size(); ++i) {
    auto & motor = message.motor_state[i];
    motor.mode = static_cast<uint8_t>(i + 1);
    motor.q = 1.0F + static_cast<float>(i);
    motor.dq = 2.0F + static_cast<float>(i);
    motor.ddq = 3.0F + static_cast<float>(i);
    motor.tau_est = 4.0F + static_cast<float>(i);
    motor.q_raw = 5.0F + static_cast<float>(i);
    motor.dq_raw = 6.0F + static_cast<float>(i);
    motor.ddq_raw = 7.0F + static_cast<float>(i);
    motor.temperature = static_cast<int8_t>(-20 + i);
    motor.lost = 1000U + static_cast<uint32_t>(i);
    motor.reserve = {{2000U + static_cast<uint32_t>(i), 3000U + static_cast<uint32_t>(i)}};
  }
  message.bms_state.version_high = 1;
  message.bms_state.version_low = 2;
  message.bms_state.status = 3;
  message.bms_state.soc = 4;
  message.bms_state.current = -5678;
  message.bms_state.cycle = 789;
  for (std::size_t i = 0; i < message.bms_state.bq_ntc.size(); ++i) {
    message.bms_state.bq_ntc[i] = static_cast<int8_t>(-10 + i);
    message.bms_state.mcu_ntc[i] = static_cast<int8_t>(10 + i);
  }
  for (std::size_t i = 0; i < message.bms_state.cell_vol.size(); ++i) {
    message.bms_state.cell_vol[i] = static_cast<uint16_t>(3700 + i);
  }
  for (std::size_t i = 0; i < message.foot_force.size(); ++i) {
    message.foot_force[i] = static_cast<int16_t>(-100 + i);
    message.foot_force_est[i] = static_cast<int16_t>(100 + i);
    message.fan_frequency[i] = static_cast<uint16_t>(1000 + i);
  }
  message.tick = 0x10203040U;
  for (std::size_t i = 0; i < message.wireless_remote.size(); ++i) {
    message.wireless_remote[i] = static_cast<uint8_t>(i);
  }
  message.bit_flag = 0xa5;
  message.adc_reel = 12.5F;
  message.temperature_ntc1 = -30;
  message.temperature_ntc2 = 31;
  message.power_v = 24.6F;
  message.power_a = -3.2F;
  message.reserve = 0xabcdef01U;
  message.crc = 0x12345678U;
  return message;
}

rclcpp::SerializedMessage serialize(const LowState & message)
{
  rclcpp::Serialization<LowState> serializer;
  rclcpp::SerializedMessage serialized;
  serializer.serialize_message(&message, &serialized);
  return serialized;
}

LowState deserialize_low_state(const std::vector<uint8_t> & payload)
{
  rclcpp::SerializedMessage serialized(payload.size());
  auto & raw = serialized.get_rcl_serialized_message();
  std::memcpy(raw.buffer, payload.data(), payload.size());
  raw.buffer_length = payload.size();
  LowState message;
  rclcpp::Serialization<LowState> serializer;
  serializer.deserialize_message(&serialized, &message);
  return message;
}

template<typename MessageT>
rclcpp::SerializedMessage serialize_control(const MessageT & message)
{
  rclcpp::Serialization<MessageT> serializer;
  rclcpp::SerializedMessage serialized;
  serializer.serialize_message(&message, &serialized);
  return serialized;
}

template<typename MessageT>
MessageT deserialize_control(const std::vector<uint8_t> & payload)
{
  rclcpp::SerializedMessage serialized(payload.size());
  auto & raw = serialized.get_rcl_serialized_message();
  std::memcpy(raw.buffer, payload.data(), payload.size());
  raw.buffer_length = payload.size();
  MessageT message;
  rclcpp::Serialization<MessageT> serializer;
  serializer.deserialize_message(&serialized, &message);
  return message;
}

void expect_equal(const LowState & actual, const LowState & expected)
{
  EXPECT_EQ(actual.head, expected.head);
  EXPECT_EQ(actual.level_flag, expected.level_flag);
  EXPECT_EQ(actual.frame_reserve, expected.frame_reserve);
  EXPECT_EQ(actual.sn, expected.sn);
  EXPECT_EQ(actual.version, expected.version);
  EXPECT_EQ(actual.bandwidth, expected.bandwidth);
  EXPECT_EQ(actual.imu_state.temperature, expected.imu_state.temperature);
  for (std::size_t i = 0; i < actual.imu_state.quaternion.size(); ++i) {
    EXPECT_FLOAT_EQ(actual.imu_state.quaternion[i], expected.imu_state.quaternion[i]);
  }
  for (std::size_t i = 0; i < actual.imu_state.gyroscope.size(); ++i) {
    EXPECT_FLOAT_EQ(actual.imu_state.gyroscope[i], expected.imu_state.gyroscope[i]);
    EXPECT_FLOAT_EQ(actual.imu_state.accelerometer[i], expected.imu_state.accelerometer[i]);
    EXPECT_FLOAT_EQ(actual.imu_state.rpy[i], expected.imu_state.rpy[i]);
  }
  for (std::size_t i = 0; i < actual.motor_state.size(); ++i) {
    const auto & a = actual.motor_state[i];
    const auto & e = expected.motor_state[i];
    EXPECT_EQ(a.mode, e.mode);
    EXPECT_FLOAT_EQ(a.q, e.q);
    EXPECT_FLOAT_EQ(a.dq, e.dq);
    EXPECT_FLOAT_EQ(a.ddq, e.ddq);
    EXPECT_FLOAT_EQ(a.tau_est, e.tau_est);
    EXPECT_FLOAT_EQ(a.q_raw, e.q_raw);
    EXPECT_FLOAT_EQ(a.dq_raw, e.dq_raw);
    EXPECT_FLOAT_EQ(a.ddq_raw, e.ddq_raw);
    EXPECT_EQ(a.temperature, e.temperature);
    EXPECT_EQ(a.lost, e.lost);
    EXPECT_EQ(a.reserve, e.reserve);
  }
  EXPECT_EQ(actual.bms_state.version_high, expected.bms_state.version_high);
  EXPECT_EQ(actual.bms_state.version_low, expected.bms_state.version_low);
  EXPECT_EQ(actual.bms_state.status, expected.bms_state.status);
  EXPECT_EQ(actual.bms_state.soc, expected.bms_state.soc);
  EXPECT_EQ(actual.bms_state.current, expected.bms_state.current);
  EXPECT_EQ(actual.bms_state.cycle, expected.bms_state.cycle);
  EXPECT_EQ(actual.bms_state.bq_ntc, expected.bms_state.bq_ntc);
  EXPECT_EQ(actual.bms_state.mcu_ntc, expected.bms_state.mcu_ntc);
  EXPECT_EQ(actual.bms_state.cell_vol, expected.bms_state.cell_vol);
  EXPECT_EQ(actual.foot_force, expected.foot_force);
  EXPECT_EQ(actual.foot_force_est, expected.foot_force_est);
  EXPECT_EQ(actual.tick, expected.tick);
  EXPECT_EQ(actual.wireless_remote, expected.wireless_remote);
  EXPECT_EQ(actual.bit_flag, expected.bit_flag);
  EXPECT_FLOAT_EQ(actual.adc_reel, expected.adc_reel);
  EXPECT_EQ(actual.temperature_ntc1, expected.temperature_ntc1);
  EXPECT_EQ(actual.temperature_ntc2, expected.temperature_ntc2);
  EXPECT_FLOAT_EQ(actual.power_v, expected.power_v);
  EXPECT_FLOAT_EQ(actual.power_a, expected.power_a);
  EXPECT_EQ(actual.fan_frequency, expected.fan_frequency);
  EXPECT_EQ(actual.reserve, expected.reserve);
  EXPECT_EQ(actual.crc, expected.crc);
}

TEST(CustomMsgTransport, CdrSerializationPreservesAllFieldsAndEncapsulation)
{
  const auto expected = make_message(7, 11);
  const auto serialized = serialize(expected);
  const auto & raw = serialized.get_rcl_serialized_message();

  ASSERT_GE(raw.buffer_length, 4u);
  // ROS serialization includes a DDS CDR encapsulation before the message data.
  EXPECT_TRUE(
    (raw.buffer[0] == 0x00 && (raw.buffer[1] == 0x01 || raw.buffer[1] == 0x03)) ||
    (raw.buffer[0] == 0x00 && raw.buffer[1] == 0x00));

  std::vector<uint8_t> payload(raw.buffer, raw.buffer + raw.buffer_length);
  expect_equal(deserialize(payload), expected);
}

TEST(CustomMsgTransport, CdrtFramesPreserveContinuousCustomMsgFramesAndSequences)
{
  const auto sockets = tcp_socket_pair();
  std::vector<CustomMsg> expected;
  expected.reserve(12);
  for (uint32_t i = 0; i < 12; ++i) {
    // The 120,000-point frame exercises a multi-megabyte dynamic CDR array;
    // the others verify adjacent small and medium TCP frames stay separated.
    const uint32_t point_count = i == 5 ? 120000 : (i % 2 == 0 ? 3 : 4096);
    expected.push_back(make_message(point_count, i + 1));
  }
  std::vector<rclcpp::SerializedMessage> serialized;
  serialized.reserve(expected.size());
  for (const auto & message : expected) {
    serialized.push_back(serialize(message));
  }

  IoStatus send_status = IoStatus::kOk;
  std::thread sender([&]() {
      for (std::size_t i = 0; i < serialized.size(); ++i) {
      const auto & raw = serialized[i].get_rcl_serialized_message();
      FrameHeader header;
      header.channel_id = 1;
      header.payload_size = static_cast<uint32_t>(raw.buffer_length);
      header.sequence = 41 + i;
      header.send_timestamp_ns = 1700000000000000000ULL + header.sequence;
      send_status = send_frame(
        sockets[0], header, raw.buffer, std::chrono::milliseconds(5000));
      if (send_status != IoStatus::kOk) {
        return;
      }
    }
    });

  std::vector<FrameHeader> headers;
  std::vector<std::vector<uint8_t>> payloads;
  headers.reserve(expected.size());
  payloads.reserve(expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i) {
    FrameHeader header;
    std::vector<uint8_t> payload;
    std::string error;
    const auto receive_status = receive_frame(
      sockets[1], 16 * 1024 * 1024, header, payload,
      std::chrono::milliseconds(5000), error);
    if (receive_status != IoStatus::kOk) {
      sender.join();
      ADD_FAILURE() << "frame " << i << " receive failed: " << error;
      ::close(sockets[0]);
      ::close(sockets[1]);
      return;
    }
    headers.push_back(header);
    payloads.push_back(std::move(payload));
  }
  sender.join();
  EXPECT_EQ(send_status, IoStatus::kOk);
  for (std::size_t i = 0; i < expected.size(); ++i) {
    const auto & header = headers[i];
    const auto & payload = payloads[i];
    EXPECT_EQ(header.channel_id, 1);
    EXPECT_EQ(header.sequence, 41u + i);
    EXPECT_EQ(header.payload_size, payload.size());
    expect_equal(deserialize(payload), expected[i]);
  }
  ::close(sockets[0]);
  ::close(sockets[1]);
}

TEST(CustomMsgTransport, RejectsCustomMsgFrameAboveConfiguredLimit)
{
  const auto expected = make_message(256, 9);
  const auto serialized = serialize(expected);
  const auto & raw = serialized.get_rcl_serialized_message();
  FrameHeader header;
  header.channel_id = 1;
  header.payload_size = static_cast<uint32_t>(raw.buffer_length);
  const auto encoded = encode_header(header);
  FrameHeader decoded;
  std::string error;
  ASSERT_FALSE(decode_header(encoded.data(), encoded.size(), raw.buffer_length - 1, decoded, error));
  EXPECT_EQ(error, "payload exceeds configured maximum");
}

TEST(LowStateTransport, CdrSerializationAndCdrtFramePreserveAllFields)
{
  const auto expected = make_low_state();
  const auto serialized = serialize(expected);
  const auto & raw = serialized.get_rcl_serialized_message();
  ASSERT_GE(raw.buffer_length, 4u);
  ASSERT_LE(raw.buffer_length, 65536u);
  EXPECT_TRUE(
    (raw.buffer[0] == 0x00 && (raw.buffer[1] == 0x01 || raw.buffer[1] == 0x03)) ||
    (raw.buffer[0] == 0x00 && raw.buffer[1] == 0x00));

  const auto sockets = tcp_socket_pair();
  FrameHeader sent;
  sent.channel_id = 3;
  sent.payload_size = static_cast<uint32_t>(raw.buffer_length);
  sent.sequence = 99;
  sent.send_timestamp_ns = 1700000000000000000ULL;
  ASSERT_EQ(send_frame(sockets[0], sent, raw.buffer, std::chrono::milliseconds(5000)), IoStatus::kOk);
  FrameHeader received;
  std::vector<uint8_t> payload;
  std::string error;
  ASSERT_EQ(receive_frame(sockets[1], 65536, received, payload, std::chrono::milliseconds(5000), error), IoStatus::kOk) << error;
  EXPECT_EQ(received.channel_id, 3);
  EXPECT_EQ(received.sequence, 99u);
  EXPECT_EQ(received.payload_size, payload.size());
  expect_equal(deserialize_low_state(payload), expected);
  ::close(sockets[0]);
  ::close(sockets[1]);
}

TEST(ControlTransport, DedicatedFramesPreserveAllControlMessageTypes)
{
  geometry_msgs::msg::Twist nav;
  nav.linear.x = 0.25;
  nav.linear.y = -0.10;
  nav.linear.z = 0.01;
  nav.angular.x = -0.02;
  nav.angular.y = 0.03;
  nav.angular.z = -0.60;
  geometry_msgs::msg::Twist teleop;
  teleop.linear.x = -0.20;
  teleop.angular.z = 0.40;
  std_msgs::msg::String mode;
  mode.data = "autonomous";
  std_msgs::msg::String mode_command;
  mode_command.data = "stop";

  const auto sockets = tcp_socket_pair();
  const std::array<uint16_t, 4> ids{{10, 11, 12, 13}};
  const std::array<rclcpp::SerializedMessage, 4> messages{{
      serialize_control(nav), serialize_control(teleop),
      serialize_control(mode), serialize_control(mode_command)}};
  for (std::size_t i = 0; i < messages.size(); ++i) {
    const auto & raw = messages[i].get_rcl_serialized_message();
    FrameHeader header;
    header.channel_id = ids[i];
    header.payload_size = static_cast<uint32_t>(raw.buffer_length);
    header.sequence = 100 + i;
    header.send_timestamp_ns = 1700000000000000000ULL + i;
    ASSERT_EQ(send_frame(sockets[0], header, raw.buffer, std::chrono::milliseconds(5000)), IoStatus::kOk);
  }
  for (std::size_t i = 0; i < ids.size(); ++i) {
    FrameHeader header;
    std::vector<uint8_t> payload;
    std::string error;
    ASSERT_EQ(receive_frame(sockets[1], 4096, header, payload, std::chrono::milliseconds(5000), error), IoStatus::kOk) << error;
    EXPECT_EQ(header.channel_id, ids[i]);
    EXPECT_EQ(header.sequence, 100u + i);
    if (header.channel_id == 10) {
      const auto actual = deserialize_control<geometry_msgs::msg::Twist>(payload);
      EXPECT_DOUBLE_EQ(actual.linear.x, nav.linear.x);
      EXPECT_DOUBLE_EQ(actual.linear.y, nav.linear.y);
      EXPECT_DOUBLE_EQ(actual.linear.z, nav.linear.z);
      EXPECT_DOUBLE_EQ(actual.angular.x, nav.angular.x);
      EXPECT_DOUBLE_EQ(actual.angular.y, nav.angular.y);
      EXPECT_DOUBLE_EQ(actual.angular.z, nav.angular.z);
    } else if (header.channel_id == 11) {
      const auto actual = deserialize_control<geometry_msgs::msg::Twist>(payload);
      EXPECT_DOUBLE_EQ(actual.linear.x, teleop.linear.x);
      EXPECT_DOUBLE_EQ(actual.angular.z, teleop.angular.z);
    } else if (header.channel_id == 12) {
      EXPECT_EQ(deserialize_control<std_msgs::msg::String>(payload).data, mode.data);
    } else {
      EXPECT_EQ(deserialize_control<std_msgs::msg::String>(payload).data, mode_command.data);
    }
  }
  ::close(sockets[0]);
  ::close(sockets[1]);
}

}  // namespace
}  // namespace cdr_tcp_bridge_client
