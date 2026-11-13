#pragma once
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>
namespace cdr_tcp_bridge_server
{
constexpr uint32_t kMagic = 0x43445254U;  // "CDRT", compatible with upstream v1
constexpr uint16_t kProtocolVersion = 1;
constexpr std::size_t kHeaderSize = 32;
struct FrameHeader {uint16_t channel_id = 0; uint16_t flags = 0; uint32_t payload_size = 0; uint64_t sequence = 0; uint64_t send_timestamp_ns = 0;};
enum class IoStatus {kOk, kTimeout, kClosed, kError, kInvalid};
std::array<uint8_t, kHeaderSize> encode_header(const FrameHeader &);
bool decode_header(const uint8_t *, std::size_t, std::size_t, FrameHeader &, std::string &);
IoStatus send_frame(int, const FrameHeader &, const uint8_t *, std::chrono::milliseconds);
IoStatus receive_frame(int, std::size_t, FrameHeader &, std::vector<uint8_t> &, std::chrono::milliseconds, std::string &);
uint64_t system_time_ns();
}
