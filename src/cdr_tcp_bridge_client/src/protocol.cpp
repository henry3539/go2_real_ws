#include "cdr_tcp_bridge_client/protocol.hpp"

#include <poll.h>
#include <sys/socket.h>
#include <cerrno>
#include <cstring>

namespace cdr_tcp_bridge_client
{
namespace
{
void put16(uint8_t * p, uint16_t v) {p[0] = static_cast<uint8_t>(v >> 8); p[1] = static_cast<uint8_t>(v);}
void put32(uint8_t * p, uint32_t v) {for (int i = 3; i >= 0; --i) {p[3 - i] = static_cast<uint8_t>(v >> (i * 8));}}
void put64(uint8_t * p, uint64_t v) {for (int i = 7; i >= 0; --i) {p[7 - i] = static_cast<uint8_t>(v >> (i * 8));}}
uint16_t get16(const uint8_t * p) {return static_cast<uint16_t>((p[0] << 8) | p[1]);}
uint32_t get32(const uint8_t * p) {uint32_t v = 0; for (int i = 0; i < 4; ++i) {v = (v << 8) | p[i];} return v;}
uint64_t get64(const uint8_t * p) {uint64_t v = 0; for (int i = 0; i < 8; ++i) {v = (v << 8) | p[i];} return v;}
int left_ms(std::chrono::steady_clock::time_point d) {
  const auto n = std::chrono::duration_cast<std::chrono::milliseconds>(d - std::chrono::steady_clock::now()).count();
  return n <= 0 ? 0 : static_cast<int>(n > 2147483647 ? 2147483647 : n);
}
IoStatus wait_fd(int fd, short events, std::chrono::steady_clock::time_point deadline) {
  while (true) {
    pollfd pfd{fd, events, 0}; const int r = ::poll(&pfd, 1, left_ms(deadline));
    if (r == 0) {return IoStatus::kTimeout;}
    if (r < 0) {if (errno == EINTR) {continue;} return IoStatus::kError;}
    if (pfd.revents & (POLLERR | POLLNVAL)) {return IoStatus::kError;}
    if (pfd.revents & POLLHUP) {return IoStatus::kClosed;}
    if (pfd.revents & events) {return IoStatus::kOk;}
  }
}
IoStatus write_exact(int fd, const uint8_t * p, std::size_t n, std::chrono::steady_clock::time_point d) {
  std::size_t off = 0; while (off < n) {const auto ready = wait_fd(fd, POLLOUT, d); if (ready != IoStatus::kOk) {return ready;}
    const auto r = ::send(fd, p + off, n - off, MSG_NOSIGNAL); if (r > 0) {off += static_cast<std::size_t>(r); continue;} if (r == 0) {return IoStatus::kClosed;}
    if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {continue;} return (errno == EPIPE || errno == ECONNRESET) ? IoStatus::kClosed : IoStatus::kError;}
  return IoStatus::kOk;
}
IoStatus read_exact(int fd, uint8_t * p, std::size_t n, std::chrono::steady_clock::time_point d, bool idle_ok) {
  std::size_t off = 0; while (off < n) {const auto ready = wait_fd(fd, POLLIN, d); if (ready != IoStatus::kOk) {return ready == IoStatus::kTimeout && (off > 0 || !idle_ok) ? IoStatus::kError : ready;}
    const auto r = ::recv(fd, p + off, n - off, 0); if (r > 0) {off += static_cast<std::size_t>(r); continue;} if (r == 0) {return IoStatus::kClosed;}
    if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {continue;} return errno == ECONNRESET ? IoStatus::kClosed : IoStatus::kError;}
  return IoStatus::kOk;
}
}  // namespace
std::array<uint8_t, kHeaderSize> encode_header(const FrameHeader & h) {
  std::array<uint8_t, kHeaderSize> b{}; put32(b.data(), kMagic); put16(b.data() + 4, kProtocolVersion); put16(b.data() + 6, kHeaderSize);
  put16(b.data() + 8, h.channel_id); put16(b.data() + 10, h.flags); put32(b.data() + 12, h.payload_size); put64(b.data() + 16, h.sequence); put64(b.data() + 24, h.send_timestamp_ns); return b;
}
bool decode_header(const uint8_t * p, std::size_t n, std::size_t max, FrameHeader & h, std::string & e) {
  if (n != kHeaderSize) {e = "wrong header size"; return false;} if (get32(p) != kMagic) {e = "bad magic"; return false;}
  if (get16(p + 4) != kProtocolVersion) {e = "unsupported protocol version"; return false;} if (get16(p + 6) != kHeaderSize) {e = "unsupported header size"; return false;}
  h.channel_id = get16(p + 8); h.flags = get16(p + 10); h.payload_size = get32(p + 12); h.sequence = get64(p + 16); h.send_timestamp_ns = get64(p + 24);
  if (h.channel_id == 0) {e = "channel id 0 is reserved"; return false;} if (h.payload_size > max) {e = "payload exceeds configured maximum"; return false;} return true;
}
IoStatus send_frame(int fd, const FrameHeader & h, const uint8_t * p, std::chrono::milliseconds timeout) {
  if (h.payload_size && p == nullptr) {return IoStatus::kInvalid;} const auto d = std::chrono::steady_clock::now() + timeout; const auto b = encode_header(h);
  const auto status = write_exact(fd, b.data(), b.size(), d); return status != IoStatus::kOk || !h.payload_size ? status : write_exact(fd, p, h.payload_size, d);
}
IoStatus receive_frame(int fd, std::size_t max, FrameHeader & h, std::vector<uint8_t> & p, std::chrono::milliseconds timeout, std::string & e) {
  const auto d = std::chrono::steady_clock::now() + timeout; std::array<uint8_t, kHeaderSize> b{}; const auto s = read_exact(fd, b.data(), b.size(), d, true);
  if (s != IoStatus::kOk) {return s;} if (!decode_header(b.data(), b.size(), max, h, e)) {return IoStatus::kInvalid;} p.resize(h.payload_size); return p.empty() ? IoStatus::kOk : read_exact(fd, p.data(), p.size(), d, false);
}
uint64_t system_time_ns() {return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count());}
}  // namespace cdr_tcp_bridge_client
