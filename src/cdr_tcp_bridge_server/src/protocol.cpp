#include "cdr_tcp_bridge_server/protocol.hpp"
#include <poll.h>
#include <sys/socket.h>
#include <cerrno>
namespace cdr_tcp_bridge_server
{
namespace
{
void p16(uint8_t *p,uint16_t v){p[0]=static_cast<uint8_t>(v>>8);p[1]=static_cast<uint8_t>(v);} void p32(uint8_t*p,uint32_t v){for(int i=3;i>=0;--i)p[3-i]=static_cast<uint8_t>(v>>(i*8));} void p64(uint8_t*p,uint64_t v){for(int i=7;i>=0;--i)p[7-i]=static_cast<uint8_t>(v>>(i*8));}
uint16_t g16(const uint8_t*p){return static_cast<uint16_t>((p[0]<<8)|p[1]);} uint32_t g32(const uint8_t*p){uint32_t v=0;for(int i=0;i<4;++i)v=(v<<8)|p[i];return v;} uint64_t g64(const uint8_t*p){uint64_t v=0;for(int i=0;i<8;++i)v=(v<<8)|p[i];return v;}
int remain(std::chrono::steady_clock::time_point d){const auto n=std::chrono::duration_cast<std::chrono::milliseconds>(d-std::chrono::steady_clock::now()).count();return n<=0?0:static_cast<int>(n>2147483647?2147483647:n);}
IoStatus waitfd(int fd,short e,std::chrono::steady_clock::time_point d){while(true){pollfd p{fd,e,0};const int r=::poll(&p,1,remain(d));if(r==0)return IoStatus::kTimeout;if(r<0){if(errno==EINTR)continue;return IoStatus::kError;}if(p.revents&(POLLERR|POLLNVAL))return IoStatus::kError;if(p.revents&POLLHUP)return IoStatus::kClosed;if(p.revents&e)return IoStatus::kOk;}}
IoStatus writeall(int fd,const uint8_t*p,std::size_t n,std::chrono::steady_clock::time_point d){std::size_t o=0;while(o<n){const auto w=waitfd(fd,POLLOUT,d);if(w!=IoStatus::kOk)return w;const auto r=::send(fd,p+o,n-o,MSG_NOSIGNAL);if(r>0){o+=static_cast<std::size_t>(r);continue;}if(r==0)return IoStatus::kClosed;if(errno==EINTR||errno==EAGAIN||errno==EWOULDBLOCK)continue;return(errno==EPIPE||errno==ECONNRESET)?IoStatus::kClosed:IoStatus::kError;}return IoStatus::kOk;}
IoStatus readall(int fd,uint8_t*p,std::size_t n,std::chrono::steady_clock::time_point d,bool idle){std::size_t o=0;while(o<n){const auto w=waitfd(fd,POLLIN,d);if(w!=IoStatus::kOk)return w==IoStatus::kTimeout&&(o>0||!idle)?IoStatus::kError:w;const auto r=::recv(fd,p+o,n-o,0);if(r>0){o+=static_cast<std::size_t>(r);continue;}if(r==0)return IoStatus::kClosed;if(errno==EINTR||errno==EAGAIN||errno==EWOULDBLOCK)continue;return errno==ECONNRESET?IoStatus::kClosed:IoStatus::kError;}return IoStatus::kOk;}
}
std::array<uint8_t,kHeaderSize> encode_header(const FrameHeader&h){std::array<uint8_t,kHeaderSize>b{};p32(b.data(),kMagic);p16(b.data()+4,kProtocolVersion);p16(b.data()+6,kHeaderSize);p16(b.data()+8,h.channel_id);p16(b.data()+10,h.flags);p32(b.data()+12,h.payload_size);p64(b.data()+16,h.sequence);p64(b.data()+24,h.send_timestamp_ns);return b;}
bool decode_header(const uint8_t*p,std::size_t n,std::size_t max,FrameHeader&h,std::string&e){if(n!=kHeaderSize){e="wrong header size";return false;}if(g32(p)!=kMagic){e="bad magic";return false;}if(g16(p+4)!=kProtocolVersion){e="unsupported protocol version";return false;}if(g16(p+6)!=kHeaderSize){e="unsupported header size";return false;}h.channel_id=g16(p+8);h.flags=g16(p+10);h.payload_size=g32(p+12);h.sequence=g64(p+16);h.send_timestamp_ns=g64(p+24);if(!h.channel_id){e="channel id 0 is reserved";return false;}if(h.payload_size>max){e="payload exceeds configured maximum";return false;}return true;}
IoStatus send_frame(int fd,const FrameHeader&h,const uint8_t*p,std::chrono::milliseconds t){if(h.payload_size&&!p)return IoStatus::kInvalid;const auto d=std::chrono::steady_clock::now()+t;const auto b=encode_header(h);const auto s=writeall(fd,b.data(),b.size(),d);return s!=IoStatus::kOk||!h.payload_size?s:writeall(fd,p,h.payload_size,d);}
IoStatus receive_frame(int fd,std::size_t max,FrameHeader&h,std::vector<uint8_t>&p,std::chrono::milliseconds t,std::string&e){const auto d=std::chrono::steady_clock::now()+t;std::array<uint8_t,kHeaderSize>b{};const auto s=readall(fd,b.data(),b.size(),d,true);if(s!=IoStatus::kOk)return s;if(!decode_header(b.data(),b.size(),max,h,e))return IoStatus::kInvalid;p.resize(h.payload_size);return p.empty()?IoStatus::kOk:readall(fd,p.data(),p.size(),d,false);}
uint64_t system_time_ns(){return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count());}
}
