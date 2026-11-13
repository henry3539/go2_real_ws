#include "cdr_tcp_bridge_server/bounded_fifo.hpp"
#include "cdr_tcp_bridge_server/control_watchdog.hpp"
#include "cdr_tcp_bridge_server/generic_compat.hpp"
#include "cdr_tcp_bridge_server/protocol.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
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
#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>
namespace cdr_tcp_bridge_server
{
namespace
{
using namespace std::chrono_literals;
void close_fd(int&fd){if(fd>=0){::close(fd);fd=-1;}}
sockaddr_in endpoint(const std::string&ip,uint16_t port){sockaddr_in e{};e.sin_family=AF_INET;e.sin_port=htons(port);if(::inet_pton(AF_INET,ip.c_str(),&e.sin_addr)!=1)throw std::runtime_error("not a numeric IPv4 address: "+ip);return e;}
void nonblocking(int fd){const int f=::fcntl(fd,F_GETFL,0);if(f<0||::fcntl(fd,F_SETFL,f|O_NONBLOCK)<0)throw std::runtime_error("fcntl(O_NONBLOCK): "+std::string(std::strerror(errno)));}
void configure_peer(int fd,int buffer){const int yes=1;(void)::setsockopt(fd,IPPROTO_TCP,TCP_NODELAY,&yes,sizeof(yes));(void)::setsockopt(fd,SOL_SOCKET,SO_KEEPALIVE,&yes,sizeof(yes));if(buffer>0)(void)::setsockopt(fd,SOL_SOCKET,SO_SNDBUF,&buffer,sizeof(buffer));nonblocking(fd);}
int listener(const std::string&ip,uint16_t port){int fd=::socket(AF_INET,SOCK_STREAM,0);if(fd<0)throw std::runtime_error("socket: "+std::string(std::strerror(errno)));try{const int yes=1;(void)::setsockopt(fd,SOL_SOCKET,SO_REUSEADDR,&yes,sizeof(yes));const auto e=endpoint(ip,port);if(::bind(fd,reinterpret_cast<const sockaddr*>(&e),sizeof(e))<0)throw std::runtime_error("bind "+ip+":"+std::to_string(port)+": "+std::strerror(errno));if(::listen(fd,1)<0)throw std::runtime_error("listen: "+std::string(std::strerror(errno)));nonblocking(fd);}catch(...){close_fd(fd);throw;}return fd;}
int accept_one(int lfd,int buffer,std::string&peer){pollfd p{lfd,POLLIN,0};if(::poll(&p,1,250)<=0||!(p.revents&POLLIN))return -1;sockaddr_in a{};socklen_t n=sizeof(a);int fd=::accept(lfd,reinterpret_cast<sockaddr*>(&a),&n);if(fd<0)return -1;try{configure_peer(fd,buffer);}catch(...){close_fd(fd);throw;}char text[INET_ADDRSTRLEN]{};(void)::inet_ntop(AF_INET,&a.sin_addr,text,sizeof(text));peer=std::string(text)+":"+std::to_string(ntohs(a.sin_port));return fd;}
rclcpp::QoS qos_from(const std::string&r,int depth){if(depth<1)throw std::runtime_error("qos_depth must be positive");rclcpp::QoS q{rclcpp::KeepLast(depth)};if(r=="best_effort")q.best_effort();else if(r=="reliable")q.reliable();else throw std::runtime_error("qos_reliability must be best_effort or reliable");return q.durability_volatile();}
struct Channel {
  uint16_t id;std::string topic,type;uint16_t port;std::size_t max_payload;BoundedFifo<rclcpp::SerializedMessage> fifo;
#if !GO2_CDR_HAS_NATIVE_GENERIC
  std::shared_ptr<rcpputils::SharedLibrary> typesupport_library;
#endif
  GenericSubscription::SharedPtr subscription;int listener_fd=-1;std::atomic<uint64_t> sent{0},oversize{0},connections{0};
  Channel(uint16_t i,std::string t,std::string ty,uint16_t p,std::size_t max,std::size_t capacity):id(i),topic(std::move(t)),type(std::move(ty)),port(p),max_payload(max),fifo(capacity){}
};
}
class Server final:public rclcpp::Node
{
public:
  Server():Node("cdr_tcp_bridge_server"){
    const auto mode=declare_parameter<std::string>("mode","wifi");const auto wifi=declare_parameter<std::string>("wifi_bind_ip","192.168.50.101");const auto eth=declare_parameter<std::string>("ethernet_bind_ip","192.168.123.18");bind_ip_=declare_parameter<std::string>("bind_ip","");
    if(mode=="wifi"){if(bind_ip_.empty())bind_ip_=wifi;}else if(mode=="ethernet"){if(bind_ip_.empty())bind_ip_=eth;}else throw std::runtime_error("mode must be wifi or ethernet");
    const int lidar_port=declare_parameter<int>("lidar_port",5556),imu_port=declare_parameter<int>("imu_port",5557),lowstate_port=declare_parameter<int>("lowstate_port",5558),control_port=declare_parameter<int>("control_port",5559);if(lidar_port<1||lidar_port>65535||imu_port<1||imu_port>65535||lowstate_port<1||lowstate_port>65535||control_port<1||control_port>65535||lidar_port==imu_port||lidar_port==lowstate_port||lidar_port==control_port||imu_port==lowstate_port||imu_port==control_port||lowstate_port==control_port)throw std::runtime_error("lidar_port, imu_port, lowstate_port, and control_port must be distinct ports in [1,65535]");
    const auto max_lidar=declare_parameter<int64_t>("max_lidar_payload_bytes",16*1024*1024),max_imu=declare_parameter<int64_t>("max_imu_payload_bytes",65536),max_lowstate=declare_parameter<int64_t>("max_lowstate_payload_bytes",65536);const auto lidar_depth=declare_parameter<int>("lidar_queue_depth",2),imu_depth=declare_parameter<int>("imu_queue_depth",4096),lowstate_depth=declare_parameter<int>("lowstate_queue_depth",1024);
    if(max_lidar<1||max_imu<1||max_lowstate<1||max_lidar>UINT32_MAX||max_imu>UINT32_MAX||max_lowstate>UINT32_MAX||lidar_depth<1||imu_depth<1||lowstate_depth<1)throw std::runtime_error("payload limits and queue depths must be positive");
    send_timeout_ms_=declare_parameter<int>("send_timeout_ms",100);socket_buffer_bytes_=declare_parameter<int>("socket_buffer_bytes",4*1024*1024);if(send_timeout_ms_<1)throw std::runtime_error("send_timeout_ms must be positive");
    control_port_=static_cast<uint16_t>(control_port);control_receive_timeout_ms_=declare_parameter<int>("control_receive_timeout_ms",100);const int control_command_timeout_ms=declare_parameter<int>("control_command_timeout_ms",500);const int control_max_payload=declare_parameter<int>("max_control_payload_bytes",4096);if(control_receive_timeout_ms_<1||control_command_timeout_ms<1||control_max_payload<1)throw std::runtime_error("control timeouts and payload limit must be positive");control_max_payload_=static_cast<std::size_t>(control_max_payload);
    const int qos_depth=declare_parameter<int>("qos_depth",50);
    const auto qos=qos_from(declare_parameter<std::string>("qos_reliability","best_effort"),qos_depth);
    const auto lowstate_qos=qos_from(declare_parameter<std::string>("lowstate_qos_reliability","reliable"),declare_parameter<int>("lowstate_qos_depth",qos_depth));
    rclcpp::QoS control_qos{rclcpp::KeepLast(10)};control_qos.reliable().durability_volatile();
    nav_command_publisher_=create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_nav",control_qos);
    teleop_command_publisher_=create_publisher<geometry_msgs::msg::Twist>("/cmd_vel",control_qos);
    control_mode_publisher_=create_publisher<std_msgs::msg::String>("/go2_control_mode",control_qos);
    mode_command_publisher_=create_publisher<std_msgs::msg::String>("/go2_mode_cmd",control_qos);
    nav_watchdog_=std::make_unique<ControlWatchdog>(std::chrono::milliseconds(control_command_timeout_ms));
    teleop_watchdog_=std::make_unique<ControlWatchdog>(std::chrono::milliseconds(control_command_timeout_ms));
    channels_.emplace_back(new Channel(1,declare_parameter<std::string>("lidar_topic","/livox/lidar"),"livox_ros_driver2/msg/CustomMsg",static_cast<uint16_t>(lidar_port),static_cast<std::size_t>(max_lidar),static_cast<std::size_t>(lidar_depth)));
    channels_.emplace_back(new Channel(2,declare_parameter<std::string>("imu_topic","/livox/imu"),"sensor_msgs/msg/Imu",static_cast<uint16_t>(imu_port),static_cast<std::size_t>(max_imu),static_cast<std::size_t>(imu_depth)));
    channels_.emplace_back(new Channel(3,declare_parameter<std::string>("lowstate_topic","/lowstate"),"unitree_go/msg/LowState",static_cast<uint16_t>(lowstate_port),static_cast<std::size_t>(max_lowstate),static_cast<std::size_t>(lowstate_depth)));
    for(auto&c:channels_){
      const auto &channel_qos=c->id==3?lowstate_qos:qos;
#if GO2_CDR_HAS_NATIVE_GENERIC
      c->subscription=create_generic_subscription(c->topic,c->type,channel_qos,[cptr=c.get()](std::shared_ptr<rclcpp::SerializedMessage>m){if(m->size()>cptr->max_payload){++cptr->oversize;return;}cptr->fifo.push(std::move(m));});
#else
      const auto ts=load_typesupport(c->type);c->typesupport_library=ts.library;c->subscription=std::make_shared<GenericSubscription>(get_node_base_interface().get(),*ts.handle,c->topic,channel_qos,[cptr=c.get()](std::shared_ptr<rclcpp::SerializedMessage>m){if(m->size()>cptr->max_payload){++cptr->oversize;return;}cptr->fifo.push(std::move(m));});get_node_topics_interface()->add_subscription(c->subscription,nullptr);
#endif
    }
    // Bind synchronously: a wrong/missing selected interface fails cleanly at
    // startup instead of throwing from a worker thread.
    try {for(auto&c:channels_)c->listener_fd=listener(bind_ip_,c->port);control_listener_fd_=listener(bind_ip_,static_cast<uint16_t>(control_port));} catch (...) {for(auto&c:channels_)close_fd(c->listener_fd);close_fd(control_listener_fd_);throw;}
    RCLCPP_INFO(get_logger(),"CDR server mode=%s bind=%s; lidar TCP/%d, IMU TCP/%d, LowState TCP/%d, control RX TCP/%d",mode.c_str(),bind_ip_.c_str(),lidar_port,imu_port,lowstate_port,control_port);
    running_=true;for(auto&c:channels_)threads_.emplace_back(&Server::send_loop,this,c.get());control_thread_=std::thread(&Server::control_receive_loop,this);control_watchdog_timer_=create_wall_timer(50ms,std::bind(&Server::check_control_watchdogs,this));stats_timer_=create_wall_timer(5s,std::bind(&Server::stats,this));
  }
  ~Server()override{running_=false;if(control_thread_.joinable())control_thread_.join();for(auto&t:threads_)if(t.joinable())t.join();}
private:
  void send_loop(Channel*c){int &lfd=c->listener_fd,peer=-1;RCLCPP_INFO(get_logger(),"listening for %s on %s:%u",c->topic.c_str(),bind_ip_.c_str(),c->port);while(running_){if(peer<0){std::string text;peer=accept_one(lfd,socket_buffer_bytes_,text);if(peer>=0){++c->connections;RCLCPP_INFO(get_logger(),"%s client connected: %s",c->topic.c_str(),text.c_str());}continue;}auto item=c->fifo.pop_for(5ms);if(!item.value)continue;const auto&raw=item.value->get_rcl_serialized_message();FrameHeader h;h.channel_id=c->id;h.payload_size=static_cast<uint32_t>(raw.buffer_length);h.sequence=item.sequence;h.send_timestamp_ns=system_time_ns();const auto status=send_frame(peer,h,raw.buffer,std::chrono::milliseconds(send_timeout_ms_));if(status!=IoStatus::kOk){RCLCPP_WARN(get_logger(),"%s TCP client stalled/disconnected; reconnecting",c->topic.c_str());close_fd(peer);continue;}++c->sent;}close_fd(peer);close_fd(lfd);}
  template<typename MessageT> MessageT deserialize_control(const std::vector<uint8_t>&payload){rclcpp::SerializedMessage serialized(payload.size());auto&raw=serialized.get_rcl_serialized_message();if(!payload.empty())std::memcpy(raw.buffer,payload.data(),payload.size());raw.buffer_length=payload.size();MessageT message;rclcpp::Serialization<MessageT> serializer;serializer.deserialize_message(&serialized,&message);return message;}
  bool finite_twist(const geometry_msgs::msg::Twist&message)const{return std::isfinite(message.linear.x)&&std::isfinite(message.linear.y)&&std::isfinite(message.linear.z)&&std::isfinite(message.angular.x)&&std::isfinite(message.angular.y)&&std::isfinite(message.angular.z);}
  void publish_zero_velocities(const char*reason){geometry_msgs::msg::Twist zero;nav_command_publisher_->publish(zero);teleop_command_publisher_->publish(zero);nav_watchdog_->invalidate();teleop_watchdog_->invalidate();++control_safety_stops_;RCLCPP_WARN(get_logger(),"control safety stop: %s",reason);}
  void check_control_watchdogs(){const auto now=ControlWatchdog::Clock::now();geometry_msgs::msg::Twist zero;if(nav_watchdog_->expire(now)){nav_command_publisher_->publish(zero);++control_timeout_stops_;RCLCPP_WARN(get_logger(),"control timeout: publishing zero /cmd_vel_nav");}if(teleop_watchdog_->expire(now)){teleop_command_publisher_->publish(zero);++control_timeout_stops_;RCLCPP_WARN(get_logger(),"control timeout: publishing zero /cmd_vel");}}
  bool publish_control_frame(const FrameHeader&header,const std::vector<uint8_t>&payload){try{const auto now=ControlWatchdog::Clock::now();switch(header.channel_id){case 10:{const auto message=deserialize_control<geometry_msgs::msg::Twist>(payload);if(!finite_twist(message))throw std::runtime_error("/cmd_vel_nav has non-finite field");nav_command_publisher_->publish(message);nav_watchdog_->record(now);++control_nav_received_;break;}case 11:{const auto message=deserialize_control<geometry_msgs::msg::Twist>(payload);if(!finite_twist(message))throw std::runtime_error("/cmd_vel has non-finite field");teleop_command_publisher_->publish(message);teleop_watchdog_->record(now);++control_teleop_received_;break;}case 12:control_mode_publisher_->publish(deserialize_control<std_msgs::msg::String>(payload));++control_mode_received_;break;case 13:mode_command_publisher_->publish(deserialize_control<std_msgs::msg::String>(payload));++mode_command_received_;break;default:RCLCPP_ERROR(get_logger(),"control TCP received unknown channel %u",header.channel_id);return false;}++control_received_;return true;}catch(const std::exception&e){++control_invalid_;RCLCPP_ERROR(get_logger(),"invalid control frame on channel %u: %s",header.channel_id,e.what());return false;}}
  void control_receive_loop(){int peer=-1;RCLCPP_INFO(get_logger(),"listening for control on %s:%u",bind_ip_.c_str(),control_port_);while(running_){if(peer<0){std::string text;peer=accept_one(control_listener_fd_,socket_buffer_bytes_,text);if(peer>=0){++control_connections_;publish_zero_velocities("control client connected; waiting for fresh commands");RCLCPP_INFO(get_logger(),"control client connected: %s",text.c_str());}continue;}FrameHeader header;std::vector<uint8_t>payload;std::string error;const auto status=receive_frame(peer,control_max_payload_,header,payload,std::chrono::milliseconds(control_receive_timeout_ms_),error);if(status==IoStatus::kTimeout)continue;if(status!=IoStatus::kOk||!publish_control_frame(header,payload)){if(!running_){close_fd(peer);break;}if(status==IoStatus::kInvalid)RCLCPP_ERROR(get_logger(),"invalid control TCP frame: %s",error.c_str());else RCLCPP_WARN(get_logger(),"control TCP connection closed/error; invalidating commands");publish_zero_velocities("control TCP disconnected or invalid frame");close_fd(peer);}}close_fd(peer);close_fd(control_listener_fd_);}
  void stats(){for(const auto&c:channels_)RCLCPP_INFO(get_logger(),"TX %s received=%llu sent=%llu fifo_overflow=%llu fifo_depth=%zu oversize=%llu connections=%llu",c->topic.c_str(),static_cast<unsigned long long>(c->fifo.received()),static_cast<unsigned long long>(c->sent.load()),static_cast<unsigned long long>(c->fifo.overflow()),c->fifo.size(),static_cast<unsigned long long>(c->oversize.load()),static_cast<unsigned long long>(c->connections.load()));RCLCPP_INFO(get_logger(),"RX control received=%llu nav=%llu teleop=%llu mode=%llu mode_cmd=%llu invalid=%llu connections=%llu safety_stops=%llu timeout_stops=%llu",static_cast<unsigned long long>(control_received_.load()),static_cast<unsigned long long>(control_nav_received_.load()),static_cast<unsigned long long>(control_teleop_received_.load()),static_cast<unsigned long long>(control_mode_received_.load()),static_cast<unsigned long long>(mode_command_received_.load()),static_cast<unsigned long long>(control_invalid_.load()),static_cast<unsigned long long>(control_connections_.load()),static_cast<unsigned long long>(control_safety_stops_.load()),static_cast<unsigned long long>(control_timeout_stops_.load()));}
  std::string bind_ip_;int send_timeout_ms_=100,socket_buffer_bytes_=0,control_receive_timeout_ms_=100;uint16_t control_port_=5559;std::size_t control_max_payload_=4096;int control_listener_fd_=-1;std::atomic<bool>running_{false};std::vector<std::unique_ptr<Channel>>channels_;std::vector<std::thread>threads_;std::thread control_thread_;std::unique_ptr<ControlWatchdog>nav_watchdog_,teleop_watchdog_;std::atomic<uint64_t>control_received_{0},control_nav_received_{0},control_teleop_received_{0},control_mode_received_{0},mode_command_received_{0},control_invalid_{0},control_connections_{0},control_safety_stops_{0},control_timeout_stops_{0};rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr nav_command_publisher_,teleop_command_publisher_;rclcpp::Publisher<std_msgs::msg::String>::SharedPtr control_mode_publisher_,mode_command_publisher_;rclcpp::TimerBase::SharedPtr stats_timer_,control_watchdog_timer_;
};
}
int main(int argc,char**argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<cdr_tcp_bridge_server::Server>());}catch(const std::exception&e){RCLCPP_FATAL(rclcpp::get_logger("cdr_tcp_bridge_server"),"%s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
