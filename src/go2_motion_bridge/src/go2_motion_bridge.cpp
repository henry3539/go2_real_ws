#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <map>
#include <string>
#include <sstream>

#include "action_msgs/msg/goal_status_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rcl_interfaces/msg/log.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "unitree_api/msg/request.hpp"
#include "unitree_api/msg/response.hpp"

#include "go2_motion_bridge/motion_policy.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

namespace
{
constexpr int64_t kSportApiDamp = 1001;
constexpr int64_t kSportApiStopMove = 1003;
constexpr int64_t kSportApiStandUp = 1004;
constexpr int64_t kSportApiStandDown = 1005;
constexpr int64_t kSportApiMove = 1008;
constexpr int64_t kSportApiSit = 1009;
}

class Go2MotionBridge : public rclcpp::Node
{
public:
  Go2MotionBridge()
  : Node("go2_motion_bridge"), arbiter_(0.5)
  {
    declare_parameter<std::string>("sdk_request_topic", "/api/sport/request");
    declare_parameter<std::string>("sdk_response_topic", "/api/sport/response");
    declare_parameter<std::string>("limited_cmd_topic", "/go2/motion_bridge/limited_cmd_vel");
    declare_parameter<bool>("dry_run", true);
    declare_parameter<bool>("enable_motion_output", false);
    declare_parameter<double>("command_timeout", 0.5);
    declare_parameter<double>("control_frequency", 5.0);
    declare_parameter<double>("max_linear_x", 0.30);
    declare_parameter<double>("max_linear_y", 0.30);
    declare_parameter<double>("max_angular_z", 1.00);
    declare_parameter<double>("max_accel_x", 0.50);
    declare_parameter<double>("max_accel_y", 0.50);
    declare_parameter<double>("max_accel_z", 1.00);
    declare_parameter<double>("deadband", 0.01);
    declare_parameter<double>("min_in_place_angular_speed", 0.25);

    sdk_request_topic_ = get_parameter("sdk_request_topic").as_string();
    sdk_response_topic_ = get_parameter("sdk_response_topic").as_string();
    request_id_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    dry_run_ = get_parameter("dry_run").as_bool();
    enable_motion_output_ = get_parameter("enable_motion_output").as_bool();
    timeout_seconds_ = get_parameter("command_timeout").as_double();
    const double frequency = get_parameter("control_frequency").as_double();
    limits_ = {get_parameter("max_linear_x").as_double(),
      get_parameter("max_linear_y").as_double(), get_parameter("max_angular_z").as_double(),
      get_parameter("max_accel_x").as_double(), get_parameter("max_accel_y").as_double(),
      get_parameter("max_accel_z").as_double(), get_parameter("deadband").as_double(),
      get_parameter("min_in_place_angular_speed").as_double()};

    if (!go2_motion_bridge::is_valid(limits_) || !std::isfinite(timeout_seconds_) ||
      timeout_seconds_ <= 0.0 || !std::isfinite(frequency) || frequency <= 0.0)
    {
      throw std::invalid_argument("invalid motion bridge limits, timeout, or control frequency");
    }
    arbiter_ = go2_motion_bridge::CommandArbiter(timeout_seconds_);
    control_period_seconds_ = 1.0 / frequency;
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(control_period_seconds_));

    limited_cmd_publisher_ = create_publisher<geometry_msgs::msg::Twist>(
      get_parameter("limited_cmd_topic").as_string(), 10);
    sdk_publisher_ = create_publisher<unitree_api::msg::Request>(sdk_request_topic_, 10);
    sdk_response_subscription_ = create_subscription<unitree_api::msg::Response>(
      sdk_response_topic_, 10, std::bind(&Go2MotionBridge::on_sdk_response, this, _1));
    nav_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_nav", 10, std::bind(&Go2MotionBridge::on_nav_command, this, _1));
    teleop_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, std::bind(&Go2MotionBridge::on_teleop_command, this, _1));
    control_mode_subscription_ = create_subscription<std_msgs::msg::String>(
      "/go2_control_mode", 10, std::bind(&Go2MotionBridge::on_control_mode, this, _1));
    mode_command_subscription_ = create_subscription<std_msgs::msg::String>(
      "/go2_mode_cmd", 10, std::bind(&Go2MotionBridge::on_mode_command, this, _1));
    navigate_to_pose_status_subscription_ =
      create_subscription<action_msgs::msg::GoalStatusArray>(
      "/navigate_to_pose/_action/status", 10,
      std::bind(&Go2MotionBridge::on_navigate_to_pose_status, this, _1));
    navigate_through_poses_status_subscription_ =
      create_subscription<action_msgs::msg::GoalStatusArray>(
      "/navigate_through_poses/_action/status", 10,
      std::bind(&Go2MotionBridge::on_navigate_through_poses_status, this, _1));
    follow_path_status_subscription_ = create_subscription<action_msgs::msg::GoalStatusArray>(
      "/follow_path/_action/status", 10,
      std::bind(&Go2MotionBridge::on_follow_path_status, this, _1));
    rosout_subscription_ = create_subscription<rcl_interfaces::msg::Log>(
      "/rosout", 100, std::bind(&Go2MotionBridge::on_rosout, this, _1));
    controller_state_client_ = create_client<lifecycle_msgs::srv::GetState>(
      "/controller_server/get_state");
    controller_state_timer_ = create_wall_timer(
      1s, std::bind(&Go2MotionBridge::refresh_controller_state, this));
    timer_ = create_wall_timer(period, std::bind(&Go2MotionBridge::control_loop, this));

    RCLCPP_WARN(get_logger(),
      "Motion output gate: dry_run=%s, enable_motion_output=%s; ROS publish is not robot execution confirmation",
      dry_run_ ? "true" : "false", enable_motion_output_ ? "true" : "false");
    RCLCPP_INFO(get_logger(),
      "Started in autonomous mode: /cmd_vel_nav -> %s; /cmd_vel takes latched teleop priority; "
      "publish autonomous to /go2_control_mode to resume Nav2",
      sdk_request_topic_.c_str());
  }

  ~Go2MotionBridge() override
  {
    if (sdk_motion_active_) {
      publish_stop_request("shutdown");
    }
  }

private:
  double steady_seconds() const
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  go2_motion_bridge::Velocity from_twist(const geometry_msgs::msg::Twist & message) const
  {
    return {message.linear.x, message.linear.y, message.angular.z};
  }

  void on_nav_command(const geometry_msgs::msg::Twist::SharedPtr message)
  {
    const auto now = steady_seconds();
    last_nav_command_ = from_twist(*message);
    last_nav_command_time_ = now;
    nav_command_seen_ = true;
    ++nav_command_count_;
    const bool translating = std::fabs(last_nav_command_.x) > limits_.deadband ||
      std::fabs(last_nav_command_.y) > limits_.deadband;
    const bool rotating = std::fabs(last_nav_command_.yaw) > limits_.deadband;
    if (rotating && !translating) {
      ++pure_rotation_command_count_;
    } else if (!rotating && !translating) {
      ++zero_nav_command_count_;
      if (!nav_zero_run_active_) {
        log_nav_zero_diagnostic();
        nav_zero_run_active_ = true;
      }
    } else {
      nav_zero_run_active_ = false;
    }
    if (translating || rotating) {
      last_nonzero_nav_command_ = last_nav_command_;
      last_nonzero_nav_command_time_ = now;
    }
    arbiter_.receive_nav(last_nav_command_, now);
  }

  void update_action_status(
    const action_msgs::msg::GoalStatusArray & message, const char * label,
    bool & goal_active, std::string & status_summary)
  {
    size_t active_count = 0;
    int8_t latest_status = action_msgs::msg::GoalStatus::STATUS_UNKNOWN;
    for (const auto & status : message.status_list) {
      latest_status = status.status;
      if (status.status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
        status.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
        status.status == action_msgs::msg::GoalStatus::STATUS_CANCELING)
      {
        ++active_count;
      }
    }
    goal_active = active_count > 0;
    std::ostringstream summary;
    summary << label << ":active=" << active_count << ",latest_status=" <<
      static_cast<int>(latest_status);
    status_summary = summary.str();
  }

  void on_navigate_to_pose_status(
    const action_msgs::msg::GoalStatusArray::SharedPtr message)
  {
    update_action_status(*message, "NavigateToPose", navigate_to_pose_active_,
      navigate_to_pose_status_);
  }

  void on_navigate_through_poses_status(
    const action_msgs::msg::GoalStatusArray::SharedPtr message)
  {
    update_action_status(*message, "NavigateThroughPoses", navigate_through_poses_active_,
      navigate_through_poses_status_);
  }

  void on_follow_path_status(const action_msgs::msg::GoalStatusArray::SharedPtr message)
  {
    update_action_status(*message, "FollowPath", follow_path_active_, follow_path_status_);
  }

  void on_rosout(const rcl_interfaces::msg::Log::SharedPtr message)
  {
    if (message->name == "controller_server" &&
      message->level >= rcl_interfaces::msg::Log::WARN)
    {
      last_controller_diagnostic_ = message->msg;
      last_controller_diagnostic_time_ = steady_seconds();
    }
  }

  void refresh_controller_state()
  {
    if (!controller_state_client_->service_is_ready() || controller_state_request_pending_) {
      return;
    }
    controller_state_request_pending_ = true;
    auto request = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
    controller_state_client_->async_send_request(request,
      [this](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture future) {
        controller_state_request_pending_ = false;
        try {
          controller_lifecycle_state_ = future.get()->current_state.label;
        } catch (const std::exception & error) {
          controller_lifecycle_state_ = std::string("query_error:") + error.what();
        }
      });
  }

  void log_nav_zero_diagnostic()
  {
    std::ostringstream publishers;
    bool first = true;
    for (const auto & endpoint : get_publishers_info_by_topic("/cmd_vel_nav")) {
      if (!first) {
        publishers << ',';
      }
      publishers << endpoint.node_namespace() << '/' << endpoint.node_name();
      first = false;
    }
    if (first) {
      publishers << "unknown";
    }
    const double diagnostic_age = last_controller_diagnostic_time_ > 0.0 ?
      (steady_seconds() - last_controller_diagnostic_time_) : -1.0;
    RCLCPP_WARN(get_logger(),
      "Nav zero edge: cmd=(%.3f,%.3f,%.3f) publishers=[%s] "
      "action_status=(%s;%s) follow_path_status=(%s) "
      "active_goals=(navigate_to_pose:%s navigate_through_poses:%s follow_path:%s) "
      "controller_lifecycle=%s "
      "controller_last_warn_error_age=%.1fs controller_last_warn_error='%s'",
      last_nav_command_.x, last_nav_command_.y, last_nav_command_.yaw,
      publishers.str().c_str(), navigate_to_pose_status_.c_str(),
      navigate_through_poses_status_.c_str(), follow_path_status_.c_str(),
      navigate_to_pose_active_ ? "true" : "false",
      navigate_through_poses_active_ ? "true" : "false",
      follow_path_active_ ? "true" : "false", controller_lifecycle_state_.c_str(),
      diagnostic_age, last_controller_diagnostic_.c_str());
  }

  void on_sdk_response(const unitree_api::msg::Response::SharedPtr response)
  {
    const auto id = response->header.identity.id;
    const auto found = pending_requests_.find(id);
    if (found == pending_requests_.end() ||
      found->second.api_id != response->header.identity.api_id)
    {
      ++unmatched_response_count_;
      last_unmatched_response_id_ = id;
      last_unmatched_response_api_id_ = response->header.identity.api_id;
      return;
    }
    last_matched_response_id_ = id;
    last_matched_response_api_id_ = response->header.identity.api_id;
    last_matched_response_code_ = response->header.status.code;
    last_response_latency_ms_ = (steady_seconds() - found->second.sent_at) * 1000.0;
    if (response->header.status.code == 0) {
      ++successful_response_count_;
    } else {
      ++failed_response_count_;
      last_failed_response_api_id_ = response->header.identity.api_id;
      last_failed_response_code_ = response->header.status.code;
    }
    pending_requests_.erase(found);
  }

  void on_teleop_command(const geometry_msgs::msg::Twist::SharedPtr message)
  {
    const auto previous_mode = arbiter_.mode();
    const auto command = from_twist(*message);
    const auto now = steady_seconds();
    ++teleop_command_count_;
    const bool translating = std::fabs(command.x) > limits_.deadband ||
      std::fabs(command.y) > limits_.deadband;
    const bool rotating = std::fabs(command.yaw) > limits_.deadband;
    if (rotating && !translating) {
      ++pure_rotation_teleop_count_;
    } else if (!rotating && !translating) {
      ++zero_teleop_command_count_;
    }
    const bool accepted = arbiter_.receive_teleop(command, now);
    if (!accepted) {
      RCLCPP_DEBUG(get_logger(),
        "Ignoring zero/noise /cmd_vel while autonomous; threshold is %.3f per axis",
        go2_motion_bridge::kTeleopActivationThreshold);
      return;
    }
    const bool taking_over = previous_mode == go2_motion_bridge::ControlMode::Autonomous &&
      arbiter_.mode() == go2_motion_bridge::ControlMode::Teleop;
    if (taking_over) {
      filtered_ = {};
      publish_limited_command(filtered_);
      publish_stop_request("teleop command acquired control");
      RCLCPP_WARN(get_logger(), "Teleop owns control; Nav2 commands are ignored until explicit release");
    }
    if (!go2_motion_bridge::is_moving(
        command, go2_motion_bridge::kTeleopActivationThreshold)) {
      filtered_ = {};
      publish_limited_command(filtered_);
      publish_stop_request("teleop zero command");
    }
  }

  void on_control_mode(const std_msgs::msg::String::SharedPtr message)
  {
    const auto previous = arbiter_.mode();
    if (!arbiter_.set_mode(message->data)) {
      RCLCPP_ERROR(get_logger(),
        "Unknown /go2_control_mode '%s'; use 'teleop' or 'autonomous'", message->data.c_str());
      return;
    }
    reset_command_output(message->data == "autonomous" || message->data == "auto" ?
      "autonomous mode requested" : "teleop mode requested");
    RCLCPP_WARN(get_logger(), "Control mode changed from %s to %s; waiting for a fresh command",
      previous == go2_motion_bridge::ControlMode::Teleop ? "teleop" : "autonomous",
      arbiter_.mode() == go2_motion_bridge::ControlMode::Teleop ? "teleop" : "autonomous");
  }

  void on_mode_command(const std_msgs::msg::String::SharedPtr message)
  {
    if (arbiter_.mode() != go2_motion_bridge::ControlMode::Teleop) {
      RCLCPP_WARN(get_logger(),
        "Ignoring /go2_mode_cmd '%s': mode commands require teleop ownership",
        message->data.c_str());
      return;
    }
    if (message->data == "sit") {
      publish_simple_request(kSportApiSit, "sit");
    } else if (message->data == "stand") {
      publish_simple_request(kSportApiStandUp, "stand");
    } else if (message->data == "stop") {
      arbiter_.stop_teleop(steady_seconds());
      filtered_ = {};
      publish_limited_command(filtered_);
      publish_stop_request("teleop mode command stop");
    } else if (message->data == "damp") {
      publish_simple_request(kSportApiDamp, "damp");
    } else if (message->data == "stand_down") {
      publish_simple_request(kSportApiStandDown, "stand_down");
    } else {
      RCLCPP_ERROR(get_logger(), "Unsupported /go2_mode_cmd '%s'", message->data.c_str());
    }
  }

  void reset_command_output(const char * reason)
  {
    filtered_ = {};
    arbiter_.reset_output();
    publish_limited_command(filtered_);
    publish_stop_request(reason);
  }

  void control_loop()
  {
    const auto now = steady_seconds();
    prune_pending_requests(now);
    const auto selection = arbiter_.select(now);
    const auto target = selection.timed_out ? go2_motion_bridge::Velocity{} :
      go2_motion_bridge::apply_in_place_angular_speed_floor(
        go2_motion_bridge::sanitize_and_limit(selection.velocity, limits_), limits_);
    last_target_command_ = target;
    last_selected_command_ = selection.velocity;
    last_selected_mode_ = selection.mode;
    last_selected_time_ = now;
    if (go2_motion_bridge::is_moving(selection.velocity, limits_.deadband)) {
      last_nonzero_selected_command_ = selection.velocity;
      last_nonzero_selected_time_ = now;
    }
    const bool active_motion_target = go2_motion_bridge::has_active_motion_target(
      target, limits_, selection.timed_out);
    if (!active_motion_target) {
      filtered_ = {};
    } else {
      filtered_ = go2_motion_bridge::slew_limit(
        target, filtered_, limits_, control_period_seconds_);
    }
    publish_limited_command(filtered_);

    if (active_motion_target) {
      if (!go2_motion_bridge::is_moving(filtered_, limits_.deadband)) {
        ++slew_deadband_move_count_;
      }
      // Move=1008 remains the active velocity command during a slew reversal.
      // A zero-valued Move through the output deadband is not StopMove=1003;
      // it preserves the SDK command flow until the limited velocity changes sign.
      publish_move_request(filtered_);
    } else if (sdk_motion_active_) {
      if (selection.timed_out) {
        publish_stop_request("command timeout");
      } else if (selection.mode == go2_motion_bridge::ControlMode::Autonomous) {
        publish_stop_request("Nav2 zero command (goal terminal cause unavailable)");
      } else {
        publish_stop_request("selected teleop zero command");
      }
    }

    if (now - last_diagnostic_time_ >= 5.0) {
      const double nav_age = nav_command_seen_ ? now - last_nav_command_time_ : -1.0;
      RCLCPP_INFO(get_logger(),
        "Motion diagnostic: mode=%s nav_age=%.2fs nav_cmd=(%.3f,%.3f,%.3f) "
        "selected=(%.3f,%.3f,%.3f) limited=(%.3f,%.3f,%.3f) timed_out=%s "
        "sdk_move_published=%s output_allowed=%s counts/5s nav=%llu pure_rotation=%llu "
        "zero_nav=%llu teleop=%llu pure_rotation_teleop=%llu zero_teleop=%llu "
        "move_req=%llu stop_req=%llu zero_to_stop=%llu slew_deadband_move=%llu "
        "stop_causes=(zero:%llu timeout:%llu mode:%llu teleop_zero:%llu explicit:%llu shutdown:%llu other:%llu) "
        "api_response_ok=%llu api_response_error=%llu api_response_unmatched=%llu "
        "api_response_unanswered=%llu "
        "last_match=(%lld,%lld,%d,%.1fms) last_unmatched=(%lld,%lld) "
        "last_api_error=(%lld,%d) pending=%zu",
        selection.mode == go2_motion_bridge::ControlMode::Autonomous ? "autonomous" : "teleop",
        nav_age, last_nav_command_.x, last_nav_command_.y, last_nav_command_.yaw,
        selection.velocity.x, selection.velocity.y, selection.velocity.yaw,
        filtered_.x, filtered_.y, filtered_.yaw,
        selection.timed_out ? "true" : "false",
        sdk_motion_active_ ? "true" : "false", output_allowed() ? "true" : "false",
        static_cast<unsigned long long>(nav_command_count_),
        static_cast<unsigned long long>(pure_rotation_command_count_),
        static_cast<unsigned long long>(zero_nav_command_count_),
        static_cast<unsigned long long>(teleop_command_count_),
        static_cast<unsigned long long>(pure_rotation_teleop_count_),
        static_cast<unsigned long long>(zero_teleop_command_count_),
        static_cast<unsigned long long>(move_request_count_),
        static_cast<unsigned long long>(stop_request_count_),
        static_cast<unsigned long long>(zero_to_stop_count_),
        static_cast<unsigned long long>(slew_deadband_move_count_),
        static_cast<unsigned long long>(stop_zero_count_),
        static_cast<unsigned long long>(stop_timeout_count_),
        static_cast<unsigned long long>(stop_mode_switch_count_),
        static_cast<unsigned long long>(stop_teleop_zero_count_),
        static_cast<unsigned long long>(stop_explicit_count_),
        static_cast<unsigned long long>(stop_shutdown_count_),
        static_cast<unsigned long long>(stop_other_count_),
        static_cast<unsigned long long>(successful_response_count_),
        static_cast<unsigned long long>(failed_response_count_),
        static_cast<unsigned long long>(unmatched_response_count_),
        static_cast<unsigned long long>(unanswered_response_count_),
        static_cast<long long>(last_matched_response_id_),
        static_cast<long long>(last_matched_response_api_id_), last_matched_response_code_,
        last_response_latency_ms_,
        static_cast<long long>(last_unmatched_response_id_),
        static_cast<long long>(last_unmatched_response_api_id_),
        static_cast<long long>(last_failed_response_api_id_), last_failed_response_code_,
        pending_requests_.size());
      reset_diagnostic_counts();
      last_diagnostic_time_ = now;
    }
  }

  bool output_allowed() const
  {
    return go2_motion_bridge::sdk_output_allowed(dry_run_, enable_motion_output_);
  }

  void reset_diagnostic_counts()
  {
    nav_command_count_ = 0;
    pure_rotation_command_count_ = 0;
    zero_nav_command_count_ = 0;
    teleop_command_count_ = 0;
    pure_rotation_teleop_count_ = 0;
    zero_teleop_command_count_ = 0;
    move_request_count_ = 0;
    stop_request_count_ = 0;
    zero_to_stop_count_ = 0;
    stop_zero_count_ = 0;
    slew_deadband_move_count_ = 0;
    stop_timeout_count_ = 0;
    stop_mode_switch_count_ = 0;
    stop_teleop_zero_count_ = 0;
    stop_explicit_count_ = 0;
    stop_shutdown_count_ = 0;
    stop_other_count_ = 0;
    successful_response_count_ = 0;
    failed_response_count_ = 0;
    unmatched_response_count_ = 0;
    unanswered_response_count_ = 0;
  }

  void prune_pending_requests(double now)
  {
    for (auto request = pending_requests_.begin(); request != pending_requests_.end();) {
      if (now - request->second.sent_at > 2.0) {
        ++unanswered_response_count_;
        request = pending_requests_.erase(request);
      } else {
        ++request;
      }
    }
  }

  void publish_request(unitree_api::msg::Request & request)
  {
    request.header.identity.id = ++request_id_;
    pending_requests_[request.header.identity.id] = {
      request.header.identity.api_id, steady_seconds()};
    while (pending_requests_.size() > 256) {
      pending_requests_.erase(pending_requests_.begin());
    }
    sdk_publisher_->publish(request);
  }

  bool is_single_bridge_publisher() const
  {
    size_t bridge_publishers = 0;
    for (const auto & endpoint : get_publishers_info_by_topic(sdk_request_topic_)) {
      if (endpoint.node_name() == "go2_motion_bridge") {
        ++bridge_publishers;
      }
    }
    if (bridge_publishers > 1) {
      RCLCPP_ERROR(get_logger(),
        "Refusing Unitree request: %zu go2_motion_bridge publishers are active", bridge_publishers);
      return false;
    }
    return true;
  }

  void publish_limited_command(const go2_motion_bridge::Velocity & command)
  {
    geometry_msgs::msg::Twist output;
    output.linear.x = command.x;
    output.linear.y = command.y;
    output.angular.z = command.yaw;
    limited_cmd_publisher_->publish(output);
    if (go2_motion_bridge::is_moving(command, limits_.deadband)) {
      last_nonzero_limited_ = command;
      last_nonzero_limited_time_ = steady_seconds();
    }
  }

  void publish_move_request(const go2_motion_bridge::Velocity & command)
  {
    if (!output_allowed()) {
      if (!dry_run_notice_logged_) {
        RCLCPP_WARN(get_logger(), "Move blocked by dry_run/enable_motion_output safety gates");
        dry_run_notice_logged_ = true;
      }
      return;
    }
    if (!is_single_bridge_publisher()) {
      return;
    }
    unitree_api::msg::Request request;
    request.header.identity.api_id = kSportApiMove;
    request.parameter = go2_motion_bridge::move_parameter(command);
    publish_request(request);
    ++move_request_count_;
    sdk_motion_active_ = true;
    const auto now = steady_seconds();
    if (last_stop_time_ > last_move_time_) {
      RCLCPP_INFO(get_logger(),
        "Move after stop: api_id=%ld elapsed_ms=%.1f previous_stop_cause=%s "
        "cmd=(%.3f,%.3f,%.3f)", static_cast<long>(kSportApiMove),
        (now - last_stop_time_) * 1000.0, last_stop_reason_.c_str(),
        command.x, command.y, command.yaw);
    }
    last_move_time_ = now;
    RCLCPP_DEBUG(get_logger(), "Published Unitree Move API 1008 request: %s",
      request.parameter.c_str());
  }

  void publish_stop_request(const char * reason)
  {
    if (!output_allowed()) {
      if (sdk_motion_active_) {
        RCLCPP_WARN(get_logger(), "StopMove requested (%s), but SDK output gates are closed", reason);
      }
      sdk_motion_active_ = false;
      return;
    }
    if (!is_single_bridge_publisher()) {
      return;
    }
    unitree_api::msg::Request request;
    request.header.identity.api_id = kSportApiStopMove;
    request.parameter = "";
    publish_request(request);
    ++stop_request_count_;
    std::string cause(reason);
    if (cause == "Nav2 zero command (goal terminal cause unavailable)" ||
      cause == "selected teleop zero command") {
      ++zero_to_stop_count_;
      ++stop_zero_count_;
    } else if (cause == "command timeout") {
      ++stop_timeout_count_;
    } else if (cause.find("mode requested") != std::string::npos ||
      cause == "teleop command acquired control") {
      ++stop_mode_switch_count_;
    } else if (cause == "teleop zero command") {
      ++stop_teleop_zero_count_;
    } else if (cause == "teleop mode command stop") {
      ++stop_explicit_count_;
    } else if (cause == "shutdown") {
      ++stop_shutdown_count_;
    } else {
      ++stop_other_count_;
    }
    const auto now = steady_seconds();
    RCLCPP_WARN(get_logger(),
      "Stop event: api_id=%ld cause=%s mode=%s nav_cmd=(%.3f,%.3f,%.3f) "
      "nav_age_ms=%.1f selected=(%.3f,%.3f,%.3f) target=(%.3f,%.3f,%.3f) selected_mode=%s "
      "last_nonzero_selected=(%.3f,%.3f,%.3f) age_ms=%.1f "
      "last_nonzero_nav=(%.3f,%.3f,%.3f) age_ms=%.1f "
      "limited_after=(%.3f,%.3f,%.3f) last_nonzero_limited=(%.3f,%.3f,%.3f) age_ms=%.1f",
      static_cast<long>(kSportApiStopMove), cause.c_str(),
      arbiter_.mode() == go2_motion_bridge::ControlMode::Autonomous ? "autonomous" : "teleop",
      last_nav_command_.x, last_nav_command_.y, last_nav_command_.yaw,
      nav_command_seen_ ? (now - last_nav_command_time_) * 1000.0 : -1.0,
      last_selected_command_.x, last_selected_command_.y, last_selected_command_.yaw,
      last_target_command_.x, last_target_command_.y, last_target_command_.yaw,
      last_selected_mode_ == go2_motion_bridge::ControlMode::Autonomous ? "autonomous" : "teleop",
      last_nonzero_selected_command_.x, last_nonzero_selected_command_.y,
      last_nonzero_selected_command_.yaw,
      last_nonzero_selected_time_ > 0.0 ? (now - last_nonzero_selected_time_) * 1000.0 : -1.0,
      last_nonzero_nav_command_.x, last_nonzero_nav_command_.y, last_nonzero_nav_command_.yaw,
      last_nonzero_nav_command_time_ > 0.0 ? (now - last_nonzero_nav_command_time_) * 1000.0 : -1.0,
      filtered_.x, filtered_.y, filtered_.yaw,
      last_nonzero_limited_.x, last_nonzero_limited_.y, last_nonzero_limited_.yaw,
      last_nonzero_limited_time_ > 0.0 ? (now - last_nonzero_limited_time_) * 1000.0 : -1.0);
    last_stop_time_ = now;
    last_stop_reason_ = cause;
    sdk_motion_active_ = false;
    RCLCPP_INFO(get_logger(), "Published Unitree StopMove API 1003 request (%s); execution unconfirmed",
      reason);
  }

  void publish_simple_request(int64_t api_id, const char * label)
  {
    if (!output_allowed()) {
      RCLCPP_WARN(get_logger(), "%s request blocked by dry_run/enable_motion_output safety gates", label);
      return;
    }
    if (!is_single_bridge_publisher()) {
      return;
    }
    unitree_api::msg::Request request;
    request.header.identity.api_id = api_id;
    request.parameter = "";
    publish_request(request);
    RCLCPP_WARN(get_logger(), "Published Unitree %s API %ld request; execution unconfirmed",
      label, static_cast<long>(api_id));
  }

  std::string sdk_request_topic_;
  std::string sdk_response_topic_;
  bool dry_run_{true};
  bool enable_motion_output_{false};
  bool dry_run_notice_logged_{false};
  bool sdk_motion_active_{false};
  bool nav_command_seen_{false};
  bool nav_zero_run_active_{false};
  bool navigate_to_pose_active_{false};
  bool navigate_through_poses_active_{false};
  bool follow_path_active_{false};
  bool controller_state_request_pending_{false};
  double timeout_seconds_{0.5};
  double control_period_seconds_{0.05};
  double last_nav_command_time_{0.0};
  double last_diagnostic_time_{0.0};
  int64_t request_id_{0};
  int64_t last_failed_response_api_id_{0};
  int64_t last_matched_response_id_{0};
  int64_t last_matched_response_api_id_{0};
  int64_t last_unmatched_response_id_{0};
  int64_t last_unmatched_response_api_id_{0};
  int32_t last_failed_response_code_{0};
  int32_t last_matched_response_code_{0};
  double last_response_latency_ms_{0.0};
  double last_nonzero_nav_command_time_{0.0};
  double last_selected_time_{0.0};
  double last_nonzero_selected_time_{0.0};
  double last_nonzero_limited_time_{0.0};
  double last_stop_time_{0.0};
  double last_move_time_{0.0};
  double last_controller_diagnostic_time_{0.0};
  std::string navigate_to_pose_status_{"unknown"};
  std::string navigate_through_poses_status_{"unknown"};
  std::string follow_path_status_{"unknown"};
  std::string controller_lifecycle_state_{"unknown"};
  std::string last_controller_diagnostic_{"none"};
  go2_motion_bridge::ControlMode last_selected_mode_{go2_motion_bridge::ControlMode::Autonomous};
  std::string last_stop_reason_;
  uint64_t nav_command_count_{0};
  uint64_t pure_rotation_command_count_{0};
  uint64_t zero_nav_command_count_{0};
  uint64_t teleop_command_count_{0};
  uint64_t pure_rotation_teleop_count_{0};
  uint64_t zero_teleop_command_count_{0};
  uint64_t move_request_count_{0};
  uint64_t stop_request_count_{0};
  uint64_t zero_to_stop_count_{0};
  uint64_t stop_zero_count_{0};
  uint64_t slew_deadband_move_count_{0};
  uint64_t stop_timeout_count_{0};
  uint64_t stop_mode_switch_count_{0};
  uint64_t stop_teleop_zero_count_{0};
  uint64_t stop_explicit_count_{0};
  uint64_t stop_shutdown_count_{0};
  uint64_t stop_other_count_{0};
  uint64_t successful_response_count_{0};
  uint64_t failed_response_count_{0};
  uint64_t unmatched_response_count_{0};
  uint64_t unanswered_response_count_{0};
  struct PendingRequest
  {
    int64_t api_id;
    double sent_at;
  };
  std::map<int64_t, PendingRequest> pending_requests_;
  go2_motion_bridge::Limits limits_;
  go2_motion_bridge::CommandArbiter arbiter_;
  go2_motion_bridge::Velocity filtered_;
  go2_motion_bridge::Velocity last_nav_command_;
  go2_motion_bridge::Velocity last_nonzero_nav_command_;
  go2_motion_bridge::Velocity last_selected_command_;
  go2_motion_bridge::Velocity last_target_command_;
  go2_motion_bridge::Velocity last_nonzero_selected_command_;
  go2_motion_bridge::Velocity last_nonzero_limited_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr teleop_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr control_mode_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_command_subscription_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr
    navigate_to_pose_status_subscription_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr
    navigate_through_poses_status_subscription_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr follow_path_status_subscription_;
  rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr rosout_subscription_;
  rclcpp::Subscription<unitree_api::msg::Response>::SharedPtr sdk_response_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr limited_cmd_publisher_;
  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr sdk_publisher_;
  rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr controller_state_client_;
  rclcpp::TimerBase::SharedPtr controller_state_timer_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Go2MotionBridge>());
  rclcpp::shutdown();
  return 0;
}
