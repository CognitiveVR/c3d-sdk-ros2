#include "cognitive3d_ros_teleop/teleop_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "cognitive3d_ros_teleop/protocol.hpp"

namespace cognitive3d_ros_teleop {

namespace {

// How long the node waits between attempts to join, so a robot with no network, or a token that
// is refused, does not spin.
constexpr std::chrono::seconds kReconnectDelay{5};

std::string Trimmed(const std::string& text) {
  const auto first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) return {};
  const auto last = text.find_last_not_of(" \t\r\n");
  return text.substr(first, last - first + 1);
}

bool StartsWith(const std::string& text, const std::string& prefix) {
  return text.compare(0, prefix.size(), prefix) == 0;
}

std::string Number(double value) {
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.4f", std::isfinite(value) ? value : 0.0);
  return buffer;
}

}  // namespace

bool CheckServerUrl(const std::string& url, bool allow_insecure, std::string* why) {
  if (StartsWith(url, "wss://") && url.size() > 6) return true;
  if (!StartsWith(url, "ws://") || url.size() <= 5) {
    *why = "server_url must start with wss:// (or ws:// for a server on this machine)";
    return false;
  }
  if (allow_insecure) return true;
  // The host, without a port or a path. An IPv6 literal is bracketed.
  std::string host = url.substr(5);
  host = host.substr(0, host.find('/'));
  if (!host.empty() && host[0] == '[') {
    host = host.substr(0, host.find(']') + 1);
  } else {
    host = host.substr(0, host.find(':'));
  }
  if (host == "localhost" || host == "127.0.0.1" || host == "[::1]") return true;
  *why = "server_url is ws://, which sends the room token unencrypted; use wss://, or set "
         "allow_insecure_url for a server on a network you trust";
  return false;
}

bool ImageToRgba(const std::string& encoding, std::uint32_t width, std::uint32_t height,
                 std::uint32_t step, const std::uint8_t* data, std::size_t size,
                 std::vector<std::uint8_t>* rgba, std::string* why) {
  int channels = 0;
  int red = 0, green = 0, blue = 0;
  if (encoding == "rgb8") {
    channels = 3, red = 0, green = 1, blue = 2;
  } else if (encoding == "bgr8") {
    channels = 3, red = 2, green = 1, blue = 0;
  } else if (encoding == "rgba8") {
    channels = 4, red = 0, green = 1, blue = 2;
  } else if (encoding == "bgra8") {
    channels = 4, red = 2, green = 1, blue = 0;
  } else if (encoding == "mono8") {
    channels = 1;
  } else {
    *why = "encoding '" + encoding + "' is not one of rgb8, bgr8, rgba8, bgra8, mono8";
    return false;
  }
  const std::size_t row = static_cast<std::size_t>(width) * channels;
  if (width == 0 || height == 0 || width > 65535 || height > 65535 || step < row ||
      data == nullptr || size < static_cast<std::size_t>(step) * (height - 1) + row) {
    *why = "the image is smaller than its width, height and step say";
    return false;
  }
  rgba->resize(static_cast<std::size_t>(width) * height * 4);
  std::uint8_t* out = rgba->data();
  for (std::uint32_t y = 0; y < height; ++y) {
    const std::uint8_t* in = data + static_cast<std::size_t>(step) * y;
    for (std::uint32_t x = 0; x < width; ++x, in += channels, out += 4) {
      out[0] = in[red];
      out[1] = in[green];
      out[2] = in[blue];
      out[3] = 255;
    }
  }
  return true;
}

TeleopNode::TeleopNode(const rclcpp::NodeOptions& options, TransportFactory factory)
    : rclcpp::Node("cognitive3d_teleop", options), factory_(std::move(factory)) {
  // Refused before anything is declared, and without repeating the value.
  for (const auto& entry : get_node_parameters_interface()->get_parameter_overrides()) {
    if (entry.first == "token") {
      throw std::runtime_error(std::string("the room token is never a parameter: remove `token` "
                                           "and set ") + kTokenEnv + " or " + kTokenFileEnv +
                               " in the node's environment");
    }
  }
  DeclareParameters();

  server_url_ = Trimmed(get_parameter("server_url").as_string());
  std::string why;
  if (server_url_.empty()) {
    throw std::runtime_error("server_url is not set: the wss:// address of the LiveKit server");
  }
  if (!CheckServerUrl(server_url_, get_parameter("allow_insecure_url").as_bool(), &why)) {
    throw std::runtime_error(why);
  }
  std::string token;
  if (!ReadToken(&token, &why)) throw std::runtime_error(why);

  const double publish_rate = get_parameter("publish_rate_hz").as_double();
  const double status_rate = get_parameter("status_rate_hz").as_double();
  if (!(publish_rate >= 5.0 && publish_rate <= 200.0)) {
    throw std::runtime_error("publish_rate_hz must be between 5 and 200");
  }
  if (!(status_rate >= 0.5 && status_rate <= 30.0)) {
    throw std::runtime_error("status_rate_hz must be between 0.5 and 30");
  }
  gate_ = std::make_unique<CommandGate>(ReadGateConfig());
  if (get_parameter("start_stopped").as_bool()) gate_->SetLocalStop(true, Now());

  VideoSettings video;
  video.max_bitrate_kbps = static_cast<int>(get_parameter("camera.max_bitrate_kbps").as_int());
  video.max_fps = get_parameter("camera.max_fps").as_double();
  if (video.max_bitrate_kbps < 50 || video.max_bitrate_kbps > 20000) {
    throw std::runtime_error("camera.max_bitrate_kbps must be between 50 and 20000");
  }
  if (!(video.max_fps >= 1.0 && video.max_fps <= 60.0)) {
    throw std::runtime_error("camera.max_fps must be between 1 and 60");
  }
  max_fps_ = video.max_fps;
  camera_topic_ = Trimmed(get_parameter("camera.topic").as_string());
  const std::string reliability = get_parameter("camera.reliability").as_string();
  if (reliability != "best_effort" && reliability != "reliable") {
    throw std::runtime_error("camera.reliability must be best_effort or reliable");
  }
  camera_reliable_ = reliability == "reliable";

  TransportHandlers handlers;
  handlers.on_command = [this](const std::string& identity, const std::uint8_t* bytes,
                               std::size_t size) { OnCommand(identity, bytes, size); };
  handlers.on_request = [this](const std::string& method, const std::string& identity,
                               const std::string&) { return OnRequest(method, identity); };
  handlers.on_participant_left = [this](const std::string& identity) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (gate_->holder() == identity) {
      RCLCPP_WARN(get_logger(), "%s left the room while holding control; stopping",
                  identity.c_str());
    }
    gate_->ParticipantLeft(identity, Now());
  };
  handlers.on_link = [this](bool up, const std::string& detail) { OnLink(up, detail); };
  if (factory_) {
    transport_ = factory_(handlers, video);
  } else {
    transport_ = MakeLiveKitTransport(handlers, video);
  }
  if (!transport_) {
    throw std::runtime_error(
        "this build of cognitive3d_ros_teleop has no transport: it was built without the LiveKit "
        "C++ SDK. Rebuild with -DLiveKit_DIR=<sdk>/lib/cmake/LiveKit; see docs/teleop.md");
  }

  stamped_ = get_parameter("cmd_vel_stamped").as_bool();
  frame_id_ = get_parameter("cmd_vel_frame_id").as_string();
  const std::string cmd_vel_topic = Trimmed(get_parameter("cmd_vel_topic").as_string());
  if (cmd_vel_topic.empty()) throw std::runtime_error("cmd_vel_topic is empty");
  // Depth 1: a command that could not be delivered is replaced by the next, never queued.
  const rclcpp::QoS command_qos = rclcpp::QoS(1).reliable();
  if (stamped_) {
    stamped_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(cmd_vel_topic, command_qos);
  } else {
    twist_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, command_qos);
  }

  stop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "~/stop", rclcpp::QoS(10).reliable(), [this](const std_msgs::msg::Bool::ConstSharedPtr& m) {
        // Only `true` does anything here: the latch is lifted by the service, so a publisher
        // that sends false on its way down cannot hand control back.
        if (!m->data) return;
        std::lock_guard<std::mutex> lock(mutex_);
        if (!gate_->local_stop()) RCLCPP_WARN(get_logger(), "local stop latched");
        gate_->SetLocalStop(true, Now());
      });
  clear_stop_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/clear_stop", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                             std_srvs::srv::Trigger::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(mutex_);
        gate_->SetLocalStop(false, Now());
        response->success = true;
        response->message = "local stop cleared; an operator has to take control again";
        RCLCPP_INFO(get_logger(), "local stop cleared");
      });

  recorder_node_ = Trimmed(get_parameter("recorder_node").as_string());
  lobby_id_ = Trimmed(get_parameter("lobby_id").as_string());
  if (!recorder_node_.empty()) {
    recorder_params_ = std::make_shared<rclcpp::AsyncParametersClient>(this, recorder_node_);
  }

  using std::chrono::duration;
  using std::chrono::duration_cast;
  using std::chrono::nanoseconds;
  publish_timer_ = create_wall_timer(duration_cast<nanoseconds>(duration<double>(1.0 / publish_rate)),
                                     [this] { PublishTick(); });
  status_timer_ = create_wall_timer(duration_cast<nanoseconds>(duration<double>(1.0 / status_rate)),
                                    [this] { StatusTick(); });
  if (camera_topic_.empty()) {
    RCLCPP_WARN(get_logger(), "camera.topic is not set: the operator will have no picture");
  } else {
    discover_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { DiscoverCamera(); });
  }

  // The last thing this node says on the command topic is zero, on every way out that still has a
  // context to publish with.
  shutdown_handle_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback([this] {
    PublishVelocity(Velocity{});
  });

  const GateLimits& limits = gate_->config().limits;
  RCLCPP_INFO(get_logger(),
              "teleop commands go to %s (%s), at most %.2f m/s forward, %.2f m/s reverse, %.2f "
              "m/s sideways, %.2f rad/s; stop after %.2f s without a command",
              cmd_vel_topic.c_str(), stamped_ ? "TwistStamped" : "Twist", limits.max_linear_x,
              limits.max_linear_x_reverse, limits.max_linear_y, limits.max_yaw_rate,
              gate_->config().deadman_timeout_s);
  connect_thread_ = std::thread([this] { ConnectLoop(); });
}

TeleopNode::~TeleopNode() {
  get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_handle_);
  {
    std::lock_guard<std::mutex> lock(connect_mutex_);
    stopping_ = true;
  }
  connect_wake_.notify_all();
  if (connect_thread_.joinable()) connect_thread_.join();
  // Before the members the handlers reach are gone.
  if (transport_) transport_->Disconnect();
  if (rclcpp::ok(get_node_base_interface()->get_context())) PublishVelocity(Velocity{});
}

void TeleopNode::DeclareParameters() {
  declare_parameter<std::string>("server_url", "");
  declare_parameter<bool>("allow_insecure_url", false);
  declare_parameter<std::string>("cmd_vel_topic", "cmd_vel");
  declare_parameter<bool>("cmd_vel_stamped", false);
  declare_parameter<std::string>("cmd_vel_frame_id", "base_link");
  declare_parameter<double>("publish_rate_hz", 20.0);
  declare_parameter<double>("status_rate_hz", 5.0);
  declare_parameter<double>("max_linear_x_mps", 0.5);
  declare_parameter<double>("max_linear_x_reverse_mps", 0.25);
  declare_parameter<double>("max_linear_y_mps", 0.0);
  declare_parameter<double>("max_yaw_rate_radps", 1.0);
  declare_parameter<double>("max_linear_accel_mps2", 1.0);
  declare_parameter<double>("max_yaw_accel_radps2", 3.0);
  declare_parameter<double>("deadman_timeout_s", 0.3);
  declare_parameter<double>("max_command_lateness_s", 0.25);
  declare_parameter<double>("lease_idle_timeout_s", 10.0);
  declare_parameter<double>("stop_hold_s", 0.5);
  declare_parameter<std::vector<std::string>>("operators", std::vector<std::string>{});
  declare_parameter<bool>("start_stopped", false);
  declare_parameter<std::string>("camera.topic", "");
  declare_parameter<std::string>("camera.reliability", "best_effort");
  declare_parameter<int>("camera.max_bitrate_kbps", 1500);
  declare_parameter<double>("camera.max_fps", 30.0);
  declare_parameter<std::string>("recorder_node", "/cognitive3d");
  declare_parameter<std::string>("lobby_id", "");
}

GateConfig TeleopNode::ReadGateConfig() {
  GateConfig config;
  const auto bounded = [this](const char* name, double low, double high) {
    const double value = get_parameter(name).as_double();
    if (!(value >= low && value <= high)) {
      throw std::runtime_error(std::string(name) + " must be between " + Number(low) + " and " +
                               Number(high) + ", got " + Number(value));
    }
    return value;
  };
  // The upper bounds are not what a robot can do; they are where a typo, a speed in the wrong
  // unit say, stops being taken at its word.
  config.limits.max_linear_x = bounded("max_linear_x_mps", 0.0, 5.0);
  config.limits.max_linear_x_reverse = bounded("max_linear_x_reverse_mps", 0.0, 5.0);
  config.limits.max_linear_y = bounded("max_linear_y_mps", 0.0, 5.0);
  config.limits.max_yaw_rate = bounded("max_yaw_rate_radps", 0.0, 6.3);
  config.limits.max_linear_accel = bounded("max_linear_accel_mps2", 0.0, 50.0);
  config.limits.max_yaw_accel = bounded("max_yaw_accel_radps2", 0.0, 100.0);
  config.deadman_timeout_s = bounded("deadman_timeout_s", 0.1, 2.0);
  config.max_command_lateness_s = bounded("max_command_lateness_s", 0.05, 2.0);
  config.lease_idle_timeout_s = bounded("lease_idle_timeout_s", 1.0, 3600.0);
  config.stop_hold_s = bounded("stop_hold_s", 0.0, 5.0);
  const std::vector<std::string> operators = get_parameter("operators").as_string_array();
  for (const std::string& name : operators) {
    const std::string trimmed = Trimmed(name);
    if (!trimmed.empty()) config.operators.push_back(trimmed);
  }
  return config;
}

bool TeleopNode::ReadToken(std::string* token, std::string* why) const {
  const char* value = std::getenv(kTokenEnv);
  if (value != nullptr && !Trimmed(value).empty()) {
    *token = Trimmed(value);
    return true;
  }
  const char* path = std::getenv(kTokenFileEnv);
  if (path == nullptr || Trimmed(path).empty()) {
    *why = std::string("no room token: set ") + kTokenEnv + ", or " + kTokenFileEnv +
           " to a file that holds it, in the node's environment";
    return false;
  }
  std::ifstream file(Trimmed(path));
  std::stringstream contents;
  contents << file.rdbuf();
  *token = Trimmed(contents.str());
  if (!file || token->empty()) {
    *why = std::string(kTokenFileEnv) + " names a file that cannot be read or is empty";
    return false;
  }
  return true;
}

// Never ROS time: under use_sim_time the clock can stop or jump, and the deadman must not.
double TeleopNode::Now() const {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

void TeleopNode::ConnectLoop() {
  std::unique_lock<std::mutex> lock(connect_mutex_);
  while (!stopping_) {
    if (!connect_wanted_) {
      connect_wake_.wait(lock);
      continue;
    }
    lock.unlock();
    std::string token, error;
    bool joined = false;
    if (!ReadToken(&token, &error)) {
      RCLCPP_ERROR(get_logger(), "%s", error.c_str());
    } else if (!transport_->Connect(server_url_, token, &error)) {
      RCLCPP_ERROR(get_logger(), "could not join the teleop room at %s: %s; trying again in %lld s",
                   server_url_.c_str(), error.c_str(),
                   static_cast<long long>(kReconnectDelay.count()));
    } else {
      joined = true;
      RCLCPP_INFO(get_logger(), "online in room '%s' as '%s'", transport_->room().c_str(),
                  transport_->identity().c_str());
    }
    lock.lock();
    if (joined) {
      connect_wanted_ = false;
    } else {
      connect_wake_.wait_for(lock, kReconnectDelay, [this] { return stopping_; });
    }
  }
}

void TeleopNode::OnLink(bool up, const std::string& detail) {
  if (up) {
    RCLCPP_INFO(get_logger(), "teleop link up (%s)", detail.c_str());
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!gate_->holder().empty()) {
      RCLCPP_WARN(get_logger(), "teleop link down (%s) while %s held control; stopping",
                  detail.c_str(), gate_->holder().c_str());
    } else {
      RCLCPP_WARN(get_logger(), "teleop link down (%s)", detail.c_str());
    }
    gate_->LinkDown(Now());
  }
  // A drop the transport is recovering from by itself needs nothing; one it gave up on does.
  if (StartsWith(detail, "disconnected")) {
    {
      std::lock_guard<std::mutex> lock(connect_mutex_);
      connect_wanted_ = true;
    }
    connect_wake_.notify_all();
  }
}

void TeleopNode::OnCommand(const std::string& identity, const std::uint8_t* bytes,
                           std::size_t size) {
  Command command;
  std::string why;
  std::lock_guard<std::mutex> lock(mutex_);
  if (!ParseCommand(bytes, size, &command, &why)) {
    ++malformed_;
    if (why != last_malformed_) {
      last_malformed_ = why;
      RCLCPP_WARN(get_logger(), "dropped a command from %s: %s", identity.c_str(), why.c_str());
    }
    return;
  }
  gate_->OnCommand(identity, command, Now());
}

RequestReply TeleopNode::OnRequest(const std::string& method, const std::string& identity) {
  RequestReply reply;
  std::lock_guard<std::mutex> lock(mutex_);
  const double now = Now();
  if (method == kAcquireMethod) {
    const bool had = gate_->holder() == identity;
    reply.ok = gate_->Acquire(identity, now, &reply.text);
    if (reply.ok) {
      if (!had) {
        RCLCPP_INFO(get_logger(), "%s took control", identity.c_str());
        lobby_pending_ = true;
      }
      reply.text = "{\"holder\":" + JsonString(identity) + "}";
    } else {
      RCLCPP_INFO(get_logger(), "%s asked for control and was refused: %s", identity.c_str(),
                  reply.text.c_str());
    }
  } else if (method == kReleaseMethod) {
    const bool released = gate_->Release(identity, now);
    if (released) RCLCPP_INFO(get_logger(), "%s gave up control", identity.c_str());
    reply.ok = true;
    reply.text = released ? "{\"released\":true}" : "{\"released\":false}";
  } else if (method == kStopMethod) {
    RCLCPP_WARN(get_logger(), "%s asked for a stop", identity.c_str());
    gate_->Stop(now);
    reply.ok = true;
    reply.text = "{\"stopped\":true}";
  } else {
    reply.text = "unknown request";
  }
  return reply;
}

void TeleopNode::PublishVelocity(const Velocity& velocity) {
  geometry_msgs::msg::Twist twist;
  twist.linear.x = velocity.linear_x;
  twist.linear.y = velocity.linear_y;
  twist.angular.z = velocity.yaw;
  if (stamped_pub_) {
    geometry_msgs::msg::TwistStamped stamped;
    stamped.header.stamp = now();
    stamped.header.frame_id = frame_id_;
    stamped.twist = twist;
    stamped_pub_->publish(stamped);
  } else if (twist_pub_) {
    twist_pub_->publish(twist);
  }
}

void TeleopNode::PublishTick() {
  GateOutput output;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    output = gate_->Tick(Now());
    if (output.state == GateState::kDeadman && last_output_.state != GateState::kDeadman) {
      RCLCPP_WARN(get_logger(), "no command from %s for %.2f s; holding at zero",
                  gate_->holder().c_str(), gate_->config().deadman_timeout_s);
    }
    last_output_ = output;
  }
  if (output.publish) PublishVelocity(output.velocity);
}

std::string TeleopNode::StatusJson(const GateOutput& output) {
  const GateLimits& limits = gate_->config().limits;
  const GateCounts& counts = gate_->counts();
  std::string json = "{\"v\":1";
  json += ",\"state\":" + JsonString(GateStateName(output.state));
  json += ",\"holder\":" + JsonString(gate_->holder());
  json += std::string(",\"local_stop\":") + (gate_->local_stop() ? "true" : "false");
  json += ",\"limits\":{\"linear_x_mps\":" + Number(limits.max_linear_x) +
          ",\"linear_x_reverse_mps\":" + Number(limits.max_linear_x_reverse) +
          ",\"linear_y_mps\":" + Number(limits.max_linear_y) +
          ",\"yaw_rate_radps\":" + Number(limits.max_yaw_rate) + "}";
  json += ",\"velocity\":[" + Number(output.velocity.linear_x) + "," +
          Number(output.velocity.linear_y) + "," + Number(output.velocity.yaw) + "]";
  if (gate_->ack_valid()) {
    // The operator subtracts held_ms from its own clock's difference to get the round trip.
    const double held_ms = std::max(0.0, (Now() - gate_->ack_received_at()) * 1000.0);
    json += ",\"ack\":{\"seq\":" + std::to_string(gate_->ack_seq()) +
            ",\"sent_ms\":" + std::to_string(gate_->ack_sent_ms()) +
            ",\"held_ms\":" + std::to_string(static_cast<long long>(held_ms)) + "}";
  }
  json += ",\"counts\":{\"accepted\":" + std::to_string(counts.accepted) +
          ",\"not_holder\":" + std::to_string(counts.not_holder) +
          ",\"out_of_order\":" + std::to_string(counts.out_of_order) +
          ",\"late\":" + std::to_string(counts.late) +
          ",\"while_stopped\":" + std::to_string(counts.while_stopped) +
          ",\"malformed\":" + std::to_string(malformed_) + "}";
  json += ",\"video\":{\"kind\":" + JsonString(camera_kind_) +
          ",\"width\":" + std::to_string(video_width_.load()) +
          ",\"height\":" + std::to_string(video_height_.load()) +
          ",\"frames\":" + std::to_string(frames_sent_.load()) + "}";
  json += ",\"lobby_id\":" + JsonString(lobby_id_) + "}";
  return json;
}

void TeleopNode::StatusTick() {
  std::string json;
  bool push_lobby = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (lobby_pending_ && lobby_id_.empty() && !transport_->room().empty()) {
      // One id for the life of the node: a recorded session keeps one lobby, the last written.
      lobby_id_ = "teleop-" + transport_->room() + "-" +
                  std::to_string(std::chrono::duration_cast<std::chrono::seconds>(
                                     std::chrono::system_clock::now().time_since_epoch())
                                     .count());
    }
    push_lobby = lobby_pending_ && !lobby_id_.empty();
    lobby_pending_ = false;
    json = StatusJson(last_output_);
  }
  if (push_lobby) PushLobby();
  if (transport_->up()) transport_->SendStatus(json);
}

// Gives the recording node this teleop connection's lobby id, so the robot's session and the
// operator's are grouped and played back on one timeline.
void TeleopNode::PushLobby() {
  if (!recorder_params_) return;
  if (!recorder_params_->service_is_ready()) {
    RCLCPP_WARN(get_logger(),
                "%s is not running, so this teleop connection is not marked on a recorded "
                "session (lobby id %s)",
                recorder_node_.c_str(), lobby_id_.c_str());
    return;
  }
  const std::string id = lobby_id_;
  recorder_params_->set_parameters(
      {rclcpp::Parameter("lobby_id", id)},
      [this, id](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> done) {
        const auto results = done.get();
        if (results.empty() || !results[0].successful) {
          RCLCPP_WARN(get_logger(), "%s refused lobby id %s: %s", recorder_node_.c_str(),
                      id.c_str(), results.empty() ? "no answer" : results[0].reason.c_str());
        } else {
          RCLCPP_INFO(get_logger(), "recorded sessions are in lobby %s", id.c_str());
        }
      });
}

void TeleopNode::WarnCamera(const std::string& what) {
  if (what == last_camera_warning_) return;
  last_camera_warning_ = what;
  RCLCPP_WARN(get_logger(), "camera %s: %s", camera_topic_.c_str(), what.c_str());
}

// The camera's subscription is made once the topic exists, because its type decides how it is
// read: an Image is encoded here, and a topic that already carries H.264 is sent as it is.
void TeleopNode::DiscoverCamera() {
  const std::string resolved =
      get_node_topics_interface()->resolve_topic_name(camera_topic_);
  const auto topics = get_topic_names_and_types();
  const auto found = topics.find(resolved);
  if (found == topics.end() || found->second.empty()) return;
  const std::string& type = found->second.front();
  rclcpp::QoS qos = camera_reliable_ ? rclcpp::QoS(30).reliable() : rclcpp::QoS(30).best_effort();
  cognitive3d_ros::EncodedVideoType encoded;
  if (type == "sensor_msgs/msg/Image") {
    // Only the newest picture is worth encoding.
    qos.keep_last(1);
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        resolved, qos, [this](const sensor_msgs::msg::Image::ConstSharedPtr& m) { OnImage(m); });
    camera_kind_ = "raw";
  } else if (cognitive3d_ros::EncodedVideoTypeFromName(type, &encoded)) {
    encoded_sub_ = create_generic_subscription(
        resolved, type, qos,
        [this, encoded](std::shared_ptr<rclcpp::SerializedMessage> m) { OnEncoded(encoded, m); });
    camera_kind_ = "h264";
  } else {
    WarnCamera("its type is " + type + ", which is neither an Image nor an H.264 video message");
    return;
  }
  RCLCPP_INFO(get_logger(), "camera %s is a %s, sent %s", resolved.c_str(), type.c_str(),
              camera_kind_ == "raw" ? "encoded here" : "as the H.264 it already is");
  discover_timer_->cancel();
}

bool TeleopNode::FrameDue() {
  const double now = Now();
  // A tenth of a period of slack, so a camera at exactly max_fps is not halved by jitter.
  if (last_frame_at_ >= 0.0 && now - last_frame_at_ < 0.9 / max_fps_) return false;
  last_frame_at_ = now;
  return true;
}

void TeleopNode::OnImage(const sensor_msgs::msg::Image::ConstSharedPtr& image) {
  if (!transport_->up() || !FrameDue()) return;
  std::string why;
  if (!ImageToRgba(image->encoding, image->width, image->height, image->step, image->data.data(),
                   image->data.size(), &rgba_, &why)) {
    WarnCamera(why);
    return;
  }
  const std::int64_t stamp_us = rclcpp::Time(image->header.stamp).nanoseconds() / 1000;
  if (transport_->SendRgba(static_cast<int>(image->width), static_cast<int>(image->height),
                           rgba_.data(), rgba_.size(), stamp_us)) {
    video_width_.store(image->width);
    video_height_.store(image->height);
    frames_sent_.fetch_add(1);
  }
}

void TeleopNode::OnEncoded(cognitive3d_ros::EncodedVideoType type,
                           const std::shared_ptr<rclcpp::SerializedMessage>& message) {
  if (!transport_->up()) return;
  const rcl_serialized_message_t& raw = message->get_rcl_serialized_message();
  cognitive3d_ros::EncodedVideoMessage video;
  std::string why;
  if (!cognitive3d_ros::ParseEncodedVideoCdr(type, raw.buffer, raw.buffer_length, &video, &why)) {
    WarnCamera(why);
    return;
  }
  if (video.codec != "h264") {
    WarnCamera("it carries '" + video.format + "', and only H.264 is sent as it is");
    return;
  }
  const std::string unit(reinterpret_cast<const char*>(video.data), video.data_size);
  const c3d::H264AccessUnitInfo info =
      c3d::InspectH264AccessUnit(unit, have_sps_ ? &sps_ : nullptr);
  if (!info.annexb || !info.has_slice) {
    WarnCamera("a message is not one Annex B access unit");
    return;
  }
  if (info.sps_parsed) {
    sps_ = info.sps_info;
    have_sps_ = true;
  }
  if (!have_sps_) return;  // nothing can be decoded before the stream's first parameter set
  if (transport_->SendH264(static_cast<int>(sps_.width), static_cast<int>(sps_.height),
                           video.data, video.data_size, info.has_idr, video.stamp_ns() / 1000)) {
    video_width_.store(sps_.width);
    video_height_.store(sps_.height);
    frames_sent_.fetch_add(1);
  }
}

}  // namespace cognitive3d_ros_teleop
