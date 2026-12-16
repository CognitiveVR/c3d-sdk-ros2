// The teleop node: the one place in this SDK that can move a robot.
//
// `cognitive3d_ros` records and cannot command; its node creates no publisher on a topic it does
// not own. This package is where that stops being true, which is why it is a separate package
// and a separate process: a robot that does not install it keeps the guarantee, and a robot that
// does can see exactly which node writes velocity commands.
//
// The node joins one room, publishes one camera into it, takes commands from whoever holds the
// lease and publishes what CommandGate allows on the command topic. Every decision about motion
// is CommandGate's; this file is wiring.
#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "c3d/h264_inspect.hpp"
#include "cognitive3d_ros/encoded_video_cdr.hpp"
#include "cognitive3d_ros_teleop/command_gate.hpp"
#include "cognitive3d_ros_teleop/transport.hpp"

namespace cognitive3d_ros_teleop {

// Where the room token comes from. Never a parameter: a parameter is readable by anything on the
// graph and is echoed into launch logs and parameter dumps.
constexpr const char* kTokenEnv = "C3D_TELEOP_TOKEN";
// A file holding the token, read again at every connection, so whatever issues tokens can replace
// it without restarting the node.
constexpr const char* kTokenFileEnv = "C3D_TELEOP_TOKEN_FILE";

// `url` is one the node may send a token to: wss://, or ws:// to this machine only unless
// `allow_insecure`. False with why.
bool CheckServerUrl(const std::string& url, bool allow_insecure, std::string* why);

// One picture of a sensor_msgs/Image as tightly packed RGBA. False, with why, for an encoding
// that is not rgb8, bgr8, rgba8, bgra8 or mono8, or for a message smaller than it says it is.
bool ImageToRgba(const std::string& encoding, std::uint32_t width, std::uint32_t height,
                 std::uint32_t step, const std::uint8_t* data, std::size_t size,
                 std::vector<std::uint8_t>* rgba, std::string* why);

class TeleopNode : public rclcpp::Node {
 public:
  using TransportFactory = std::function<std::unique_ptr<Transport>(const TransportHandlers&,
                                                                   const VideoSettings&)>;

  // Throws std::runtime_error, naming the parameter or variable, for a configuration it cannot
  // run with. `factory` is the test seam; empty builds the LiveKit transport.
  explicit TeleopNode(const rclcpp::NodeOptions& options, TransportFactory factory = {});
  ~TeleopNode() override;

 private:
  void DeclareParameters();
  GateConfig ReadGateConfig();
  bool ReadToken(std::string* token, std::string* why) const;
  double Now() const;

  void ConnectLoop();
  void OnCommand(const std::string& identity, const std::uint8_t* bytes, std::size_t size);
  RequestReply OnRequest(const std::string& method, const std::string& identity);
  void OnLink(bool up, const std::string& detail);

  void PublishTick();
  void PublishVelocity(const Velocity& velocity);
  void StatusTick();
  std::string StatusJson(const GateOutput& output);
  void PushLobby();

  void DiscoverCamera();
  void OnImage(const sensor_msgs::msg::Image::ConstSharedPtr& image);
  void OnEncoded(cognitive3d_ros::EncodedVideoType type,
                 const std::shared_ptr<rclcpp::SerializedMessage>& message);
  bool FrameDue();
  void WarnCamera(const std::string& what);

  TransportFactory factory_;
  std::unique_ptr<Transport> transport_;
  std::string server_url_;

  std::mutex mutex_;  // gate_, and everything below it up to the blank line
  std::unique_ptr<CommandGate> gate_;
  GateOutput last_output_;
  std::uint64_t malformed_ = 0;
  std::string last_malformed_;
  bool lobby_pending_ = false;

  // The connection is made off the executor: joining blocks, and the publish timer must not.
  std::thread connect_thread_;
  std::mutex connect_mutex_;
  std::condition_variable connect_wake_;
  bool connect_wanted_ = true;
  bool stopping_ = false;

  bool stamped_ = false;
  std::string frame_id_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr stamped_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_stop_srv_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr discover_timer_;
  rclcpp::PreShutdownCallbackHandle shutdown_handle_;

  std::string recorder_node_;
  std::string lobby_id_;
  std::shared_ptr<rclcpp::AsyncParametersClient> recorder_params_;

  std::string camera_topic_;
  bool camera_reliable_ = false;
  double max_fps_ = 30.0;
  std::string camera_kind_;  // "", "raw" or "h264", once the topic's type is known
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::GenericSubscription::SharedPtr encoded_sub_;
  double last_frame_at_ = -1.0;
  std::vector<std::uint8_t> rgba_;
  bool have_sps_ = false;
  c3d::H264Sps sps_;
  std::string last_camera_warning_;
  std::atomic<std::uint32_t> video_width_{0};
  std::atomic<std::uint32_t> video_height_{0};
  std::atomic<std::uint64_t> frames_sent_{0};
};

}  // namespace cognitive3d_ros_teleop
