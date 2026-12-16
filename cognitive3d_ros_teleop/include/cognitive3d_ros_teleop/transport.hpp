// The link between the robot and its operators, as the node sees it. The node never names the
// service that carries it, so the node's tests run against a transport made of function calls,
// and the package builds, and says so, on a machine without the LiveKit SDK.
//
// Handlers run on the transport's own threads, never on the caller's, and never while the caller
// is inside one of the transport's methods.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace cognitive3d_ros_teleop {

struct RequestReply {
  bool ok = false;
  // The JSON answer when ok, the reason when not.
  std::string text;
};

struct TransportHandlers {
  // `identity` is the sender as the server authenticated it.
  std::function<void(const std::string& identity, const std::uint8_t* bytes, std::size_t size)>
      on_command;
  std::function<RequestReply(const std::string& method, const std::string& identity,
                             const std::string& payload)>
      on_request;
  std::function<void(const std::string& identity)> on_participant_left;
  // `up` false is every way the link stops carrying commands: a drop the transport is recovering
  // from as much as a disconnect it is not.
  std::function<void(bool up, const std::string& detail)> on_link;
};

struct VideoSettings {
  int max_bitrate_kbps = 1500;
  double max_fps = 30.0;
};

class Transport {
 public:
  virtual ~Transport() = default;

  // Joins the room `token` names on the server at `url`. Blocks until joined or refused.
  virtual bool Connect(const std::string& url, const std::string& token, std::string* error) = 0;
  virtual void Disconnect() = 0;
  // Joined, and not in the middle of recovering the connection.
  virtual bool up() const = 0;
  // The room and this robot's identity in it, as the token named them. Empty until joined.
  virtual std::string room() const = 0;
  virtual std::string identity() const = 0;

  // A status packet to everyone in the room. Dropped while the link is down.
  virtual void SendStatus(const std::string& json) = 0;
  // One picture as tightly packed RGBA rows, for the transport to encode. Its encoder follows the
  // link: it lowers the bitrate when the path narrows and makes a keyframe when a viewer asks.
  virtual bool SendRgba(int width, int height, const std::uint8_t* rgba, std::size_t size,
                        std::int64_t timestamp_us) = 0;
  // One H.264 access unit, Annex B, sent as it is. Nothing is sent until the first keyframe.
  virtual bool SendH264(int width, int height, const std::uint8_t* annexb, std::size_t size,
                        bool keyframe, std::int64_t timestamp_us) = 0;
};

// Whether this build carries the LiveKit transport.
bool LiveKitTransportBuilt();
// The LiveKit transport, or null in a build without it.
std::unique_ptr<Transport> MakeLiveKitTransport(const TransportHandlers& handlers,
                                                const VideoSettings& video);

}  // namespace cognitive3d_ros_teleop
