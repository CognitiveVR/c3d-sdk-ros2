// The transport over a LiveKit room. Built only when the LiveKit C++ SDK is found; without it the
// two factory functions at the foot of this file say so and the node refuses to start.
//
// Why a room: the robot and the operator each open one outbound connection to the server and
// never one to each other, so what NAT either is behind does not decide whether it works. The
// robot stays in its room for as long as the node runs, which is what "online" means to anything
// that lists rooms.
#include "cognitive3d_ros_teleop/transport.hpp"

#ifdef C3D_TELEOP_HAVE_LIVEKIT

#include <atomic>
#include <exception>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

#include "cognitive3d_ros_teleop/protocol.hpp"
#include "livekit/livekit.h"

namespace cognitive3d_ros_teleop {

namespace {

class LiveKitTransport : public Transport, private livekit::RoomDelegate {
 public:
  LiveKitTransport(TransportHandlers handlers, const VideoSettings& video)
      : handlers_(std::move(handlers)), video_(video) {}

  ~LiveKitTransport() override { Disconnect(); }

  bool Connect(const std::string& url, const std::string& token, std::string* error) override {
    Disconnect();
    static std::once_flag initialized;
    std::call_once(initialized, [] { livekit::initialize(livekit::LogLevel::Warn); });
    auto room = std::make_unique<livekit::Room>();
    room->setDelegate(this);
    livekit::RoomOptions options;
    // The robot plays nothing back. Data packets and requests arrive regardless.
    options.auto_subscribe = false;
    try {
      if (!room->connect(url, token, options)) {
        *error = "the server refused the connection, or could not be reached";
        return false;
      }
      const auto local = room->localParticipant().lock();
      if (!local) {
        *error = "joined, but the room has no local participant";
        return false;
      }
      for (const char* method : {kAcquireMethod, kReleaseMethod, kStopMethod}) {
        local->registerRpcMethod(method, [this, name = std::string(method)](
                                             const livekit::RpcInvocationData& call) {
          return HandleRequest(name, call);
        });
      }
      std::lock_guard<std::mutex> lock(mutex_);
      room_name_ = room->roomInfo().name;
      identity_ = local->identity();
      room_ = std::move(room);
    } catch (const std::exception& e) {
      *error = e.what();
      return false;
    }
    up_.store(true);
    if (handlers_.on_link) handlers_.on_link(true, "joined");
    return true;
  }

  void Disconnect() override {
    std::unique_ptr<livekit::Room> room;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      room = std::move(room_);
      track_.reset();
      raw_source_.reset();
      encoded_source_.reset();
      room_name_.clear();
      identity_.clear();
    }
    up_.store(false);
    if (!room) return;
    // Outside the lock: the room's own threads may be in a handler that takes it.
    room->setDelegate(nullptr);
    try {
      room->disconnect();
    } catch (const std::exception&) {
    }
  }

  bool up() const override { return up_.load(); }

  std::string room() const override {
    std::lock_guard<std::mutex> lock(mutex_);
    return room_name_;
  }

  std::string identity() const override {
    std::lock_guard<std::mutex> lock(mutex_);
    return identity_;
  }

  void SendStatus(const std::string& json) override {
    if (!up_.load()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto local = Local();
    if (!local) return;
    try {
      local->publishData(std::vector<std::uint8_t>(json.begin(), json.end()), /*reliable=*/false,
                         {}, kStatusTopic);
    } catch (const std::exception&) {
    }
  }

  bool SendRgba(int width, int height, const std::uint8_t* rgba, std::size_t size,
                std::int64_t timestamp_us) override {
    if (!up_.load() || width <= 0 || height <= 0 ||
        size != static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4) {
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    try {
      if (!raw_source_ || raw_source_->width() != width || raw_source_->height() != height) {
        auto source = std::make_shared<livekit::VideoSource>(width, height);
        if (!PublishRaw(source)) return false;
        raw_source_ = std::move(source);
        encoded_source_.reset();
      }
      const livekit::VideoFrame frame(width, height, livekit::VideoBufferType::RGBA,
                                      std::vector<std::uint8_t>(rgba, rgba + size));
      raw_source_->captureFrame(frame, timestamp_us);
      return true;
    } catch (const std::exception&) {
      return false;
    }
  }

  bool SendH264(int width, int height, const std::uint8_t* annexb, std::size_t size, bool keyframe,
                std::int64_t timestamp_us) override {
    if (!up_.load() || width <= 0 || height <= 0 || size == 0) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    try {
      if (!encoded_source_ || encoded_source_->width() != width ||
          encoded_source_->height() != height) {
        // A decoder can start only at a keyframe, and a new size arrives with one.
        if (!keyframe) return false;
        auto source = std::make_shared<livekit::EncodedVideoSource>(livekit::VideoCodec::H264,
                                                                    width, height);
        if (!PublishEncoded(source)) return false;
        encoded_source_ = std::move(source);
        raw_source_.reset();
      }
      livekit::EncodedVideoSource::Frame frame;
      frame.is_keyframe = keyframe;
      frame.width = static_cast<std::uint32_t>(width);
      frame.height = static_cast<std::uint32_t>(height);
      frame.timestamp_us = timestamp_us;
      frame.data.assign(annexb, annexb + size);
      return encoded_source_->captureFrame(frame);
    } catch (const std::exception&) {
      return false;
    }
  }

 private:
  // Called with mutex_ held.
  std::shared_ptr<livekit::LocalParticipant> Local() const {
    return room_ ? room_->localParticipant().lock() : nullptr;
  }

  // Called with mutex_ held.
  void Unpublish(const std::shared_ptr<livekit::LocalParticipant>& local) {
    if (track_ && track_->publication()) local->unpublishTrack(track_->publication()->sid());
    track_.reset();
  }

  // Replaces the published camera track with one this SDK encodes from `source`'s pictures.
  // Called with mutex_ held.
  bool PublishRaw(const std::shared_ptr<livekit::VideoSource>& source) {
    const auto local = Local();
    if (!local) return false;
    Unpublish(local);
    auto track = livekit::LocalVideoTrack::createLocalVideoTrack(kCameraTrack, source);
    livekit::TrackPublishOptions options;
    options.video_codec = livekit::VideoCodec::H264;
    options.source = livekit::TrackSource::SOURCE_CAMERA;
    // One layer: the operator's view is the only subscriber that matters, and every extra layer
    // is encoder time on the robot.
    options.simulcast = false;
    livekit::VideoEncodingOptions encoding;
    encoding.max_bitrate = static_cast<std::uint64_t>(video_.max_bitrate_kbps) * 1000;
    encoding.max_framerate = video_.max_fps;
    options.video_encoding = encoding;
    local->publishTrack(track, options);
    track_ = std::move(track);
    return true;
  }

  // Replaces the published camera track with one that forwards `source`'s access units. Only
  // publishVideoTrack selects the SDK's pass-through path; a track published with options of
  // our own is given an encoder, and an encoded source then reaches no subscriber.
  // Called with mutex_ held.
  bool PublishEncoded(const std::shared_ptr<livekit::EncodedVideoSource>& source) {
    const auto local = Local();
    if (!local) return false;
    Unpublish(local);
    track_ = local->publishVideoTrack(kCameraTrack, source, livekit::TrackSource::SOURCE_CAMERA);
    return track_ != nullptr;
  }

  std::optional<std::string> HandleRequest(const std::string& method,
                                           const livekit::RpcInvocationData& call) {
    if (!handlers_.on_request) {
      throw livekit::RpcError(livekit::RpcError::ErrorCode::APPLICATION_ERROR, "not ready");
    }
    const RequestReply reply = handlers_.on_request(method, call.caller_identity, call.payload);
    if (!reply.ok) {
      throw livekit::RpcError(livekit::RpcError::ErrorCode::APPLICATION_ERROR, reply.text);
    }
    return reply.text;
  }

  void onUserPacketReceived(livekit::Room&, const livekit::UserDataPacketEvent& event) override {
    if (event.topic != kCommandTopic || event.participant == nullptr) return;
    if (handlers_.on_command) {
      handlers_.on_command(event.participant->identity(), event.data.data(), event.data.size());
    }
  }

  void onParticipantDisconnected(livekit::Room&,
                                 const livekit::ParticipantDisconnectedEvent& event) override {
    if (event.participant != nullptr && handlers_.on_participant_left) {
      handlers_.on_participant_left(event.participant->identity());
    }
  }

  void onReconnecting(livekit::Room&, const livekit::ReconnectingEvent&) override {
    Link(false, "reconnecting");
  }

  void onReconnected(livekit::Room&, const livekit::ReconnectedEvent&) override {
    Link(true, "reconnected");
  }

  void onDisconnected(livekit::Room&, const livekit::DisconnectedEvent& event) override {
    Link(false, "disconnected (reason " + std::to_string(static_cast<int>(event.reason)) + ")");
  }

  void Link(bool up, const std::string& detail) {
    up_.store(up);
    if (handlers_.on_link) handlers_.on_link(up, detail);
  }

  const TransportHandlers handlers_;
  const VideoSettings video_;
  std::atomic<bool> up_{false};
  mutable std::mutex mutex_;
  std::unique_ptr<livekit::Room> room_;
  std::string room_name_;
  std::string identity_;
  std::shared_ptr<livekit::LocalVideoTrack> track_;
  std::shared_ptr<livekit::VideoSource> raw_source_;
  std::shared_ptr<livekit::EncodedVideoSource> encoded_source_;
};

}  // namespace

bool LiveKitTransportBuilt() { return true; }

std::unique_ptr<Transport> MakeLiveKitTransport(const TransportHandlers& handlers,
                                                const VideoSettings& video) {
  return std::make_unique<LiveKitTransport>(handlers, video);
}

}  // namespace cognitive3d_ros_teleop

#else  // C3D_TELEOP_HAVE_LIVEKIT

namespace cognitive3d_ros_teleop {

bool LiveKitTransportBuilt() { return false; }

std::unique_ptr<Transport> MakeLiveKitTransport(const TransportHandlers&, const VideoSettings&) {
  return nullptr;
}

}  // namespace cognitive3d_ros_teleop

#endif  // C3D_TELEOP_HAVE_LIVEKIT
