// The h264 camera (camera.<name>.mode h264): its settings, and the capture that sends what passes
// core's gate through a real session, on libx264 streams from core/test/fixtures/h264, in each of
// the three message types it takes. The gate's own checks are tested in core
// (core/test/test_h264_input.cpp); the CDR parsers in test_encoded_video_cdr. CompressedVideo and
// FFMPEGPacket messages are written as CDR bytes by hand, as a publisher's rmw writes them, because
// neither the SDK nor this test builds against foxglove_msgs or ffmpeg_image_transport_msgs; a
// CompressedImage is serialized by the real rmw.
#include <gtest/gtest.h>
#include <unistd.h>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "c3d/h264_inspect.hpp"
#include "c3d/h264_stream_sampler.hpp"
#include "c3d/sensor_blocks.hpp"
#include "c3d/spool.hpp"
#include "c3d/transport.hpp"
#include "cognitive3d_ros/h264_camera.hpp"
#include "cognitive3d_ros/media_capture.hpp"
#include "cognitive3d_ros/media_config.hpp"

using namespace cognitive3d_ros;
namespace fs = std::filesystem;

namespace {

const std::string kAud("\x00\x00\x00\x01\x09\xF0", 6);
constexpr const char* kOpticalFrame = "camera0_color_optical_frame";

std::vector<std::string> Units(const std::string& name) {
  std::ifstream in(std::string(C3D_H264_FIXTURES) + "/" + name, std::ios::binary);
  EXPECT_TRUE(in.good()) << name;
  return c3d::SplitH264AccessUnits(
      std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()));
}

// A foxglove_msgs/msg/CompressedVideo in little-endian plain CDR: builtin_interfaces/Time
// timestamp, string frame_id, uint8[] data, string format.
rclcpp::SerializedMessage CompressedVideoCdr(double stamp, const std::string& frame_id,
                                             const std::string& data, const std::string& format) {
  std::vector<std::uint8_t> out = {0x00, 0x01, 0x00, 0x00};
  const auto u32 = [&out](std::uint32_t v) {
    while ((out.size() - 4) % 4 != 0) out.push_back(0);
    for (int i = 0; i < 4; ++i) out.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
  };
  const auto string = [&](const std::string& text) {
    u32(static_cast<std::uint32_t>(text.size() + 1));
    out.insert(out.end(), text.begin(), text.end());
    out.push_back(0);
  };
  u32(static_cast<std::uint32_t>(static_cast<std::int32_t>(std::floor(stamp))));
  u32(static_cast<std::uint32_t>(std::llround((stamp - std::floor(stamp)) * 1e9)));
  string(frame_id);
  u32(static_cast<std::uint32_t>(data.size()));
  out.insert(out.end(), data.begin(), data.end());
  string(format);
  rclcpp::SerializedMessage message(out.size());
  rcl_serialized_message_t& raw = message.get_rcl_serialized_message();
  std::memcpy(raw.buffer, out.data(), out.size());
  raw.buffer_length = out.size();
  return message;
}

// A little-endian plain-CDR writer: each primitive aligned to its own size, counted from the end
// of the encapsulation header.
class LittleCdr {
 public:
  LittleCdr() : out_{0x00, 0x01, 0x00, 0x00} {}
  void Unsigned(std::uint64_t v, std::size_t width) {
    while ((out_.size() - 4) % width != 0) out_.push_back(0);
    for (std::size_t i = 0; i < width; ++i) out_.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
  }
  void String(const std::string& text) {
    Unsigned(text.size() + 1, 4);
    out_.insert(out_.end(), text.begin(), text.end());
    out_.push_back(0);
  }
  void Octets(const std::string& data) {
    Unsigned(data.size(), 4);
    out_.insert(out_.end(), data.begin(), data.end());
  }
  void Stamp(double stamp) {
    Unsigned(static_cast<std::uint32_t>(static_cast<std::int32_t>(std::floor(stamp))), 4);
    Unsigned(static_cast<std::uint32_t>(std::llround((stamp - std::floor(stamp)) * 1e9)), 4);
  }
  const std::vector<std::uint8_t>& bytes() const { return out_; }

 private:
  std::vector<std::uint8_t> out_;
};

rclcpp::SerializedMessage Serialized(const std::vector<std::uint8_t>& bytes) {
  rclcpp::SerializedMessage message(bytes.size());
  rcl_serialized_message_t& raw = message.get_rcl_serialized_message();
  std::memcpy(raw.buffer, bytes.data(), bytes.size());
  raw.buffer_length = bytes.size();
  return message;
}

// An ffmpeg_image_transport_msgs/msg/FFMPEGPacket in little-endian plain CDR: std_msgs/Header
// header, int32 width, int32 height, string encoding, uint64 pts, uint8 flags, bool is_bigendian,
// uint8[] data. FfmpegPacketCdrIsTheGoldenLayout pins it to bytes written out by hand.
struct Packet {
  double stamp = 100.0;
  std::string frame_id = "camera0_color_optical_frame";
  std::int32_t width = 64, height = 48;
  // What ffmpeg_image_transport 3.x writes; 1.x and 2.x wrote the encoder's name ("libx264").
  std::string encoding = "h264;yuv420p;bgr8;bgr8";
  std::uint64_t pts = 0;
  std::uint8_t flags = 0;
};
std::vector<std::uint8_t> FfmpegPacketBytes(const Packet& p, const std::string& data) {
  LittleCdr cdr;
  cdr.Stamp(p.stamp);
  cdr.String(p.frame_id);
  cdr.Unsigned(static_cast<std::uint32_t>(p.width), 4);
  cdr.Unsigned(static_cast<std::uint32_t>(p.height), 4);
  cdr.String(p.encoding);
  cdr.Unsigned(p.pts, 8);
  cdr.Unsigned(p.flags, 1);
  cdr.Unsigned(0, 1);  // is_bigendian
  cdr.Octets(data);
  return cdr.bytes();
}

// A sensor_msgs/msg/CompressedImage, serialized by the rmw.
rclcpp::SerializedMessage CompressedImageCdr(double stamp, const std::string& frame_id,
                                             const std::string& data, const std::string& format) {
  sensor_msgs::msg::CompressedImage image;
  image.header.stamp.sec = static_cast<std::int32_t>(std::floor(stamp));
  image.header.stamp.nanosec =
      static_cast<std::uint32_t>(std::llround((stamp - std::floor(stamp)) * 1e9));
  image.header.frame_id = frame_id;
  image.format = format;
  image.data.assign(data.begin(), data.end());
  rclcpp::SerializedMessage message;
  rclcpp::Serialization<sensor_msgs::msg::CompressedImage>().serialize_message(&image, &message);
  return message;
}

CameraConfig H264Camera() {
  CameraConfig camera;
  camera.name = "wrist";
  camera.topic = "/capture/camera0/color/video";
  camera.mode = kH264Mode;
  return camera;
}

TEST(H264CameraConfig, ValidatesItsSettingsAndNeedsNoFfmpeg) {
  const CameraConfig camera = H264Camera();
  EXPECT_EQ(ValidateCameraConfig(camera), "");
  EXPECT_TRUE(camera.h264());
  EXPECT_FALSE(camera.video());
  EXPECT_EQ(camera.keep, "all");
  EXPECT_EQ(camera.gop_stride, 1);
  EXPECT_DOUBLE_EQ(camera.tf_wait_s, 0.2);
  EXPECT_DOUBLE_EQ(camera.max_pose_age_s, 0.5);

  const auto refusal = [&camera](void (*change)(CameraConfig*)) {
    CameraConfig bad = camera;
    change(&bad);
    return ValidateCameraConfig(bad);
  };
  EXPECT_NE(refusal([](CameraConfig* c) { c->mode = "passthrough"; }).find("'h264'"),
            std::string::npos);
  EXPECT_NE(refusal([](CameraConfig* c) { c->mode = "experimental_h264_passthrough"; })
                .find("was renamed 'h264'"),
            std::string::npos);
  EXPECT_NE(refusal([](CameraConfig* c) { c->keep = "idr"; }).find("camera.wrist.keep"),
            std::string::npos);
  EXPECT_NE(refusal([](CameraConfig* c) { c->gop_stride = 0; }).find("camera.wrist.gop_stride"),
            std::string::npos);
  EXPECT_NE(refusal([](CameraConfig* c) { c->gop_stride = kMaxGopStride + 1; })
                .find("camera.wrist.gop_stride"),
            std::string::npos);
  // gop_stride applies to keep "all" only: beside keep "keyframes" it would be ignored silently.
  EXPECT_EQ(refusal([](CameraConfig* c) {
              c->keep = "keyframes";
              c->gop_stride = 3;
            }),
            "camera.wrist.gop_stride is 3 and camera.wrist.keep is 'keyframes': gop_stride "
            "applies only to keep 'all' (one GOP in N sent whole), and keep 'keyframes' sends "
            "every keyframe. Set gop_stride to 1, or keep to 'all'");
  // From 2, the first stride that skips a GOP.
  EXPECT_NE(refusal([](CameraConfig* c) {
              c->keep = "keyframes";
              c->gop_stride = 2;
            }).find("camera.wrist.gop_stride is 2 and camera.wrist.keep is 'keyframes'"),
            std::string::npos);
  EXPECT_EQ(refusal([](CameraConfig* c) { c->keep = "keyframes"; }), "");
  EXPECT_EQ(refusal([](CameraConfig* c) { c->gop_stride = 3; }), "");
  EXPECT_NE(refusal([](CameraConfig* c) { c->tf_wait_s = 1.01; }).find("camera.wrist.tf_wait_s"),
            std::string::npos);
  EXPECT_NE(refusal([](CameraConfig* c) { c->tf_wait_s = -0.01; }).find("camera.wrist.tf_wait_s"),
            std::string::npos);
  EXPECT_NE(refusal([](CameraConfig* c) { c->tf_wait_s = std::nan(""); })
                .find("camera.wrist.tf_wait_s"),
            std::string::npos);
  EXPECT_NE(refusal([](CameraConfig* c) { c->max_pose_age_s = -0.5; })
                .find("camera.wrist.max_pose_age_s"),
            std::string::npos);
  EXPECT_NE(refusal([](CameraConfig* c) { c->max_pose_age_s = kMaxPoseAgeSeconds + 1.0; })
                .find("camera.wrist.max_pose_age_s"),
            std::string::npos);
  // A value just past a limit is printed as given, not rounded to the limit.
  EXPECT_NE(refusal([](CameraConfig* c) { c->tf_wait_s = 1.0000001; }).find("got 1.0000001"),
            std::string::npos);
  EXPECT_NE(refusal([](CameraConfig* c) { c->tf_wait_s = -0.1; }).find("got -0.1"),
            std::string::npos);
  EXPECT_NE(refusal([](CameraConfig* c) { c->max_pose_age_s = 10.0000001; })
                .find("got 10.0000001"),
            std::string::npos);
  EXPECT_EQ(refusal([](CameraConfig* c) { c->tf_wait_s = 1.0; }), "");
  EXPECT_EQ(refusal([](CameraConfig* c) { c->tf_wait_s = 0.0; }), "");
  EXPECT_EQ(refusal([](CameraConfig* c) { c->max_pose_age_s = 0.0; }), "");

  // A binary that does not exist: only a camera that encodes video asks for one.
  std::string version;
  EXPECT_EQ(ProbeCameraEncoders("/nonexistent/ffmpeg", {camera}, &version), "");
  CameraConfig video = camera;
  video.mode = "video";
  EXPECT_NE(ProbeCameraEncoders("/nonexistent/ffmpeg", {camera, video}, &version), "");

  EXPECT_TRUE(CameraTakesType(camera, kFoxgloveCompressedVideoType));
  EXPECT_FALSE(CameraTakesType(camera, "sensor_msgs/msg/Image"));
  EXPECT_FALSE(CameraTakesType(video, kFoxgloveCompressedVideoType));
  EXPECT_TRUE(CameraTakesType(video, "sensor_msgs/msg/CompressedImage"));
  EXPECT_TRUE(IsCameraType(kFoxgloveCompressedVideoType));
  EXPECT_EQ(CameraTypesTaken(camera),
            "foxglove_msgs/msg/CompressedVideo, ffmpeg_image_transport_msgs/msg/FFMPEGPacket, "
            "sensor_msgs/msg/CompressedImage (mode h264)");
  // The adapters: an h264 camera takes an FFMPEGPacket and a CompressedImage too, by the type its
  // topic has; a camera in another mode still takes a CompressedImage as a JPEG or PNG, and is
  // told what mode encoded video wants.
  EXPECT_TRUE(CameraTakesType(camera, kFfmpegPacketType));
  EXPECT_TRUE(CameraTakesType(camera, kCompressedImageType));
  EXPECT_FALSE(CameraTakesType(video, kFfmpegPacketType));
  EXPECT_TRUE(IsCameraType(kFfmpegPacketType));
  EXPECT_NE(CameraTypesTaken(video).find("(mode video; a camera that publishes H.264 already "
                                         "encoded is mode h264)"),
            std::string::npos)
      << CameraTypesTaken(video);
}

// Reliable, keep_last and two seconds deep, at least 60, wherever the camera's own qos.* leaves a
// field unset; a camera in another mode is left as it was.
TEST(H264CameraConfig, QosDefaultsToReliableAndTwoSecondsDeep) {
  CameraConfig camera = H264Camera();
  QosOverride qos = CameraQos(camera);
  EXPECT_EQ(qos.reliability, "reliable");
  EXPECT_EQ(qos.history, "keep_last");
  EXPECT_EQ(qos.durability, "");
  EXPECT_EQ(qos.depth, 60);  // 2 s at 30 Hz is 60
  camera.rate_hz = 6.6;
  EXPECT_EQ(CameraQos(camera).depth, 60);
  camera.rate_hz = 100.0;
  EXPECT_EQ(CameraQos(camera).depth, 200);
  camera.rate_hz = 45.2;
  EXPECT_EQ(CameraQos(camera).depth, 91);  // ceil(90.4)
  camera.qos.reliability = "best_effort";
  camera.qos.depth = 5;
  qos = CameraQos(camera);
  EXPECT_EQ(qos.reliability, "best_effort");
  EXPECT_EQ(qos.depth, 5);
  CameraConfig video = H264Camera();
  video.mode = "video";
  EXPECT_FALSE(CameraQos(video).any());
}

TEST(H264CameraConfig, NamesTheOpticalFrameAndTheMissingTypeSupport) {
  EXPECT_TRUE(LooksLikeOpticalFrame("camera0_color_optical_frame"));
  EXPECT_TRUE(LooksLikeOpticalFrame("wrist_cam_Optical"));
  EXPECT_FALSE(LooksLikeOpticalFrame("wrist3_Link"));
  EXPECT_FALSE(LooksLikeOpticalFrame(""));

  EXPECT_EQ(RosPackageOfType("foxglove_msgs/msg/CompressedVideo"), "foxglove_msgs");
  EXPECT_EQ(AptInstallLine("foxglove_msgs"), "sudo apt install ros-$ROS_DISTRO-foxglove-msgs");
  // Each type's own package, named in its refusal when the topic turns out to have it.
  EXPECT_EQ(RosPackageOfType(kFfmpegPacketType), "ffmpeg_image_transport_msgs");
  EXPECT_EQ(AptInstallLine(RosPackageOfType(kFfmpegPacketType)),
            "sudo apt install ros-$ROS_DISTRO-ffmpeg-image-transport-msgs");
  EXPECT_EQ(MissingTypeSupport(kCompressedImageType), "");
  // sensor_msgs is installed wherever this SDK builds.
  EXPECT_EQ(MissingTypeSupport("sensor_msgs/msg/Image"), "");
  const std::string missing = MissingTypeSupport("no_such_video_msgs/msg/Video");
  EXPECT_EQ(missing.rfind("the type support for no_such_video_msgs/msg/Video is not installed "
                          "on this host",
                          0),
            0u)
      << missing;
  EXPECT_NE(missing.find("`sudo apt install ros-$ROS_DISTRO-no-such-video-msgs`"),
            std::string::npos)
      << missing;
}

class NullTransport : public c3d::ITransport {
 public:
  c3d::HttpResponse Post(const std::string&, const std::string&,
                         const std::vector<std::string>&) override {
    c3d::HttpResponse ok;
    ok.status = 200;
    ok.saw_request_time_header = true;
    return ok;
  }
};

struct Call {
  std::uint32_t seq = 0;
  std::string frame_id;
  c3d::Vec3 position;
  c3d::Quat rotation;
  c3d::VideoChunkContext context;
  std::string bytes;
  bool keyframe = false;
  c3d::VideoUnitFate fate = c3d::VideoUnitFate::kDropped;
};

class RecordingRunner : public SessionRunner {
 public:
  using SessionRunner::SessionRunner;
  c3d::VideoUnitFate RecordCameraAccessUnit(const std::string& camera_id, std::uint64_t time_ms,
                                            std::uint32_t seq, const std::string& frame_id,
                                            const c3d::Vec3& ros_position,
                                            const c3d::Quat& ros_rotation,
                                            c3d::VideoChunkContext context,
                                            std::string access_unit, bool keyframe) override {
    Call call{seq, frame_id, ros_position, ros_rotation, context, access_unit, keyframe};
    call.fate = SessionRunner::RecordCameraAccessUnit(camera_id, time_ms, seq, frame_id,
                                                      ros_position, ros_rotation,
                                                      std::move(context), std::move(access_unit),
                                                      keyframe);
    calls.push_back(call);
    return call.fate;
  }
  std::vector<Call> calls;
};

class H264CaptureTest : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() / ("c3d_h264_camera_" + std::to_string(::getpid()));
    fs::create_directories(dir_);
    c3d::Config cfg;
    cfg.application_key = "K";
    cfg.scene_id = "S";
    cfg.scene_version = "1";
    cfg.device_id = "robot";
    cfg.spool_dir = dir_.string();
    cfg.auto_send_interval_s = 3600.0;
    cfg.worker_tick_s = 0.01;
    runner_ = std::make_unique<RecordingRunner>(
        cfg, PoseConvention::kRep103, std::make_shared<NullTransport>(),
        std::make_shared<c3d::DiskSpool>(dir_.string(), 64ull << 20,
                                         std::make_shared<c3d::NullLogger>()),
        std::make_shared<c3d::NullLogger>());
    ASSERT_TRUE(runner_->Begin());
    // tf answers at a stamp up to tf_until_ (and never at one in no_pose_s_), and its newest pose
    // is stamped latest_stamp_, when that is not negative.
    environment_.lookup_pose = [this](const std::string& frame, const rclcpp::Time& stamp,
                                      c3d::Vec3* position, c3d::Quat* rotation) {
      looked_up_.push_back(frame);
      if (stamp.seconds() > tf_until_ + 1e-9) return false;
      if (no_pose_s_.count(std::llround(stamp.seconds())) != 0) return false;
      *position = c3d::Vec3{1.0, 2.0, 3.0};
      *rotation = c3d::Quat{0.0, 0.0, std::sqrt(0.5), std::sqrt(0.5)};
      return true;
    };
    environment_.lookup_latest_pose = [this](const std::string& frame, c3d::Vec3* position,
                                             c3d::Quat* rotation, double* stamp_s) {
      latest_asked_.push_back(frame);
      if (latest_stamp_ < 0.0) return false;
      *position = c3d::Vec3{5.0, 6.0, 7.0};
      *rotation = c3d::Quat{0.0, 0.0, 0.0, 1.0};
      *stamp_s = latest_stamp_;
      return true;
    };
    environment_.wire_time = [](const rclcpp::Time& stamp) {
      return 1788383000.0 + stamp.seconds();
    };
    environment_.warn_once = [this](const std::string& text) { warnings_.push_back(text); };
    // The pose clock, which the tf buffer runs on: a frame arrives at its own stamp unless a test
    // says otherwise.
    environment_.pose_clock = [this]() { return clock_; };
  }
  void TearDown() override {
    if (runner_) runner_->End("test");
    runner_.reset();
    std::error_code ec;
    fs::remove_all(dir_, ec);
  }

  static CameraConfig Wrist() {
    CameraConfig camera = H264Camera();
    camera.rate_hz = 30.0;
    camera.hfov_degrees = 90.0;
    camera.vfov_degrees = 60.0;
    return camera;
  }
  // A capture whose encoder factory fails the test if it is ever asked for one.
  std::unique_ptr<CameraCapture> Capture(CameraConfig camera = Wrist()) {
    return std::make_unique<CameraCapture>(
        std::move(camera), "/nonexistent/ffmpeg",
        [](const c3d::H264EncoderSettings&, c3d::OnAccessUnit, c3d::OnEncoderFailure) {
          ADD_FAILURE() << "an h264 camera built an encoder";
          return std::unique_ptr<c3d::IH264Encoder>();
        });
  }
  // One unit, stamped `stamp` and arriving then on the pose clock, or at `arrival` when given.
  bool Send(CameraCapture& capture, const std::string& unit, double stamp,
            const std::string& format = "h264", const std::string& frame_id = kOpticalFrame,
            double arrival = -1.0) {
    clock_ = arrival >= 0.0 ? arrival : stamp;
    const rclcpp::SerializedMessage message = CompressedVideoCdr(stamp, frame_id, unit, format);
    return capture.Handle(kFoxgloveCompressedVideoType, message, environment_, *runner_);
  }
  bool SendPacket(CameraCapture& capture, const std::string& unit, const Packet& packet) {
    clock_ = packet.stamp;
    const rclcpp::SerializedMessage message = Serialized(FfmpegPacketBytes(packet, unit));
    return capture.Handle(kFfmpegPacketType, message, environment_, *runner_);
  }
  // Unit i of `units`, as ffmpeg_image_transport publishes it: flagged a keyframe when it is an
  // IDR, its pts the frame's number.
  static Packet PacketOf(const std::vector<std::string>& units, std::size_t i) {
    Packet packet;
    packet.stamp = 100.0 + static_cast<double>(i) / 30.0;
    packet.pts = i;
    packet.flags = c3d::InspectH264AccessUnit(units[i]).has_idr ? kFfmpegPacketFlagKey : 0;
    return packet;
  }
  bool SendImage(CameraCapture& capture, const std::string& unit, double stamp,
                 const std::string& format = "h264") {
    clock_ = stamp;
    const rclcpp::SerializedMessage message =
        CompressedImageCdr(stamp, kOpticalFrame, unit, format);
    return capture.Handle(kCompressedImageType, message, environment_, *runner_);
  }
  std::size_t Appended() const {
    std::size_t appended = 0;
    for (const Call& call : runner_->calls) {
      if (call.fate == c3d::VideoUnitFate::kAppended) ++appended;
    }
    return appended;
  }
  // Every unit the gate forwarded reached the session or was counted lost after the gate.
  static void ExpectEveryForwardedUnitAccountedFor(const CameraCapture& capture) {
    const CameraStats stats = capture.stats();
    EXPECT_EQ(stats.h264.forwarded, stats.frames + stats.h264.lost_after_gate)
        << "forwarded " << stats.h264.forwarded << ", recorded " << stats.frames
        << ", lost after the gate " << stats.h264.lost_after_gate;
  }
  static std::uint64_t Lost(const CameraStats& stats, c3d::H264Fault fault) {
    return stats.h264.frames_lost[static_cast<int>(fault)];
  }
  static std::uint64_t Broken(const CameraStats& stats, c3d::H264Fault fault) {
    return stats.h264.gops_broken[static_cast<int>(fault)];
  }

  fs::path dir_;
  std::unique_ptr<RecordingRunner> runner_;
  MediaEnvironment environment_;
  std::vector<std::string> looked_up_;
  std::vector<std::string> latest_asked_;
  std::vector<std::string> warnings_;
  double clock_ = 50.0;
  double tf_until_ = 1e9;
  double latest_stamp_ = -1.0;
  // Whole-second stamps tf cannot pose.
  std::set<long long> no_pose_s_;
  // GOPs of units 0-4, 5-9 and 10-11.
  std::vector<std::string> units_ = Units("gop5_64x48.h264");
};

TEST_F(H264CaptureTest, SendsEachUnitAsPublishedPosedByItsOwnOpticalFrame) {
  auto capture = Capture();
  for (std::size_t i = 0; i < units_.size(); ++i) {
    EXPECT_TRUE(Send(*capture, units_[i], 100.0 + static_cast<double>(i) / 30.0)) << i;
  }
  const std::vector<Call>& calls = runner_->calls;
  ASSERT_EQ(calls.size(), 12u);
  for (std::size_t i = 0; i < calls.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_EQ(calls[i].seq, i);
    EXPECT_EQ(calls[i].keyframe, i % 5 == 0);
    EXPECT_EQ(calls[i].bytes, kAud + units_[i]);
    EXPECT_EQ(calls[i].fate, c3d::VideoUnitFate::kAppended);
    // Posed by the message's own frame, and recorded under it: no parent, no offset.
    EXPECT_EQ(calls[i].frame_id, kOpticalFrame);
    EXPECT_NEAR(calls[i].position.x, 1.0, 1e-9);
    EXPECT_NEAR(calls[i].position.y, 2.0, 1e-9);
    EXPECT_NEAR(calls[i].position.z, 3.0, 1e-9);
    EXPECT_EQ(calls[i].context.width, 64);
    EXPECT_EQ(calls[i].context.height, 48);
    EXPECT_FLOAT_EQ(calls[i].context.nominal_fps, 30.0f);
    EXPECT_FLOAT_EQ(calls[i].context.hfov_deg, 90.0f);
    EXPECT_EQ(calls[i].context.encoder_settings, kH264EncoderSettings);
    const c3d::H264AccessUnitInfo idr = c3d::InspectH264AccessUnit(units_[i / 5 * 5]);
    EXPECT_EQ(calls[i].context.codec_params, c3d::BuildAvcC(idr.sps, idr.pps));
  }
  ASSERT_FALSE(looked_up_.empty());
  for (const std::string& frame : looked_up_) EXPECT_EQ(frame, kOpticalFrame);
  const CameraStats stats = capture->stats();
  EXPECT_EQ(stats.frames, 12u);
  EXPECT_EQ(stats.h264.forwarded, 12u);
  EXPECT_EQ(stats.pose_waited, 0u);
  EXPECT_EQ(stats.pose_newest, 0u);
  EXPECT_FALSE(capture->has_encoder());
  EXPECT_TRUE(warnings_.empty()) << warnings_.front();
}

// camera.<name>.frame, as in video mode, names the frame the camera is posed AND recorded at.
TEST_F(H264CaptureTest, AConfiguredFrameIsTheOnePosedAndRecorded) {
  CameraConfig camera = Wrist();
  camera.frame = "wrist_camera_optical";
  auto capture = Capture(camera);
  Send(*capture, units_[0], 100.0);
  ASSERT_EQ(runner_->calls.size(), 1u);
  EXPECT_EQ(runner_->calls[0].frame_id, "wrist_camera_optical");
  EXPECT_EQ(looked_up_.front(), "wrist_camera_optical");
  EXPECT_TRUE(warnings_.empty());
}

// Session Replay takes the viewing axis from the frame's name: one that does not say optical is
// warned of once, and still recorded.
TEST_F(H264CaptureTest, AFrameThatIsNotAnOpticalOneIsWarnedOfOnce) {
  auto capture = Capture();
  for (std::size_t i = 0; i < 3; ++i) {
    Send(*capture, units_[i], 100.0 + static_cast<double>(i), "h264", "wrist3_Link");
  }
  EXPECT_EQ(Appended(), 3u);
  ASSERT_EQ(warnings_.size(), 1u);
  EXPECT_NE(warnings_[0].find("'wrist3_Link', whose name does not say it is an optical frame"),
            std::string::npos)
      << warnings_[0];
  EXPECT_NE(warnings_[0].find("must be its own optical frame in tf"), std::string::npos);
}

// No rate gate: every frame of a GOP at 1000 Hz arrives, since one dropped breaks the GOP.
TEST_F(H264CaptureTest, IsNotRateGated) {
  CameraConfig camera = Wrist();
  camera.rate_hz = 1.0;
  auto capture = Capture(camera);
  for (std::size_t i = 0; i < 5; ++i) Send(*capture, units_[i], 100.0 + 0.001 * i);
  EXPECT_EQ(runner_->calls.size(), 5u);
}

// The bounded wait: a frame tf cannot pose at its stamp yet is held, and recorded at its stamp's
// pose once tf has it, inside tf_wait_s.
TEST_F(H264CaptureTest, AFrameIsHeldForTfAtItsStampUpToTfWait) {
  auto capture = Capture();
  tf_until_ = 99.9;
  Send(*capture, units_[0], 100.0);
  Send(*capture, units_[1], 100.033);
  EXPECT_TRUE(runner_->calls.empty());
  EXPECT_EQ(capture->held(), 2u);
  clock_ = 100.15;  // inside the wait of both
  tf_until_ = 100.1;
  capture->ServiceHeld(environment_, *runner_);
  ASSERT_EQ(runner_->calls.size(), 2u);
  for (const Call& call : runner_->calls) EXPECT_NEAR(call.position.x, 1.0, 1e-9);
  const CameraStats stats = capture->stats();
  EXPECT_EQ(stats.pose_waited, 2u);
  EXPECT_EQ(stats.pose_newest, 0u);
  EXPECT_TRUE(latest_asked_.empty());
  EXPECT_TRUE(warnings_.empty());
}

// Past tf_wait_s, the newest pose is taken while it is at most max_pose_age_s older than the
// frame's arrival; then the frame is dropped as stale_pose, and the rest of its GOP with it.
TEST_F(H264CaptureTest, TheNewestPoseIsTakenUpToMaxPoseAgeThenTheFrameIsDropped) {
  CameraConfig camera = Wrist();
  camera.tf_wait_s = 0.0;
  camera.max_pose_age_s = 0.55;
  auto capture = Capture(camera);
  tf_until_ = 100.1;
  latest_stamp_ = 100.1;
  // Unit i arrives at 100 + 0.1 i: units 0 and 1 are posed at their stamps, 2 to 6 take the
  // newest pose 0.1 to 0.5 s old, 7 is 0.6 s past it.
  for (std::size_t i = 0; i < units_.size(); ++i) {
    Send(*capture, units_[i], 100.0 + 0.1 * static_cast<double>(i));
  }
  ASSERT_EQ(runner_->calls.size(), 7u);
  for (std::size_t i = 0; i < 7; ++i) {
    EXPECT_EQ(runner_->calls[i].seq, i);
    EXPECT_EQ(runner_->calls[i].fate, c3d::VideoUnitFate::kAppended);
    EXPECT_NEAR(runner_->calls[i].position.x, i < 2 ? 1.0 : 5.0, 1e-9) << i;
  }
  const CameraStats stats = capture->stats();
  EXPECT_EQ(stats.pose_newest, 5u);
  // 7 and 10 were dropped (stale); 8, 9 and 11, the rest of their GOPs, never left the gate.
  EXPECT_EQ(stats.pose_failures, 2u);
  EXPECT_EQ(Lost(stats, c3d::H264Fault::kStalePose), 5u);
  EXPECT_EQ(Broken(stats, c3d::H264Fault::kStalePose), 2u);
  EXPECT_EQ(Lost(stats, c3d::H264Fault::kNoPose), 0u);
  ExpectEveryForwardedUnitAccountedFor(*capture);
  double max_ms = 0.0, mean_ms = 0.0;
  capture->TakePoseAgeMs(&max_ms, &mean_ms);
  EXPECT_NEAR(max_ms, 500.0, 1e-6);
  EXPECT_NEAR(mean_ms, 300.0, 1e-6);
  capture->TakePoseAgeMs(&max_ms, &mean_ms);
  EXPECT_EQ(max_ms, 0.0);
  bool newest_said = false, stale_said = false;
  for (const std::string& warning : warnings_) {
    newest_said = newest_said || warning.find(".h264_pose_newest") != std::string::npos;
    stale_said = stale_said ||
                 (warning.find("past max_pose_age_s 0.55") != std::string::npos &&
                  warning.find("h264_frames_lost.stale_pose") != std::string::npos);
  }
  EXPECT_TRUE(newest_said);
  EXPECT_TRUE(stale_said);
  EXPECT_EQ(warnings_.size(), 2u);
}

// The age is the frame's arrival less the transform's stamp, and never negative: a transform
// stamped after the frame arrived is 0 s old, and so is a chain of static transforms (stamp 0).
TEST_F(H264CaptureTest, ThePosesAgeIsNeverNegative) {
  for (const double transform_stamp : {100.4, 0.0}) {
    SCOPED_TRACE(transform_stamp);
    runner_->calls.clear();
    CameraConfig camera = Wrist();
    camera.tf_wait_s = 0.0;
    camera.max_pose_age_s = 0.1;
    auto capture = Capture(camera);
    tf_until_ = 0.0;
    latest_stamp_ = transform_stamp;
    for (std::size_t i = 0; i < 5; ++i) Send(*capture, units_[i], 100.0 + 0.1 * i);
    EXPECT_EQ(Appended(), 5u);
    EXPECT_EQ(capture->stats().pose_newest, 5u);
    double max_ms = -1.0, mean_ms = -1.0;
    capture->TakePoseAgeMs(&max_ms, &mean_ms);
    EXPECT_EQ(max_ms, 0.0);
    EXPECT_EQ(mean_ms, 0.0);
  }
}

// A frame tf has no pose for at all is dropped as no_pose, and the rest of its GOP never leaves
// the gate. Runs of them, keyframes among them: each forwarded unit is either recorded or counted.
TEST_F(H264CaptureTest, EveryFrameWithNoPoseIsCountedWithItsGop) {
  struct Case {
    std::set<long long> lost;  // unit i is stamped 100 + i
    std::uint64_t recorded, frames_lost, pose_failures;
  };
  const std::vector<Case> cases = {
      // Unit 1 drops 1 to 4; the IDR 10 drops 10 and 11.
      {{101, 102, 103, 110}, 6, 6, 2},
      // The session's first IDR, all of GOP 1; then 8, which takes 9 with it.
      {{100, 108, 109}, 5, 7, 2},
      // One frame inside a GOP.
      {{102}, 9, 3, 1},
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(*c.lost.begin());
    runner_->calls.clear();
    warnings_.clear();
    CameraConfig camera = Wrist();
    camera.tf_wait_s = 0.0;
    auto capture = Capture(camera);
    no_pose_s_ = c.lost;
    for (std::size_t i = 0; i < units_.size(); ++i) {
      Send(*capture, units_[i], 100.0 + static_cast<double>(i));
    }
    const CameraStats stats = capture->stats();
    EXPECT_EQ(Appended(), c.recorded);
    EXPECT_EQ(stats.frames, c.recorded);
    EXPECT_EQ(stats.pose_failures, c.pose_failures);
    EXPECT_EQ(Lost(stats, c3d::H264Fault::kNoPose), c.frames_lost);
    EXPECT_EQ(Lost(stats, c3d::H264Fault::kLostBeforeSession), 0u);
    ExpectEveryForwardedUnitAccountedFor(*capture);
    // Recorded frames take consecutive seqs: a frame with no pose takes none.
    for (std::size_t i = 0; i < runner_->calls.size(); ++i) {
      EXPECT_EQ(runner_->calls[i].seq, i);
    }
    // One frame a second makes keyframes 5 s apart, which the start-up line warns of: not this
    // test's warning.
    std::vector<std::string> startup;
    for (auto it = warnings_.begin(); it != warnings_.end();) {
      if (it->find(": keyframes up to 5.0 s apart") != std::string::npos) {
        startup.push_back(*it);
        it = warnings_.erase(it);
      } else {
        ++it;
      }
    }
    EXPECT_EQ(startup.size(), 1u);
    ASSERT_EQ(warnings_.size(), 1u);
    EXPECT_NE(warnings_[0].find("tf had no pose for 'camera0_color_optical_frame'"),
              std::string::npos)
        << warnings_[0];
    EXPECT_NE(warnings_[0].find("h264_frames_lost.no_pose"), std::string::npos);
  }
}

// max_pose_age_s 0 takes no newest pose at all: the frame is dropped, as no_pose.
TEST_F(H264CaptureTest, MaxPoseAgeZeroTakesNoNewestPose) {
  CameraConfig camera = Wrist();
  camera.tf_wait_s = 0.0;
  camera.max_pose_age_s = 0.0;
  auto capture = Capture(camera);
  no_pose_s_ = {102};
  latest_stamp_ = 102.0;
  for (std::size_t i = 0; i < 5; ++i) Send(*capture, units_[i], 100.0 + static_cast<double>(i));
  EXPECT_EQ(Appended(), 2u);
  EXPECT_TRUE(latest_asked_.empty());
  EXPECT_EQ(capture->stats().pose_newest, 0u);
  EXPECT_EQ(Lost(capture->stats(), c3d::H264Fault::kNoPose), 3u);
}

// A held frame whose wait runs out is recorded with the newest pose in its place: the frame
// behind it, which tf can pose, waits for it.
TEST_F(H264CaptureTest, AHeldFrameTakesTheNewestPoseInOrderWhenItsWaitRunsOut) {
  auto capture = Capture();
  no_pose_s_ = {102};
  latest_stamp_ = 50.0;
  // Stamped a second apart by the camera's clock, arriving 33 ms apart by tf's.
  for (std::size_t i = 0; i < 4; ++i) {
    Send(*capture, units_[i], 100.0 + static_cast<double>(i), "h264", kOpticalFrame,
         50.0 + 0.033 * static_cast<double>(i));
  }
  EXPECT_EQ(runner_->calls.size(), 2u);  // 2 is held, and 3 behind it
  clock_ = 50.4;                         // past 2's wait; it arrived at 50.066
  capture->ServiceHeld(environment_, *runner_);
  ASSERT_EQ(runner_->calls.size(), 4u);
  EXPECT_NEAR(runner_->calls[2].position.x, 5.0, 1e-9);
  EXPECT_NEAR(runner_->calls[3].position.x, 1.0, 1e-9);
  for (const Call& call : runner_->calls) EXPECT_EQ(call.fate, c3d::VideoUnitFate::kAppended);
  EXPECT_EQ(capture->stats().pose_newest, 1u);
  EXPECT_EQ(capture->stats().pose_waited, 1u);  // 3, posed at its own stamp
  double max_ms = 0.0, mean_ms = 0.0;
  capture->TakePoseAgeMs(&max_ms, &mean_ms);
  EXPECT_NEAR(max_ms, 66.0, 1e-6);  // its arrival, not its stamp, against the transform's
}

// At the end of a session, the frames still held are posed if tf can now, and every other is
// given up on and counted: none is lost uncounted.
TEST_F(H264CaptureTest, FramesStillHeldAtTheEndAreFlushedAndCounted) {
  auto capture = Capture();
  tf_until_ = 99.0;
  for (std::size_t i = 0; i < 4; ++i) Send(*capture, units_[i], 100.0 + 0.033 * i);
  EXPECT_EQ(capture->held(), 4u);
  EXPECT_TRUE(runner_->calls.empty());
  tf_until_ = 100.05;  // units 0 and 1 can be posed now, 2 and 3 cannot
  capture->FlushHeld(environment_, *runner_);
  EXPECT_EQ(capture->held(), 0u);
  EXPECT_EQ(Appended(), 2u);
  const CameraStats stats = capture->stats();
  EXPECT_EQ(stats.pose_waited, 2u);
  EXPECT_EQ(stats.pose_failures, 2u);
  EXPECT_EQ(Lost(stats, c3d::H264Fault::kNoPose), 2u);
  ExpectEveryForwardedUnitAccountedFor(*capture);
}

// A frame with no frame_id (and no camera.<name>.frame) cannot be posed. It is lost in its place
// in the order: the frames held for tf ahead of it are still recorded, and not counted lost too.
TEST_F(H264CaptureTest, AFrameWithNoFrameIdIsLostInItsPlaceBehindTheHeldOnes) {
  for (const bool flush : {false, true}) {
    SCOPED_TRACE(flush);
    runner_->calls.clear();
    warnings_.clear();
    auto capture = Capture();
    tf_until_ = 99.0;
    Send(*capture, units_[0], 100.0);
    Send(*capture, units_[1], 100.033);
    Send(*capture, units_[2], 100.066, "h264", "");
    EXPECT_TRUE(runner_->calls.empty());
    EXPECT_EQ(capture->held(), 3u);
    tf_until_ = 1e9;
    if (flush) {
      // The session ends with all three held.
      capture->FlushHeld(environment_, *runner_);
    } else {
      for (std::size_t i = 3; i < units_.size(); ++i) {
        Send(*capture, units_[i], 100.0 + static_cast<double>(i) / 30.0);
      }
    }
    EXPECT_EQ(capture->held(), 0u);
    const CameraStats stats = capture->stats();
    // 0 and 1 recorded; 2 lost, and with it 3 and 4, the rest of its GOP; 5 to 11 recorded.
    EXPECT_EQ(stats.frames, flush ? 2u : 9u);
    EXPECT_EQ(Lost(stats, c3d::H264Fault::kNoPose), flush ? 1u : 3u);
    EXPECT_EQ(Lost(stats, c3d::H264Fault::kLostBeforeSession), 0u);
    EXPECT_EQ(Broken(stats, c3d::H264Fault::kNoPose), 1u);
    EXPECT_EQ(stats.pose_failures, 1u);
    ExpectEveryForwardedUnitAccountedFor(*capture);
    // In order. A unit that left the gate before 2's loss reached it is posed, and takes a seq,
    // before it is dropped to the next keyframe, so the seqs may skip but never go back.
    for (std::size_t i = 0; i < runner_->calls.size(); ++i) {
      if (i > 0) EXPECT_GT(runner_->calls[i].seq, runner_->calls[i - 1].seq);
      EXPECT_EQ(runner_->calls[i].fate, c3d::VideoUnitFate::kAppended);
    }
  }
}

// A stream fault while the camera waits for the pose reference is not the session's: nothing of
// the gate's is counted until the reference is decided, so forwarded = recorded + lost holds even
// for a session that ends before then. A fault once frames are sent is counted and warned of.
TEST_F(H264CaptureTest, AFaultWhileWaitingForThePoseReferenceIsNotCountedAsTheSessions) {
  bool ready = false;
  environment_.pose_reference_ready = [&ready]() { return ready; };
  auto capture = Capture();
  for (std::size_t i = 0; i < 4; ++i) Send(*capture, units_[i], 100.0 + i / 30.0);
  Send(*capture, units_[4], 100.0 + 4.0 / 30.0, "h265");
  capture->FlushHeld(environment_, *runner_);
  CameraStats stats = capture->stats();
  EXPECT_EQ(stats.waiting_for_pose, 4u);
  EXPECT_EQ(stats.refused, 1u);
  EXPECT_EQ(stats.h264.forwarded, 0u);
  for (const std::uint64_t count : stats.h264.faults) EXPECT_EQ(count, 0u);
  for (const std::uint64_t count : stats.h264.gops_broken) EXPECT_EQ(count, 0u);
  ExpectEveryForwardedUnitAccountedFor(*capture);
  EXPECT_TRUE(warnings_.empty()) << warnings_.front();

  ready = true;
  for (std::size_t i = 5; i < 10; ++i) Send(*capture, units_[i], 100.0 + i / 30.0);
  Send(*capture, units_[10], 100.0 + 10.0 / 30.0, "h265");
  stats = capture->stats();
  EXPECT_EQ(stats.frames, 5u);
  EXPECT_EQ(stats.h264.forwarded, 5u);
  EXPECT_EQ(stats.h264.faults[static_cast<int>(c3d::H264Fault::kFormat)], 1u);
  ExpectEveryForwardedUnitAccountedFor(*capture);
  ASSERT_EQ(warnings_.size(), 1u);
  EXPECT_NE(warnings_[0].find("format is 'h265'"), std::string::npos) << warnings_[0];
}

// Until the pose reference is decided at the start of a session, frames are counted as waiting
// for it and not sent. The gate starts over when it is decided, keeping the parameter sets a
// camera sent only once, during the wait: the next bare IDR is sent with them put back.
TEST_F(H264CaptureTest, FramesBeforeThePoseReferenceWaitAndKeepTheParameterSets) {
  const std::vector<std::string> units = Units("headers_once_64x48.h264");
  ASSERT_EQ(units.size(), 12u);
  bool ready = false;
  environment_.pose_reference_ready = [&ready]() { return ready; };
  auto capture = Capture();
  for (std::size_t i = 0; i < units.size(); ++i) {
    ready = i >= 3;
    Send(*capture, units[i], 100.0 + static_cast<double>(i) / 30.0);
  }
  // Units 0 to 2 waited, 3 and 4 waited for a keyframe, 5 to 11 were sent.
  ASSERT_EQ(runner_->calls.size(), 7u);
  EXPECT_TRUE(runner_->calls[0].keyframe);
  EXPECT_EQ(runner_->calls[0].seq, 0u);
  const CameraStats stats = capture->stats();
  EXPECT_EQ(stats.waiting_for_pose, 3u);
  EXPECT_EQ(stats.h264.waiting_for_keyframe, 2u);
  EXPECT_EQ(stats.h264.forwarded, 7u);
  EXPECT_EQ(stats.h264.parameter_sets_inserted, 2u);
  for (const std::uint64_t count : stats.h264.faults) EXPECT_EQ(count, 0u);
  EXPECT_EQ(stats.pose_failures, 0u);
  EXPECT_TRUE(warnings_.empty()) << warnings_.front();
  // A new session waits again.
  capture->Reset();
  ready = false;
  Send(*capture, units[0], 200.0);
  EXPECT_EQ(capture->stats().waiting_for_pose, 1u);
  EXPECT_EQ(runner_->calls.size(), 7u);
}

TEST_F(H264CaptureTest, WrongFormatIsRefusedWithOneWarning) {
  auto capture = Capture();
  for (std::size_t i = 0; i < 3; ++i) Send(*capture, units_[i], 100.0 + i, "h265");
  EXPECT_TRUE(runner_->calls.empty());
  EXPECT_EQ(capture->stats().refused, 3u);
  ASSERT_EQ(warnings_.size(), 1u);
  EXPECT_NE(warnings_[0].find("format is 'h265'"), std::string::npos) << warnings_[0];
  EXPECT_NE(warnings_[0].find("camera 'wrist' (h264)"), std::string::npos) << warnings_[0];
}

// A message whose bytes cannot be read is refused, said once, and costs nothing else.
TEST_F(H264CaptureTest, AnUnreadableMessageIsRefusedWithOneWarning) {
  auto capture = Capture();
  for (int i = 0; i < 2; ++i) {
    rclcpp::SerializedMessage message = CompressedVideoCdr(100.0, kOpticalFrame, units_[0], "h264");
    message.get_rcl_serialized_message().buffer_length = 20;  // into frame_id
    EXPECT_FALSE(capture->Handle(kFoxgloveCompressedVideoType, message, environment_, *runner_));
  }
  EXPECT_EQ(capture->stats().refused, 2u);
  EXPECT_EQ(capture->stats().h264.forwarded, 0u);
  ASSERT_EQ(warnings_.size(), 1u);
  EXPECT_NE(warnings_[0].find("records nothing from a message it cannot read"),
            std::string::npos)
      << warnings_[0];
  // A type it does not take is not read at all.
  const rclcpp::SerializedMessage message = CompressedVideoCdr(100.0, kOpticalFrame, units_[0],
                                                               "h264");
  EXPECT_FALSE(capture->Handle("sensor_msgs/msg/Image", message, environment_, *runner_));
  EXPECT_EQ(capture->stats().refused, 2u);
}

// An IDR the session refuses for size (over 9 MiB) takes its GOP with it.
TEST_F(H264CaptureTest, ASessionRefusalDropsTheRestOfTheGop) {
  auto capture = Capture();
  // A filler data NAL unit (type 12) makes the IDR too large without changing what it decodes to.
  const std::string filler = std::string("\x00\x00\x01\x0C", 4) +
                             std::string(c3d::kMaxVideoFirstUnitBytes + 1024, '\xFF') + "\x80";
  Send(*capture, units_[0] + filler, 100.0);
  for (std::size_t i = 1; i < units_.size(); ++i) Send(*capture, units_[i], 100.0 + i);
  ASSERT_GE(runner_->calls.size(), 1u);
  EXPECT_NE(runner_->calls[0].fate, c3d::VideoUnitFate::kAppended);
  EXPECT_EQ(Appended(), 7u);  // units 5 to 11
  bool warned = false;
  for (const std::string& warning : warnings_) {
    warned = warned || warning.find("keyframe of") != std::string::npos;
  }
  EXPECT_TRUE(warned);
  EXPECT_GT(Lost(capture->stats(), c3d::H264Fault::kSessionRefused), 0u);
}

TEST_F(H264CaptureTest, HeaderOfACompressedVideoIsItsTimestampAndFrame) {
  const rclcpp::SerializedMessage message =
      CompressedVideoCdr(7.25, "camera1_color_optical_frame", "", "h264");
  std_msgs::msg::Header header;
  ASSERT_TRUE(MediaMessageHeader(kFoxgloveCompressedVideoType, message, &header));
  EXPECT_EQ(header.stamp.sec, 7);
  EXPECT_EQ(header.stamp.nanosec, 250000000u);
  EXPECT_EQ(header.frame_id, "camera1_color_optical_frame");
}

// The start-up line: once the session's stream has closed two GOPs, its figures are said once at
// INFO, and its warnings at WARN; doctor's sampling of the same stream is test_h264_doctor.cpp's.
TEST_F(H264CaptureTest, SaysItsMeasuredFiguresOnceAfterTwoCompleteGops) {
  std::vector<std::string> infos;
  environment_.info = [&infos](const std::string& text) { infos.push_back(text); };
  auto capture = Capture();
  // GOPs of units 0-4 and 5-9 close when unit 10, an IDR, arrives.
  EXPECT_FALSE(capture->startup_sampling());
  for (std::size_t i = 0; i < 10; ++i) Send(*capture, units_[i], 100.0 + i / 30.0);
  EXPECT_TRUE(infos.empty());
  EXPECT_TRUE(capture->startup_sampling());
  Send(*capture, units_[10], 100.0 + 10 / 30.0);
  ASSERT_EQ(infos.size(), 1u);
  // Its sampler, a GOP's bytes and more, is given back once the line is said.
  EXPECT_FALSE(capture->startup_sampling());
  EXPECT_EQ(infos[0].rfind("camera 'wrist' (h264) on /capture/camera0/color/video, as published "
                           "at the start of this session: 64x48 High ",
                           0),
            0u)
      << infos[0];
  EXPECT_NE(infos[0].find("30 fps, a keyframe every 5.0 frames"), std::string::npos) << infos[0];
  EXPECT_NE(infos[0].find("; over 2 complete GOPs. Uploads are charged by these bytes"),
            std::string::npos)
      << infos[0];
  EXPECT_EQ(infos[0].find("PROVISIONAL"), std::string::npos) << infos[0];
  // Short GOPs of tiny frames: nothing to warn of.
  EXPECT_TRUE(warnings_.empty());
  // Said once: more GOPs say nothing more, and the run's own sending is as before.
  Send(*capture, units_[11], 100.0 + 11 / 30.0);
  for (std::size_t i = 0; i < 10; ++i) Send(*capture, units_[i], 101.0 + i / 30.0);
  EXPECT_EQ(infos.size(), 1u);
  EXPECT_EQ(capture->stats().frames, 22u);
  ExpectEveryForwardedUnitAccountedFor(*capture);

  // A new session says it again.
  capture->Reset();
  for (std::size_t i = 0; i < 11; ++i) Send(*capture, units_[i], 200.0 + i / 30.0);
  EXPECT_EQ(infos.size(), 2u);
}

TEST_F(H264CaptureTest, ItsWarningsAreSaidWithIt) {
  std::vector<std::string> infos;
  environment_.info = [&infos](const std::string& text) { infos.push_back(text); };
  auto capture = Capture();
  // One frame a second: a keyframe every 5 s.
  for (std::size_t i = 0; i < 11; ++i) Send(*capture, units_[i], 100.0 + i);
  ASSERT_EQ(infos.size(), 1u);
  std::size_t interval = 0;
  for (const std::string& warning : warnings_) {
    if (warning.rfind("camera 'wrist' (h264) on /capture/camera0/color/video: keyframes up to "
                      "5.0 s apart (over ~2.0 s; mean 5.0 s over 2 complete GOPs)",
                      0) == 0) {
      ++interval;
    }
    // 64x48 is not HD: no ~1 s advice beside the interval's warning.
    EXPECT_EQ(warning.find("HD"), std::string::npos) << warning;
  }
  EXPECT_EQ(interval, 1u);
}

// A camera that has not closed two GOPs by kH264StartupSampleCapSeconds says what it has, marked
// provisional, and stops sampling.
TEST_F(H264CaptureTest, SaysWhatItHasAtTheCapMarkedProvisional) {
  std::vector<std::string> infos;
  environment_.info = [&infos](const std::string& text) { infos.push_back(text); };
  double arrival = 0.0;
  environment_.arrival_time = [&arrival]() { return arrival; };
  auto capture = Capture();
  for (std::size_t i = 0; i < 5; ++i) {
    arrival = static_cast<double>(i);
    Send(*capture, units_[i], 100.0 + i);
  }
  EXPECT_TRUE(infos.empty());
  arrival = CameraCapture::kH264StartupSampleCapSeconds;
  EXPECT_TRUE(capture->startup_sampling());
  Send(*capture, units_[5], 160.0);
  ASSERT_EQ(infos.size(), 1u);
  EXPECT_NE(infos[0].find("over 1 complete GOP, PROVISIONAL"), std::string::npos) << infos[0];
  EXPECT_FALSE(capture->startup_sampling());
  arrival += 1.0;
  Send(*capture, units_[6], 161.0);
  EXPECT_EQ(infos.size(), 1u);
}

// The FFMPEGPacket helper's bytes are FFMPEGPacket.msg's layout, written out by hand as
// test_encoded_video_cdr's golden bytes are: offsets after the encapsulation header.
TEST(H264CameraAdapters, FfmpegPacketCdrIsTheGoldenLayout) {
  Packet packet;
  packet.stamp = 1700000000.5;
  packet.frame_id = "cam";
  packet.width = 640;
  packet.height = 480;
  packet.pts = 0x0102030405060708ULL;
  packet.flags = 1;
  const std::vector<std::uint8_t> golden = {
      0x00, 0x01, 0x00, 0x00,                          // CDR_LE, no options
      0x00, 0xF1, 0x53, 0x65,                          // @0 stamp.sec 1700000000
      0x00, 0x65, 0xCD, 0x1D,                          // @4 stamp.nanosec 500000000
      0x04, 0x00, 0x00, 0x00, 'c', 'a', 'm', 0x00,     // @8 frame_id "cam"
      0x80, 0x02, 0x00, 0x00,                          // @16 width 640
      0xE0, 0x01, 0x00, 0x00,                          // @20 height 480
      0x17, 0x00, 0x00, 0x00,                          // @24 encoding, 23 bytes with its NUL
      'h', '2', '6', '4', ';', 'y', 'u', 'v', '4', '2', '0', 'p', ';', 'b', 'g', 'r', '8', ';',
      'b', 'g', 'r', '8', 0x00,
      0x00, 0x00, 0x00, 0x00, 0x00,                    // to 8-byte alignment
      0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01,  // @56 pts
      0x01, 0x00, 0x00, 0x00,                          // @64 flags KEY, @65 is_bigendian, padding
      0x02, 0x00, 0x00, 0x00, 0xAB, 0xCD,              // @68 data, 2 bytes
  };
  EXPECT_EQ(FfmpegPacketBytes(packet, "\xAB\xCD"), golden);
}

// FFMPEGPacket, ffmpeg_image_transport's message: each unit sent as published, stamped by
// header.stamp, whether its encoding is 3.x's "h264;yuv420p;..." or 1.x's encoder name.
TEST_F(H264CaptureTest, AnFfmpegPacketStreamIsSentAsPublished) {
  int run = 0;
  for (const std::string encoding : {"h264;yuv420p;bgr8;bgr8", "libx264", "h264_nvenc"}) {
    SCOPED_TRACE(encoding);
    runner_->calls.clear();
    // A camera of its own each time, so each starts its own chunks.
    CameraConfig camera = Wrist();
    camera.name = "packet" + std::to_string(run++);
    auto capture = Capture(camera);
    for (std::size_t i = 0; i < units_.size(); ++i) {
      Packet packet = PacketOf(units_, i);
      packet.encoding = encoding;
      EXPECT_TRUE(SendPacket(*capture, units_[i], packet)) << i;
    }
    ASSERT_EQ(runner_->calls.size(), 12u);
    for (std::size_t i = 0; i < 12; ++i) {
      EXPECT_EQ(runner_->calls[i].keyframe, i % 5 == 0);
      EXPECT_EQ(runner_->calls[i].bytes, kAud + units_[i]);
      EXPECT_EQ(runner_->calls[i].frame_id, kOpticalFrame);
    }
    const CameraStats stats = capture->stats();
    EXPECT_EQ(stats.frames, 12u);
    for (const std::uint64_t count : stats.h264.faults) EXPECT_EQ(count, 0u);
    EXPECT_TRUE(warnings_.empty()) << warnings_.front();
    ExpectEveryForwardedUnitAccountedFor(*capture);
  }
  Packet packet;
  packet.stamp = 7.25;
  packet.frame_id = "camera2_color_optical_frame";
  std_msgs::msg::Header header;
  ASSERT_TRUE(
      MediaMessageHeader(kFfmpegPacketType, Serialized(FfmpegPacketBytes(packet, "")), &header));
  EXPECT_EQ(header.stamp.sec, 7);
  EXPECT_EQ(header.stamp.nanosec, 250000000u);
  EXPECT_EQ(header.frame_id, "camera2_color_optical_frame");
}

// Another codec is refused with its name, said once and counted as format.
TEST_F(H264CaptureTest, AnFfmpegPacketOfAnotherCodecIsRefusedWithItsName) {
  auto capture = Capture();
  for (std::size_t i = 0; i < 3; ++i) {
    Packet packet = PacketOf(units_, i);
    packet.encoding = i == 0 ? "hevc;yuv420p;bgr8;bgr8" : "libx265";
    EXPECT_FALSE(SendPacket(*capture, units_[i], packet));
  }
  EXPECT_TRUE(runner_->calls.empty());
  const CameraStats stats = capture->stats();
  EXPECT_EQ(stats.refused, 3u);
  EXPECT_EQ(stats.h264.faults[static_cast<int>(c3d::H264Fault::kFormat)], 3u);
  ASSERT_EQ(warnings_.size(), 1u);
  EXPECT_NE(warnings_[0].find("an FFMPEGPacket's encoding 'hevc;yuv420p;bgr8;bgr8' names the "
                              "codec 'hevc', not h264"),
            std::string::npos)
      << warnings_[0];
  EXPECT_NE(warnings_[0].find("h264_frames_lost.format"), std::string::npos) << warnings_[0];
}

// The packet's keyframe flag is checked against its bytes, never trusted over them: a P frame
// flagged a keyframe is a fault with the reason, costing the rest of its GOP, and the camera
// resumes at the next IDR.
TEST_F(H264CaptureTest, AnFfmpegPacketWhoseFlagDisagreesWithItsBytesIsAFault) {
  auto capture = Capture();
  for (std::size_t i = 0; i < units_.size(); ++i) {
    Packet packet = PacketOf(units_, i);
    if (i == 2) packet.flags = kFfmpegPacketFlagKey;
    SendPacket(*capture, units_[i], packet);
  }
  EXPECT_EQ(Appended(), 9u);  // 0, 1, then 5 to 11
  const CameraStats stats = capture->stats();
  EXPECT_EQ(Lost(stats, c3d::H264Fault::kPacketDisagrees), 3u);
  EXPECT_EQ(Broken(stats, c3d::H264Fault::kPacketDisagrees), 1u);
  ASSERT_EQ(warnings_.size(), 1u);
  EXPECT_NE(warnings_[0].find("flagged a keyframe, but its bytes hold no IDR slice"),
            std::string::npos)
      << warnings_[0];
  EXPECT_NE(warnings_[0].find("h264_frames_lost.packet_disagrees"), std::string::npos)
      << warnings_[0];
  ExpectEveryForwardedUnitAccountedFor(*capture);
}

// A pts that goes back inside a GOP says the frames are out of presentation order, which the bytes
// (no B slice) deny.
TEST_F(H264CaptureTest, AnFfmpegPacketWhosePtsGoesBackIsAFault) {
  auto capture = Capture();
  for (std::size_t i = 0; i < 5; ++i) {
    Packet packet = PacketOf(units_, i);
    if (i == 3) packet.pts = 1;
    SendPacket(*capture, units_[i], packet);
  }
  EXPECT_EQ(Appended(), 3u);
  EXPECT_EQ(Lost(capture->stats(), c3d::H264Fault::kPacketDisagrees), 2u);
  ASSERT_EQ(warnings_.size(), 1u);
  EXPECT_NE(warnings_[0].find("pts went back from 2 to 1"), std::string::npos) << warnings_[0];
}

// An FFMPEGPacket has nowhere to carry an encoder's extradata, so parameter sets that live only
// there never arrive: every IDR waits for them, nothing is sent, and the warning says why.
TEST_F(H264CaptureTest, AnFfmpegPacketStreamThatNeverSendsParameterSetsIsRefusedWithWhy) {
  auto capture = Capture();
  for (std::size_t i = 0; i < units_.size(); ++i) {
    const c3d::H264AccessUnitInfo info = c3d::InspectH264AccessUnit(units_[i]);
    std::string bare;
    for (const c3d::NalUnit& nal : info.nals) {
      if (nal.type != c3d::kNalSps && nal.type != c3d::kNalPps) {
        bare += units_[i].substr(nal.offset, nal.length);
      }
    }
    SendPacket(*capture, bare, PacketOf(units_, i));
  }
  EXPECT_TRUE(runner_->calls.empty());
  const CameraStats stats = capture->stats();
  EXPECT_EQ(stats.h264.faults[static_cast<int>(c3d::H264Fault::kWaitingForParameterSets)], 3u);
  ASSERT_EQ(warnings_.size(), 1u);
  EXPECT_NE(warnings_[0].find("neither it nor any message before it carried"), std::string::npos)
      << warnings_[0];
  EXPECT_NE(warnings_[0].find("no field for its encoder's extradata"), std::string::npos)
      << warnings_[0];
  EXPECT_NE(warnings_[0].find("AV_CODEC_FLAG_GLOBAL_HEADER"), std::string::npos) << warnings_[0];
}

// Parameter sets sent once, at the start, are what the gate's cache covers: every later IDR is
// sent with them put back.
TEST_F(H264CaptureTest, AnFfmpegPacketStreamWithParameterSetsOnceIsSent) {
  const std::vector<std::string> units = Units("headers_once_64x48.h264");
  auto capture = Capture();
  for (std::size_t i = 0; i < units.size(); ++i) SendPacket(*capture, units[i], PacketOf(units, i));
  EXPECT_EQ(Appended(), units.size());
  EXPECT_GT(capture->stats().h264.parameter_sets_inserted, 0u);
  EXPECT_TRUE(warnings_.empty()) << warnings_.front();
}

// CompressedImage with format "h264", as Isaac ROS and Isaac Sim publish it: one access unit a
// message, stamped by header.stamp, sent as published.
TEST_F(H264CaptureTest, ACompressedImageOfH264IsSentAsPublished) {
  auto capture = Capture();
  for (std::size_t i = 0; i < units_.size(); ++i) {
    EXPECT_TRUE(SendImage(*capture, units_[i], 100.0 + static_cast<double>(i) / 30.0,
                          i == 0 ? "H264" : "h264"))
        << i;
  }
  ASSERT_EQ(runner_->calls.size(), 12u);
  for (std::size_t i = 0; i < 12; ++i) {
    EXPECT_EQ(runner_->calls[i].keyframe, i % 5 == 0);
    EXPECT_EQ(runner_->calls[i].bytes, kAud + units_[i]);
    EXPECT_EQ(runner_->calls[i].frame_id, kOpticalFrame);
  }
  EXPECT_FALSE(capture->has_encoder());
  EXPECT_TRUE(warnings_.empty()) << warnings_.front();
  ExpectEveryForwardedUnitAccountedFor(*capture);
  std_msgs::msg::Header header;
  ASSERT_TRUE(MediaMessageHeader(kCompressedImageType,
                                 CompressedImageCdr(7.25, kOpticalFrame, "", "h264"), &header));
  EXPECT_EQ(header.stamp.sec, 7);
  EXPECT_EQ(header.stamp.nanosec, 250000000u);
}

// In mode h264 a CompressedImage of another format is refused, naming the format it carried; the
// same message in mode video is still decoded as a JPEG would be, and a video camera given H.264
// in one is told which mode takes it.
TEST_F(H264CaptureTest, ACompressedImageOfAnotherFormatIsRefusedWithItsFormat) {
  auto capture = Capture();
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_FALSE(SendImage(*capture, "\xFF\xD8\xFF\xE0 not really a jpeg", 100.0 + i, "jpeg"));
  }
  EXPECT_TRUE(runner_->calls.empty());
  EXPECT_EQ(capture->stats().refused, 3u);
  ASSERT_EQ(warnings_.size(), 1u);
  EXPECT_NE(warnings_[0].find("a CompressedImage's format is 'jpeg', not 'h264'"),
            std::string::npos)
      << warnings_[0];
  EXPECT_NE(warnings_[0].find("is mode video or stills"), std::string::npos) << warnings_[0];

  CameraConfig video = Wrist();
  video.mode = "video";
  auto video_capture = Capture(video);
  PreparedFrame frame;
  std::string why;
  EXPECT_FALSE(video_capture->PrepareFrame(
      kCompressedImageType, CompressedImageCdr(1.0, kOpticalFrame, units_[0], "h264"), &frame,
      &why));
  EXPECT_NE(why.find("OpenCV cannot decode a CompressedImage with format 'h264'; a camera that "
                     "publishes H.264 in a CompressedImage is mode h264"),
            std::string::npos)
      << why;
}

// doctor's sample reads the two adapters' types as the run does: an FFMPEGPacket's flag goes to
// the sampler's gate as a claim, and a CompressedImage of another format fails framing.
TEST_F(H264CaptureTest, DoctorSamplesEachAdapterAsTheRunReadsIt) {
  auto capture = Capture();
  const auto framing = [](const c3d::H264StreamReport& report) {
    return report.contract[static_cast<int>(c3d::H264ContractItem::kFraming)];
  };
  std::string why;
  c3d::H264StreamSampler packets;
  for (std::size_t i = 0; i < units_.size(); ++i) {
    const Packet packet = PacketOf(units_, i);
    ASSERT_TRUE(capture->SampleH264(kFfmpegPacketType,
                                    Serialized(FfmpegPacketBytes(packet, units_[i])),
                                    packet.stamp, &packets, &why))
        << why;
  }
  c3d::H264StreamReport report = packets.Report();
  EXPECT_EQ(report.frames, 12u);
  EXPECT_EQ(report.keyframes, 3u);
  EXPECT_EQ(report.width, 64u);
  EXPECT_EQ(framing(report).status, c3d::H264CheckStatus::kPass);

  c3d::H264StreamSampler unflagged;
  Packet packet = PacketOf(units_, 0);
  packet.flags = 0;
  ASSERT_TRUE(capture->SampleH264(kFfmpegPacketType,
                                  Serialized(FfmpegPacketBytes(packet, units_[0])), 100.0,
                                  &unflagged, &why));
  report = unflagged.Report();
  EXPECT_EQ(framing(report).status, c3d::H264CheckStatus::kFail);
  EXPECT_NE(framing(report).reason.find("not flagged a keyframe"), std::string::npos)
      << framing(report).reason;

  c3d::H264StreamSampler images;
  for (std::size_t i = 0; i < units_.size(); ++i) {
    const double t = 100.0 + static_cast<double>(i) / 30.0;
    ASSERT_TRUE(capture->SampleH264(kCompressedImageType,
                                    CompressedImageCdr(t, kOpticalFrame, units_[i], "h264"), t,
                                    &images, &why))
        << why;
  }
  EXPECT_EQ(images.Report().frames, 12u);
  EXPECT_EQ(framing(images.Report()).status, c3d::H264CheckStatus::kPass);
  c3d::H264StreamSampler pngs;
  ASSERT_TRUE(capture->SampleH264(kCompressedImageType,
                                  CompressedImageCdr(1.0, kOpticalFrame, units_[0], "png"), 1.0,
                                  &pngs, &why));
  EXPECT_EQ(framing(pngs.Report()).status, c3d::H264CheckStatus::kFail);
  EXPECT_NE(framing(pngs.Report()).reason.find("format is 'png'"), std::string::npos)
      << framing(pngs.Report()).reason;
  EXPECT_EQ(capture->stats().h264.forwarded, 0u);
}

}  // namespace
