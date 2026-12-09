// What `doctor` says of an h264 camera: its topic sampled message by message through the parser
// the run reads it with (CameraCapture::SampleH264) into core's stream sampler, then judged by
// doctor's own check, on libx264 streams from core/test/fixtures/h264. The subscription itself is
// run_doctor.cpp's; the capture tier runs the whole doctor against two h264 publishers. Messages
// are CDR bytes written by hand, as test_h264_camera.cpp writes them, since nothing here builds
// against foxglove_msgs.
#include <gtest/gtest.h>

#include <rclcpp/serialized_message.hpp>

#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "c3d/h264_inspect.hpp"
#include "c3d/h264_stream_sampler.hpp"
#include "cognitive3d_ros/doctor.hpp"
#include "cognitive3d_ros/h264_camera.hpp"
#include "cognitive3d_ros/media_capture.hpp"
#include "cognitive3d_ros/media_config.hpp"

using namespace cognitive3d_ros;
using cognitive3d_ros::doctor::Check;
using cognitive3d_ros::doctor::MediaSensorFacts;
using cognitive3d_ros::doctor::Severity;

namespace {

constexpr const char* kOpticalFrame = "camera1_color_optical_frame";

std::vector<std::string> Units(const std::string& name) {
  std::ifstream in(std::string(C3D_H264_FIXTURES) + "/" + name, std::ios::binary);
  EXPECT_TRUE(in.good()) << name;
  return c3d::SplitH264AccessUnits(
      std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()));
}

// A foxglove_msgs/msg/CompressedVideo in little-endian plain CDR: builtin_interfaces/Time
// timestamp, string frame_id, uint8[] data, string format.
rclcpp::SerializedMessage CompressedVideoCdr(double stamp, const std::string& data,
                                             const std::string& format = "h264") {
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
  string(kOpticalFrame);
  u32(static_cast<std::uint32_t>(data.size()));
  out.insert(out.end(), data.begin(), data.end());
  string(format);
  rclcpp::SerializedMessage message(out.size());
  rcl_serialized_message_t& raw = message.get_rcl_serialized_message();
  std::memcpy(raw.buffer, out.data(), out.size());
  raw.buffer_length = out.size();
  return message;
}

CameraConfig SceneCamera() {
  CameraConfig camera;
  camera.name = "scene";
  camera.topic = "/capture/camera1/color/video";
  camera.mode = kH264Mode;
  camera.rate_hz = 6.6;
  return camera;
}

// The facts run_doctor.cpp gathers for an h264 camera whose topic carried `units`, `period_s`
// apart (stamp and arrival alike), each read by the capture's own parser.
MediaSensorFacts Sampled(const std::vector<std::string>& units, double period_s,
                         std::uint64_t spool_max_bytes = 1024ull * 1024 * 1024) {
  const CameraConfig camera = SceneCamera();
  const CameraCapture capture(camera, "/nonexistent/ffmpeg");
  c3d::H264SamplerOptions options;
  options.spool_max_bytes = spool_max_bytes;
  c3d::H264StreamSampler sampler(options);
  MediaSensorFacts facts;
  facts.kind = "camera";
  facts.name = camera.name;
  facts.topic = camera.topic;
  facts.rate_hz = camera.rate_hz;
  facts.topic_present = true;
  facts.type = kFoxgloveCompressedVideoType;
  facts.type_handled = true;
  facts.qos = "reliable/volatile/keep_last(60)";
  facts.frame = kOpticalFrame;
  facts.frame_resolves = true;
  facts.sample_seen = !units.empty();
  facts.h264 = true;
  facts.h264_sample_cap_s = 15.0;
  for (std::size_t i = 0; i < units.size(); ++i) {
    const double t = 100.0 + period_s * static_cast<double>(i);
    std::string why;
    EXPECT_TRUE(capture.SampleH264(kFoxgloveCompressedVideoType, CompressedVideoCdr(t, units[i]),
                                   t, &sampler, &why))
        << i << ": " << why;
  }
  facts.h264_report = sampler.Report();
  // Nothing of the capture's own was touched.
  EXPECT_EQ(capture.stats().h264.forwarded, 0u);
  return facts;
}

// `count` units of a fixture's first GOP played over and over: GOPs of `gop` frames.
std::vector<std::string> Looped(const std::string& fixture, std::size_t gop, std::size_t count) {
  const std::vector<std::string> units = Units(fixture);
  std::vector<std::string> out;
  for (std::size_t i = 0; i < count; ++i) out.push_back(units[i % gop]);
  return out;
}

bool Has(const std::string& text, const std::string& part) {
  return text.find(part) != std::string::npos;
}

}  // namespace

TEST(H264Doctor, AStreamInsideTheContractPasses) {
  // 4 GOPs of 5 frames at 30 fps, SPS and PPS on every IDR.
  const MediaSensorFacts facts = Sampled(Looped("gop5_64x48.h264", 5, 21), 1.0 / 30.0);
  const Check check = doctor::CheckMediaSensor(facts);
  EXPECT_EQ(check.severity, Severity::kOk) << check.detail << "\n" << check.remedy;
  EXPECT_EQ(check.name, "camera/scene");
  EXPECT_TRUE(Has(check.detail, "/capture/camera1/color/video [foxglove_msgs/msg/CompressedVideo]"
                                " qos=reliable/volatile/keep_last(60) frame=" +
                                    std::string(kOpticalFrame) +
                                    ", h264 sent as published, sampled for up to 15 s:\nscene: "
                                    "64x48 High "))
      << check.detail;
  EXPECT_TRUE(Has(check.detail, "30 fps by stamp")) << check.detail;
  EXPECT_TRUE(Has(check.detail, "keyframe every 5.0 frames")) << check.detail;
  EXPECT_TRUE(Has(check.detail, "contract: passes; parameter sets on every IDR; no B-frames"))
      << check.detail;
  EXPECT_TRUE(Has(check.detail, "offline, a 1024 MiB spool keeps the last ")) << check.detail;
  EXPECT_TRUE(Has(check.detail, "sampled 21 frames over 0.67 s, 4 complete GOPs")) << check.detail;
  EXPECT_FALSE(Has(check.detail, "PROVISIONAL")) << check.detail;
  EXPECT_EQ(check.detail.back(), 's') << "Render ends the line, not the detail";
  EXPECT_TRUE(check.remedy.empty()) << check.remedy;
}

TEST(H264Doctor, BFramesFail) {
  const MediaSensorFacts facts = Sampled(Units("bframes_64x48.h264"), 1.0 / 30.0);
  const Check check = doctor::CheckMediaSensor(facts);
  EXPECT_EQ(check.severity, Severity::kFatal);
  EXPECT_TRUE(Has(check.detail, "contract: FAILS")) << check.detail;
  EXPECT_TRUE(Has(check.detail, "FAIL no B-frames (1x): the stream has B-frames")) << check.detail;
  EXPECT_TRUE(Has(check.remedy, "a stream with B-frames sends nothing at all")) << check.remedy;
  EXPECT_TRUE(Has(check.remedy, "What the stream must be")) << check.remedy;
}

// v1-core's D2: one message alone could not say this. A bare IDR is legal once its SPS and PPS
// came earlier in the stream, and the sampler's gate keeps them as the run's does.
TEST(H264Doctor, ParameterSetsSentOncePass) {
  // SPS and PPS on the first IDR only; IDRs at 0, 5 and 10.
  const MediaSensorFacts facts = Sampled(Units("headers_once_64x48.h264"), 1.0 / 30.0);
  const Check check = doctor::CheckMediaSensor(facts);
  EXPECT_EQ(check.severity, Severity::kOk) << check.detail;
  EXPECT_TRUE(Has(check.detail, "contract: passes; parameter sets once; no B-frames"))
      << check.detail;
}

// The contract allows parameter sets sent once, at the camera's start: a sample that began after
// them is a note saying what that costs and how to tell, not a failure.
TEST(H264Doctor, ParameterSetsThatWentByBeforeTheSampleAreANote) {
  std::vector<std::string> units = Units("headers_once_64x48.h264");
  units.erase(units.begin(), units.begin() + 5);
  const Check check = doctor::CheckMediaSensor(Sampled(units, 1.0 / 30.0));
  EXPECT_EQ(check.severity, Severity::kAdvisory) << check.detail;
  EXPECT_TRUE(Has(check.detail, "contract: passes; parameter sets not in the sample;"))
      << check.detail;
  EXPECT_TRUE(Has(check.detail, "parameter sets: 2 IDRs sampled referred to parameter sets that "
                                "no message before them in the sample carried"))
      << check.detail;
  EXPECT_EQ(check.remedy.rfind("the IDRs sampled refer to an SPS and PPS that nothing before them "
                               "in the sample carried. The contract allows a camera to send them "
                               "once",
                               0),
            0u)
      << check.remedy;
  EXPECT_TRUE(Has(check.remedy, "no sample, however long, can tell it from a camera that never "
                                "sends them"))
      << check.remedy;
  EXPECT_TRUE(Has(check.remedy, "start doctor first and the camera while it samples"))
      << check.remedy;
  EXPECT_TRUE(Has(check.remedy, "repeat them on every IDR")) << check.remedy;

  // Beside a failure it is the same note, after the failure's remedy.
  MediaSensorFacts failed = Sampled(units, 1.0 / 30.0);
  failed.h264_unreadable = 1;
  failed.encode_error = "unreadable";
  const Check both = doctor::CheckMediaSensor(failed);
  EXPECT_EQ(both.severity, Severity::kFatal);
  EXPECT_TRUE(Has(both.remedy, "docs/camera-and-lidar.md. The IDRs sampled refer to an SPS and "
                               "PPS"))
      << both.remedy;
}

// The note is a note on its own, not only beside a warning or a short sample: a sample whose first
// IDR came without its parameter sets and whose later IDRs carried them is long enough and warns of
// nothing else, as a camera that repeats them less often than every IDR looks.
TEST(H264Doctor, ParameterSetsMissingFromOneIdrAreANoteInAnOtherwiseCleanSample) {
  std::vector<std::string> units = Looped("gop5_64x48.h264", 5, 21);
  std::string first;
  for (const c3d::NalUnit& nal : c3d::SplitNalUnits(units[0])) {
    if (nal.type != c3d::kNalSps && nal.type != c3d::kNalPps) {
      first += units[0].substr(nal.offset, nal.length);
    }
  }
  ASSERT_LT(first.size(), units[0].size()) << "the first IDR carried no parameter sets to take";
  units[0] = first;
  const MediaSensorFacts facts = Sampled(units, 1.0 / 30.0);
  ASSERT_TRUE(facts.h264_report.enough) << "a short sample is advisory anyway";
  ASSERT_TRUE(facts.h264_report.warnings.empty()) << "a warning is advisory anyway";
  ASSERT_FALSE(facts.h264_report.contract_failed);
  const Check check = doctor::CheckMediaSensor(facts);
  EXPECT_EQ(check.severity, Severity::kAdvisory) << check.detail << "\n" << check.remedy;
  EXPECT_TRUE(Has(check.detail, "parameter sets not in the sample")) << check.detail;
  EXPECT_EQ(check.remedy.rfind("the IDRs sampled refer to an SPS and PPS", 0), 0u)
      << check.remedy;
}

// The run refuses a camera whose type support is missing at discovery, naming what to install;
// doctor checks it the same way (run_doctor.cpp, and test_doctor_graph.cpp on a real graph) and
// says so, rather than that the topic published no frame_id.
TEST(H264Doctor, ATypeSupportNotInstalledFailsNamingTheInstallLine) {
  MediaSensorFacts facts;
  facts.kind = "camera";
  facts.name = "pkt";
  facts.topic = "/capture/camera2/color/image_raw/ffmpeg";
  facts.topic_present = true;
  // A package no host has, since this one has all three of the types a camera takes.
  facts.type = "no_such_video_msgs/msg/Video";
  facts.type_handled = true;
  facts.h264 = true;
  facts.subscribe_problem = MissingTypeSupport(facts.type);
  const Check check = doctor::CheckMediaSensor(facts);
  EXPECT_EQ(check.severity, Severity::kFatal);
  EXPECT_EQ(check.name, "camera/pkt");
  EXPECT_TRUE(Has(check.detail, "/capture/camera2/color/image_raw/ffmpeg "
                                "[no_such_video_msgs/msg/Video] cannot be subscribed to: the type "
                                "support for no_such_video_msgs/msg/Video is not installed"))
      << check.detail;
  EXPECT_TRUE(Has(check.detail, "`sudo apt install ros-$ROS_DISTRO-no-such-video-msgs`"))
      << check.detail;
  EXPECT_FALSE(Has(check.detail, "frame_id")) << check.detail;
  EXPECT_TRUE(Has(check.remedy, "the node cannot subscribe to it either")) << check.remedy;
}

// A topic of a type no camera takes is told every type each mode takes.
TEST(H264Doctor, ATypeNoCameraTakesIsToldTheTypesOfEachMode) {
  MediaSensorFacts facts;
  facts.kind = "camera";
  facts.name = "scene";
  facts.topic = "/capture/camera1/color/video";
  facts.topic_present = true;
  facts.type = "theora_image_transport/msg/Packet";
  const Check check = doctor::CheckMediaSensor(facts);
  EXPECT_EQ(check.severity, Severity::kFatal);
  EXPECT_EQ(check.remedy,
            "a camera in mode video or stills takes sensor_msgs/msg/Image or "
            "sensor_msgs/msg/CompressedImage, and one in mode h264 takes H.264 as "
            "foxglove_msgs/msg/CompressedVideo, ffmpeg_image_transport_msgs/msg/FFMPEGPacket or "
            "sensor_msgs/msg/CompressedImage");
}

TEST(H264Doctor, ALongIntervalHdStreamWarnsAndPasses) {
  // gop5_1280x720.h264's first GOP, looped at 1 fps: a keyframe every 5 s, 1280x720.
  const MediaSensorFacts facts = Sampled(Looped("gop5_1280x720.h264", 5, 16), 1.0);
  const Check check = doctor::CheckMediaSensor(facts);
  EXPECT_EQ(check.severity, Severity::kAdvisory) << check.detail;
  EXPECT_TRUE(Has(check.detail, "contract: passes")) << check.detail;
  EXPECT_TRUE(Has(check.detail, "warning: keyframes up to 5.0 s apart (over ~2.0 s; mean 5.0 s "
                                "over 3 complete GOPs)"))
      << check.detail;
  EXPECT_TRUE(Has(check.detail, "warning: advice for HD (1280x720): a keyframe interval of about "
                                "1.0 s (1 frame at 1.0 fps)"))
      << check.detail;
  EXPECT_TRUE(Has(check.remedy, "the stream is taken as it is")) << check.remedy;
  EXPECT_TRUE(Has(check.remedy, "so for HD set the camera's keyframe interval to about 1 s. See "
                                "\"What the stream costs\""))
      << check.remedy;
  EXPECT_FALSE(Has(check.remedy, "PROVISIONAL")) << check.remedy;
}

// The ~1 s advice is for HD: a smaller stream with keyframes as far apart is warned of the
// interval, and its remedy does not tell it to set what it was not advised.
TEST(H264Doctor, ALongIntervalStreamThatIsNotHdIsNotAdvisedForHd) {
  // gop5_64x48.h264's first GOP, looped at 1 fps: a keyframe every 5 s, 64x48.
  const MediaSensorFacts facts = Sampled(Looped("gop5_64x48.h264", 5, 16), 1.0);
  const Check check = doctor::CheckMediaSensor(facts);
  EXPECT_EQ(check.severity, Severity::kAdvisory) << check.detail;
  EXPECT_TRUE(Has(check.detail, "warning: keyframes up to 5.0 s apart")) << check.detail;
  EXPECT_FALSE(Has(check.detail, "advice for HD")) << check.detail;
  EXPECT_FALSE(Has(check.remedy, "HD")) << check.remedy;
  EXPECT_FALSE(Has(check.remedy, "about 1 s")) << check.remedy;
  EXPECT_TRUE(Has(check.remedy, "the stream is taken as it is: these are what it costs. Session "
                                "Replay downloads a whole chunk, one keyframe interval, before it "
                                "shows any frame of it, so a shorter keyframe interval or a lower "
                                "bitrate makes seeks quicker. See \"What the stream costs\" in "
                                "docs/camera-and-lidar.md."))
      << check.remedy;
}

TEST(H264Doctor, FewerThanTwoGopsIsAProvisionalNote) {
  // One GOP closed, the next open: a short sample of a slow camera.
  const MediaSensorFacts facts = Sampled(Looped("gop5_64x48.h264", 5, 7), 1.0 / 30.0);
  const Check check = doctor::CheckMediaSensor(facts);
  EXPECT_EQ(check.severity, Severity::kAdvisory);
  EXPECT_TRUE(Has(check.detail, "1 complete GOP: PROVISIONAL")) << check.detail;
  EXPECT_TRUE(Has(check.remedy, "C3D_DOCTOR_H264_SAMPLE_S")) << check.remedy;

  // No IDR at all in the window: the keyframes are not checked, and it says to sample longer.
  std::vector<std::string> p_frames = Units("gop5_64x48.h264");
  p_frames = {p_frames.begin() + 1, p_frames.begin() + 5};
  const Check none = doctor::CheckMediaSensor(Sampled(p_frames, 1.0));
  EXPECT_EQ(none.severity, Severity::kAdvisory);
  EXPECT_TRUE(Has(none.detail, "keyframes: no IDR in 4 frames")) << none.detail;
  EXPECT_TRUE(Has(none.remedy, "C3D_DOCTOR_H264_SAMPLE_S")) << none.remedy;
}

TEST(H264Doctor, MessagesTheRunCannotReadFail) {
  MediaSensorFacts facts = Sampled(Looped("gop5_64x48.h264", 5, 11), 1.0 / 30.0);
  const CameraCapture capture(SceneCamera(), "/nonexistent/ffmpeg");
  c3d::H264StreamSampler sampler;
  std::string why;
  // Cut short in its data: the CDR parser refuses it, as the run would.
  rclcpp::SerializedMessage cut = CompressedVideoCdr(1.0, Units("gop5_64x48.h264")[0]);
  cut.get_rcl_serialized_message().buffer_length = 30;
  EXPECT_FALSE(capture.SampleH264(kFoxgloveCompressedVideoType, cut, 1.0, &sampler, &why));
  EXPECT_FALSE(why.empty());
  EXPECT_FALSE(capture.SampleH264("sensor_msgs/msg/Image", cut, 1.0, &sampler, &why));
  EXPECT_EQ(sampler.Report().units, 0u);
  facts.h264_unreadable = 3;
  facts.encode_error = "a message could not be read as foxglove_msgs/msg/CompressedVideo";
  const Check check = doctor::CheckMediaSensor(facts);
  EXPECT_EQ(check.severity, Severity::kFatal);
  EXPECT_TRUE(Has(check.detail, "FAIL 3 message(s) could not be read: a message could not be "
                                "read as foxglove_msgs/msg/CompressedVideo"))
      << check.detail;
}

TEST(H264Doctor, TheWrongFormatFailsTheFraming) {
  const std::vector<std::string> units = Looped("gop5_64x48.h264", 5, 11);
  const CameraCapture capture(SceneCamera(), "/nonexistent/ffmpeg");
  c3d::H264StreamSampler sampler;
  std::string why;
  for (std::size_t i = 0; i < units.size(); ++i) {
    ASSERT_TRUE(capture.SampleH264(kFoxgloveCompressedVideoType,
                                   CompressedVideoCdr(static_cast<double>(i), units[i], "h265"),
                                   static_cast<double>(i), &sampler, &why));
  }
  EXPECT_TRUE(sampler.Report().contract_failed);
}

// The measured rate is what the bandwidth line adds up, not one message times rate_hz.
TEST(H264Doctor, TheBandwidthLineTakesTheMeasuredRate) {
  MediaSensorFacts facts = Sampled(Looped("gop5_64x48.h264", 5, 11), 1.0 / 30.0);
  facts.h264_report.bitrate_bit_s = 8e6;
  const Check check = doctor::CheckMediaBandwidth({facts});
  // In the MB the h264 report uses, 10^6 bytes: 8 Mbit/s is 1.0 MB/s.
  EXPECT_TRUE(Has(check.detail, "1.0 MB/s across 1 sensor(s), 3600.0 MB per hour")) << check.detail;
}

TEST(H264Doctor, TheSpoolLineAddsTheH264CamerasUp) {
  MediaSensorFacts wrist = Sampled(Looped("gop5_64x48.h264", 5, 11), 1.0 / 30.0);
  wrist.name = "wrist";
  wrist.h264_report.mb_per_minute = 45.0;
  MediaSensorFacts scene = Sampled(Looped("gop5_64x48.h264", 5, 11), 1.0 / 30.0);
  scene.h264_report.mb_per_minute = 26.0;
  // 1 GiB over 71 MB a minute, a third more on disk: 11.3 minutes.
  Check check = doctor::CheckH264Spool({wrist, scene}, 1024ull * 1024 * 1024);
  EXPECT_EQ(check.name, "h264 cameras/spool");
  EXPECT_EQ(check.severity, Severity::kOk);
  EXPECT_TRUE(Has(check.detail, "while the robot is offline, spool_max_mb 1024 keeps the last 11 "
                                "min of the h264 cameras' video (wrist 45 MB, scene 26 MB a "
                                "minute, and a third more than that on disk, as base64)"))
      << check.detail;
  EXPECT_TRUE(Has(check.detail, "evicts the oldest camera and lidar chunks first")) << check.detail;
  EXPECT_FALSE(Has(check.detail, "share those minutes")) << check.detail;

  // A camera that records video shares the tier.
  MediaSensorFacts lidar;
  lidar.kind = "lidar";
  lidar.name = "front";
  lidar.sample_seen = true;
  lidar.encoded_bytes = 1000;
  lidar.rate_hz = 10.0;
  check = doctor::CheckH264Spool({wrist, scene, lidar}, 1024ull * 1024 * 1024);
  EXPECT_TRUE(Has(check.detail, "the other cameras and lidars share those minutes"))
      << check.detail;

  // One not measured: said, and the minutes are an upper bound.
  MediaSensorFacts silent = scene;
  silent.name = "rear";
  silent.sample_seen = false;
  check = doctor::CheckH264Spool({wrist, silent}, 1024ull * 1024 * 1024);
  EXPECT_TRUE(Has(check.detail, "less with rear, not measured")) << check.detail;
  check = doctor::CheckH264Spool({silent}, 1024ull * 1024 * 1024);
  EXPECT_EQ(check.name, "h264 cameras/spool (NOT CHECKED)");

  // No h264 camera: no line.
  EXPECT_TRUE(doctor::CheckH264Spool({lidar}, 1024ull * 1024 * 1024).name.empty());
}

TEST(H264Doctor, TheSampleTimeComesFromTheEnvironment) {
  std::string problem;
  EXPECT_EQ(doctor::DoctorH264SampleSeconds(nullptr, &problem), doctor::kDoctorH264SampleSeconds);
  EXPECT_TRUE(problem.empty());
  EXPECT_EQ(doctor::DoctorH264SampleSeconds("20", &problem), 20.0);
  EXPECT_EQ(doctor::DoctorH264SampleSeconds("7.5", &problem), 7.5);
  EXPECT_TRUE(problem.empty());
  for (const char* bad : {"", "abc", "0.5", "200", "12s", "nan"}) {
    problem.clear();
    EXPECT_EQ(doctor::DoctorH264SampleSeconds(bad, &problem), doctor::kDoctorH264SampleSeconds)
        << bad;
    EXPECT_TRUE(Has(problem, "C3D_DOCTOR_H264_SAMPLE_S is '" + std::string(bad) + "'")) << bad;
  }
}

// A check of several lines carries on under the remedy's indent.
TEST(H264Doctor, AReportOfSeveralLinesIsIndentedUnderItsCheck) {
  const Check check = doctor::CheckMediaSensor(
      Sampled(Looped("gop5_1280x720.h264", 5, 16), 1.0));
  const std::string text = doctor::Render({check});
  EXPECT_TRUE(Has(text, "] camera/scene  /capture/camera1/color/video")) << text;
  EXPECT_TRUE(Has(text, ":\n         scene: 1280x720 High ")) << text;
  EXPECT_TRUE(Has(text, "\n           warning: keyframes up to 5.0 s apart")) << text;
  EXPECT_TRUE(Has(text, "\n         -> the stream is taken as it is")) << text;
  EXPECT_FALSE(Has(text, "\n\n         ")) << text;
}
