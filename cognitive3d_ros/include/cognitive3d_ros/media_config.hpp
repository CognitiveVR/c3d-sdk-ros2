#pragma once

#include <string>
#include <vector>

#include "c3d/media.hpp"
#include "cognitive3d_ros/topic_plan.hpp"

namespace cognitive3d_ros {

// One configured camera. The NAME is what reaches the wire as `cameraId` and what
// the per-sensor `c3d.camera.<name>.*` series are keyed on, so it is a label an
// operator chooses rather than the topic: a robot that renames `/oakd/...` keeps
// its history joined.
struct CameraConfig {
  std::string name;
  std::string topic;
  // "video" records H.264 chunks; "stills" records JPEG stills, which the platform stores apart
  // from video under the same camera id. Stills use none of rate_hz, preset, crf,
  // max_bitrate_kbps or replay_max_mb, and run no encoder. Every setting is validated in either
  // mode.
  //
  // "h264" (kH264Mode, h264_camera.hpp): the topic carries H.264 already encoded, by the camera or
  // its driver, one access unit a message, and the access units are sent as published, with no
  // decode, no encoder and no ffmpeg (docs/camera-and-lidar.md has the stream contract). It reads
  // rate_hz (as the chunks' nominal rate only: nothing is rate gated), frame, the field of view,
  // camera_info_topic, qos, keep, gop_stride, tf_wait_s and max_pose_age_s, and ignores the rest.
  std::string mode = "video";
  double rate_hz = 30.0;
  // Stills a second in stills mode, above 0 and at most kMaxStillRateHz.
  double still_rate_hz = 1.0;
  // The JPEG quality a still is encoded at, 1 to 100. Not read for a still passed through.
  int still_jpeg_quality = 80;
  // x264's speed preset: "ultrafast" or "veryfast", the two measured on a robot's
  // CPU. veryfast spends more CPU for fewer bytes.
  std::string preset = "ultrafast";
  // The constant rate factor, kMinCameraCrf to kMaxCameraCrf: lower is higher
  // quality and more bytes.
  int crf = 28;
  // A bitrate cap in kilobits per second, passed as -maxrate with a buffer of
  // twice that. 0 is no cap; at most kMaxCameraBitrateKbps.
  int max_bitrate_kbps = 0;
  // The memory, in MiB, that holds the frames fed to the encoder whose access units are not yet in
  // a chunk, so that a chunk that reaches its byte cap can be ended and those frames re-encoded
  // from a new keyframe. 1 to kMaxCameraReplayMb.
  int replay_max_mb = 192;
  // 0 means never resize. Above 0, a wider frame is scaled down with the aspect
  // ratio kept -- and the width that reaches the wire is the one that was sent,
  // cropped to even, not the one that was configured.
  int max_width_px = 640;
  // Empty means the message's own `header.frame_id`. Set it when the publisher
  // leaves the header blank, which is commoner than it should be.
  std::string frame;
  // The camera's field of view, as two full angles in degrees, sent with every
  // frame. 0 by 0 is "not set". Set, they win over any other source: an operator's
  // measured number beats a driver's calibration, which is often absent or a
  // placeholder. Both or neither, each strictly between 0 and 180.
  double hfov_degrees = 0.0;
  double vfov_degrees = 0.0;
  // The sensor_msgs/CameraInfo topic the field of view is computed from when the
  // parameters above are unset, resolved: the image topic's sibling by default
  // (see SiblingCameraInfoTopic), empty when it is switched off. The latest message
  // is the one used, so a driver that republishes it as it zooms changes the field
  // of view frame by frame.
  std::string camera_info_topic;
  QosOverride qos;
  // h264 only. "all" sends every access unit; "keyframes" only the IDRs, each a chunk of one frame.
  std::string keep = "all";
  // h264 only. Sends one GOP in this many, from 1 (every GOP) to kMaxGopStride, dropping the
  // others whole.
  int gop_stride = 1;
  // h264 only. How long a frame is held for tf to have its frame's pose at the frame's stamp, in
  // seconds on the tf buffer's clock, from 0 (not held) to kMaxTfWaitSeconds.
  double tf_wait_s = 0.2;
  // h264 only. A frame tf could not pose at its stamp within tf_wait_s is recorded with the newest
  // pose tf has for its frame, as long as that pose is at most this old: the frame's arrival less
  // the transform's stamp, both on the tf buffer's clock, never below 0. Otherwise it is dropped,
  // and with it the rest of its GOP. 0 takes no newest pose at all. At most kMaxPoseAgeSeconds.
  double max_pose_age_s = 0.5;

  bool fov_set() const { return hfov_degrees != 0.0 || vfov_degrees != 0.0; }
  bool stills() const { return mode == "stills"; }
  // Sends H.264 its publisher encoded, as published.
  bool h264() const;
  // Records H.264 it encodes itself, and so needs ffmpeg.
  bool video() const { return mode == "video"; }
  // The rate the camera's rate gate admits messages at.
  double gate_rate_hz() const { return stills() ? still_rate_hz : rate_hz; }
};

constexpr int kMaxGopStride = 1000;
// tf_wait_s holds a frame on the node's callback thread's queue, not the thread itself, but every
// frame held is memory and the session's latency; a second is far past any tf chain's lag.
constexpr double kMaxTfWaitSeconds = 1.0;
constexpr double kMaxPoseAgeSeconds = 10.0;
// An h264 camera's subscription depth when its qos.depth is unset: two seconds of frames at
// rate_hz, and never fewer than this. One message lost to a shallow queue costs its whole GOP.
constexpr int kMinH264QueueDepth = 60;
// An h264 camera's QoS where its own qos.* leave a field unset: reliable, keep_last, and
// kMinH264QueueDepth or two seconds of frames at rate_hz, whichever is more. Every other field as
// `camera.qos` sets it, and nothing changed for a camera in another mode.
QosOverride CameraQos(const CameraConfig& camera);
// Whether a frame id names an optical frame by the usual convention (REP 103's `_optical` suffix,
// or "optical" anywhere in it). Session Replay takes a camera's viewing axis from its frame's
// name: an optical frame looks along +z, any other along +x.
bool LooksLikeOpticalFrame(const std::string& frame_id);

// Each still is a record of its own on the platform, so a stills camera is rate limited harder
// than a video one.
constexpr double kMaxStillRateHz = 10.0;

// The crf band the encoder's sizes and picture quality were measured over;
// outside it neither is known.
constexpr int kMinCameraCrf = 24;
constexpr int kMaxCameraCrf = 32;
// 1 Gbit/s: far past anything a robot's camera needs, and short of where twice it overflows an int.
constexpr int kMaxCameraBitrateKbps = 1000000;
constexpr int kMaxCameraReplayMb = 16384;

// The bytes a camera's chunk is sized to. A chunk closes at c3d::kMaxVideoChunkBytes whatever the
// estimate says; the margin is for a scene busier than the footage the estimate was fitted to.
constexpr double kCameraChunkTargetBytes = 6.0 * 1024 * 1024;
constexpr double kMinCameraChunkSeconds = 1.0;

// Bytes per second a camera's video costs, ESTIMATED: 5120 bytes per frame at
// 640x480 and crf 28, in proportion to the pixel count, doubling every 4 crf
// steps lower, times `rate_hz`. Fitted to footage recorded across the 24 to 32
// band, so it says what such a camera usually costs, not what this one will: the
// bytes follow what the scene does. `preset` is not in it: no measurement here
// separates the presets' bytes at one crf.
double EstimatedCameraBytesPerSecond(int width, int height, int crf, double rate_hz);
// That estimate for `camera` at this frame size, capped by its max_bitrate_kbps when set.
double CameraBytesPerSecond(const CameraConfig& camera, int width, int height);
// The chunk length for `camera` at this frame size: the longest, in tenths of a second from
// kMinCameraChunkSeconds to c3d::kVideoChunkSeconds, whose CameraBytesPerSecond fits
// kCameraChunkTargetBytes. 0 when not even kMinCameraChunkSeconds does.
double CameraChunkSeconds(const CameraConfig& camera, int width, int height);
// Why not even kMinCameraChunkSeconds fits at this frame size, naming the parameters that change
// it, for the node and doctor alike.
std::string CameraChunkTooLarge(const CameraConfig& camera, int width, int height);

// The frames a size restart may have to encode again, at most: the encoder's queue, pipe and
// input, x264's lookahead at veryfast, the unit the splitter holds, and those that arrive while
// the restart is found and the replacement spawns.
constexpr int kReplayWindowFrames = 28;
// Whether kReplayWindowFrames frames of this size, as yuv420p, overflow replay_max_mb. Then a size
// restart cannot be relied on to lose nothing, and the encoder caps its bitrate by default.
bool ReplayNeedsBitrateCap(const CameraConfig& camera, int width, int height);
// The default cap then: kCameraChunkTargetBytes over a chunk of `chunk_s`, in kilobits per second.
int DefaultCameraBitrateKbps(double chunk_s);
// That cap's buffer, in kilobits: 1.5 MiB, the most a chunk of any length passes
// kCameraChunkTargetBytes by, which keeps it under c3d::kMaxVideoChunkBytes. A buffer in proportion
// to the rate does not: at one second of it, a 1-second chunk reaches twice its target.
constexpr int kDefaultCameraBufferKbps = 12582;

struct LidarConfig {
  std::string name;
  std::string topic;
  double rate_hz = 30.0;
  std::string frame;
  // LaserScan only. Intensities double a scan's size and most 2D lidars publish
  // a constant, so they are dropped unless asked for.
  bool intensities = false;
  // PointCloud2 only. Ignored for a LaserScan, which is sent as published.
  c3d::PointCloudOptions pointcloud;
};

// Empty when the configuration is usable, otherwise the reason, naming the
// parameter. Configure fails on any of these rather than running with a value
// nobody chose -- the failures they prevent are all silent ones: a rate of 0
// records nothing, an unknown `color` is a 400 per part, and a camera with no
// topic is a stream that never starts while the run looks configured.
std::string ValidateCameraConfig(const CameraConfig& camera);

// Why `ffmpeg_path` cannot encode the configured cameras, given c3d::ProbeFfmpeg's reason, and
// what to do about it. Configure refuses with the two joined by ". "; doctor's `camera encoder`
// check says the same, and reads a refusal back into the two.
std::string FfmpegProblem(const std::string& ffmpeg_path, const std::string& why);
extern const char* const kFfmpegRemedy;
// c3d::ProbeFfmpeg, then c3d::ProbeFfmpegEncode once for each preset, crf and bitrate cap among
// the `cameras` that record video: "" when every one's settings encode, or when none records
// video and so none needs ffmpeg; otherwise why not, naming the camera. Configure and doctor both
// ask this.
std::string ProbeCameraEncoders(const std::string& ffmpeg_path,
                                const std::vector<CameraConfig>& cameras, std::string* version);

// The CameraInfo topic beside an image topic, by image_transport's convention: a
// transport publishes under the base topic (`/cam/image_raw/compressed` is the
// `compressed` transport of `/cam/image_raw`), and the base's sibling is
// `camera_info` (`/cam/camera_info`). `image_topic` is fully qualified.
std::string SiblingCameraInfoTopic(const std::string& image_topic);
std::string ValidateLidarConfig(const LidarConfig& lidar);

// The message types each stream can take, read from the graph rather than
// configured: a topic's type is a fact, and asking an operator to restate it is
// asking them to get it wrong.
bool IsCameraType(const std::string& type);
// Whether a camera in `camera`'s mode takes `type`: an h264 camera takes the types H264CameraTypes
// names, the other modes Image and CompressedImage. And the sentence naming them, for a refusal.
bool CameraTakesType(const CameraConfig& camera, const std::string& type);
std::string CameraTypesTaken(const CameraConfig& camera);
// "" when the C++ type support of `type` ("pkg/msg/Type") loads on this host, which a generic
// subscription to it needs at runtime; otherwise what is missing and the line that installs it.
std::string MissingTypeSupport(const std::string& type);
bool IsLidarType(const std::string& type);

}  // namespace cognitive3d_ros
