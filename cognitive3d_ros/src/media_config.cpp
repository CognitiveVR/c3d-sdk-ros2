#include "cognitive3d_ros/media_config.hpp"

#include <algorithm>
#include <cctype>
#include <set>
#include <tuple>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <utility>

#include <rclcpp/typesupport_helpers.hpp>

#include "c3d/h264_encoder.hpp"
#include "c3d/sensor_blocks.hpp"
#include "cognitive3d_ros/h264_camera.hpp"

namespace cognitive3d_ros {
namespace {

bool Finite(double v) { return std::isfinite(v); }

// A refused value as given, at enough precision that one just past a limit (1.0000001) does not
// read as the limit itself.
std::string AsGiven(double v) {
  std::ostringstream os;
  os << std::setprecision(15) << v;
  if (std::isfinite(v) && std::stod(os.str()) != v) {
    os.str("");
    os << std::setprecision(17) << v;
  }
  return os.str();
}

// 0 (not set), or an angle the wire carries. Judged on the Float32 the wire field
// holds, so a double that rounds to 180 or to 0 is refused here rather than
// silently sent as no field of view.
bool UsableFovParameter(double degrees) {
  if (degrees == 0.0) return true;
  // NaN fails every comparison and an infinity the second, which also keeps the
  // narrowing below inside the range a float can hold.
  if (!(degrees > 0.0 && degrees < 180.0)) return false;
  const float wire = static_cast<float>(degrees);
  return wire > 0.0f && wire < 180.0f;
}

std::string Mebibytes(double bytes) {
  std::ostringstream text;
  text.precision(1);
  text << std::fixed << bytes / (1024.0 * 1024.0);
  return text.str();
}

}  // namespace

double EstimatedCameraBytesPerSecond(int width, int height, int crf, double rate_hz) {
  const double pixels = static_cast<double>(width) * static_cast<double>(height);
  return 5120.0 * pixels / (640.0 * 480.0) * std::pow(2.0, (28.0 - crf) / 4.0) * rate_hz;
}

double CameraBytesPerSecond(const CameraConfig& camera, int width, int height) {
  const double estimate = EstimatedCameraBytesPerSecond(width, height, camera.crf, camera.rate_hz);
  if (camera.max_bitrate_kbps <= 0) return estimate;
  return std::min(estimate, static_cast<double>(camera.max_bitrate_kbps) * 1000.0 / 8.0);
}

double CameraChunkSeconds(const CameraConfig& camera, int width, int height) {
  const double per_second = CameraBytesPerSecond(camera, width, height);
  if (!(per_second > 0.0)) return c3d::kVideoChunkSeconds;
  const double fits = std::floor(kCameraChunkTargetBytes / per_second * 10.0 + 1e-9) / 10.0;
  if (fits < kMinCameraChunkSeconds) return 0.0;
  return std::min(fits, c3d::kVideoChunkSeconds);
}

std::string CameraChunkTooLarge(const CameraConfig& camera, int width, int height) {
  std::ostringstream text;
  text << "at " << width << "x" << height << ", crf " << camera.crf << " and " << camera.rate_hz
       << " Hz";
  if (camera.max_bitrate_kbps > 0) text << " under max_bitrate_kbps " << camera.max_bitrate_kbps;
  text << " its video is estimated at " << Mebibytes(CameraBytesPerSecond(camera, width, height))
       << " MiB a second, so not even a " << kMinCameraChunkSeconds << "-second chunk stays under "
       << "the " << Mebibytes(kCameraChunkTargetBytes) << " MiB a chunk is sized to; the platform "
       << "refuses an object over " << c3d::kMaxObjectBytes / (1024 * 1024) << " MiB. Lower "
       << "max_width_px, raise crf or set max_bitrate_kbps";
  return text.str();
}

bool ReplayNeedsBitrateCap(const CameraConfig& camera, int width, int height) {
  const double frame = static_cast<double>(width) * static_cast<double>(height) * 1.5;
  return kReplayWindowFrames * frame >
         static_cast<double>(camera.replay_max_mb) * 1024.0 * 1024.0;
}

int DefaultCameraBitrateKbps(double chunk_s) {
  return static_cast<int>(kCameraChunkTargetBytes * 8.0 / chunk_s / 1000.0);
}

bool CameraConfig::h264() const { return mode == kH264Mode; }

QosOverride CameraQos(const CameraConfig& camera) {
  QosOverride qos = camera.qos;
  if (!camera.h264()) return qos;
  if (qos.reliability.empty()) qos.reliability = "reliable";
  if (qos.history.empty()) qos.history = "keep_last";
  if (qos.depth < 0) {
    // Bounded above so an absurd rate_hz cannot ask the rmw for an absurd queue.
    const double two_seconds = std::ceil(2.0 * camera.rate_hz);
    qos.depth = static_cast<int>(
        std::min(1e6, std::max(static_cast<double>(kMinH264QueueDepth), two_seconds)));
  }
  return qos;
}

bool LooksLikeOpticalFrame(const std::string& frame_id) {
  std::string lower = frame_id;
  std::transform(lower.begin(), lower.end(), lower.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return lower.find("optical") != std::string::npos;
}

std::string RosPackageOfType(const std::string& type) {
  const auto slash = type.find('/');
  return slash == std::string::npos ? type : type.substr(0, slash);
}

std::string AptInstallLine(const std::string& package) {
  std::string debian = package;
  std::replace(debian.begin(), debian.end(), '_', '-');
  return "sudo apt install ros-$ROS_DISTRO-" + debian;
}

std::string ValidateCameraConfig(const CameraConfig& camera) {
  const std::string where = "camera." + camera.name + ".";
  if (camera.topic.empty()) {
    return where + "topic is unset: a name in `cameras` with no topic records nothing while the "
                   "run looks configured";
  }
  if (camera.mode == "experimental_h264_passthrough") {
    return where + "mode 'experimental_h264_passthrough' was renamed '" + kH264Mode +
           "'; see docs/camera-and-lidar.md for what else changed with it";
  }
  if (camera.mode != "video" && camera.mode != "stills" && !camera.h264()) {
    return where + "mode must be 'video', 'stills' or '" + kH264Mode + "', got '" + camera.mode +
           "'";
  }
  if (camera.keep != "all" && camera.keep != "keyframes") {
    return where + "keep must be 'all' or 'keyframes', got '" + camera.keep + "'";
  }
  if (camera.gop_stride < 1 || camera.gop_stride > kMaxGopStride) {
    return where + "gop_stride must be from 1 (every GOP) to " + std::to_string(kMaxGopStride) +
           ", got " + std::to_string(camera.gop_stride);
  }
  // keep "keyframes" sends every IDR and no other frame, so there is no GOP to stride over: a
  // gop_stride beside it would be ignored, and an operator who set it would think it applied.
  if (camera.keep == "keyframes" && camera.gop_stride > 1) {
    return where + "gop_stride is " + std::to_string(camera.gop_stride) + " and " + where +
           "keep is 'keyframes': gop_stride applies only to keep 'all' (one GOP in N sent "
           "whole), and keep 'keyframes' sends every keyframe. Set gop_stride to 1, or keep to "
           "'all'";
  }
  if (!Finite(camera.tf_wait_s) || camera.tf_wait_s < 0.0 ||
      camera.tf_wait_s > kMaxTfWaitSeconds) {
    std::ostringstream os;
    os << where << "tf_wait_s must be from 0 (not held) to " << kMaxTfWaitSeconds
       << " seconds, got " << AsGiven(camera.tf_wait_s);
    return os.str();
  }
  if (!Finite(camera.max_pose_age_s) || camera.max_pose_age_s < 0.0 ||
      camera.max_pose_age_s > kMaxPoseAgeSeconds) {
    std::ostringstream os;
    os << where << "max_pose_age_s must be from 0 (never take the newest pose) to "
       << kMaxPoseAgeSeconds << " seconds, got " << AsGiven(camera.max_pose_age_s);
    return os.str();
  }
  if (!Finite(camera.rate_hz) || camera.rate_hz <= 0.0) {
    return where + "rate_hz must be a positive number of frames per second";
  }
  if (!Finite(camera.still_rate_hz) || camera.still_rate_hz <= 0.0 ||
      camera.still_rate_hz > kMaxStillRateHz) {
    std::ostringstream os;
    os << where << "still_rate_hz must be above 0 and at most " << kMaxStillRateHz
       << " stills per second, got " << camera.still_rate_hz
       << "; each still is stored as a record of its own, so a camera that needs more is "
          "recorded as video";
    return os.str();
  }
  if (camera.still_jpeg_quality < 1 || camera.still_jpeg_quality > 100) {
    return where + "still_jpeg_quality must be from 1 to 100, got " +
           std::to_string(camera.still_jpeg_quality);
  }
  if (camera.preset != "ultrafast" && camera.preset != "veryfast") {
    return where + "preset must be 'ultrafast' or 'veryfast', got '" + camera.preset + "'";
  }
  if (camera.crf < kMinCameraCrf || camera.crf > kMaxCameraCrf) {
    return where + "crf must be from " + std::to_string(kMinCameraCrf) + " to " +
           std::to_string(kMaxCameraCrf) + "; lower is higher quality and more bytes, got " +
           std::to_string(camera.crf);
  }
  if (camera.max_bitrate_kbps < 0 || camera.max_bitrate_kbps > kMaxCameraBitrateKbps) {
    return where + "max_bitrate_kbps must be 0 (no cap) or a number of kilobits per second up to " +
           std::to_string(kMaxCameraBitrateKbps) + ", got " +
           std::to_string(camera.max_bitrate_kbps);
  }
  if (camera.replay_max_mb < 1 || camera.replay_max_mb > kMaxCameraReplayMb) {
    return where + "replay_max_mb must be from 1 to " + std::to_string(kMaxCameraReplayMb) +
           " MiB, got " + std::to_string(camera.replay_max_mb);
  }
  if (camera.max_width_px < 0) {
    return where + "max_width_px must be 0 (never resize) or a positive width";
  }
  for (const auto& [name, value] : {std::pair<const char*, double>{"hfov_degrees",
                                                                   camera.hfov_degrees},
                                    std::pair<const char*, double>{"vfov_degrees",
                                                                   camera.vfov_degrees}}) {
    if (!UsableFovParameter(value)) {
      return where + name + " must be 0 (not set) or a full angle in degrees strictly between 0 "
                            "and 180, got " + std::to_string(value);
    }
  }
  if ((camera.hfov_degrees == 0.0) != (camera.vfov_degrees == 0.0)) {
    // One angle is half a frustum, and a reader would have to invent the other.
    return where + "hfov_degrees and vfov_degrees are set together or not at all; only " +
           (camera.hfov_degrees == 0.0 ? "vfov_degrees" : "hfov_degrees") + " is set";
  }
  return ValidateQosOverride(camera.qos, "camera." + camera.name);
}

const char* const kFfmpegRemedy =
    "Install it with `sudo apt install ffmpeg`, or set ffmpeg_path to a binary that runs, lists "
    "the libx264 encoder and encodes with the camera's preset and crf";

std::string FfmpegProblem(const std::string& ffmpeg_path, const std::string& why) {
  return "ffmpeg_path '" + ffmpeg_path + "' cannot run as the camera encoder, so no camera can "
         "record: " + why;
}

std::string ProbeCameraEncoders(const std::string& ffmpeg_path,
                                const std::vector<CameraConfig>& cameras, std::string* version) {
  bool any_video = false;
  for (const CameraConfig& camera : cameras) any_video = any_video || camera.video();
  if (!any_video) return "";
  const std::string unusable = c3d::ProbeFfmpeg(ffmpeg_path, version);
  if (!unusable.empty()) return unusable;
  std::set<std::tuple<std::string, int, int>> probed;
  for (const CameraConfig& camera : cameras) {
    if (!camera.video()) continue;
    if (!probed.emplace(camera.preset, camera.crf, camera.max_bitrate_kbps).second) continue;
    c3d::H264EncoderSettings settings;
    settings.ffmpeg_path = ffmpeg_path;
    settings.preset = camera.preset;
    settings.crf = camera.crf;
    settings.max_bitrate_kbps = camera.max_bitrate_kbps;
    const std::string why = c3d::ProbeFfmpegEncode(settings);
    if (!why.empty()) {
      return "it cannot encode camera '" + camera.name + "' (preset " + camera.preset + ", crf " +
             std::to_string(camera.crf) + "): " + why;
    }
  }
  return "";
}

std::string ValidateLidarConfig(const LidarConfig& lidar) {
  const std::string where = "lidar." + lidar.name + ".";
  if (lidar.topic.empty()) {
    return where + "topic is unset: a name in `lidars` with no topic records nothing while the "
                   "run looks configured";
  }
  if (!Finite(lidar.rate_hz) || lidar.rate_hz <= 0.0) {
    return where + "rate_hz must be a positive number of scans per second";
  }
  const c3d::PointCloudOptions& cloud = lidar.pointcloud;
  if (!Finite(cloud.voxel_leaf_m) || cloud.voxel_leaf_m < 0.0) {
    return where + "pointcloud.voxel_leaf_m must be 0 (keep every point) or a positive length "
                   "in metres";
  }
  // The leaf reaches the wire as a UInt16 of millimetres, so a leaf past 65.535 m
  // would be stored as something else entirely.
  if (cloud.voxel_leaf_m > 65.0) {
    return where + "pointcloud.voxel_leaf_m is larger than the 65 m the wire field can carry";
  }
  if (cloud.max_points == 0) {
    return where + "pointcloud.max_points must be positive; 0 would drop every cloud";
  }
  const std::size_t ceiling = c3d::pointcloud::MaxPointsWithin(c3d::kMaxCloudBytes, cloud);
  if (cloud.max_points > ceiling) {
    return where + "pointcloud.max_points is " + std::to_string(cloud.max_points) +
           ", but at this position, color, intensity and zstd_level a cloud of more than " +
           std::to_string(ceiling) + " points can encode to more than " +
           std::to_string(c3d::kMaxCloudBytes / (1024 * 1024)) +
           " MiB, and the platform refuses an object over " +
           std::to_string(c3d::kMaxObjectBytes / (1024 * 1024)) + " MiB. Set it to at most " +
           std::to_string(ceiling) +
           ", and raise voxel_leaf_m if the sensor's clouds then exceed it";
  }
  if (cloud.zstd_level < 0 || cloud.zstd_level > 22) {
    return where + "pointcloud.zstd_level must be between 0 (uncompressed) and 22";
  }
  return "";
}

std::string SiblingCameraInfoTopic(const std::string& image_topic) {
  // The transports image_transport's own plugins and the common third-party ones publish under.
  static const char* const kTransports[] = {"compressed", "compressedDepth", "theora", "zstd",
                                            "ffmpeg"};
  std::string base = image_topic;
  const auto last = base.rfind('/');
  if (last != std::string::npos && last > 0) {
    const std::string leaf = base.substr(last + 1);
    for (const char* transport : kTransports) {
      if (leaf == transport) {
        base.erase(last);
        break;
      }
    }
  }
  const auto slash = base.rfind('/');
  return (slash == std::string::npos ? std::string("/") : base.substr(0, slash + 1)) +
         "camera_info";
}

bool IsCameraType(const std::string& type) {
  if (type == "sensor_msgs/msg/Image" || type == "sensor_msgs/msg/CompressedImage") return true;
  const auto& h264 = H264CameraTypes();
  return std::find(h264.begin(), h264.end(), type) != h264.end();
}

bool CameraTakesType(const CameraConfig& camera, const std::string& type) {
  if (camera.h264()) {
    const auto& h264 = H264CameraTypes();
    return std::find(h264.begin(), h264.end(), type) != h264.end();
  }
  return type == "sensor_msgs/msg/Image" || type == "sensor_msgs/msg/CompressedImage";
}

std::string CameraTypesTaken(const CameraConfig& camera) {
  if (camera.h264()) {
    std::string named;
    for (const std::string& type : H264CameraTypes()) named += (named.empty() ? "" : ", ") + type;
    return named + " (mode " + kH264Mode + ")";
  }
  // A topic of encoded video found by a camera in another mode is most likely a mode left unset.
  return "sensor_msgs/msg/Image and sensor_msgs/msg/CompressedImage (mode " + camera.mode +
         "; a camera that publishes H.264 already encoded is mode " + kH264Mode + ")";
}

std::string MissingTypeSupport(const std::string& type) {
  try {
    // The library a generic subscription loads for the type, found through the ament index.
    rclcpp::get_typesupport_library(type, "rosidl_typesupport_cpp");
    return "";
  } catch (const std::exception& e) {
    const std::string package = RosPackageOfType(type);
    return "the type support for " + type + " is not installed on this host (" + e.what() +
           "), and the SDK reads the messages through it at runtime. Install it with `" +
           AptInstallLine(package) + "`, or build " + package + " into a workspace, and source " +
           "that environment before starting the node";
  }
}

bool IsLidarType(const std::string& type) {
  return type == "sensor_msgs/msg/LaserScan" || type == "sensor_msgs/msg/PointCloud2";
}

}  // namespace cognitive3d_ros
