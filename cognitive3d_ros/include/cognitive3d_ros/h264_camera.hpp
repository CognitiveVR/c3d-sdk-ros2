// A camera that publishes H.264 already (camera.<name>.mode h264), sent on as published, with no
// decode, no encoder and no ffmpeg. The checks its access units go through are core's H.264 input
// gate (c3d/h264_input.hpp), which holds the stream contract; the message is read from its CDR
// bytes (encoded_video_cdr.hpp), so the SDK needs no build dependency on the message packages.
#pragma once

#include <string>
#include <vector>

#include "c3d/h264_input.hpp"
#include "cognitive3d_ros/encoded_video_cdr.hpp"

namespace cognitive3d_ros {

constexpr const char* kH264Mode = "h264";

// What `encoder_settings` says on every chunk of an h264 camera.
constexpr const char* kH264EncoderSettings = "h264 as published (not re-encoded)";

// The message types an h264 camera takes, by their ROS names, each read by ParseEncodedVideoCdr.
// Which one a camera subscribes to is the type its topic has on the graph, as for every other
// sensor: there is no parameter for it, since a topic's type is a fact and restating it is a way
// to get it wrong. Each needs its type support on the host at runtime, checked when the topic is
// discovered and refused there, naming the package to install.
//   - foxglove_msgs/msg/CompressedVideo with format "h264".
//   - ffmpeg_image_transport_msgs/msg/FFMPEGPacket whose `encoding` names the h264 codec (any
//     version of ffmpeg_image_transport). Its keyframe flag and pts are checked against the bytes
//     (c3d::H264PacketClaims), never trusted over them.
//   - sensor_msgs/msg/CompressedImage with format "h264" (Isaac ROS, Isaac Sim). The same type in
//     mode video or stills is a JPEG or PNG camera, as before.
inline const std::vector<std::string>& H264CameraTypes() {
  static const std::vector<std::string> types = {kFoxgloveCompressedVideoType, kFfmpegPacketType,
                                                 kCompressedImageType};
  return types;
}

// The package a ROS type name ("pkg/msg/Type") lives in, and the line that installs it from the ROS
// apt repository: `sudo apt install ros-$ROS_DISTRO-foxglove-msgs` for foxglove_msgs,
// `sudo apt install ros-$ROS_DISTRO-ffmpeg-image-transport-msgs` for ffmpeg_image_transport_msgs.
std::string RosPackageOfType(const std::string& type);
std::string AptInstallLine(const std::string& package);

}  // namespace cognitive3d_ros
