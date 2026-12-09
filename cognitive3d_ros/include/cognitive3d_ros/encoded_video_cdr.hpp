// The three message types an H.264 camera can arrive in, read from their serialized CDR bytes.
//
// The SDK takes encoded video from a `rclcpp::GenericSubscription`, which hands over the bytes as
// they came off the wire, so it needs no build or run dependency on foxglove_msgs or
// ffmpeg_image_transport_msgs: a robot without them installed can still run the SDK, and a robot
// with them gets its camera read. The layouts are fixed by the .msg files below and have not
// changed in any released version. ROS-free, so the parsing is testable on bytes alone.
//
// What the wire carries: a 4-byte encapsulation header, then the fields in plain CDR. Every rmw
// in use on Humble and Jazzy writes plain (XCDR1) CDR for ROS messages: rmw_fastrtps
// (Fast CDR's DDS_CDR on Humble, XCDRv1 on Jazzy), rmw_cyclonedds (its CDR_Legacy writer) and
// rmw_zenoh (DDS_CDR). So the header is 00 00 (big-endian) or 00 01 (little-endian); anything
// else is refused with the value it had, rather than misread. Alignment counts from the end of
// that header, primitives align to their own size up to 8, a string is a uint32 length that
// includes its NUL, and a sequence is a uint32 element count.
//
// Use, on a GenericSubscription callback's message:
//
//   const rcl_serialized_message_t& raw = serialized->get_rcl_serialized_message();
//   EncodedVideoMessage msg;
//   std::string error;
//   if (!ParseEncodedVideoCdr(type, raw.buffer, raw.buffer_length, &msg, &error)) { ... }
//
// `msg.data` points into `raw.buffer`, so it is valid only while that message lives.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace cognitive3d_ros {

// The type names a GenericSubscription is created with.
constexpr const char* kFoxgloveCompressedVideoType = "foxglove_msgs/msg/CompressedVideo";
constexpr const char* kFfmpegPacketType = "ffmpeg_image_transport_msgs/msg/FFMPEGPacket";
constexpr const char* kCompressedImageType = "sensor_msgs/msg/CompressedImage";

enum class EncodedVideoType {
  // builtin_interfaces/Time timestamp, string frame_id, uint8[] data, string format
  kFoxgloveCompressedVideo,
  // std_msgs/Header header, int32 width, int32 height, string encoding, uint64 pts, uint8 flags,
  // bool is_bigendian, uint8[] data. The same fields in every release from 1.0.0 to 1.3.0.
  kFfmpegPacket,
  // std_msgs/Header header, string format, uint8[] data
  kCompressedImage,
};

// The type for a ROS type name ("pkg/msg/Type"), or false when it is none of the three.
bool EncodedVideoTypeFromName(const std::string& type_name, EncodedVideoType* type);
const char* EncodedVideoTypeName(EncodedVideoType type);

// libav's AV_PKT_FLAG_KEY: FFMPEGPacket's `flags` is the encoder's AVPacket.flags, copied as is.
constexpr std::uint8_t kFfmpegPacketFlagKey = 0x1;

// One message, whichever type it came as.
struct EncodedVideoMessage {
  EncodedVideoType type = EncodedVideoType::kFoxgloveCompressedVideo;
  // `timestamp` of a CompressedVideo, `header.stamp` of the other two.
  std::int32_t stamp_sec = 0;
  std::uint32_t stamp_nanosec = 0;
  std::string frame_id;
  // `format` of a CompressedVideo or CompressedImage, `encoding` of an FFMPEGPacket, as published.
  std::string format;
  // The codec `format` names, lowercase and trimmed: "h264", "hevc", "jpeg", ... Empty when
  // `format` is. See CodecFromFfmpegEncoding for how an FFMPEGPacket's is found.
  std::string codec;
  // The payload, in the caller's buffer: not copied, so valid only while that buffer is.
  const std::uint8_t* data = nullptr;
  std::size_t data_size = 0;

  // FFMPEGPacket only; zero and false for the other two types.
  bool has_packet_fields = false;
  std::int32_t width = 0;
  std::int32_t height = 0;
  std::uint64_t pts = 0;
  std::uint8_t flags = 0;
  bool keyframe = false;  // flags & kFfmpegPacketFlagKey
  // Set by no known publisher, and says nothing about the bytes in `data`. Read, not used.
  bool is_bigendian = false;

  std::int64_t stamp_ns() const {
    return static_cast<std::int64_t>(stamp_sec) * 1000000000LL + stamp_nanosec;
  }
};

// Reads one serialized message of `type`, encapsulation header included, from
// [bytes, bytes + size). On success fills `out` and returns true; bytes past the last field are
// ignored (an rmw may pad the payload). On failure returns false and says why in `error`, naming
// the field: truncated input, a length or count larger than what is left, a string without its
// NUL, a bool that is neither 0 nor 1, or an encapsulation other than plain CDR. Never reads
// outside the buffer.
bool ParseEncodedVideoCdr(EncodedVideoType type, const std::uint8_t* bytes, std::size_t size,
                          EncodedVideoMessage* out, std::string* error);

// The codec an FFMPEGPacket's `encoding` names. ffmpeg_image_transport 3.x writes
// "codec;av_source_pixel_format;cv_bridge_target_format;ros_encoding" (e.g. "h264;yuv420p;bgr8;
// bgr8"), so the codec is its first field. 1.x and 2.x wrote the name of the libav ENCODER there
// instead ("libx264", "h264_nvenc", "h264_vaapi", ...), so an encoder name of a known family maps
// to its codec, as ffmpeg_encoder_decoder 3.x's own decoder does for old publishers: libx264,
// libx264rgb, libopenh264 and h264_* to "h264"; libx265, libkvazaar and hevc_* to "hevc". Any
// other value comes back lowercased and trimmed, for the caller to refuse by name.
std::string CodecFromFfmpegEncoding(const std::string& encoding);

}  // namespace cognitive3d_ros
