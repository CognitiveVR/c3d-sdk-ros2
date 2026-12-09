// The CDR parsers for the three encoded-video message types. sensor_msgs/CompressedImage is
// serialized by the real rmw through rclcpp::Serialization and read back. foxglove_msgs/
// CompressedVideo is too, when foxglove_msgs is installed at build time (C3D_HAVE_FOXGLOVE_MSGS).
// ffmpeg_image_transport_msgs/FFMPEGPacket is read from golden bytes written out by hand from its
// .msg, in both byte orders, so this test needs no ffmpeg_image_transport_msgs (the test images
// carry it for the capture tier's publisher only). A small CDR writer builds
// everything else; it is itself checked against the rmw's bytes first, so a case it builds is a
// case the wire can carry.
//
// This binary is built with AddressSanitizer, and every input sits in a buffer of exactly its own
// size, so a read past the end fails the run rather than reading a neighbour.
#include <gtest/gtest.h>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#ifdef C3D_HAVE_FOXGLOVE_MSGS
#include <foxglove_msgs/msg/compressed_video.hpp>
#endif

#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "cognitive3d_ros/encoded_video_cdr.hpp"

using namespace cognitive3d_ros;

namespace {

using Bytes = std::vector<std::uint8_t>;

// Plain CDR, as the rmw writes it: the encapsulation header, then each field aligned to its own
// size counted from the end of that header.
class CdrWriter {
 public:
  explicit CdrWriter(bool little_endian) : little_(little_endian) {
    out_ = {0x00, static_cast<std::uint8_t>(little_ ? 0x01 : 0x00), 0x00, 0x00};
  }
  CdrWriter& U8(std::uint8_t v) {
    out_.push_back(v);
    return *this;
  }
  CdrWriter& U32(std::uint32_t v) { return Unsigned(v, 4); }
  CdrWriter& I32(std::int32_t v) { return Unsigned(static_cast<std::uint32_t>(v), 4); }
  CdrWriter& U64(std::uint64_t v) { return Unsigned(v, 8); }
  CdrWriter& String(const std::string& s) {
    U32(static_cast<std::uint32_t>(s.size() + 1));
    out_.insert(out_.end(), s.begin(), s.end());
    out_.push_back(0);
    return *this;
  }
  CdrWriter& Octets(const Bytes& data) {
    U32(static_cast<std::uint32_t>(data.size()));
    out_.insert(out_.end(), data.begin(), data.end());
    return *this;
  }
  Bytes bytes() const { return out_; }
  // Which bytes are alignment padding: their value carries nothing, and an rmw need not zero it.
  const std::vector<bool>& padding() const { return padding_; }

 private:
  CdrWriter& Unsigned(std::uint64_t v, std::size_t width) {
    while ((out_.size() - 4) % width != 0) {
      out_.push_back(0);
      padding_.resize(out_.size(), false);
      padding_.back() = true;
    }
    for (std::size_t i = 0; i < width; ++i) {
      const std::size_t shift = 8 * (little_ ? i : width - 1 - i);
      out_.push_back(static_cast<std::uint8_t>(v >> shift));
    }
    return *this;
  }
  bool little_;
  Bytes out_;
  std::vector<bool> padding_;
};

struct Fields {
  std::int32_t sec = 1700000000;
  std::uint32_t nanosec = 500000000;
  std::string frame_id = "cam";
  std::string format = "h264";
  Bytes data = {0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84};
  // FFMPEGPacket only.
  std::int32_t width = 640, height = 480;
  std::uint64_t pts = 0x0102030405060708ULL;
  std::uint8_t flags = 1;
  std::uint8_t is_bigendian = 0;
};

CdrWriter Writer(EncodedVideoType type, const Fields& f, bool little_endian) {
  CdrWriter w(little_endian);
  w.I32(f.sec).U32(f.nanosec).String(f.frame_id);
  switch (type) {
    case EncodedVideoType::kFoxgloveCompressedVideo:
      w.Octets(f.data).String(f.format);
      break;
    case EncodedVideoType::kFfmpegPacket:
      w.I32(f.width).I32(f.height).String(f.format).U64(f.pts).U8(f.flags).U8(f.is_bigendian);
      w.Octets(f.data);
      break;
    case EncodedVideoType::kCompressedImage:
      w.String(f.format).Octets(f.data);
      break;
  }
  return w;
}

Bytes Write(EncodedVideoType type, const Fields& f, bool little_endian) {
  return Writer(type, f, little_endian).bytes();
}

// The rmw's bytes against the writer's, field for field: the options bytes (2-3) and alignment
// padding are not compared, since neither carries a value and an rmw may leave them unset. An rmw
// may also pad the end of the payload; nothing more may follow.
::testing::AssertionResult SameFields(const Bytes& rmw, const CdrWriter& w) {
  const Bytes ours = w.bytes();
  if (rmw.size() < ours.size() || rmw.size() - ours.size() >= 4) {
    return ::testing::AssertionFailure()
           << "the rmw wrote " << rmw.size() << " bytes, the writer " << ours.size();
  }
  for (std::size_t i = 0; i < ours.size(); ++i) {
    if (i == 2 || i == 3 || (i < w.padding().size() && w.padding()[i])) continue;
    if (rmw[i] != ours[i]) {
      return ::testing::AssertionFailure()
             << "byte " << i << ": the rmw wrote " << int(rmw[i]) << ", the writer "
             << int(ours[i]);
    }
  }
  return ::testing::AssertionSuccess();
}

// Parses a copy of `bytes` in a heap buffer of exactly its size, for AddressSanitizer to guard.
// The data view points into that copy, so it is checked here and then dropped.
bool Parse(EncodedVideoType type, const Bytes& bytes, EncodedVideoMessage* out,
           std::string* error, Bytes* data = nullptr) {
  std::unique_ptr<std::uint8_t[]> exact(new std::uint8_t[bytes.size() == 0 ? 1 : bytes.size()]);
  if (!bytes.empty()) std::memcpy(exact.get(), bytes.data(), bytes.size());
  const bool ok = ParseEncodedVideoCdr(type, bytes.empty() ? nullptr : exact.get(), bytes.size(),
                                       out, error);
  if (ok) {
    EXPECT_TRUE(out->data_size == 0 ||
                (out->data >= exact.get() &&
                 out->data + out->data_size <= exact.get() + bytes.size()))
        << "the data view is not inside the parsed buffer";
    if (data) data->assign(out->data, out->data + out->data_size);
  }
  out->data = nullptr;
  return ok;
}

// The example: a GenericSubscription hands its callback a SerializedMessage, and this is all it
// takes to read one. `out.data` points into `serialized`'s buffer.
bool ParseSerialized(EncodedVideoType type, const rclcpp::SerializedMessage& serialized,
                     EncodedVideoMessage* out, std::string* error) {
  const rcl_serialized_message_t& raw = serialized.get_rcl_serialized_message();
  return ParseEncodedVideoCdr(type, raw.buffer, raw.buffer_length, out, error);
}

Bytes BytesOf(const rclcpp::SerializedMessage& serialized) {
  const rcl_serialized_message_t& raw = serialized.get_rcl_serialized_message();
  return Bytes(raw.buffer, raw.buffer + raw.buffer_length);
}

sensor_msgs::msg::CompressedImage Image(const Fields& f) {
  sensor_msgs::msg::CompressedImage msg;
  msg.header.stamp.sec = f.sec;
  msg.header.stamp.nanosec = f.nanosec;
  msg.header.frame_id = f.frame_id;
  msg.format = f.format;
  msg.data = f.data;
  return msg;
}

Bytes Pattern(std::size_t n) {
  Bytes out(n);
  for (std::size_t i = 0; i < n; ++i) out[i] = static_cast<std::uint8_t>(i * 7 + 3);
  return out;
}

// Lengths of frame_id and format that land every following field on each alignment.
std::vector<Fields> Variety() {
  std::vector<Fields> out;
  out.push_back(Fields{});
  for (const char* id : {"", "a", "ab", "abc", "abcd", "camera_optical_frame"}) {
    Fields f;
    f.frame_id = id;
    out.push_back(f);
  }
  Fields empty;
  empty.format = "";
  empty.data.clear();
  out.push_back(empty);
  Fields large;
  large.sec = -3;
  large.nanosec = 999999999;
  large.data = Pattern(300001);
  out.push_back(large);
  return out;
}

void ExpectFields(const EncodedVideoMessage& m, const Fields& f, const Bytes& data) {
  EXPECT_EQ(m.stamp_sec, f.sec);
  EXPECT_EQ(m.stamp_nanosec, f.nanosec);
  EXPECT_EQ(m.frame_id, f.frame_id);
  EXPECT_EQ(m.format, f.format);
  EXPECT_EQ(data, f.data);
}

}  // namespace

// --- the writer against the rmw ----------------------------------------------------------------

// The rmw's own bytes, field for field, so the writer's cases below are real wire shapes.
TEST(EncodedVideoCdr, WriterMatchesTheRmwForCompressedImage) {
  rclcpp::Serialization<sensor_msgs::msg::CompressedImage> serialization;
  for (const Fields& f : Variety()) {
    rclcpp::SerializedMessage serialized;
    const auto msg = Image(f);
    serialization.serialize_message(&msg, &serialized);
    const Bytes rmw = BytesOf(serialized);
    // The host is little-endian, and the rmw writes in its own order.
    EXPECT_TRUE(SameFields(rmw, Writer(EncodedVideoType::kCompressedImage, f, true)))
        << "frame_id '" << f.frame_id << "'";
  }
}

// --- sensor_msgs/CompressedImage ---------------------------------------------------------------

TEST(EncodedVideoCdr, CompressedImageRoundTripsThroughTheRmw) {
  rclcpp::Serialization<sensor_msgs::msg::CompressedImage> serialization;
  for (const Fields& f : Variety()) {
    rclcpp::SerializedMessage serialized;
    const auto msg = Image(f);
    serialization.serialize_message(&msg, &serialized);
    EncodedVideoMessage m;
    std::string error;
    Bytes data;
    ASSERT_TRUE(Parse(EncodedVideoType::kCompressedImage, BytesOf(serialized), &m, &error, &data))
        << error;
    EXPECT_EQ(m.type, EncodedVideoType::kCompressedImage);
    ExpectFields(m, f, data);
    EXPECT_EQ(m.codec, f.format);
    EXPECT_FALSE(m.has_packet_fields);
    EXPECT_EQ(m.stamp_ns(), static_cast<std::int64_t>(f.sec) * 1000000000LL + f.nanosec);
  }
}

// The example above, on a message the rmw serialized: the view is into the message's own buffer,
// not a copy.
TEST(EncodedVideoCdr, ASerializedMessageIsReadInPlace) {
  Fields f;
  f.data = Pattern(4096);
  rclcpp::Serialization<sensor_msgs::msg::CompressedImage> serialization;
  rclcpp::SerializedMessage serialized;
  const auto msg = Image(f);
  serialization.serialize_message(&msg, &serialized);

  EncodedVideoMessage m;
  std::string error;
  ASSERT_TRUE(ParseSerialized(EncodedVideoType::kCompressedImage, serialized, &m, &error))
      << error;
  const rcl_serialized_message_t& raw = serialized.get_rcl_serialized_message();
  EXPECT_GE(m.data, raw.buffer);
  EXPECT_LE(m.data + m.data_size, raw.buffer + raw.buffer_length);
  EXPECT_EQ(Bytes(m.data, m.data + m.data_size), f.data);
  EXPECT_EQ(m.codec, "h264");
}

TEST(EncodedVideoCdr, CompressedImageReadsBigEndian) {
  for (const Fields& f : Variety()) {
    EncodedVideoMessage m;
    std::string error;
    Bytes data;
    ASSERT_TRUE(Parse(EncodedVideoType::kCompressedImage,
                      Write(EncodedVideoType::kCompressedImage, f, false), &m, &error, &data))
        << error;
    ExpectFields(m, f, data);
  }
}

// An image format is free text, so only the whole of it, trimmed and lowercased, is the codec.
TEST(EncodedVideoCdr, CompressedImageCodecIsTheWholeFormat) {
  for (const auto& [format, codec] : std::vector<std::pair<std::string, std::string>>{
           {"h264", "h264"}, {" H264 ", "h264"}, {"jpeg", "jpeg"},
           {"rgb8; jpeg compressed bgr8", "rgb8; jpeg compressed bgr8"}}) {
    Fields f;
    f.format = format;
    EncodedVideoMessage m;
    std::string error;
    ASSERT_TRUE(Parse(EncodedVideoType::kCompressedImage,
                      Write(EncodedVideoType::kCompressedImage, f, true), &m, &error))
        << error;
    EXPECT_EQ(m.codec, codec) << format;
  }
}

// --- foxglove_msgs/CompressedVideo -------------------------------------------------------------

#ifdef C3D_HAVE_FOXGLOVE_MSGS
TEST(EncodedVideoCdr, FoxgloveCompressedVideoRoundTripsThroughTheRmw) {
  rclcpp::Serialization<foxglove_msgs::msg::CompressedVideo> serialization;
  for (const Fields& f : Variety()) {
    foxglove_msgs::msg::CompressedVideo msg;
    msg.timestamp.sec = f.sec;
    msg.timestamp.nanosec = f.nanosec;
    msg.frame_id = f.frame_id;
    msg.data = f.data;
    msg.format = f.format;
    rclcpp::SerializedMessage serialized;
    serialization.serialize_message(&msg, &serialized);
    const Bytes rmw = BytesOf(serialized);

    EncodedVideoMessage m;
    std::string error;
    Bytes data;
    ASSERT_TRUE(Parse(EncodedVideoType::kFoxgloveCompressedVideo, rmw, &m, &error, &data))
        << error;
    ExpectFields(m, f, data);
    EXPECT_EQ(m.codec, f.format);
    // And the writer agrees with the rmw on this type as well.
    EXPECT_TRUE(SameFields(rmw, Writer(EncodedVideoType::kFoxgloveCompressedVideo, f, true)))
        << "frame_id '" << f.frame_id << "'";
  }
}
#else
TEST(EncodedVideoCdr, FoxgloveCompressedVideoRoundTripsThroughTheRmw) {
  GTEST_SKIP() << "foxglove_msgs was not found at build time";
}
#endif

TEST(EncodedVideoCdr, FoxgloveCompressedVideoReadsBothByteOrders) {
  for (bool little : {true, false}) {
    for (const Fields& f : Variety()) {
      EncodedVideoMessage m;
      std::string error;
      Bytes data;
      ASSERT_TRUE(Parse(EncodedVideoType::kFoxgloveCompressedVideo,
                        Write(EncodedVideoType::kFoxgloveCompressedVideo, f, little), &m, &error,
                        &data))
          << error;
      ExpectFields(m, f, data);
      EXPECT_FALSE(m.has_packet_fields);
    }
  }
}

// --- ffmpeg_image_transport_msgs/FFMPEGPacket --------------------------------------------------

namespace {

void Append(Bytes* out, std::initializer_list<int> bytes) {
  for (int b : bytes) out->push_back(static_cast<std::uint8_t>(b));
}
void Append(Bytes* out, const char* text) {
  out->insert(out->end(), text, text + std::strlen(text) + 1);  // with its NUL
}

// Written out by hand from FFMPEGPacket.msg, offsets counted after the encapsulation header:
// std_msgs/Header header (stamp.sec int32 @0, stamp.nanosec uint32 @4, frame_id "cam" @8),
// int32 width @16, int32 height @20, string encoding @24 (23 bytes with its NUL, to 51),
// uint64 pts @56 after 5 bytes of padding, uint8 flags @64, bool is_bigendian @65,
// uint8[] data @68 after 2 bytes of padding (count, then 6 bytes from @72).
Bytes GoldenFfmpegPacket(bool little) {
  Bytes b;
  if (little) {
    Append(&b, {0x00, 0x01, 0x00, 0x00});              // CDR_LE, no options
    Append(&b, {0x00, 0xF1, 0x53, 0x65});              // stamp.sec 1700000000
    Append(&b, {0x00, 0x65, 0xCD, 0x1D});              // stamp.nanosec 500000000
    Append(&b, {0x04, 0x00, 0x00, 0x00});              // frame_id length 4
    Append(&b, "cam");
    Append(&b, {0x80, 0x02, 0x00, 0x00});              // width 640
    Append(&b, {0xE0, 0x01, 0x00, 0x00});              // height 480
    Append(&b, {0x17, 0x00, 0x00, 0x00});              // encoding length 23
    Append(&b, "h264;yuv420p;bgr8;bgr8");
    Append(&b, {0x00, 0x00, 0x00, 0x00, 0x00});        // to 8-byte alignment
    Append(&b, {0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01});  // pts
    Append(&b, {0x01, 0x00, 0x00, 0x00});              // flags KEY, is_bigendian false, padding
    Append(&b, {0x06, 0x00, 0x00, 0x00});              // data count 6
  } else {
    Append(&b, {0x00, 0x00, 0x00, 0x00});              // CDR_BE, no options
    Append(&b, {0x65, 0x53, 0xF1, 0x00});
    Append(&b, {0x1D, 0xCD, 0x65, 0x00});
    Append(&b, {0x00, 0x00, 0x00, 0x04});
    Append(&b, "cam");
    Append(&b, {0x00, 0x00, 0x02, 0x80});
    Append(&b, {0x00, 0x00, 0x01, 0xE0});
    Append(&b, {0x00, 0x00, 0x00, 0x17});
    Append(&b, "h264;yuv420p;bgr8;bgr8");
    Append(&b, {0x00, 0x00, 0x00, 0x00, 0x00});
    Append(&b, {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08});
    Append(&b, {0x01, 0x00, 0x00, 0x00});
    Append(&b, {0x00, 0x00, 0x00, 0x06});
  }
  Append(&b, {0x00, 0x00, 0x00, 0x01, 0x65, 0x88});  // the payload: an IDR slice's start
  return b;
}

}  // namespace

TEST(EncodedVideoCdr, FfmpegPacketGoldenBytesInBothByteOrders) {
  for (bool little : {true, false}) {
    const Bytes golden = GoldenFfmpegPacket(little);
    ASSERT_EQ(golden.size(), 4u + 78u);
    EncodedVideoMessage m;
    std::string error;
    Bytes data;
    ASSERT_TRUE(Parse(EncodedVideoType::kFfmpegPacket, golden, &m, &error, &data)) << error;
    EXPECT_EQ(m.type, EncodedVideoType::kFfmpegPacket);
    EXPECT_EQ(m.stamp_sec, 1700000000);
    EXPECT_EQ(m.stamp_nanosec, 500000000u);
    EXPECT_EQ(m.frame_id, "cam");
    EXPECT_TRUE(m.has_packet_fields);
    EXPECT_EQ(m.width, 640);
    EXPECT_EQ(m.height, 480);
    EXPECT_EQ(m.format, "h264;yuv420p;bgr8;bgr8");
    EXPECT_EQ(m.codec, "h264");
    EXPECT_EQ(m.pts, 0x0102030405060708ULL);
    EXPECT_EQ(m.flags, 1u);
    EXPECT_TRUE(m.keyframe);
    EXPECT_FALSE(m.is_bigendian);
    EXPECT_EQ(data, (Bytes{0x00, 0x00, 0x00, 0x01, 0x65, 0x88}));

    // The writer builds the same bytes, so the cases it builds below are this layout.
    Fields f;
    f.format = "h264;yuv420p;bgr8;bgr8";
    f.data = data;
    EXPECT_EQ(Write(EncodedVideoType::kFfmpegPacket, f, little), golden);
  }
}

TEST(EncodedVideoCdr, FfmpegPacketFieldsAcrossAlignments) {
  for (bool little : {true, false}) {
    for (Fields f : Variety()) {
      f.width = -1;
      f.height = 1 << 20;
      f.pts = 0xFFFFFFFFFFFFFFFEULL;
      f.flags = 0x06;  // not KEY
      f.is_bigendian = 1;
      EncodedVideoMessage m;
      std::string error;
      Bytes data;
      ASSERT_TRUE(Parse(EncodedVideoType::kFfmpegPacket,
                        Write(EncodedVideoType::kFfmpegPacket, f, little), &m, &error, &data))
          << error;
      ExpectFields(m, f, data);
      EXPECT_EQ(m.width, -1);
      EXPECT_EQ(m.height, 1 << 20);
      EXPECT_EQ(m.pts, 0xFFFFFFFFFFFFFFFEULL);
      EXPECT_EQ(m.flags, 0x06);
      EXPECT_FALSE(m.keyframe);
      EXPECT_TRUE(m.is_bigendian);
    }
  }
}

// 3.x puts the codec first; 1.x and 2.x put the libav encoder's name there.
TEST(EncodedVideoCdr, FfmpegEncodingNamesItsCodec) {
  for (const auto& [encoding, codec] : std::vector<std::pair<std::string, std::string>>{
           {"h264;yuv420p;bgr8;bgr8", "h264"}, {"h264", "h264"}, {" H264 ;nv12", "h264"},
           {"hevc;yuv420p;bgr8;bgr8", "hevc"}, {"libx264", "h264"}, {"libx264rgb", "h264"},
           {"libopenh264", "h264"}, {"h264_nvenc", "h264"}, {"h264_vaapi", "h264"},
           {"h264_nvmpi", "h264"}, {"h264_qsv", "h264"}, {"h264_v4l2m2m", "h264"},
           {"libx265", "hevc"}, {"hevc_nvenc", "hevc"}, {"libvpx-vp9", "libvpx-vp9"},
           {"av1;yuv420p", "av1"}, {"", ""}, {";yuv420p", ""}}) {
    EXPECT_EQ(CodecFromFfmpegEncoding(encoding), codec) << "'" << encoding << "'";
  }
  Fields f;
  f.format = "libx264";
  EncodedVideoMessage m;
  std::string error;
  ASSERT_TRUE(Parse(EncodedVideoType::kFfmpegPacket,
                    Write(EncodedVideoType::kFfmpegPacket, f, true), &m, &error))
      << error;
  EXPECT_EQ(m.format, "libx264");
  EXPECT_EQ(m.codec, "h264");
}

// --- type names --------------------------------------------------------------------------------

TEST(EncodedVideoCdr, TypeNames) {
  for (EncodedVideoType type :
       {EncodedVideoType::kFoxgloveCompressedVideo, EncodedVideoType::kFfmpegPacket,
        EncodedVideoType::kCompressedImage}) {
    EncodedVideoType back = EncodedVideoType::kCompressedImage;
    ASSERT_TRUE(EncodedVideoTypeFromName(EncodedVideoTypeName(type), &back));
    EXPECT_EQ(back, type);
  }
  EncodedVideoType unused;
  EXPECT_FALSE(EncodedVideoTypeFromName("sensor_msgs/msg/Image", &unused));
  EXPECT_FALSE(EncodedVideoTypeFromName("foxglove_msgs/CompressedVideo", &unused));
  EXPECT_STREQ(kFfmpegPacketType, "ffmpeg_image_transport_msgs/msg/FFMPEGPacket");
}

// --- malformed input ---------------------------------------------------------------------------

namespace {

const EncodedVideoType kAllTypes[] = {EncodedVideoType::kFoxgloveCompressedVideo,
                                      EncodedVideoType::kFfmpegPacket,
                                      EncodedVideoType::kCompressedImage};

std::string Refusal(EncodedVideoType type, const Bytes& bytes) {
  EncodedVideoMessage m;
  std::string error;
  EXPECT_FALSE(Parse(type, bytes, &m, &error));
  EXPECT_FALSE(error.empty());
  EXPECT_EQ(m.data_size, 0u);
  EXPECT_TRUE(m.frame_id.empty());
  return error;
}

// Overwrites the uint32 at `offset` (counted from the start, header included).
void Poke32(Bytes* b, std::size_t offset, std::uint32_t v, bool little) {
  for (std::size_t i = 0; i < 4; ++i) {
    (*b)[offset + i] = static_cast<std::uint8_t>(v >> (8 * (little ? i : 3 - i)));
  }
}

}  // namespace

TEST(EncodedVideoCdr, RefusesWhatIsShorterThanTheHeader) {
  for (EncodedVideoType type : kAllTypes) {
    EXPECT_NE(Refusal(type, {}).find("encapsulation header"), std::string::npos);
    EXPECT_NE(Refusal(type, {0x00, 0x01, 0x00}).find("encapsulation header"), std::string::npos);
    EncodedVideoMessage m;
    std::string error;
    EXPECT_FALSE(ParseEncodedVideoCdr(type, nullptr, 100, &m, &error));
  }
}

// XCDR2 (0x0006, 0x0007 and the delimited and parameter-list kinds), PL_CDR (0x0002, 0x0003) and
// anything else is refused by its value: none of them is laid out the way plain CDR is.
TEST(EncodedVideoCdr, RefusesEncapsulationsOtherThanPlainCdr) {
  for (const auto& id : std::vector<std::pair<int, int>>{
           {0x00, 0x02}, {0x00, 0x03}, {0x00, 0x06}, {0x00, 0x07}, {0x00, 0x0a}, {0x00, 0x0b},
           {0x01, 0x00}, {0x01, 0x01}, {0xff, 0xff}}) {
    for (EncodedVideoType type : kAllTypes) {
      Bytes b = Write(type, Fields{}, true);
      b[0] = static_cast<std::uint8_t>(id.first);
      b[1] = static_cast<std::uint8_t>(id.second);
      const std::string error = Refusal(type, b);
      EXPECT_NE(error.find("not plain CDR"), std::string::npos) << error;
    }
  }
  // The options bytes are not read.
  Bytes b = Write(EncodedVideoType::kCompressedImage, Fields{}, true);
  b[2] = 0x12;
  b[3] = 0x03;
  EncodedVideoMessage m;
  std::string error;
  EXPECT_TRUE(Parse(EncodedVideoType::kCompressedImage, b, &m, &error)) << error;
}

// Every strict prefix of a good message is refused as truncated, in both byte orders.
TEST(EncodedVideoCdr, RefusesEveryTruncation) {
  for (bool little : {true, false}) {
    for (EncodedVideoType type : kAllTypes) {
      Fields f;
      f.frame_id = "ab";  // padding before width and the uint64
      const Bytes full = Write(type, f, little);
      for (std::size_t n = 4; n < full.size(); ++n) {
        const std::string error = Refusal(type, Bytes(full.begin(), full.begin() + n));
        EXPECT_NE(error.find("truncated"), std::string::npos) << n << ": " << error;
        EXPECT_NE(error.find(EncodedVideoTypeName(type)), std::string::npos) << error;
      }
    }
  }
}

TEST(EncodedVideoCdr, RefusesLengthsLargerThanTheBuffer) {
  for (bool little : {true, false}) {
    // CompressedImage, offsets from the start: header.frame_id's length @12, format's @20,
    // data's count @32 after 3 bytes of padding, data from @36 (with "cam" and "h264").
    const Bytes good = Write(EncodedVideoType::kCompressedImage, Fields{}, little);
    const std::size_t left_after_count = good.size() - 36;
    for (const auto& [offset, value, field] :
         std::vector<std::tuple<std::size_t, std::uint32_t, std::string>>{
             {12, 0xFFFFFFFFu, "header.frame_id"},
             {12, 0x80000000u, "header.frame_id"},
             {20, 0xFFFFFFFFu, "format"},
             {32, 0xFFFFFFFFu, "data"},
             {32, 0xFFFFFFFCu, "data"},
             {32, static_cast<std::uint32_t>(left_after_count + 1), "data"}}) {
      Bytes b = good;
      Poke32(&b, offset, value, little);
      const std::string error = Refusal(EncodedVideoType::kCompressedImage, b);
      EXPECT_NE(error.find(field + ": truncated"), std::string::npos) << error;
    }
    // A count that fits exactly is read, and a smaller one leaves bytes after it, which are
    // ignored.
    Bytes b = good;
    EncodedVideoMessage m;
    std::string error;
    Bytes data;
    Poke32(&b, 32, static_cast<std::uint32_t>(left_after_count - 2), little);
    ASSERT_TRUE(Parse(EncodedVideoType::kCompressedImage, b, &m, &error, &data)) << error;
    EXPECT_EQ(data.size(), left_after_count - 2);
  }
}

TEST(EncodedVideoCdr, RefusesAStringWithoutItsNul) {
  Bytes b = Write(EncodedVideoType::kFoxgloveCompressedVideo, Fields{}, true);
  // frame_id's length at 12..15, then "cam" and its NUL at 16..19.
  ASSERT_EQ(b[19], 0x00);
  b[19] = 'x';
  const std::string error = Refusal(EncodedVideoType::kFoxgloveCompressedVideo, b);
  EXPECT_NE(error.find("frame_id: a string of length 4 without its NUL"), std::string::npos)
      << error;
}

TEST(EncodedVideoCdr, ReadsAZeroLengthStringAsEmpty) {
  // frame_id written as length 0 and no bytes, which no rmw writes and Fast CDR still reads.
  CdrWriter w(true);
  w.I32(1).U32(2).U32(0).String("h264").Octets({0x00, 0x00, 0x01});
  EncodedVideoMessage m;
  std::string error;
  ASSERT_TRUE(Parse(EncodedVideoType::kCompressedImage, w.bytes(), &m, &error)) << error;
  EXPECT_EQ(m.frame_id, "");
  EXPECT_EQ(m.format, "h264");
  EXPECT_EQ(m.data_size, 3u);
}

TEST(EncodedVideoCdr, RefusesABoolThatIsNeitherZeroNorOne) {
  for (bool little : {true, false}) {
    Bytes b = GoldenFfmpegPacket(little);
    b[4 + 65] = 0x02;
    const std::string error = Refusal(EncodedVideoType::kFfmpegPacket, b);
    EXPECT_NE(error.find("is_bigendian: a bool of 2"), std::string::npos) << error;
  }
}

// One type's bytes read as another's: refused, never misread into a plausible message.
TEST(EncodedVideoCdr, RefusesAnotherTypesBytes) {
  Fields f;
  f.data = Pattern(1000);
  const Bytes video = Write(EncodedVideoType::kFoxgloveCompressedVideo, f, true);
  // CompressedImage reads data's count as format's length, finds no NUL where it would be.
  Refusal(EncodedVideoType::kCompressedImage, video);
  Refusal(EncodedVideoType::kFfmpegPacket, video);
}

TEST(EncodedVideoCdr, TrailingBytesAreIgnored) {
  for (EncodedVideoType type : kAllTypes) {
    Bytes b = Write(type, Fields{}, true);
    b.insert(b.end(), {0x00, 0x00, 0x00});
    EncodedVideoMessage m;
    std::string error;
    Bytes data;
    ASSERT_TRUE(Parse(type, b, &m, &error, &data)) << error;
    EXPECT_EQ(data, Fields{}.data);
  }
}
