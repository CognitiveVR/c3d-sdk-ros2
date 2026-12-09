#include "cognitive3d_ros/encoded_video_cdr.hpp"

#include <cctype>
#include <cstdio>

namespace cognitive3d_ros {

namespace {

constexpr std::size_t kEncapsulationSize = 4;

// A bounds-checked plain-CDR reader over the bytes after the encapsulation header. Every read
// checks what is left before it moves, so a length or count from the wire can never take it past
// the end, and the first failure is kept, naming the field it happened on.
class CdrReader {
 public:
  CdrReader(const std::uint8_t* body, std::size_t size, bool little_endian)
      : body_(body), size_(size), little_endian_(little_endian) {}

  bool U8(const char* field, std::uint8_t* value) {
    if (!Need(field, 1)) return false;
    *value = body_[pos_++];
    return true;
  }

  // Fast CDR refuses a bool that is not 0 or 1, and so does this: anything else means the bytes
  // are not the type they are being read as.
  bool Bool(const char* field, bool* value) {
    std::uint8_t byte = 0;
    if (!U8(field, &byte)) return false;
    if (byte > 1) {
      char buf[96];
      std::snprintf(buf, sizeof buf, "%s: a bool of %u, not 0 or 1, at offset %zu", field,
                    static_cast<unsigned>(byte), pos_ - 1);
      return Fail(buf);
    }
    *value = byte == 1;
    return true;
  }

  bool U32(const char* field, std::uint32_t* value) {
    std::uint64_t v = 0;
    if (!Unsigned(field, 4, &v)) return false;
    *value = static_cast<std::uint32_t>(v);
    return true;
  }

  bool I32(const char* field, std::int32_t* value) {
    std::uint32_t v = 0;
    if (!U32(field, &v)) return false;
    *value = static_cast<std::int32_t>(v);
    return true;
  }

  bool U64(const char* field, std::uint64_t* value) { return Unsigned(field, 8, value); }

  // A uint32 length that counts the terminating NUL, then the characters and the NUL. Every rmw
  // writes an empty string as length 1 and a lone NUL; a length of 0 is read as empty too, as
  // Fast CDR does.
  bool String(const char* field, std::string* value) {
    std::uint32_t length = 0;
    if (!U32(field, &length)) return false;
    if (length == 0) {
      value->clear();
      return true;
    }
    if (!Need(field, length)) return false;
    if (body_[pos_ + length - 1] != 0) {
      char buf[128];
      std::snprintf(buf, sizeof buf, "%s: a string of length %u without its NUL, at offset %zu",
                    field, length, pos_);
      return Fail(buf);
    }
    value->assign(reinterpret_cast<const char*>(body_ + pos_), length - 1);
    pos_ += length;
    return true;
  }

  // A uint8[]: a uint32 count, then the bytes, returned in place.
  bool Octets(const char* field, const std::uint8_t** data, std::size_t* size) {
    std::uint32_t count = 0;
    if (!U32(field, &count)) return false;
    if (!Need(field, count)) return false;
    *data = body_ + pos_;
    *size = count;
    pos_ += count;
    return true;
  }

  const std::string& error() const { return error_; }

 private:
  bool Unsigned(const char* field, std::size_t width, std::uint64_t* value) {
    // Aligned to its own size, counted from the end of the encapsulation header. The padding is
    // part of what must be there.
    const std::size_t padding = (width - pos_ % width) % width;
    if (!Need(field, padding + width)) return false;
    pos_ += padding;
    std::uint64_t v = 0;
    for (std::size_t i = 0; i < width; ++i) {
      const std::uint64_t byte = body_[pos_ + (little_endian_ ? width - 1 - i : i)];
      v = (v << 8) | byte;
    }
    pos_ += width;
    *value = v;
    return true;
  }

  // Compares against what is left rather than adding to pos_, so a count near 2^32 cannot wrap.
  bool Need(const char* field, std::size_t n) {
    if (n <= size_ - pos_) return true;
    char buf[160];
    std::snprintf(buf, sizeof buf,
                  "%s: truncated, needs %zu bytes at offset %zu and %zu are left", field, n,
                  pos_, size_ - pos_);
    return Fail(buf);
  }

  bool Fail(const char* message) {
    error_ = message;
    return false;
  }

  const std::uint8_t* body_;
  std::size_t size_;
  std::size_t pos_ = 0;
  bool little_endian_;
  std::string error_;
};

std::string LowerTrimmed(const std::string& text) {
  std::size_t begin = 0, end = text.size();
  while (begin < end && std::isspace(static_cast<unsigned char>(text[begin]))) ++begin;
  while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1]))) --end;
  std::string out = text.substr(begin, end - begin);
  for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return out;
}

bool StartsWith(const std::string& text, const char* prefix) {
  return text.rfind(prefix, 0) == 0;
}

// std_msgs/Header and builtin_interfaces/Time open the same way: sec, nanosec.
bool ReadStamp(CdrReader* in, const char* sec_field, const char* nanosec_field,
               EncodedVideoMessage* out) {
  return in->I32(sec_field, &out->stamp_sec) && in->U32(nanosec_field, &out->stamp_nanosec);
}

bool ReadFields(EncodedVideoType type, CdrReader* in, EncodedVideoMessage* out) {
  switch (type) {
    case EncodedVideoType::kFoxgloveCompressedVideo:
      if (!ReadStamp(in, "timestamp.sec", "timestamp.nanosec", out) ||
          !in->String("frame_id", &out->frame_id) ||
          !in->Octets("data", &out->data, &out->data_size) ||
          !in->String("format", &out->format)) {
        return false;
      }
      out->codec = LowerTrimmed(out->format);
      return true;
    case EncodedVideoType::kFfmpegPacket:
      if (!ReadStamp(in, "header.stamp.sec", "header.stamp.nanosec", out) ||
          !in->String("header.frame_id", &out->frame_id) || !in->I32("width", &out->width) ||
          !in->I32("height", &out->height) || !in->String("encoding", &out->format) ||
          !in->U64("pts", &out->pts) || !in->U8("flags", &out->flags) ||
          !in->Bool("is_bigendian", &out->is_bigendian) ||
          !in->Octets("data", &out->data, &out->data_size)) {
        return false;
      }
      out->has_packet_fields = true;
      out->keyframe = (out->flags & kFfmpegPacketFlagKey) != 0;
      out->codec = CodecFromFfmpegEncoding(out->format);
      return true;
    case EncodedVideoType::kCompressedImage:
      // `format` is free text for images ("jpeg", "rgb8; jpeg compressed bgr8"), so the whole of
      // it is the codec: H.264 here is the format "h264" and nothing longer.
      if (!ReadStamp(in, "header.stamp.sec", "header.stamp.nanosec", out) ||
          !in->String("header.frame_id", &out->frame_id) ||
          !in->String("format", &out->format) ||
          !in->Octets("data", &out->data, &out->data_size)) {
        return false;
      }
      out->codec = LowerTrimmed(out->format);
      return true;
  }
  return false;
}

}  // namespace

bool EncodedVideoTypeFromName(const std::string& type_name, EncodedVideoType* type) {
  if (type_name == kFoxgloveCompressedVideoType) {
    *type = EncodedVideoType::kFoxgloveCompressedVideo;
  } else if (type_name == kFfmpegPacketType) {
    *type = EncodedVideoType::kFfmpegPacket;
  } else if (type_name == kCompressedImageType) {
    *type = EncodedVideoType::kCompressedImage;
  } else {
    return false;
  }
  return true;
}

const char* EncodedVideoTypeName(EncodedVideoType type) {
  switch (type) {
    case EncodedVideoType::kFoxgloveCompressedVideo: return kFoxgloveCompressedVideoType;
    case EncodedVideoType::kFfmpegPacket: return kFfmpegPacketType;
    case EncodedVideoType::kCompressedImage: return kCompressedImageType;
  }
  return "unknown";
}

std::string CodecFromFfmpegEncoding(const std::string& encoding) {
  const std::string codec = LowerTrimmed(encoding.substr(0, encoding.find(';')));
  if (codec == "libx264" || codec == "libx264rgb" || codec == "libopenh264" ||
      StartsWith(codec, "h264_")) {
    return "h264";
  }
  if (codec == "libx265" || codec == "libkvazaar" || StartsWith(codec, "hevc_")) return "hevc";
  return codec;
}

bool ParseEncodedVideoCdr(EncodedVideoType type, const std::uint8_t* bytes, std::size_t size,
                          EncodedVideoMessage* out, std::string* error) {
  *out = EncodedVideoMessage{};
  out->type = type;
  if (bytes == nullptr || size < kEncapsulationSize) {
    *error = "shorter than the 4-byte CDR encapsulation header (" + std::to_string(size) +
             " bytes)";
    return false;
  }
  // Bytes 0-1 are the representation identifier, 2-3 the options, which plain CDR leaves unused.
  if (bytes[0] != 0x00 || (bytes[1] != 0x00 && bytes[1] != 0x01)) {
    char buf[160];
    std::snprintf(buf, sizeof buf,
                  "CDR encapsulation 0x%02x%02x is not plain CDR (0x0000 big-endian or 0x0001 "
                  "little-endian), which every Humble and Jazzy rmw writes",
                  bytes[0], bytes[1]);
    *error = buf;
    return false;
  }
  CdrReader in(bytes + kEncapsulationSize, size - kEncapsulationSize, bytes[1] == 0x01);
  if (!ReadFields(type, &in, out)) {
    *error = std::string(EncodedVideoTypeName(type)) + ": " + in.error();
    const EncodedVideoType kept = out->type;
    *out = EncodedVideoMessage{};
    out->type = kept;
    return false;
  }
  return true;
}

}  // namespace cognitive3d_ros
