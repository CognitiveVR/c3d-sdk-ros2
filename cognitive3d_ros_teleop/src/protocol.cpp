#include "cognitive3d_ros_teleop/protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace cognitive3d_ros_teleop {

namespace {

std::uint32_t ReadU32(const std::uint8_t* p) {
  return static_cast<std::uint32_t>(p[0]) | static_cast<std::uint32_t>(p[1]) << 8 |
         static_cast<std::uint32_t>(p[2]) << 16 | static_cast<std::uint32_t>(p[3]) << 24;
}

float ReadF32(const std::uint8_t* p) {
  const std::uint32_t bits = ReadU32(p);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

void WriteU32(std::string* out, std::uint32_t value) {
  for (int shift = 0; shift < 32; shift += 8) out->push_back(static_cast<char>(value >> shift));
}

void WriteF32(std::string* out, float value) {
  std::uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  WriteU32(out, bits);
}

}  // namespace

bool ParseCommand(const std::uint8_t* bytes, std::size_t size, Command* out, std::string* why) {
  if (bytes == nullptr || size != kCommandSize) {
    *why = "a command is " + std::to_string(kCommandSize) + " bytes, got " + std::to_string(size);
    return false;
  }
  if (ReadU32(bytes) != kCommandMagic) {
    *why = "not a teleop command (magic)";
    return false;
  }
  if (bytes[4] != kCommandVersion) {
    *why = "command version " + std::to_string(bytes[4]) + ", this robot reads version " +
           std::to_string(kCommandVersion);
    return false;
  }
  if (bytes[6] != 0 || bytes[7] != 0) {
    *why = "reserved bytes are not zero";
    return false;
  }
  Command command;
  command.flags = bytes[5];
  command.seq = ReadU32(bytes + 8);
  command.sent_ms = ReadU32(bytes + 12);
  float* axes[] = {&command.linear_x, &command.linear_y, &command.yaw};
  for (int i = 0; i < 3; ++i) {
    const float value = ReadF32(bytes + 16 + 4 * i);
    if (!std::isfinite(value)) {
      *why = "an axis is not finite";
      return false;
    }
    *axes[i] = std::max(-1.0f, std::min(1.0f, value));
  }
  *out = command;
  return true;
}

std::string SerializeCommand(const Command& command) {
  std::string out;
  out.reserve(kCommandSize);
  WriteU32(&out, kCommandMagic);
  out.push_back(static_cast<char>(kCommandVersion));
  out.push_back(static_cast<char>(command.flags));
  out.push_back(0);
  out.push_back(0);
  WriteU32(&out, command.seq);
  WriteU32(&out, command.sent_ms);
  WriteF32(&out, command.linear_x);
  WriteF32(&out, command.linear_y);
  WriteF32(&out, command.yaw);
  return out;
}

std::string JsonString(const std::string& text) {
  std::string out = "\"";
  for (const char c : text) {
    const unsigned char u = static_cast<unsigned char>(c);
    if (c == '"' || c == '\\') {
      out.push_back('\\');
      out.push_back(c);
    } else if (u < 0x20) {
      char buffer[8];
      std::snprintf(buffer, sizeof(buffer), "\\u%04x", u);
      out += buffer;
    } else {
      out.push_back(c);
    }
  }
  out.push_back('"');
  return out;
}

}  // namespace cognitive3d_ros_teleop
