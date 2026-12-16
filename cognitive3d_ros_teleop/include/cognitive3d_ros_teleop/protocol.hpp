// What crosses the teleop link, and nothing about how it is carried. ROS-free and transport-free,
// so both ends can be checked on bytes alone. The operator's side of this file is
// `console/app/teleop/protocol.js` in Fovea: change them together.
//
// Three things cross:
//
//   commands   operator to robot, a lossy packet on kCommandTopic, about 20 a second. Lossy on
//              purpose: a command is only worth acting on while it is fresh, and a retransmitted
//              one arrives after the command that replaced it.
//   status     robot to everyone in the room, a lossy JSON packet on kStatusTopic.
//   requests   operator to robot, reliable calls by name: take the lease, give it back, stop.
//
// A command carries no speed. Its axes are fractions of the robot's own limits, in [-1, 1], so the
// fastest an operator can ask for is whatever the robot's params file allows, and an operator's
// client cannot raise it.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace cognitive3d_ros_teleop {

constexpr const char* kCommandTopic = "c3d.teleop.cmd";
constexpr const char* kStatusTopic = "c3d.teleop.status";
constexpr const char* kAcquireMethod = "c3d.teleop.acquire";
constexpr const char* kReleaseMethod = "c3d.teleop.release";
constexpr const char* kStopMethod = "c3d.teleop.stop";
// The name the robot's camera is published under.
constexpr const char* kCameraTrack = "camera";

constexpr std::uint32_t kCommandMagic = 0x43543343;  // "C3TC" as the bytes are sent
constexpr std::uint8_t kCommandVersion = 1;
constexpr std::size_t kCommandSize = 28;
// The operator's input device is live: a key is down, a stick is held. Clear, the axes are read
// as zero whatever they say.
constexpr std::uint8_t kCommandFlagEnable = 0x1;

// Little-endian on the wire, in this order, with no padding:
//   u32 magic, u8 version, u8 flags, u16 reserved (zero), u32 seq, u32 sent_ms,
//   f32 linear_x, f32 linear_y, f32 yaw
struct Command {
  std::uint8_t flags = 0;
  // Counts up by one per command from an operator's client; wraps.
  std::uint32_t seq = 0;
  // The operator's own monotonic clock, milliseconds; wraps. Compared only with itself.
  std::uint32_t sent_ms = 0;
  // Fractions of the robot's limits: forward, left, counter-clockwise are positive (REP 103).
  float linear_x = 0.0f;
  float linear_y = 0.0f;
  float yaw = 0.0f;

  bool enabled() const { return (flags & kCommandFlagEnable) != 0; }
};

// Reads one command. False, with why, for anything that is not exactly one: a wrong size, magic or
// version, a reserved field that is not zero, or an axis that is not finite. An axis outside
// [-1, 1] is clamped, not refused.
bool ParseCommand(const std::uint8_t* bytes, std::size_t size, Command* out, std::string* why);
std::string SerializeCommand(const Command& command);

// `text` as a JSON string, quotes included.
std::string JsonString(const std::string& text);

}  // namespace cognitive3d_ros_teleop
