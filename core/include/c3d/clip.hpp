// Clips: named, tagged time ranges on a session, sent to the platform's clips route and shown in
// Session Replay beside the clips people make there. Session::StartClip, EndClip and RecordClip
// record them; this header is what a clip is and the rules the platform holds it to.
//
// A clip goes on the wire only once it has ended: the wire has no open clip, so a session holds a
// started one until it ends. ClipProblem holds a clip to the ingest gateway's rules, in the order
// the gateway checks them and naming the field as it does, so a clip it would refuse is refused
// when it is recorded rather than discarded later with the part that carried it.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "c3d/types.hpp"

namespace c3d {

// The gateway's limits for a clip. The platform turns at most kMaxClipsPerSession clips of a
// session into clips, and a part carries at most kMaxClipsPerPart.
constexpr std::size_t kMaxClipsPerSession = 10000;
constexpr std::size_t kMaxClipsPerPart = 10000;
constexpr std::uint64_t kMinClipDurationMilliseconds = 500;
constexpr std::uint64_t kMaxClipEndAheadMilliseconds = 24ull * 60 * 60 * 1000;
constexpr std::size_t kMaxClipIdCharacters = 64;
constexpr std::size_t kMaxClipTitleCharacters = 120;
constexpr std::size_t kMaxClipTags = 20;
constexpr std::size_t kMaxClipTagCharacters = 40;
constexpr std::size_t kMaxClipProperties = 50;
constexpr std::size_t kMaxClipPropertyKeyBytes = 128;
constexpr std::size_t kMaxClipPropertyStringBytes = 256;

// What a clip says besides its times. Every field is optional.
struct ClipDetails {
  // Unique within the session and never reused: 1 to 64 characters from A-Z a-z 0-9 . _ : -.
  // Empty, the session makes a random UUID. The platform keys the stored clip by it, so a part
  // sent again after a failure stores nothing twice.
  std::string id;
  // At most 120 characters, never only whitespace. Unset, the clip is untitled.
  std::optional<std::string> title;
  // Tag titles, the names people see in Session Replay: at most 20, each 1 to 40 characters, never
  // only whitespace and never starting or ending with it. A title the project has no tag type for
  // is stored as sent; sending one never creates a tag type.
  std::vector<std::string> tags;
  // Where the clip starts and ends, in world space: the scene's coordinates, as event and gaze
  // positions are. Unset, the clip has no position at that end.
  std::optional<Vec3> start_position;
  std::optional<Vec3> end_position;
  // At most 50. A key is 1 to 128 bytes of UTF-8, a string value at most 256. A number travels as
  // a 32-bit float. An object the clip is about (a dynamic object, a robot) goes here.
  Properties properties;
};

// One ended clip, as it goes on the wire.
struct Clip {
  std::string id;
  // Epoch wall-clock milliseconds, never ROS time. The end is at least 500 ms after the start.
  std::uint64_t start_epoch_milliseconds = 0;
  std::uint64_t end_epoch_milliseconds = 0;
  std::optional<std::string> title;
  std::vector<std::string> tags;
  std::optional<Vec3> start_position;
  std::optional<Vec3> end_position;
  Properties properties;
};

// "" for an id the gateway accepts, otherwise why not, as `id: ...`.
std::string ClipIdProblem(const std::string& id);

// "" for a clip the gateway accepts, otherwise the first rule it breaks, as `field: reason` with
// the gateway's own field names (`endMs`, `tags[3]`, `properties[2].key`, `start.y`).
// `now_epoch_milliseconds` is the clock the end is bounded by: at most 24 hours ahead of it.
std::string ClipProblem(const Clip& clip, std::uint64_t now_epoch_milliseconds);

// A random (version 4) UUID, lowercase, as a clip id.
std::string NewClipId();

}  // namespace c3d
