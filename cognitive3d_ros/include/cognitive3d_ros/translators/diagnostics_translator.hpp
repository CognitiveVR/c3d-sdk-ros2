#pragma once

#include <diagnostic_msgs/msg/diagnostic_array.hpp>

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "cognitive3d_ros/translators.hpp"

namespace cognitive3d_ros {

// The `diagnostics_frames` parameter: which diagnostic statuses' events are placed at a tf frame
// rather than where the robot is. A gripper driver's fault belongs at the gripper, not at the base.
//
// Each entry is `hardware_id:<id>=<frame>`, matching a status whose `hardware_id` is exactly <id>,
// or `name:<prefix>=<frame>`, matching a status whose `name` starts with <prefix>. The frame is
// everything after the LAST `=`, so an id or prefix may hold one and a frame may not, which tf
// forbids anyway.
//
// Precedence, when several entries match one status: a `hardware_id` entry before any `name`
// entry, and among `name` entries the longest prefix. An id or a prefix given twice is refused,
// so no two entries can tie and the order they are listed in never matters.
class DiagnosticFrameRules {
 public:
  // False, with `error` naming the entry and what is wrong with it, on an entry of neither form,
  // an empty id, prefix or frame, a frame with a leading `/` or whitespace (tf2 refuses both), or
  // an id or prefix given twice. `out` is untouched then.
  static bool Parse(const std::vector<std::string>& entries, DiagnosticFrameRules* out,
                    std::string* error);

  // The frame a status is placed at, or null for none: at the robot, as without the parameter.
  const std::string* FrameFor(const std::string& hardware_id, const std::string& name) const;

  bool empty() const { return by_hardware_id_.empty() && by_name_prefix_.empty(); }
  // Every frame an entry names, once each, in the order first named.
  std::vector<std::string> frames() const;

 private:
  std::map<std::string, std::string> by_hardware_id_;
  // Longest prefix first, so the first match is the one that wins.
  std::vector<std::pair<std::string, std::string>> by_name_prefix_;
  std::vector<std::string> frames_;
};

// diagnostic_msgs/DiagnosticArray to Cognitive3D custom events, ON STATE CHANGE
// ONLY.
//
// This is the highest signal-to-bandwidth source on a robot, and also the
// easiest to ruin. /diagnostics publishes at 1 Hz with every status in every
// message, so streaming it verbatim produces thousands of identical events per
// hour and buries the three that mattered. We emit only when a named status
// changes level, which turns it into an event stream about failures rather than
// a log of everything being fine.
//
// ONE instance serves every DiagnosticArray topic on the robot, because the
// registry keys translators by TYPE and `auto_subscribe_standard_types` takes the
// type wherever it appears. A component name is unique only within its own
// publisher -- `motor_driver` at WARN on one arm and at OK on another is two
// facts, not a transition -- so the level is remembered per (topic, name).
//
// An event is placed where the robot is, unless `diagnostics_frames` names a frame for its status
// (see DiagnosticFrameRules); then it is placed at that frame's origin through the context's
// `place_at_frame`, and where the robot is when the frame cannot be placed.
class DiagnosticsTranslator : public ITranslator {
 public:
  const char* type_name() const override { return "diagnostic_msgs/msg/DiagnosticArray"; }
  void Translate(const rclcpp::SerializedMessage& message, const TranslationContext& ctx,
                 SessionRunner& runner) override;
  void Reset() override;

  static const char* LevelName(unsigned char level);

  // Set at configure. Empty, the default, places every event where the robot is.
  void set_frame_rules(DiagnosticFrameRules rules) { frame_rules_ = std::move(rules); }

 private:
  DiagnosticFrameRules frame_rules_;
  // topic to status name to last observed level.
  std::map<std::string, std::map<std::string, unsigned char>> last_level_;
};

}  // namespace cognitive3d_ros
