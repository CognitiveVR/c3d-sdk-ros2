#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

#include <map>
#include <memory>
#include <string>

#include "cognitive3d_ros/translators.hpp"

namespace cognitive3d_ros {

// What the two velocity-command translators share for a session: the series each command topic
// records under, and each topic's rate gate.
//
// The registry keys translators by TYPE, and a command arrives as either of two: `Twist`, and
// `TwistStamped` where Nav2 runs with `enable_stamped_cmd_vel`. A robot's command chain is several
// topics -- a planner's output, a smoother's, a teleop's, the one the base obeys -- and nothing
// makes them one type. Held per translator, each type's first topic would claim the bare `cmd.`
// names and the two would interleave on one series, which describes neither. So all of it is
// keyed by topic and shared by both.
class CommandTopics {
 public:
  // The sensor-series prefix `topic` records under, chosen the first time it is asked for. The
  // FIRST command topic a session records keeps the bare `cmd.` names, so a robot with one command
  // topic records unqualified series; every further topic is qualified by its own name.
  const std::string& PrefixFor(const std::string& topic);
  // Whether a message on `topic` arriving at `gate_time` is recorded: it passes that topic's own
  // rate gate, or it is a stop -- a command of zero -- and the last one recorded on the topic was
  // a command to move. A gate shared between topics would let a fast planner starve the command
  // the base obeys.
  //
  // The stop is let through because it is usually the LAST message: a publisher faster than the
  // gate that ends on one zero has it land inside a gate period as often as not, and the series
  // then ends on a speed the robot was no longer told to hold. It adds at most one sample for each
  // recorded command to move.
  bool Accept(const std::string& topic, double gate_time, double rate_hz, bool stop);
  // Whether `topic` records its linear y: from the first command on it whose y is not zero, and
  // for the rest of the session. A base that cannot move sideways is commanded a y of exactly
  // zero for ever, and a series of zeros beside every command topic would say nothing.
  bool Sideways(const std::string& topic, double linear_y);
  void Reset();

  static std::string SeriesPrefix(const std::string& topic, bool first_seen);

 private:
  struct Gate {
    RateGate rate;
    bool moving = false;
    bool sideways = false;
  };
  std::map<std::string, std::string> prefixes_;
  std::map<std::string, Gate> gates_;
};

// geometry_msgs/Twist to the commanded speed and the commanded yaw rate: the two that
// `odom.speed` and `odom.yaw_rate` record as achieved.
//
// The speed is the command's magnitude in the plane, so a reversing or strafing command is a
// speed and not a negative one; the yaw rate keeps its sign, as `odom.yaw_rate` does. `odom.speed`
// is the magnitude in all three axes, so the two differ wherever odometry reports vertical speed.
//
// The direction is recorded beside the speed, not in it: the command's linear x, signed, and its
// linear y once the topic has commanded one. A speed alone cannot tell a base told to back away
// from one told to advance.
//
// A command topic is silent whenever nothing is commanding, and a translator sees only what
// arrives: it records a stop that is published, and no zero for a topic that merely stops.
class TwistTranslator : public ITranslator {
 public:
  explicit TwistTranslator(
      std::shared_ptr<CommandTopics> topics = std::make_shared<CommandTopics>())
      : topics_(std::move(topics)) {}
  const char* type_name() const override { return "geometry_msgs/msg/Twist"; }
  void Translate(const rclcpp::SerializedMessage& message, const TranslationContext& ctx,
                 SessionRunner& runner) override;
  void Reset() override { topics_->Reset(); }

 private:
  std::shared_ptr<CommandTopics> topics_;
};

// geometry_msgs/TwistStamped, recorded exactly as a Twist is. The stamp is not read: the node
// places every sample by its own clock rule.
class TwistStampedTranslator : public ITranslator {
 public:
  explicit TwistStampedTranslator(
      std::shared_ptr<CommandTopics> topics = std::make_shared<CommandTopics>())
      : topics_(std::move(topics)) {}
  const char* type_name() const override { return "geometry_msgs/msg/TwistStamped"; }
  void Translate(const rclcpp::SerializedMessage& message, const TranslationContext& ctx,
                 SessionRunner& runner) override;
  void Reset() override { topics_->Reset(); }

 private:
  std::shared_ptr<CommandTopics> topics_;
};

}  // namespace cognitive3d_ros
