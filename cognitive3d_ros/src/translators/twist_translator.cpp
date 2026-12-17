#include "cognitive3d_ros/translators/twist_translator.hpp"

#include <cmath>

namespace cognitive3d_ros {

namespace {

const geometry_msgs::msg::Twist& CommandIn(const geometry_msgs::msg::Twist& message) {
  return message;
}
const geometry_msgs::msg::Twist& CommandIn(const geometry_msgs::msg::TwistStamped& message) {
  return message.twist;
}

template <typename MessageT>
void TranslateCommand(CommandTopics& topics, const rclcpp::SerializedMessage& message,
                      const TranslationContext& ctx, SessionRunner& runner) {
  auto* session = runner.session();
  if (session == nullptr) return;

  // Read BEFORE the rate gate, where every other translator gates first: whether this message is
  // a stop decides whether the gate may drop it, and a message with nothing to record must spend
  // neither the gate nor the bare names. A command is six doubles, so reading each one is cheap.
  MessageT msg;
  if (!Deserialize(message, &msg)) return;
  const geometry_msgs::msg::Twist& command = CommandIn(msg);

  // The speed itself is tested, not its components: two finite components can overflow it, and a
  // speed that is not finite reaches the wire as a zero the robot was never commanded.
  const double speed = std::hypot(command.linear.x, command.linear.y);
  const double wz = command.angular.z;
  const bool has_speed = std::isfinite(speed);
  const bool has_yaw_rate = std::isfinite(wz);
  if (!has_speed && !has_yaw_rate) return;

  // A stop is a whole command of zero. One with a value missing zeroes only the series it can
  // record, and counting it as the stop would let the real one that follows be dropped.
  const bool stop = has_speed && has_yaw_rate && speed == 0.0 && wz == 0.0;
  if (!topics.Accept(ctx.topic, ctx.gate_time, ctx.rate_hz, stop)) return;

  // Only a topic that records takes a prefix, so one that never delivers a usable message cannot
  // hold the bare names against the topic that does.
  const std::string& prefix = topics.PrefixFor(ctx.topic);
  if (has_speed) session->RecordSensor(prefix + "linear_meters_per_second", ctx.wire_time, speed);
  if (has_yaw_rate) session->RecordSensor(prefix + "angular_radians_per_second", ctx.wire_time, wz);

  // The components keep the sign the speed drops: a reversing command is a negative x. Only
  // beside a speed that was recorded: components that overflow it cannot reach the wire either.
  if (has_speed) {
    session->RecordSensor(prefix + "linear_x_meters_per_second", ctx.wire_time, command.linear.x);
    if (topics.Sideways(ctx.topic, command.linear.y)) {
      session->RecordSensor(prefix + "linear_y_meters_per_second", ctx.wire_time,
                            command.linear.y);
    }
  }
}

}  // namespace

std::string CommandTopics::SeriesPrefix(const std::string& topic, bool first_seen) {
  if (first_seen) return "cmd.";
  std::string qualified;
  qualified.reserve(topic.size());
  for (const char c : topic) {
    if (c != '/') {
      qualified.push_back(c);
    } else if (!qualified.empty()) {
      qualified.push_back('.');
    }
  }
  if (qualified.empty()) return "cmd.";
  return "cmd." + qualified + ".";
}

const std::string& CommandTopics::PrefixFor(const std::string& topic) {
  auto it = prefixes_.find(topic);
  if (it == prefixes_.end()) {
    it = prefixes_.emplace(topic, SeriesPrefix(topic, prefixes_.empty())).first;
  }
  return it->second;
}

bool CommandTopics::Accept(const std::string& topic, double gate_time, double rate_hz,
                           bool stop) {
  Gate& gate = gates_[topic];
  const bool admitted = gate.rate.Accept(gate_time, rate_hz) || (stop && gate.moving);
  if (admitted) gate.moving = !stop;
  return admitted;
}

bool CommandTopics::Sideways(const std::string& topic, double linear_y) {
  Gate& gate = gates_[topic];
  if (linear_y != 0.0) gate.sideways = true;
  return gate.sideways;
}

void CommandTopics::Reset() {
  prefixes_.clear();
  gates_.clear();
}

void TwistTranslator::Translate(const rclcpp::SerializedMessage& message,
                                const TranslationContext& ctx, SessionRunner& runner) {
  TranslateCommand<geometry_msgs::msg::Twist>(*topics_, message, ctx, runner);
}

void TwistStampedTranslator::Translate(const rclcpp::SerializedMessage& message,
                                       const TranslationContext& ctx, SessionRunner& runner) {
  TranslateCommand<geometry_msgs::msg::TwistStamped>(*topics_, message, ctx, runner);
}

}  // namespace cognitive3d_ros
