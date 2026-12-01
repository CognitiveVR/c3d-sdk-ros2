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
  if (!topics.Accept(ctx.topic, ctx.gate_time, ctx.rate_hz)) return;

  MessageT msg;
  if (!Deserialize(message, &msg)) return;
  auto* session = runner.session();
  if (session == nullptr) return;

  // Only a topic that records takes a prefix, so one that never delivers a readable message
  // cannot hold the bare names against the topic that does.
  const std::string& prefix = topics.PrefixFor(ctx.topic);
  const geometry_msgs::msg::Twist& command = CommandIn(msg);

  const double vx = command.linear.x;
  const double vy = command.linear.y;
  const double wz = command.angular.z;
  if (std::isfinite(vx) && std::isfinite(vy)) {
    session->RecordSensor(prefix + "linear_mps", ctx.wire_time, std::hypot(vx, vy));
  }
  if (std::isfinite(wz)) session->RecordSensor(prefix + "angular_rps", ctx.wire_time, wz);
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

bool CommandTopics::Accept(const std::string& topic, double gate_time, double rate_hz) {
  return gates_[topic].Accept(gate_time, rate_hz);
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
