#include "cognitive3d_ros/translators/diagnostics_translator.hpp"

#include <algorithm>
#include <cctype>

namespace cognitive3d_ros {

namespace {

constexpr const char kHardwareIdKind[] = "hardware_id:";
constexpr const char kNameKind[] = "name:";

bool StartsWith(const std::string& text, const std::string& prefix) {
  return text.compare(0, prefix.size(), prefix) == 0;
}

bool HasWhitespace(const std::string& text) {
  return std::any_of(text.begin(), text.end(),
                     [](unsigned char c) { return std::isspace(c) != 0; });
}

}  // namespace

bool DiagnosticFrameRules::Parse(const std::vector<std::string>& entries,
                                 DiagnosticFrameRules* out, std::string* error) {
  DiagnosticFrameRules rules;
  for (const std::string& entry : entries) {
    auto refuse = [&entry, error](const std::string& why) {
      if (error != nullptr) {
        *error = "diagnostics_frames entry '" + entry + "': " + why +
                 ". Each entry is 'hardware_id:<id>=<frame>' or 'name:<prefix>=<frame>'";
      }
      return false;
    };
    const bool by_id = StartsWith(entry, kHardwareIdKind);
    const bool by_name = !by_id && StartsWith(entry, kNameKind);
    if (!by_id && !by_name) return refuse("it starts with neither 'hardware_id:' nor 'name:'");
    const std::string rest =
        entry.substr(by_id ? sizeof(kHardwareIdKind) - 1 : sizeof(kNameKind) - 1);
    const std::size_t equals = rest.rfind('=');
    if (equals == std::string::npos) return refuse("it has no '=' before the frame");
    const std::string match = rest.substr(0, equals);
    const std::string frame = rest.substr(equals + 1);
    if (match.empty()) {
      return refuse(by_id ? std::string("the hardware_id is empty")
                          : "the name prefix is empty, which would match every status");
    }
    if (frame.empty()) return refuse("the frame is empty");
    if (frame.front() == '/') return refuse("tf frame names do not start with '/'");
    if (HasWhitespace(frame)) return refuse("the frame contains whitespace");
    if (by_id) {
      if (!rules.by_hardware_id_.emplace(match, frame).second) {
        return refuse("hardware_id '" + match + "' is given more than once");
      }
    } else {
      for (const auto& rule : rules.by_name_prefix_) {
        if (rule.first == match) return refuse("prefix '" + match + "' is given more than once");
      }
      rules.by_name_prefix_.emplace_back(match, frame);
    }
    if (std::find(rules.frames_.begin(), rules.frames_.end(), frame) == rules.frames_.end()) {
      rules.frames_.push_back(frame);
    }
  }
  std::stable_sort(rules.by_name_prefix_.begin(), rules.by_name_prefix_.end(),
                   [](const auto& a, const auto& b) { return a.first.size() > b.first.size(); });
  *out = std::move(rules);
  return true;
}

const std::string* DiagnosticFrameRules::FrameFor(const std::string& hardware_id,
                                                  const std::string& name) const {
  const auto by_id = by_hardware_id_.find(hardware_id);
  if (by_id != by_hardware_id_.end()) return &by_id->second;
  for (const auto& rule : by_name_prefix_) {
    if (StartsWith(name, rule.first)) return &rule.second;
  }
  return nullptr;
}

std::vector<std::string> DiagnosticFrameRules::frames() const { return frames_; }

const char* DiagnosticsTranslator::LevelName(unsigned char level) {
  using D = diagnostic_msgs::msg::DiagnosticStatus;
  switch (level) {
    case D::OK: return "OK";
    case D::WARN: return "WARN";
    case D::ERROR: return "ERROR";
    case D::STALE: return "STALE";
    default: return "UNKNOWN";
  }
}

void DiagnosticsTranslator::Reset() { last_level_.clear(); }

void DiagnosticsTranslator::Translate(const rclcpp::SerializedMessage& message,
                                      const TranslationContext& ctx, SessionRunner& runner) {
  diagnostic_msgs::msg::DiagnosticArray msg;
  if (!Deserialize(message, &msg)) return;
  auto* session = runner.session();
  if (session == nullptr) return;

  auto& levels = last_level_[ctx.topic];
  for (const auto& status : msg.status) {
    const auto it = levels.find(status.name);
    const bool first_sight = (it == levels.end());
    const unsigned char previous = first_sight ? diagnostic_msgs::msg::DiagnosticStatus::OK
                                               : it->second;

    // Emit on transitions only. A robot publishes /diagnostics at 1 Hz with
    // every status in every message; forwarding all of it produces thousands of
    // identical events per hour and buries the three that mattered.
    const bool changed = !first_sight && status.level != previous;
    // First sight of a status that is already unhealthy is worth an event too,
    // otherwise a fault that predates the session is invisible.
    const bool born_unhealthy =
        first_sight && status.level != diagnostic_msgs::msg::DiagnosticStatus::OK;

    // Advanced only once the transition has actually been recorded. The
    // per-source rate cap discards events, and a level remembered for one that
    // was discarded loses the degradation outright: the matching `recovered`
    // still fires, and the session says a component recovered from nothing.
    bool remember = true;
    if (changed || born_unhealthy) {
      c3d::Properties props;
      props.emplace_back("component", status.name);
      props.emplace_back("level", std::string(LevelName(status.level)));
      if (changed) props.emplace_back("previous_level", std::string(LevelName(previous)));
      props.emplace_back("message", status.message);
      if (!status.hardware_id.empty()) props.emplace_back("hardware_id", status.hardware_id);
      props.emplace_back("topic", ctx.topic);

      // Diagnostic key/value pairs are arbitrary strings from the driver. Take a
      // bounded number so one chatty component cannot dominate the payload.
      int taken = 0;
      for (const auto& kv : status.values) {
        if (taken++ >= 8) break;
        props.emplace_back("kv." + kv.key, kv.value);
      }

      const bool recovering = status.level == diagnostic_msgs::msg::DiagnosticStatus::OK;
      const char* name = recovering ? "robot.diagnostic.recovered" : "robot.diagnostic.degraded";
      const std::string* frame = frame_rules_.FrameFor(status.hardware_id, status.name);
      remember = frame == nullptr
                     ? RecordTranslatorEvent(runner, ctx, name, std::move(props))
                     : RecordTranslatorEventAtFrame(runner, ctx, name, *frame, std::move(props));
    }

    if (remember) levels[status.name] = status.level;
  }
}

}  // namespace cognitive3d_ros
