#include "cognitive3d_ros_teleop/command_gate.hpp"

#include <algorithm>
#include <cmath>

namespace cognitive3d_ros_teleop {

namespace {

// How fast the best delay seen is allowed to creep up, seconds per second. The two clocks are
// different machines' and tick at slightly different rates, and a path can get honestly slower;
// without this a lease would start refusing everything some minutes in. Small, so a queue that
// builds over a second or two is still seen as one.
constexpr double kBestDelayDriftPerSecond = 0.02;
// The longest step the acceleration limit integrates over, so a stalled timer cannot turn into
// one large jump in speed.
constexpr double kMaxTickStepSeconds = 0.2;

// Moves `current` to `target`. Slowing down, and reversing through zero, are immediate; only
// growth away from zero is limited, to `accel` per second.
double Slew(double current, double target, double accel, double dt) {
  if (target == 0.0) return 0.0;
  if (current != 0.0 && (current > 0.0) != (target > 0.0)) current = 0.0;
  if (std::fabs(target) <= std::fabs(current) || accel <= 0.0) return target;
  const double step = accel * dt;
  const double grown = current + (target > 0.0 ? step : -step);
  return std::fabs(grown) >= std::fabs(target) ? target : grown;
}

}  // namespace

const char* GateStateName(GateState state) {
  switch (state) {
    case GateState::kIdle: return "idle";
    case GateState::kHolding: return "holding";
    case GateState::kDriving: return "driving";
    case GateState::kDeadman: return "deadman";
    case GateState::kStopped: return "stopped";
  }
  return "idle";
}

CommandGate::CommandGate(const GateConfig& config) : config_(config) {}

void CommandGate::EndLease(double now) {
  holder_.clear();
  have_command_ = false;
  current_ = Velocity{};
  hold_until_ = now + config_.stop_hold_s;
}

bool CommandGate::Acquire(const std::string& identity, double now, std::string* why) {
  if (local_stop_) {
    *why = "the robot is stopped locally; it has to be cleared at the robot";
    return false;
  }
  if (identity.empty()) {
    *why = "no identity";
    return false;
  }
  if (!config_.operators.empty() &&
      std::find(config_.operators.begin(), config_.operators.end(), identity) ==
          config_.operators.end()) {
    *why = "this identity is not an allowed operator";
    return false;
  }
  if (!holder_.empty() && holder_ != identity) {
    // A holder who went quiet without leaving has lost it even if no Tick has run since.
    const double quiet_since = have_command_ ? last_command_at_ : lease_started_at_;
    if (now - quiet_since <= config_.lease_idle_timeout_s) {
      *why = "held by " + holder_;
      return false;
    }
    EndLease(now);
  }
  if (holder_ == identity) return true;
  holder_ = identity;
  lease_started_at_ = now;
  have_command_ = false;
  current_ = Velocity{};
  return true;
}

bool CommandGate::Release(const std::string& identity, double now) {
  if (holder_.empty() || holder_ != identity) return false;
  EndLease(now);
  return true;
}

void CommandGate::Stop(double now) {
  if (!holder_.empty()) EndLease(now);
  hold_until_ = now + config_.stop_hold_s;
}

void CommandGate::ParticipantLeft(const std::string& identity, double now) {
  if (!holder_.empty() && holder_ == identity) EndLease(now);
}

void CommandGate::LinkDown(double now) {
  if (!holder_.empty()) EndLease(now);
}

void CommandGate::SetLocalStop(bool stopped, double now) {
  if (stopped && !local_stop_) {
    if (!holder_.empty()) EndLease(now);
    hold_until_ = now + config_.stop_hold_s;
  }
  local_stop_ = stopped;
}

CommandResult CommandGate::OnCommand(const std::string& identity, const Command& command,
                                     double now) {
  if (local_stop_) {
    ++counts_.while_stopped;
    return CommandResult::kStopped;
  }
  if (holder_.empty() || identity != holder_) {
    ++counts_.not_holder;
    return CommandResult::kNotHolder;
  }
  if (have_command_) {
    // Both counters wrap, so each is compared as a signed distance from the last one accepted.
    if (static_cast<std::int32_t>(command.seq - last_seq_) <= 0) {
      ++counts_.out_of_order;
      return CommandResult::kOutOfOrder;
    }
    const double sent_s =
        sent_s_ + static_cast<std::int32_t>(command.sent_ms - last_sent_ms_) / 1000.0;
    const double delay = now - sent_s;
    const double best =
        std::min(delay, best_delay_s_ + kBestDelayDriftPerSecond * (now - best_delay_at_));
    if (delay - best > config_.max_command_lateness_s) {
      // Not adopted as the last command: the next one is judged against the last good one.
      ++counts_.late;
      return CommandResult::kLate;
    }
    sent_s_ = sent_s;
    best_delay_s_ = best;
  } else {
    sent_s_ = command.sent_ms / 1000.0;
    best_delay_s_ = now - sent_s_;
  }
  best_delay_at_ = now;
  have_command_ = true;
  last_command_ = command;
  last_seq_ = command.seq;
  last_sent_ms_ = command.sent_ms;
  last_command_at_ = now;
  ++counts_.accepted;
  return CommandResult::kAccepted;
}

Velocity CommandGate::Target(double now) const {
  Velocity target;
  if (!have_command_ || !last_command_.enabled()) return target;
  if (now - last_command_at_ > config_.deadman_timeout_s) return target;
  const GateLimits& limits = config_.limits;
  const double x = last_command_.linear_x;
  target.linear_x = x >= 0.0 ? x * limits.max_linear_x : x * limits.max_linear_x_reverse;
  target.linear_y = last_command_.linear_y * limits.max_linear_y;
  target.yaw = last_command_.yaw * limits.max_yaw_rate;
  return target;
}

GateOutput CommandGate::Tick(double now) {
  const double dt =
      ticked_ ? std::max(0.0, std::min(now - last_tick_, kMaxTickStepSeconds)) : 0.0;
  ticked_ = true;
  last_tick_ = now;

  GateOutput out;
  if (!holder_.empty()) {
    const double quiet_since = have_command_ ? last_command_at_ : lease_started_at_;
    if (now - quiet_since > config_.lease_idle_timeout_s) EndLease(now);
  }
  if (local_stop_ || holder_.empty()) {
    current_ = Velocity{};
    out.state = local_stop_ ? GateState::kStopped : GateState::kIdle;
    out.publish = now < hold_until_;
    return out;
  }

  const Velocity target = Target(now);
  const GateLimits& limits = config_.limits;
  current_.linear_x = Slew(current_.linear_x, target.linear_x, limits.max_linear_accel, dt);
  current_.linear_y = Slew(current_.linear_y, target.linear_y, limits.max_linear_accel, dt);
  current_.yaw = Slew(current_.yaw, target.yaw, limits.max_yaw_accel, dt);

  out.publish = true;
  out.velocity = current_;
  const bool silent = have_command_ && now - last_command_at_ > config_.deadman_timeout_s;
  const bool moving = target.linear_x != 0.0 || target.linear_y != 0.0 || target.yaw != 0.0;
  out.state = silent ? GateState::kDeadman : moving ? GateState::kDriving : GateState::kHolding;
  return out;
}

}  // namespace cognitive3d_ros_teleop
