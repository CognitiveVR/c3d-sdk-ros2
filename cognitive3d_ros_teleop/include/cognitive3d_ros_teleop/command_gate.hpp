// Everything that decides whether the robot moves, in one place and with no I/O: who holds
// control, whether their last command is still worth acting on, how fast the robot may be told to
// go, and when the answer is zero. ROS-free and transport-free. Every method takes the time, in
// seconds on any monotonic clock, so a test drives it without sleeping.
//
// The rules, each of which holds whatever the operator's client does:
//
//   One operator at a time. Commands count only from the identity that holds the lease, and the
//   identity is the one the server authenticated, never a field of the packet.
//   A command is a fraction of this robot's limits. The limits are the robot's configuration.
//   Silence stops the robot. With no accepted command for deadman_timeout_s the output is zero,
//   and so it is when the link drops, the holder leaves, or the lease is given up or taken away.
//   Old commands are dropped. One that arrives out of order, or later than the best delay seen on
//   this lease by more than max_command_lateness_s, is not acted on: a burst that sat in a queue
//   must not replay.
//   The local stop wins. While it is latched nobody can take the lease, and only the robot's own
//   side can clear it.
//
// Not a safety-rated stop: it gates what this node publishes and nothing else. A robot that needs
// one has it in hardware, below the topic this node writes to.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "cognitive3d_ros_teleop/protocol.hpp"

namespace cognitive3d_ros_teleop {

struct GateLimits {
  // Meters per second and radians per second, each the size of a full-scale axis. Zero disables
  // the axis.
  double max_linear_x = 0.5;
  double max_linear_x_reverse = 0.25;
  double max_linear_y = 0.0;
  double max_yaw_rate = 1.0;
  // How fast a speed may grow, per second. Zero is no limit. Slowing down is never limited.
  double max_linear_accel = 1.0;
  double max_yaw_accel = 3.0;
};

struct GateConfig {
  GateLimits limits;
  double deadman_timeout_s = 0.3;
  double max_command_lateness_s = 0.25;
  // A lease with no accepted command for this long is given up for its holder.
  double lease_idle_timeout_s = 10.0;
  // How long zero keeps being published after control ends, so the stop is not one message that
  // a best-effort subscriber can miss.
  double stop_hold_s = 0.5;
  // Identities allowed to hold the lease. Empty allows anyone the server let into the room.
  std::vector<std::string> operators;
};

enum class GateState {
  kIdle,     // nobody holds the lease; nothing is published once the stop has been held
  kHolding,  // held, and the operator is asking for no motion
  kDriving,  // held, and a fresh command is moving the robot
  kDeadman,  // held, but commands stopped arriving: output forced to zero
  kStopped,  // the local stop is latched
};
const char* GateStateName(GateState state);

enum class CommandResult { kAccepted, kNotHolder, kOutOfOrder, kLate, kStopped };

struct Velocity {
  double linear_x = 0.0;
  double linear_y = 0.0;
  double yaw = 0.0;
};

struct GateOutput {
  // False once there is nothing to say: no lease, and the stop has been held long enough.
  bool publish = false;
  Velocity velocity;
  GateState state = GateState::kIdle;
};

struct GateCounts {
  std::uint64_t accepted = 0;
  std::uint64_t not_holder = 0;
  std::uint64_t out_of_order = 0;
  std::uint64_t late = 0;
  std::uint64_t while_stopped = 0;
};

class CommandGate {
 public:
  explicit CommandGate(const GateConfig& config);

  // Gives `identity` the lease, or says why not: the local stop is latched, the identity is not
  // an allowed operator, or someone else holds it. The holder asking again keeps it.
  bool Acquire(const std::string& identity, double now, std::string* why);
  // True when `identity` held the lease and no longer does.
  bool Release(const std::string& identity, double now);
  // Anyone in the room may stop the robot: whoever holds the lease loses it.
  void Stop(double now);
  void ParticipantLeft(const std::string& identity, double now);
  void LinkDown(double now);
  void SetLocalStop(bool stopped, double now);

  CommandResult OnCommand(const std::string& identity, const Command& command, double now);
  // What to publish at `now`. Call at the publish rate; the acceleration limit integrates over
  // the time between calls.
  GateOutput Tick(double now);

  const std::string& holder() const { return holder_; }
  bool local_stop() const { return local_stop_; }
  const GateCounts& counts() const { return counts_; }
  const GateConfig& config() const { return config_; }
  // The last accepted command of this lease, for the status the operator measures round trips
  // with. `ack_valid` is false until the lease has one.
  bool ack_valid() const { return have_command_; }
  std::uint32_t ack_seq() const { return last_seq_; }
  std::uint32_t ack_sent_ms() const { return last_sent_ms_; }
  double ack_received_at() const { return last_command_at_; }

 private:
  void EndLease(double now);
  Velocity Target(double now) const;

  GateConfig config_;
  std::string holder_;
  bool local_stop_ = false;
  double lease_started_at_ = 0.0;
  // Publish zero until this time.
  double hold_until_ = -1.0;

  bool have_command_ = false;
  Command last_command_;
  std::uint32_t last_seq_ = 0;
  std::uint32_t last_sent_ms_ = 0;
  double last_command_at_ = 0.0;
  // The operator's clock, unwrapped, and the smallest (arrival - sent) seen on this lease.
  double sent_s_ = 0.0;
  double best_delay_s_ = 0.0;
  double best_delay_at_ = 0.0;

  Velocity current_;
  bool ticked_ = false;
  double last_tick_ = 0.0;
  GateCounts counts_;
};

}  // namespace cognitive3d_ros_teleop
