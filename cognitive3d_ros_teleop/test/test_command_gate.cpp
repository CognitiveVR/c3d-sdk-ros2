// The wire format and the safety rules, driven with a clock the test owns.
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <string>

#include "cognitive3d_ros_teleop/command_gate.hpp"
#include "cognitive3d_ros_teleop/protocol.hpp"

namespace teleop = cognitive3d_ros_teleop;

namespace {

teleop::Command Drive(std::uint32_t seq, std::uint32_t sent_ms, float x, float yaw = 0.0f) {
  teleop::Command command;
  command.flags = teleop::kCommandFlagEnable;
  command.seq = seq;
  command.sent_ms = sent_ms;
  command.linear_x = x;
  command.yaw = yaw;
  return command;
}

// No acceleration limit unless a test is about it, so a speed is the command and not a ramp.
teleop::GateConfig Config() {
  teleop::GateConfig config;
  config.limits.max_linear_x = 0.5;
  config.limits.max_linear_x_reverse = 0.25;
  config.limits.max_linear_y = 0.0;
  config.limits.max_yaw_rate = 1.0;
  config.limits.max_linear_accel = 0.0;
  config.limits.max_yaw_accel = 0.0;
  return config;
}

bool Parse(const std::string& bytes, teleop::Command* out, std::string* why) {
  return teleop::ParseCommand(reinterpret_cast<const std::uint8_t*>(bytes.data()), bytes.size(),
                              out, why);
}

}  // namespace

TEST(Protocol, RoundTripsACommandInTheDocumentedLayout) {
  teleop::Command sent = Drive(0x01020304, 0x0a0b0c0d, 0.5f, -0.25f);
  sent.linear_y = 1.0f;
  const std::string bytes = teleop::SerializeCommand(sent);
  ASSERT_EQ(bytes.size(), teleop::kCommandSize);
  // The layout the operator's client writes by hand: magic, version, flags, seq, all little-endian.
  EXPECT_EQ(bytes.substr(0, 4), "C3TC");
  EXPECT_EQ(bytes[4], 1);
  EXPECT_EQ(bytes[5], 1);
  EXPECT_EQ(static_cast<unsigned char>(bytes[8]), 0x04);
  EXPECT_EQ(static_cast<unsigned char>(bytes[11]), 0x01);
  EXPECT_EQ(static_cast<unsigned char>(bytes[12]), 0x0d);

  teleop::Command got;
  std::string why;
  ASSERT_TRUE(Parse(bytes, &got, &why)) << why;
  EXPECT_EQ(got.seq, sent.seq);
  EXPECT_EQ(got.sent_ms, sent.sent_ms);
  EXPECT_TRUE(got.enabled());
  EXPECT_FLOAT_EQ(got.linear_x, 0.5f);
  EXPECT_FLOAT_EQ(got.linear_y, 1.0f);
  EXPECT_FLOAT_EQ(got.yaw, -0.25f);
}

TEST(Protocol, RefusesWhatIsNotExactlyOneCommand) {
  const std::string good = teleop::SerializeCommand(Drive(1, 1, 0.1f));
  teleop::Command out;
  std::string why;
  EXPECT_FALSE(Parse(good.substr(0, 27), &out, &why));
  EXPECT_FALSE(Parse(good + "x", &out, &why));
  std::string bad = good;
  bad[0] = 'X';
  EXPECT_FALSE(Parse(bad, &out, &why));
  bad = good;
  bad[4] = 2;
  EXPECT_FALSE(Parse(bad, &out, &why));
  EXPECT_NE(why.find("version 2"), std::string::npos) << why;
  bad = good;
  bad[6] = 1;
  EXPECT_FALSE(Parse(bad, &out, &why));
  const float nan = std::numeric_limits<float>::quiet_NaN();
  bad = good;
  std::memcpy(&bad[24], &nan, 4);
  EXPECT_FALSE(Parse(bad, &out, &why));
}

TEST(Protocol, ClampsAnAxisBeyondFullScale) {
  teleop::Command out;
  std::string why;
  ASSERT_TRUE(Parse(teleop::SerializeCommand(Drive(1, 1, 40.0f, -40.0f)), &out, &why));
  EXPECT_FLOAT_EQ(out.linear_x, 1.0f);
  EXPECT_FLOAT_EQ(out.yaw, -1.0f);
}

TEST(Protocol, JsonStringEscapes) {
  EXPECT_EQ(teleop::JsonString("a\"b\\c\n"), "\"a\\\"b\\\\c\\u000a\"");
}

TEST(CommandGate, NothingIsPublishedUntilSomeoneHoldsTheLease) {
  teleop::CommandGate gate(Config());
  EXPECT_EQ(gate.OnCommand("alice", Drive(1, 0, 1.0f), 0.0), teleop::CommandResult::kNotHolder);
  const teleop::GateOutput out = gate.Tick(0.05);
  EXPECT_FALSE(out.publish);
  EXPECT_EQ(out.state, teleop::GateState::kIdle);
  EXPECT_EQ(gate.counts().not_holder, 1u);
}

TEST(CommandGate, ScalesACommandByTheRobotsLimits) {
  teleop::CommandGate gate(Config());
  std::string why;
  ASSERT_TRUE(gate.Acquire("alice", 0.0, &why)) << why;
  ASSERT_EQ(gate.OnCommand("alice", Drive(1, 0, 1.0f, -0.5f), 0.0),
            teleop::CommandResult::kAccepted);
  teleop::GateOutput out = gate.Tick(0.05);
  EXPECT_TRUE(out.publish);
  EXPECT_EQ(out.state, teleop::GateState::kDriving);
  EXPECT_DOUBLE_EQ(out.velocity.linear_x, 0.5);
  EXPECT_DOUBLE_EQ(out.velocity.yaw, -0.5);
  // Reverse has its own, lower, limit.
  ASSERT_EQ(gate.OnCommand("alice", Drive(2, 50, -1.0f), 0.05), teleop::CommandResult::kAccepted);
  out = gate.Tick(0.1);
  EXPECT_DOUBLE_EQ(out.velocity.linear_x, -0.25);
  // An axis whose limit is zero does not move, whatever is asked.
  teleop::Command strafe = Drive(3, 100, 0.0f);
  strafe.linear_y = 1.0f;
  ASSERT_EQ(gate.OnCommand("alice", strafe, 0.1), teleop::CommandResult::kAccepted);
  EXPECT_DOUBLE_EQ(gate.Tick(0.15).velocity.linear_y, 0.0);
}

TEST(CommandGate, OnlyTheHolderCommands) {
  teleop::CommandGate gate(Config());
  std::string why;
  ASSERT_TRUE(gate.Acquire("alice", 0.0, &why));
  EXPECT_FALSE(gate.Acquire("bob", 0.1, &why));
  EXPECT_EQ(why, "held by alice");
  EXPECT_EQ(gate.OnCommand("bob", Drive(1, 0, 1.0f), 0.1), teleop::CommandResult::kNotHolder);
  EXPECT_DOUBLE_EQ(gate.Tick(0.15).velocity.linear_x, 0.0);
  // Asking again while holding it is not a refusal.
  EXPECT_TRUE(gate.Acquire("alice", 0.2, &why));
  EXPECT_FALSE(gate.Release("bob", 0.2));
  EXPECT_EQ(gate.holder(), "alice");
}

TEST(CommandGate, AnOperatorListKeepsOthersOut) {
  teleop::GateConfig config = Config();
  config.operators = {"alice"};
  teleop::CommandGate gate(config);
  std::string why;
  EXPECT_FALSE(gate.Acquire("mallory", 0.0, &why));
  EXPECT_TRUE(gate.Acquire("alice", 0.0, &why));
}

TEST(CommandGate, SilenceStopsTheRobot) {
  teleop::CommandGate gate(Config());
  std::string why;
  ASSERT_TRUE(gate.Acquire("alice", 0.0, &why));
  ASSERT_EQ(gate.OnCommand("alice", Drive(1, 0, 1.0f), 0.0), teleop::CommandResult::kAccepted);
  EXPECT_DOUBLE_EQ(gate.Tick(0.29).velocity.linear_x, 0.5);
  const teleop::GateOutput out = gate.Tick(0.31);
  EXPECT_EQ(out.state, teleop::GateState::kDeadman);
  EXPECT_DOUBLE_EQ(out.velocity.linear_x, 0.0);
  // Zero keeps being said for as long as the lease is held.
  EXPECT_TRUE(out.publish);
  EXPECT_TRUE(gate.Tick(5.0).publish);
}

TEST(CommandGate, ACommandWithItsEnableFlagClearIsZero) {
  teleop::CommandGate gate(Config());
  std::string why;
  ASSERT_TRUE(gate.Acquire("alice", 0.0, &why));
  teleop::Command command = Drive(1, 0, 1.0f);
  command.flags = 0;
  ASSERT_EQ(gate.OnCommand("alice", command, 0.0), teleop::CommandResult::kAccepted);
  const teleop::GateOutput out = gate.Tick(0.05);
  EXPECT_EQ(out.state, teleop::GateState::kHolding);
  EXPECT_DOUBLE_EQ(out.velocity.linear_x, 0.0);
}

TEST(CommandGate, DropsCommandsOutOfOrderAcrossTheCounterWrap) {
  teleop::CommandGate gate(Config());
  std::string why;
  ASSERT_TRUE(gate.Acquire("alice", 0.0, &why));
  ASSERT_EQ(gate.OnCommand("alice", Drive(0xfffffffe, 0, 0.2f), 0.00),
            teleop::CommandResult::kAccepted);
  EXPECT_EQ(gate.OnCommand("alice", Drive(0xfffffffe, 10, 1.0f), 0.01),
            teleop::CommandResult::kOutOfOrder);
  EXPECT_EQ(gate.OnCommand("alice", Drive(0xfffffff0, 10, 1.0f), 0.01),
            teleop::CommandResult::kOutOfOrder);
  // 1 follows 0xfffffffe once the counter has wrapped.
  EXPECT_EQ(gate.OnCommand("alice", Drive(1, 20, 0.4f), 0.02), teleop::CommandResult::kAccepted);
  EXPECT_NEAR(gate.Tick(0.03).velocity.linear_x, 0.2, 1e-6);
  EXPECT_EQ(gate.counts().out_of_order, 2u);
}

TEST(CommandGate, ABurstThatSatInAQueueIsNotReplayed) {
  teleop::CommandGate gate(Config());
  std::string why;
  ASSERT_TRUE(gate.Acquire("alice", 0.0, &why));
  // Twenty commands a second, each arriving 40 ms after it was sent.
  std::uint32_t seq = 0;
  for (int i = 0; i < 10; ++i) {
    ASSERT_EQ(gate.OnCommand("alice", Drive(++seq, 50 * i, 0.2f), 0.04 + 0.05 * i),
              teleop::CommandResult::kAccepted);
  }
  // The path stalls for a second. What was sent meanwhile all arrives at once: "forward" from
  // most of a second ago must not move the robot now.
  int late = 0, accepted = 0;
  for (int i = 10; i < 30; ++i) {
    const teleop::CommandResult result =
        gate.OnCommand("alice", Drive(++seq, 50 * i, 1.0f), 1.55);
    late += result == teleop::CommandResult::kLate;
    accepted += result == teleop::CommandResult::kAccepted;
  }
  // Sent at 0.5 s to 1.45 s, arriving at 1.55 s: only those under 0.04 + 0.25 s (and the drift
  // allowance) old are fresh enough, which is the last five.
  EXPECT_EQ(late, 15);
  EXPECT_EQ(accepted, 5);
}

TEST(CommandGate, TheOperatorsClockMayWrap) {
  teleop::CommandGate gate(Config());
  std::string why;
  ASSERT_TRUE(gate.Acquire("alice", 0.0, &why));
  ASSERT_EQ(gate.OnCommand("alice", Drive(1, 0xffffffe0, 0.2f), 1.00),
            teleop::CommandResult::kAccepted);
  // 50 ms later on both clocks; the operator's has wrapped past zero.
  EXPECT_EQ(gate.OnCommand("alice", Drive(2, 0x00000012, 0.2f), 1.05),
            teleop::CommandResult::kAccepted);
}

TEST(CommandGate, SpeedGrowsNoFasterThanTheLimitAndStopsAtOnce) {
  teleop::GateConfig config = Config();
  config.limits.max_linear_accel = 1.0;
  teleop::CommandGate gate(config);
  std::string why;
  ASSERT_TRUE(gate.Acquire("alice", 0.0, &why));
  gate.Tick(0.0);
  ASSERT_EQ(gate.OnCommand("alice", Drive(1, 0, 1.0f), 0.0), teleop::CommandResult::kAccepted);
  EXPECT_NEAR(gate.Tick(0.1).velocity.linear_x, 0.1, 1e-6);
  ASSERT_EQ(gate.OnCommand("alice", Drive(2, 100, 1.0f), 0.1), teleop::CommandResult::kAccepted);
  EXPECT_NEAR(gate.Tick(0.2).velocity.linear_x, 0.2, 1e-6);
  // Asking for less is immediate.
  ASSERT_EQ(gate.OnCommand("alice", Drive(3, 200, 0.2f), 0.2), teleop::CommandResult::kAccepted);
  EXPECT_NEAR(gate.Tick(0.25).velocity.linear_x, 0.1, 1e-6);
  // Reversing passes through zero and grows from there.
  ASSERT_EQ(gate.OnCommand("alice", Drive(4, 250, -1.0f), 0.25), teleop::CommandResult::kAccepted);
  EXPECT_NEAR(gate.Tick(0.3).velocity.linear_x, -0.05, 1e-6);
  // Zero is immediate.
  ASSERT_EQ(gate.OnCommand("alice", Drive(5, 300, 0.0f), 0.3), teleop::CommandResult::kAccepted);
  EXPECT_DOUBLE_EQ(gate.Tick(0.35).velocity.linear_x, 0.0);
}

TEST(CommandGate, AStalledTimerDoesNotBecomeAJumpInSpeed) {
  teleop::GateConfig config = Config();
  config.limits.max_linear_accel = 1.0;
  config.deadman_timeout_s = 2.0;
  teleop::CommandGate gate(config);
  std::string why;
  ASSERT_TRUE(gate.Acquire("alice", 0.0, &why));
  gate.Tick(0.0);
  ASSERT_EQ(gate.OnCommand("alice", Drive(1, 0, 1.0f), 0.0), teleop::CommandResult::kAccepted);
  EXPECT_LE(gate.Tick(1.5).velocity.linear_x, 0.2 + 1e-9);
}

TEST(CommandGate, TheLocalStopWinsAndOnlyClearsLocally) {
  teleop::CommandGate gate(Config());
  std::string why;
  ASSERT_TRUE(gate.Acquire("alice", 0.0, &why));
  ASSERT_EQ(gate.OnCommand("alice", Drive(1, 0, 1.0f), 0.0), teleop::CommandResult::kAccepted);
  EXPECT_DOUBLE_EQ(gate.Tick(0.05).velocity.linear_x, 0.5);
  gate.SetLocalStop(true, 0.06);
  teleop::GateOutput out = gate.Tick(0.1);
  EXPECT_EQ(out.state, teleop::GateState::kStopped);
  EXPECT_TRUE(out.publish);
  EXPECT_DOUBLE_EQ(out.velocity.linear_x, 0.0);
  EXPECT_TRUE(gate.holder().empty());
  EXPECT_EQ(gate.OnCommand("alice", Drive(2, 100, 1.0f), 0.1), teleop::CommandResult::kStopped);
  EXPECT_FALSE(gate.Acquire("alice", 0.2, &why));
  EXPECT_NE(why.find("stopped locally"), std::string::npos) << why;
  // Zero is held for stop_hold_s and then the topic is left to whatever else drives it.
  EXPECT_FALSE(gate.Tick(0.6).publish);
  // Clearing it hands nothing back: the operator has to ask again.
  gate.SetLocalStop(false, 1.0);
  EXPECT_EQ(gate.OnCommand("alice", Drive(3, 1000, 1.0f), 1.0),
            teleop::CommandResult::kNotHolder);
  EXPECT_FALSE(gate.Tick(1.05).publish);
  EXPECT_TRUE(gate.Acquire("alice", 1.1, &why));
}

TEST(CommandGate, LosingTheHolderOrTheLinkStopsAndFreesTheLease) {
  for (const bool link : {true, false}) {
    teleop::CommandGate gate(Config());
    std::string why;
    ASSERT_TRUE(gate.Acquire("alice", 0.0, &why));
    ASSERT_EQ(gate.OnCommand("alice", Drive(1, 0, 1.0f), 0.0), teleop::CommandResult::kAccepted);
    gate.Tick(0.05);
    gate.ParticipantLeft("bob", 0.06);
    EXPECT_EQ(gate.holder(), "alice");
    if (link) {
      gate.LinkDown(0.06);
    } else {
      gate.ParticipantLeft("alice", 0.06);
    }
    teleop::GateOutput out = gate.Tick(0.1);
    EXPECT_EQ(out.state, teleop::GateState::kIdle);
    EXPECT_TRUE(out.publish);
    EXPECT_DOUBLE_EQ(out.velocity.linear_x, 0.0);
    EXPECT_FALSE(gate.Tick(0.6).publish);
    EXPECT_TRUE(gate.Acquire("bob", 0.7, &why));
  }
}

TEST(CommandGate, AnyoneMayAskForAStop) {
  teleop::CommandGate gate(Config());
  std::string why;
  ASSERT_TRUE(gate.Acquire("alice", 0.0, &why));
  ASSERT_EQ(gate.OnCommand("alice", Drive(1, 0, 1.0f), 0.0), teleop::CommandResult::kAccepted);
  gate.Stop(0.05);
  EXPECT_TRUE(gate.holder().empty());
  const teleop::GateOutput out = gate.Tick(0.1);
  EXPECT_TRUE(out.publish);
  EXPECT_DOUBLE_EQ(out.velocity.linear_x, 0.0);
}

TEST(CommandGate, AQuietHolderLosesTheLease) {
  teleop::CommandGate gate(Config());
  std::string why;
  ASSERT_TRUE(gate.Acquire("alice", 0.0, &why));
  // Before any Tick has noticed: the next operator is not kept out by a holder who went away.
  EXPECT_FALSE(gate.Acquire("bob", 9.9, &why));
  EXPECT_TRUE(gate.Acquire("bob", 10.1, &why));
  EXPECT_EQ(gate.holder(), "bob");
  // And a Tick gives it up by itself.
  EXPECT_EQ(gate.Tick(20.2).state, teleop::GateState::kIdle);
  EXPECT_TRUE(gate.holder().empty());
}

TEST(CommandGate, ANewLeaseStartsFromNothing) {
  teleop::CommandGate gate(Config());
  std::string why;
  ASSERT_TRUE(gate.Acquire("alice", 0.0, &why));
  ASSERT_EQ(gate.OnCommand("alice", Drive(900, 5000, 1.0f), 0.0),
            teleop::CommandResult::kAccepted);
  ASSERT_TRUE(gate.Release("alice", 0.1));
  ASSERT_TRUE(gate.Acquire("alice", 0.2, &why));
  // The old command is not the new lease's: nothing moves until a new one arrives, and a client
  // that restarted its counter and clock is not out of order.
  EXPECT_DOUBLE_EQ(gate.Tick(0.25).velocity.linear_x, 0.0);
  EXPECT_EQ(gate.OnCommand("alice", Drive(1, 0, 0.5f), 0.3), teleop::CommandResult::kAccepted);
}
