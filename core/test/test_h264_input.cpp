// The H.264 input's contract, as the gate enforces it, on libx264 streams from fixtures/h264
// (fixtures/h264/README.md says how each was made). Every refusal reason has a test here.
#include <gtest/gtest.h>

#include <fstream>
#include <iterator>
#include <set>
#include <string>
#include <vector>

#include "c3d/h264_encoder.hpp"
#include "c3d/h264_input.hpp"
#include "c3d/h264_inspect.hpp"

using c3d::H264Action;
using c3d::H264Fault;
using c3d::H264InputGate;
using c3d::H264InputOptions;
using c3d::H264InputUnit;
using c3d::H264Keep;

namespace {

const std::string kAud("\x00\x00\x00\x01\x09\xF0", 6);
const std::string kStartCode("\x00\x00\x00\x01", 4);

std::vector<std::string> Units(const std::string& name) {
  std::ifstream in(std::string(C3D_H264_FIXTURES) + "/" + name, std::ios::binary);
  EXPECT_TRUE(in.good()) << name;
  return c3d::SplitH264AccessUnits(
      std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()));
}

// The unit without the NAL units of the given types.
std::string Without(const std::string& unit, std::set<std::uint8_t> types) {
  std::string out;
  for (const c3d::NalUnit& nal : c3d::SplitNalUnits(unit)) {
    if (types.count(nal.type) != 0) continue;
    out += unit.substr(nal.offset, nal.length);
  }
  return out;
}
std::string WithoutParameterSets(const std::string& unit) {
  return Without(unit, {c3d::kNalSps, c3d::kNalPps});
}

std::uint64_t Lost(const H264InputGate& gate, H264Fault fault) {
  return gate.stats().frames_lost[static_cast<int>(fault)];
}
std::uint64_t Broken(const H264InputGate& gate, H264Fault fault) {
  return gate.stats().gops_broken[static_cast<int>(fault)];
}
std::uint64_t Faults(const H264InputGate& gate, H264Fault fault) {
  return gate.stats().faults[static_cast<int>(fault)];
}

// gop5_64x48.h264: 12 units, IDRs at 0, 5 and 10, SPS and PPS on each.
class GateTest : public ::testing::Test {
 protected:
  std::vector<std::string> units_ = Units("gop5_64x48.h264");
};

TEST_F(GateTest, IdrOpensAGopAndItsFramesJoinIt) {
  ASSERT_EQ(units_.size(), 12u);
  H264InputGate gate;
  std::string gop_avcc;
  for (std::size_t i = 0; i < units_.size(); ++i) {
    SCOPED_TRACE(i);
    const H264InputUnit unit = gate.Offer("h264", units_[i], 0.1 * static_cast<double>(i));
    ASSERT_EQ(unit.action, H264Action::kForward) << unit.problem;
    EXPECT_EQ(unit.keyframe, i % 5 == 0);
    EXPECT_FALSE(unit.parameter_sets_inserted);
    EXPECT_EQ(unit.index, i);
    EXPECT_EQ(unit.gop, i / 5 + 1);
    EXPECT_EQ(unit.width, 64);
    EXPECT_EQ(unit.height, 48);
    // An AUD in front of the unit as published, which had none.
    EXPECT_EQ(unit.annexb, kAud + units_[i]);
    if (unit.keyframe) {
      const c3d::H264AccessUnitInfo info = c3d::InspectH264AccessUnit(units_[i]);
      EXPECT_EQ(unit.avcc, c3d::BuildAvcC(info.sps, info.pps));
      gop_avcc = unit.avcc;
    }
    EXPECT_EQ(unit.avcc, gop_avcc);
  }
  EXPECT_EQ(gate.stats().forwarded, 12u);
  EXPECT_EQ(gate.stats().aud_inserted, 12u);
  EXPECT_EQ(gate.stats().parameter_set_changes, 0u);
  for (int i = 0; i < c3d::kH264FaultKinds; ++i) {
    EXPECT_EQ(gate.stats().faults[i], 0u);
    EXPECT_EQ(gate.stats().frames_lost[i], 0u);
    EXPECT_EQ(gate.stats().gops_broken[i], 0u);
  }
}

TEST_F(GateTest, AnAudAlreadyThereIsNotDoubled) {
  H264InputGate gate;
  const H264InputUnit unit = gate.Offer("h264", kAud + units_[0], 0.0);
  ASSERT_EQ(unit.action, H264Action::kForward);
  EXPECT_EQ(unit.annexb, kAud + units_[0]);
  EXPECT_EQ(gate.stats().aud_inserted, 0u);
}

TEST_F(GateTest, FramesBeforeTheFirstIdrWait) {
  H264InputGate gate;
  for (std::size_t i = 1; i < 5; ++i) {
    EXPECT_EQ(gate.Offer("h264", units_[i], 0.0).action, H264Action::kWaitingForKeyframe);
  }
  EXPECT_EQ(gate.Offer("h264", units_[5], 0.0).action, H264Action::kForward);
  EXPECT_EQ(gate.stats().waiting_for_keyframe, 4u);
  for (const std::uint64_t count : gate.stats().faults) EXPECT_EQ(count, 0u);
  for (const std::uint64_t count : gate.stats().frames_lost) EXPECT_EQ(count, 0u);
}

TEST_F(GateTest, KeyframesOnlySendsTheIdrs) {
  H264InputGate gate(H264InputOptions{H264Keep::kKeyframes, 1});
  std::vector<std::size_t> forwarded;
  for (std::size_t i = 0; i < units_.size(); ++i) {
    const H264InputUnit unit = gate.Offer("h264", units_[i], 0.0);
    if (unit.action == H264Action::kForward) {
      EXPECT_TRUE(unit.keyframe);
      forwarded.push_back(i);
    } else {
      EXPECT_EQ(unit.action, H264Action::kSkipped);
    }
  }
  EXPECT_EQ(forwarded, (std::vector<std::size_t>{0, 5, 10}));
  EXPECT_EQ(gate.stats().skipped, 9u);
}

TEST_F(GateTest, GopStrideDropsWholeGops) {
  H264InputGate gate(H264InputOptions{H264Keep::kAll, 2});
  std::vector<std::size_t> forwarded;
  for (std::size_t i = 0; i < units_.size(); ++i) {
    if (gate.Offer("h264", units_[i], 0.0).action == H264Action::kForward) {
      forwarded.push_back(i);
    }
  }
  // GOPs 1 and 3 of 3.
  EXPECT_EQ(forwarded, (std::vector<std::size_t>{0, 1, 2, 3, 4, 10, 11}));
  EXPECT_EQ(gate.stats().skipped, 5u);
}

// A GOP gop_stride leaves out loses nothing when it breaks: it was never going to be sent.
TEST_F(GateTest, AFaultInAGopLeftOutCostsNoFrames) {
  H264InputGate gate(H264InputOptions{H264Keep::kAll, 2});
  for (std::size_t i = 0; i < 5; ++i) gate.Offer("h264", units_[i], 0.0);
  EXPECT_EQ(gate.Offer("h265", units_[5], 0.0).fault, H264Fault::kFormat);
  for (std::size_t i = 6; i < 10; ++i) gate.Offer("h264", units_[i], 0.0);
  EXPECT_EQ(Faults(gate, H264Fault::kFormat), 1u);
  EXPECT_EQ(Lost(gate, H264Fault::kFormat), 0u);
  EXPECT_EQ(Broken(gate, H264Fault::kFormat), 0u);
}

TEST_F(GateTest, BSlicesStopTheCameraUntilReset) {
  const std::vector<std::string> bframes = Units("bframes_64x48.h264");
  H264InputGate gate;
  std::size_t faults = 0;
  for (const std::string& unit : bframes) {
    const H264InputUnit out = gate.Offer("h264", unit, 0.0);
    if (out.action == H264Action::kFault) {
      EXPECT_EQ(out.fault, H264Fault::kBSlice);
      EXPECT_NE(out.problem.find("B-frames"), std::string::npos);
      ++faults;
    }
  }
  EXPECT_EQ(faults, 1u);
  EXPECT_TRUE(gate.stats().stopped);
  // Not even a clean IDR reopens it in the same session; every unit after is lost to it.
  const std::uint64_t lost = Lost(gate, H264Fault::kBSlice);
  EXPECT_GE(lost, 1u);
  EXPECT_EQ(gate.Offer("h264", units_[0], 0.0).action, H264Action::kDroppedToKeyframe);
  EXPECT_EQ(Lost(gate, H264Fault::kBSlice), lost + 1);
  gate.Reset();
  EXPECT_EQ(gate.Offer("h264", units_[0], 0.0).action, H264Action::kForward);
}

// An IDR without its parameter sets, after one with them: the cached ones go back in front of it.
TEST_F(GateTest, IdrWithoutParameterSetsGetsTheCachedOnes) {
  H264InputGate gate;
  for (std::size_t i = 0; i < units_.size(); ++i) {
    SCOPED_TRACE(i);
    const std::string unit = i == 5 ? WithoutParameterSets(units_[i]) : units_[i];
    const H264InputUnit out = gate.Offer("h264", unit, 0.0);
    ASSERT_EQ(out.action, H264Action::kForward) << out.problem;
    EXPECT_EQ(out.parameter_sets_inserted, i == 5);
    if (i == 5) EXPECT_EQ(out.annexb, kAud + units_[5]);  // SPS, PPS, then the rest, as x264 has it
  }
  EXPECT_EQ(gate.stats().parameter_sets_inserted, 1u);
}

// The parameter sets go after an AUD the unit opens on, and a PPS alone after the unit's SPS.
TEST_F(GateTest, ParameterSetsGoBackInTheirPlace) {
  const c3d::H264AccessUnitInfo info = c3d::InspectH264AccessUnit(units_[0]);
  const std::string sps = kStartCode + info.sps;
  const std::string pps = kStartCode + info.pps;
  const std::string idr = Without(units_[5], {c3d::kNalSps, c3d::kNalPps, c3d::kNalSei});
  H264InputGate gate;
  ASSERT_EQ(gate.Offer("h264", units_[0], 0.0).action, H264Action::kForward);
  for (std::size_t i = 1; i < 5; ++i) gate.Offer("h264", units_[i], 0.0);

  H264InputUnit out = gate.Offer("h264", kAud + idr, 0.0);
  ASSERT_EQ(out.action, H264Action::kForward) << out.problem;
  EXPECT_EQ(out.annexb, kAud + sps + pps + idr);
  EXPECT_EQ(gate.stats().aud_inserted, 5u);  // units 0 to 4 only

  for (std::size_t i = 6; i < 10; ++i) gate.Offer("h264", units_[i], 0.0);
  out = gate.Offer("h264", sps + idr, 0.0);  // SPS in-band, PPS missing
  ASSERT_EQ(out.action, H264Action::kForward) << out.problem;
  EXPECT_EQ(out.annexb, kAud + sps + pps + idr);
  EXPECT_EQ(gate.stats().parameter_sets_inserted, 2u);
  // Inserted or not, the GOP's avcC is the same record.
  EXPECT_EQ(out.avcc, c3d::BuildAvcC(info.sps, info.pps));
}

TEST(H264Input, HeadersOnlyOnTheFirstIdrAreCachedForTheLaterOnes) {
  // headers_once_64x48.h264: like gop5, but the IDRs at 5 and 10 carry no SPS or PPS.
  const std::vector<std::string> units = Units("headers_once_64x48.h264");
  ASSERT_EQ(units.size(), 12u);
  const std::vector<std::string> reference = Units("gop5_64x48.h264");
  H264InputGate gate;
  for (std::size_t i = 0; i < units.size(); ++i) {
    SCOPED_TRACE(i);
    const c3d::H264AccessUnitInfo info = c3d::InspectH264AccessUnit(units[i]);
    EXPECT_EQ(info.has_sps, i == 0);
    const H264InputUnit out = gate.Offer("h264", units[i], 0.0);
    ASSERT_EQ(out.action, H264Action::kForward) << out.problem;
    EXPECT_EQ(out.keyframe, i % 5 == 0);
    EXPECT_EQ(out.parameter_sets_inserted, i == 5 || i == 10);
    // Each IDR now opens on the same SPS and PPS the reference stream carries in-band.
    if (out.keyframe) {
      const c3d::H264AccessUnitInfo sent = c3d::InspectH264AccessUnit(out.annexb);
      const c3d::H264AccessUnitInfo ref = c3d::InspectH264AccessUnit(reference[i]);
      EXPECT_TRUE(sent.opens_on_aud);
      EXPECT_EQ(sent.sps, ref.sps);
      EXPECT_EQ(sent.pps, ref.pps);
      EXPECT_EQ(out.avcc, c3d::BuildAvcC(ref.sps, ref.pps));
    }
  }
  EXPECT_EQ(gate.stats().parameter_sets_inserted, 2u);
  EXPECT_EQ(gate.stats().forwarded, 12u);
}

// A session ends and the next begins mid-stream: the parameter sets seen in the first still serve.
TEST(H264Input, TheCacheOutlivesReset) {
  const std::vector<std::string> units = Units("headers_once_64x48.h264");
  H264InputGate gate;
  gate.Offer("h264", units[0], 0.0);
  gate.Reset();
  EXPECT_EQ(gate.Offer("h264", units[1], 0.0).action, H264Action::kWaitingForKeyframe);
  const H264InputUnit out = gate.Offer("h264", units[5], 0.0);
  EXPECT_EQ(out.action, H264Action::kForward) << out.problem;
  EXPECT_TRUE(out.parameter_sets_inserted);
  EXPECT_EQ(out.gop, 1u);
}

// SPS and PPS in a message of their own, as some encoders send them ahead of the IDR.
TEST_F(GateTest, ParameterSetsAloneAreCached) {
  const c3d::H264AccessUnitInfo info = c3d::InspectH264AccessUnit(units_[0]);
  H264InputGate gate;
  H264InputUnit out = gate.Offer("h264", kStartCode + info.sps + kStartCode + info.pps, 0.0);
  EXPECT_EQ(out.action, H264Action::kParameterSets);
  EXPECT_EQ(gate.stats().parameter_sets_only, 1u);
  out = gate.Offer("h264", WithoutParameterSets(units_[0]), 0.0);
  ASSERT_EQ(out.action, H264Action::kForward) << out.problem;
  EXPECT_TRUE(out.parameter_sets_inserted);
  for (const std::uint64_t count : gate.stats().faults) EXPECT_EQ(count, 0u);
}

// An IDR before any SPS or PPS: dropped with its GOP, counted, and the next IDR with them is sent.
TEST_F(GateTest, AnIdrBeforeAnyParameterSetsWaitsForThem) {
  H264InputGate gate;
  std::vector<H264Action> actions;
  for (std::size_t i = 0; i < units_.size(); ++i) {
    const std::string unit = i == 0 ? WithoutParameterSets(units_[i]) : units_[i];
    const H264InputUnit out = gate.Offer("h264", unit, 0.0);
    actions.push_back(out.action);
    if (i == 0) {
      EXPECT_EQ(out.fault, H264Fault::kWaitingForParameterSets);
      EXPECT_NE(out.problem.find("PPS id 0"), std::string::npos) << out.problem;
    }
  }
  EXPECT_EQ(actions[0], H264Action::kFault);
  for (std::size_t i = 1; i < 5; ++i) EXPECT_EQ(actions[i], H264Action::kDroppedToKeyframe) << i;
  for (std::size_t i = 5; i < 12; ++i) EXPECT_EQ(actions[i], H264Action::kForward) << i;
  EXPECT_EQ(Faults(gate, H264Fault::kWaitingForParameterSets), 1u);
  EXPECT_EQ(Broken(gate, H264Fault::kWaitingForParameterSets), 1u);
  EXPECT_EQ(Lost(gate, H264Fault::kWaitingForParameterSets), 5u);
  EXPECT_EQ(gate.stats().waiting_for_keyframe, 0u);
  EXPECT_EQ(gate.stats().dropped_to_keyframe, 4u);
}

// A P frame lost before the node: the next one's frame_num skips, and its GOP is lost from there.
TEST_F(GateTest, AFrameLostUpstreamDropsTheRestOfItsGop) {
  H264InputGate gate;
  std::vector<H264Action> actions;
  for (std::size_t i = 0; i < units_.size(); ++i) {
    if (i == 2) continue;
    const H264InputUnit out = gate.Offer("h264", units_[i], 0.0);
    actions.push_back(out.action);
    if (i == 3) {
      EXPECT_EQ(out.fault, H264Fault::kFrameNumGap);
      EXPECT_NE(out.problem.find("from 1 to 3"), std::string::npos) << out.problem;
    }
  }
  EXPECT_EQ(actions, (std::vector<H264Action>{
                         H264Action::kForward, H264Action::kForward, H264Action::kFault,
                         H264Action::kDroppedToKeyframe, H264Action::kForward,
                         H264Action::kForward, H264Action::kForward, H264Action::kForward,
                         H264Action::kForward, H264Action::kForward, H264Action::kForward}));
  // Units 3 and 4: the gap itself (unit 2) never arrived, so the gate cannot count it.
  EXPECT_EQ(Lost(gate, H264Fault::kFrameNumGap), 2u);
  EXPECT_EQ(Broken(gate, H264Fault::kFrameNumGap), 1u);
}

TEST_F(GateTest, AnIdrLostUpstreamIsSeenByFrameNum) {
  H264InputGate gate;
  for (std::size_t i = 0; i < 5; ++i) gate.Offer("h264", units_[i], 0.0);
  // Unit 5, the IDR, never arrives; unit 6 has frame_num 1 after 4.
  const H264InputUnit out = gate.Offer("h264", units_[6], 0.0);
  EXPECT_EQ(out.action, H264Action::kFault);
  EXPECT_EQ(out.fault, H264Fault::kFrameNumGap);
}

TEST_F(GateTest, RefusesAnotherFormatAndNonAnnexBAndTwoPictures) {
  H264InputGate gate;
  H264InputUnit out = gate.Offer("h265", units_[0], 0.0);
  EXPECT_EQ(out.action, H264Action::kFault);
  EXPECT_EQ(out.fault, H264Fault::kFormat);
  EXPECT_NE(out.problem.find("h265"), std::string::npos);
  out = gate.Offer("h264", "\x01\x02\x03\x04" + units_[0].substr(4), 0.0);
  EXPECT_EQ(out.fault, H264Fault::kNotAnnexB);
  out = gate.Offer("h264", units_[0] + units_[1], 0.0);
  EXPECT_EQ(out.fault, H264Fault::kNotOneAccessUnit);
  EXPECT_NE(out.problem.find("2 picture(s)"), std::string::npos) << out.problem;
  // An SEI alone is no picture and no parameter set.
  out = gate.Offer("h264", Without(units_[0], {c3d::kNalSps, c3d::kNalPps, c3d::kNalIdr}), 0.0);
  EXPECT_EQ(out.fault, H264Fault::kNotOneAccessUnit);
  // The IDR with another format and the message with two pictures each cost a GOP. The bytes
  // that are not Annex B could not be read as an IDR, so the gate cannot say they were one.
  EXPECT_EQ(Broken(gate, H264Fault::kFormat), 1u);
  EXPECT_EQ(Broken(gate, H264Fault::kNotAnnexB), 0u);
  EXPECT_EQ(Broken(gate, H264Fault::kNotOneAccessUnit), 1u);
}

TEST_F(GateTest, ParameterSetsChangedInsideAGopBreakIt) {
  const std::vector<std::string> other = Units("crop_1920x1080.h264");
  H264InputGate gate;
  gate.Offer("h264", units_[0], 0.0);
  const c3d::H264AccessUnitInfo big = c3d::InspectH264AccessUnit(other[0]);
  const std::string with_sps = kStartCode + big.sps + units_[1];
  H264InputUnit out = gate.Offer("h264", with_sps, 0.0);
  EXPECT_EQ(out.fault, H264Fault::kParameterSetsChanged);
  EXPECT_NE(out.problem.find("SPS"), std::string::npos);
  EXPECT_EQ(gate.Offer("h264", units_[2], 0.0).action, H264Action::kDroppedToKeyframe);
  EXPECT_EQ(Lost(gate, H264Fault::kParameterSetsChanged), 2u);

  // A PPS unlike the GOP's (the baseline stream's, CAVLC) inside the next GOP.
  const c3d::H264AccessUnitInfo baseline =
      c3d::InspectH264AccessUnit(Units("baseline_64x48.h264")[0]);
  gate.Offer("h264", units_[5], 0.0);
  out = gate.Offer("h264", kStartCode + baseline.pps + units_[6], 0.0);
  EXPECT_EQ(out.fault, H264Fault::kParameterSetsChanged);
  EXPECT_NE(out.problem.find("PPS"), std::string::npos);
}

TEST_F(GateTest, BackwardStampInsideAGopBreaksIt) {
  H264InputGate gate;
  gate.Offer("h264", units_[0], 10.0);
  gate.Offer("h264", units_[1], 10.1);
  const H264InputUnit out = gate.Offer("h264", units_[2], 10.05);
  EXPECT_EQ(out.fault, H264Fault::kBackwardStamp);
  EXPECT_EQ(Broken(gate, H264Fault::kBackwardStamp), 1u);
}

// An FFMPEGPacket's keyframe flag and pts, as libav sets them: the flag on each IDR, the pts one
// up a frame. Claims that agree with the bytes change nothing.
c3d::H264PacketClaims Claims(bool keyframe, std::uint64_t pts) {
  c3d::H264PacketClaims claims;
  claims.keyframe_known = true;
  claims.keyframe = keyframe;
  claims.pts_known = true;
  claims.pts = pts;
  return claims;
}

TEST_F(GateTest, PacketClaimsThatAgreeWithTheBytesChangeNothing) {
  H264InputGate gate;
  for (std::size_t i = 0; i < units_.size(); ++i) {
    SCOPED_TRACE(i);
    const H264InputUnit out = gate.Offer("h264", units_[i], 0.1 * static_cast<double>(i),
                                         Claims(i % 5 == 0, 1000 + i));
    ASSERT_EQ(out.action, H264Action::kForward) << out.problem;
    EXPECT_EQ(out.annexb, kAud + units_[i]);
  }
  // A pts that repeats, as from a publisher that leaves it 0, and one that starts over at an IDR,
  // as from an encoder restarted for a new size, are no disagreement.
  gate.Reset();
  for (std::size_t i = 0; i < units_.size(); ++i) {
    const std::uint64_t pts = i < 5 ? 0 : i - 5;
    EXPECT_EQ(gate.Offer("h264", units_[i], 0.0, Claims(i % 5 == 0, pts)).action,
              H264Action::kForward)
        << i;
  }
  EXPECT_EQ(Faults(gate, H264Fault::kPacketDisagrees), 0u);
}

// A packet flagged a keyframe whose bytes hold a P slice: its bytes decide, it is not an IDR, and
// the disagreement breaks its GOP until the next IDR.
TEST_F(GateTest, AKeyframeFlagOnAFrameThatIsNoIdrIsAFault) {
  H264InputGate gate;
  std::vector<H264Action> actions;
  for (std::size_t i = 0; i < 7; ++i) {
    const H264InputUnit out = gate.Offer("h264", units_[i], 0.0, Claims(i % 5 == 0 || i == 2, i));
    actions.push_back(out.action);
    if (i == 2) {
      EXPECT_EQ(out.fault, H264Fault::kPacketDisagrees);
      EXPECT_NE(out.problem.find("flagged a keyframe, but its bytes hold no IDR"),
                std::string::npos)
          << out.problem;
    }
  }
  EXPECT_EQ(actions, (std::vector<H264Action>{
                         H264Action::kForward, H264Action::kForward, H264Action::kFault,
                         H264Action::kDroppedToKeyframe, H264Action::kDroppedToKeyframe,
                         H264Action::kForward, H264Action::kForward}));
  EXPECT_EQ(Faults(gate, H264Fault::kPacketDisagrees), 1u);
  EXPECT_EQ(Lost(gate, H264Fault::kPacketDisagrees), 3u);
  EXPECT_EQ(Broken(gate, H264Fault::kPacketDisagrees), 1u);
}

// An IDR whose packet is not flagged a keyframe: its GOP is lost whole.
TEST_F(GateTest, AnIdrNotFlaggedAKeyframeIsAFault) {
  H264InputGate gate;
  for (std::size_t i = 0; i < 5; ++i) gate.Offer("h264", units_[i], 0.0, Claims(i == 0, i));
  const H264InputUnit out = gate.Offer("h264", units_[5], 0.0, Claims(false, 5));
  EXPECT_EQ(out.action, H264Action::kFault);
  EXPECT_EQ(out.fault, H264Fault::kPacketDisagrees);
  EXPECT_NE(out.problem.find("holds an IDR slice but is not flagged a keyframe"),
            std::string::npos)
      << out.problem;
  for (std::size_t i = 6; i < 10; ++i) {
    EXPECT_EQ(gate.Offer("h264", units_[i], 0.0, Claims(false, i)).action,
              H264Action::kDroppedToKeyframe);
  }
  EXPECT_EQ(gate.Offer("h264", units_[10], 0.0, Claims(true, 10)).action, H264Action::kForward);
  EXPECT_EQ(Lost(gate, H264Fault::kPacketDisagrees), 5u);
  EXPECT_EQ(Broken(gate, H264Fault::kPacketDisagrees), 1u);
  // A unit whose message carries no flag is not checked.
  gate.Reset();
  c3d::H264PacketClaims pts_only;
  pts_only.pts_known = true;
  EXPECT_EQ(gate.Offer("h264", units_[0], 0.0, pts_only).action, H264Action::kForward);
}

// Inside a GOP with no B slices, a pts that goes back means the packets and their bytes disagree
// about the order of the frames.
TEST_F(GateTest, APtsThatGoesBackInsideAGopIsAFault) {
  H264InputGate gate;
  gate.Offer("h264", units_[0], 0.0, Claims(true, 10));
  gate.Offer("h264", units_[1], 0.0, Claims(false, 11));
  const H264InputUnit out = gate.Offer("h264", units_[2], 0.0, Claims(false, 9));
  EXPECT_EQ(out.fault, H264Fault::kPacketDisagrees);
  EXPECT_NE(out.problem.find("pts went back from 11 to 9"), std::string::npos) << out.problem;
  EXPECT_EQ(Broken(gate, H264Fault::kPacketDisagrees), 1u);
}

// What happens after the gate: a unit lost on the way to the session, or refused by it.
TEST_F(GateTest, LossesAfterTheGateAreCountedToTheirReason) {
  H264InputGate gate;
  ASSERT_EQ(gate.Offer("h264", units_[0], 0.0).action, H264Action::kForward);
  ASSERT_EQ(gate.Offer("h264", units_[1], 0.0).action, H264Action::kForward);
  // Unit 1 (index 1) was refused by the session; a unit already through the gate is dropped
  // after it, and unit 2 at the gate.
  gate.BreakGop(1, 1, H264Fault::kSessionRefused);
  gate.CountDroppedToKeyframe(1);
  EXPECT_EQ(gate.Offer("h264", units_[2], 0.0).action, H264Action::kDroppedToKeyframe);
  EXPECT_EQ(Faults(gate, H264Fault::kSessionRefused), 1u);
  EXPECT_EQ(Broken(gate, H264Fault::kSessionRefused), 1u);
  EXPECT_EQ(Lost(gate, H264Fault::kSessionRefused), 3u);
  for (std::size_t i = 3; i < 6; ++i) gate.Offer("h264", units_[i], 0.0);
  // A late unit of GOP 1 is still counted to the refusal after GOP 2 opened.
  gate.CountDroppedToKeyframe(1);
  EXPECT_EQ(Lost(gate, H264Fault::kSessionRefused), 6u);

  // Unit 6 (index 3, GOP 2) lost before the session, then one dropped after it.
  ASSERT_EQ(gate.Offer("h264", units_[6], 0.0).index, 3u);
  gate.BreakGop(3, 1, H264Fault::kLostBeforeSession);
  gate.CountDroppedToKeyframe(2);
  EXPECT_EQ(Lost(gate, H264Fault::kLostBeforeSession), 2u);
  EXPECT_EQ(Broken(gate, H264Fault::kLostBeforeSession), 1u);
  // The gate had GOP 2 open: the rest of it stops here.
  EXPECT_EQ(gate.Offer("h264", units_[7], 0.0).action, H264Action::kDroppedToKeyframe);
  EXPECT_EQ(Lost(gate, H264Fault::kLostBeforeSession), 3u);
  // A drop the gate never heard the reason for.
  gate.CountDroppedToKeyframe(7);
  EXPECT_EQ(Lost(gate, H264Fault::kLostBeforeSession), 4u);
  // Four after the gate, and units 2 to 4 and 7 at it.
  EXPECT_EQ(gate.stats().dropped_to_keyframe, 8u);
  // Two through BreakGop, four through CountDroppedToKeyframe.
  EXPECT_EQ(gate.stats().lost_after_gate, 6u);
}

// The caller's side of losses after the gate, as the ROS h264 camera's record does it
// (media_capture.cpp): forwarded units reach the session in index order, less those lost on the
// way, so a gap in the index is that many lost, reported to the gate whether the unit after it is
// a keyframe or not. A non-keyframe after a gap, or after a refusal, is dropped to the next
// keyframe.
struct AfterGate {
  // By the unit's place in the stream, not its forwarded index: which units the gate forwards
  // depends on when it hears of a loss.
  std::set<std::size_t> lost;     // forwarded, but never reach the session
  std::set<std::size_t> refused;  // the session refuses them
  std::uint64_t next_index = 0;
  bool chain_open = false;
  std::uint64_t chain_last = 0;
  std::vector<std::uint64_t> recorded;

  void Arrive(H264InputGate& gate, const H264InputUnit& unit, std::size_t place) {
    if (lost.count(place) != 0) return;
    if (unit.index > next_index) {
      gate.BreakGop(next_index, unit.index - next_index, H264Fault::kLostBeforeSession);
      chain_open = false;
    }
    if (unit.index >= next_index) next_index = unit.index + 1;
    if (!unit.keyframe && (!chain_open || unit.index != chain_last + 1)) {
      chain_open = false;
      gate.CountDroppedToKeyframe(unit.gop);
      return;
    }
    chain_open = true;
    chain_last = unit.index;
    if (refused.count(place) != 0) {
      chain_open = false;
      gate.BreakGop(unit.index, 1, H264Fault::kSessionRefused);
      return;
    }
    recorded.push_back(unit.index);
  }
};

// Offers every unit and hands each forwarded one to `after`: as it leaves the gate, or, when
// `held`, only once all have gone through it, as when the tf hold is still holding them all.
void OfferAndArrive(const std::vector<std::string>& units, H264InputGate& gate, AfterGate& after,
         bool held) {
  std::vector<std::pair<H264InputUnit, std::size_t>> forwarded;
  for (std::size_t place = 0; place < units.size(); ++place) {
    H264InputUnit unit = gate.Offer("h264", units[place], 0.0);
    if (unit.action != H264Action::kForward) continue;
    if (held) {
      forwarded.emplace_back(std::move(unit), place);
    } else {
      after.Arrive(gate, unit, place);
    }
  }
  for (const auto& unit : forwarded) after.Arrive(gate, unit.first, unit.second);
}

// gop10_64x48.h264: 30 units, IDRs at 0, 10 and 20.
class LossAfterGateTest : public ::testing::TestWithParam<bool> {
 protected:
  // Loses the units `lost` names on the way to the session; returns the gate after.
  H264InputGate Lose(std::set<std::size_t> lost) {
    H264InputGate gate;
    after_.lost = std::move(lost);
    OfferAndArrive(units_, gate, after_, GetParam());
    return gate;
  }
  // Every forwarded unit is either recorded or counted lost after the gate.
  void ExpectAccountedFor(const H264InputGate& gate) {
    EXPECT_EQ(gate.stats().forwarded, after_.recorded.size() + gate.stats().lost_after_gate);
  }
  std::vector<std::string> units_ = Units("gop10_64x48.h264");
  AfterGate after_;
};

INSTANTIATE_TEST_SUITE_P(AsTheyLeaveOrHeld, LossAfterGateTest, ::testing::Bool());

// k frames lost in a row inside a GOP cost the rest of it, k or not: units 3 to 9.
TEST_P(LossAfterGateTest, ARunLostInsideAGopCostsTheRestOfIt) {
  for (const std::uint64_t k : {1u, 3u, 6u}) {
    SCOPED_TRACE(k);
    after_ = AfterGate{};
    std::set<std::size_t> lost;
    for (std::size_t i = 3; i < 3 + k; ++i) lost.insert(i);
    const H264InputGate gate = Lose(lost);
    EXPECT_EQ(Faults(gate, H264Fault::kLostBeforeSession), 1u);
    EXPECT_EQ(Broken(gate, H264Fault::kLostBeforeSession), 1u);
    EXPECT_EQ(Lost(gate, H264Fault::kLostBeforeSession), 7u);
    EXPECT_EQ(after_.recorded.size(), 23u);
    ExpectAccountedFor(gate);
  }
}

// The last two frames of GOP 1: they alone are lost, and seen at the next IDR, which is sent.
TEST_P(LossAfterGateTest, ALostTailOfAGopIsCountedAtTheNextKeyframe) {
  const H264InputGate gate = Lose({8, 9});
  EXPECT_EQ(Faults(gate, H264Fault::kLostBeforeSession), 1u);
  EXPECT_EQ(Broken(gate, H264Fault::kLostBeforeSession), 1u);
  EXPECT_EQ(Lost(gate, H264Fault::kLostBeforeSession), 2u);
  EXPECT_EQ(after_.recorded.size(), 28u);
  EXPECT_EQ(after_.recorded[8], 10u);  // its index: every unit was forwarded
  ExpectAccountedFor(gate);
}

// An IDR lost costs its whole GOP; the first of the session too.
TEST_P(LossAfterGateTest, ALostIdrCostsItsWholeGop) {
  for (const std::size_t idr : {10u, 0u}) {
    SCOPED_TRACE(idr);
    after_ = AfterGate{};
    const H264InputGate gate = Lose({idr});
    EXPECT_EQ(Faults(gate, H264Fault::kLostBeforeSession), 1u);
    EXPECT_EQ(Broken(gate, H264Fault::kLostBeforeSession), 1u);
    EXPECT_EQ(Lost(gate, H264Fault::kLostBeforeSession), 10u);
    EXPECT_EQ(after_.recorded.size(), 20u);
    ExpectAccountedFor(gate);
  }
}

// A run across an IDR: the tail of GOP 1 and all of GOP 2, two GOPs broken by one fault.
TEST_P(LossAfterGateTest, ARunAcrossAnIdrBreaksBothGops) {
  const H264InputGate gate = Lose({8, 9, 10, 11, 12});
  EXPECT_EQ(Faults(gate, H264Fault::kLostBeforeSession), 1u);
  EXPECT_EQ(Broken(gate, H264Fault::kLostBeforeSession), 2u);
  EXPECT_EQ(Lost(gate, H264Fault::kLostBeforeSession), 12u);
  EXPECT_EQ(after_.recorded.size(), 18u);
  ExpectAccountedFor(gate);
}

// A frame refused by the session, and a later one of the same GOP lost on the way: the GOP
// breaks once, to the refusal, and the lost one counts to it as the rest of that GOP.
TEST_P(LossAfterGateTest, ALossInAGopAlreadyBrokenBreaksNothingMore) {
  after_.refused = {3};
  const H264InputGate gate = Lose({6});
  EXPECT_EQ(Broken(gate, H264Fault::kSessionRefused), 1u);
  EXPECT_EQ(Lost(gate, H264Fault::kSessionRefused), 7u);
  EXPECT_EQ(Broken(gate, H264Fault::kLostBeforeSession), 0u);
  EXPECT_EQ(Lost(gate, H264Fault::kLostBeforeSession), 0u);
  EXPECT_EQ(after_.recorded.size(), 23u);
  ExpectAccountedFor(gate);
}

// A GOP is counted broken once, however its breaks are heard of: here a unit lost after the gate
// is reported only after the gate has faulted the same GOP, or another, for a frame removed before
// it (v3-d1's repros, on gop10 three times over: GOPs of 10 from 0). Each case breaks exactly two
// GOPs, whatever the reasons they are counted to, and as the units leave the gate or held.
TEST(H264Input, AGopIsCountedBrokenOnceWhenItsBreaksArriveLate) {
  std::vector<std::string> stream;
  for (int i = 0; i < 3; ++i) {
    const std::vector<std::string> units = Units("gop10_64x48.h264");
    stream.insert(stream.end(), units.begin(), units.end());
  }
  ASSERT_EQ(stream.size(), 90u);
  struct Case {
    std::set<std::size_t> lost, removed;  // by place in the whole stream
  };
  for (const Case& c : {Case{{60}, {65, 88}}, Case{{21, 30, 31}, {22, 32}}}) {
    for (const bool held : {false, true}) {
      SCOPED_TRACE(std::to_string(*c.lost.begin()) + (held ? " held" : " as they leave"));
      std::vector<std::string> offered;
      AfterGate after;
      for (std::size_t place = 0; place < stream.size(); ++place) {
        if (c.removed.count(place) != 0) continue;
        if (c.lost.count(place) != 0) after.lost.insert(offered.size());
        offered.push_back(stream[place]);
      }
      H264InputGate gate;
      OfferAndArrive(offered, gate, after, held);
      std::uint64_t broken = 0;
      for (int i = 0; i < c3d::kH264FaultKinds; ++i) broken += gate.stats().gops_broken[i];
      EXPECT_EQ(broken, 2u);
      EXPECT_EQ(gate.stats().forwarded, after.recorded.size() + gate.stats().lost_after_gate);
    }
  }
}

// With `keep: keyframes` each IDR is a GOP of its own: losing one costs that frame alone, and the
// frames the gate leaves out are still counted as skipped, not dropped.
TEST(H264Input, ALostKeyframeWithKeepKeyframesCostsItAlone) {
  for (const bool held : {false, true}) {
    SCOPED_TRACE(held);
    H264InputGate gate(H264InputOptions{H264Keep::kKeyframes, 1});
    AfterGate after;
    after.lost = {10};  // the IDR of GOP 2, forwarded as index 1
    OfferAndArrive(Units("gop10_64x48.h264"), gate, after, held);
    EXPECT_EQ(gate.stats().forwarded, 3u);
    EXPECT_EQ(gate.stats().skipped, 27u);
    EXPECT_EQ(Broken(gate, H264Fault::kLostBeforeSession), 1u);
    EXPECT_EQ(Lost(gate, H264Fault::kLostBeforeSession), 1u);
    EXPECT_EQ(after.recorded, (std::vector<std::uint64_t>{0, 2}));
    EXPECT_EQ(gate.stats().forwarded, after.recorded.size() + gate.stats().lost_after_gate);
  }
}

// --- Profile, chroma, bit depth and level -------------------------------------------------------

H264InputUnit FirstUnit(const std::string& fixture) {
  H264InputGate gate;
  return gate.Offer("h264", Units(fixture).front(), 0.0);
}

TEST(H264Input, TakesConstrainedBaselineMainAndHigh) {
  // baseline_64x48.h264 is x264's "baseline", which is Constrained Baseline.
  const c3d::H264AccessUnitInfo baseline =
      c3d::InspectH264AccessUnit(Units("baseline_64x48.h264").front());
  ASSERT_TRUE(baseline.sps_parsed);
  EXPECT_EQ(c3d::H264ProfileName(baseline.sps_info), "Constrained Baseline");
  EXPECT_EQ(c3d::H264InputSpsProblem(baseline.sps_info), "");
  for (const char* fixture : {"baseline_64x48.h264", "main_64x48.h264", "gop5_64x48.h264",
                              "cqm_64x48.h264", "crop_1920x1080.h264"}) {
    SCOPED_TRACE(fixture);
    H264InputGate gate;
    for (const std::string& unit : Units(fixture)) {
      const H264InputUnit out = gate.Offer("h264", unit, 0.0);
      EXPECT_EQ(out.action, H264Action::kForward) << out.problem;
    }
  }
  const c3d::H264AccessUnitInfo main = c3d::InspectH264AccessUnit(Units("main_64x48.h264")[0]);
  EXPECT_EQ(c3d::H264ProfileName(main.sps_info), "Main");
  // A Baseline SPS without constraint_set1 is plain Baseline, and taken too.
  c3d::H264Sps plain = baseline.sps_info;
  plain.constraint_flags = 0;
  EXPECT_EQ(c3d::H264ProfileName(plain), "Baseline");
  EXPECT_EQ(c3d::H264InputSpsProblem(plain), "");
}

TEST(H264Input, RefusesHigh10) {
  const H264InputUnit out = FirstUnit("high10_64x48.h264");
  EXPECT_EQ(out.action, H264Action::kFault);
  EXPECT_EQ(out.fault, H264Fault::kUnsupportedProfile);
  EXPECT_NE(out.problem.find("High 10 profile (profile_idc 110)"), std::string::npos)
      << out.problem;
  EXPECT_NE(out.problem.find("10-bit"), std::string::npos) << out.problem;
}

TEST(H264Input, Refuses422) {
  const H264InputUnit out = FirstUnit("yuv422_64x48.h264");
  EXPECT_EQ(out.fault, H264Fault::kUnsupportedProfile);
  EXPECT_NE(out.problem.find("High 4:2:2 profile (profile_idc 122)"), std::string::npos)
      << out.problem;
  EXPECT_NE(out.problem.find("4:2:2 chroma (chroma_format_idc 2)"), std::string::npos)
      << out.problem;
}

TEST(H264Input, RefusesALevelAbove51) {
  const H264InputUnit out = FirstUnit("level52_64x48.h264");
  EXPECT_EQ(out.fault, H264Fault::kUnsupportedProfile);
  EXPECT_NE(out.problem.find("level 5.2 (level_idc 52)"), std::string::npos) << out.problem;
  // Nothing else is wrong with it.
  EXPECT_EQ(out.problem.find("profile ("), std::string::npos) << out.problem;
}

TEST(H264Input, LevelNames) {
  c3d::H264Sps sps;
  sps.profile_idc = 66;
  sps.level_idc = 51;
  EXPECT_EQ(c3d::H264LevelName(sps), "5.1");
  EXPECT_EQ(c3d::H264InputSpsProblem(sps), "");
  sps.level_idc = 9;
  EXPECT_EQ(c3d::H264LevelName(sps), "1b");
  sps.level_idc = 11;
  sps.constraint_flags = 0x10;  // constraint_set3
  EXPECT_EQ(c3d::H264LevelName(sps), "1b");
  sps.profile_idc = 100;
  EXPECT_EQ(c3d::H264LevelName(sps), "1.1");
}

TEST_F(GateTest, RefusesParameterSetsItCannotRead) {
  const c3d::H264AccessUnitInfo info = c3d::InspectH264AccessUnit(units_[0]);
  const std::string idr = WithoutParameterSets(units_[0]);
  H264InputGate gate;
  // An SPS cut off after its level.
  H264InputUnit out = gate.Offer("h264", kStartCode + info.sps.substr(0, 4) + idr, 0.0);
  EXPECT_EQ(out.fault, H264Fault::kUnreadableParameterSets);
  EXPECT_NE(out.problem.find("SPS"), std::string::npos) << out.problem;
  // A PPS of its header byte alone.
  out = gate.Offer("h264", kStartCode + info.sps + kStartCode + std::string("\x68", 1) + idr, 0.0);
  EXPECT_EQ(out.fault, H264Fault::kUnreadableParameterSets);
  EXPECT_NE(out.problem.find("PPS"), std::string::npos) << out.problem;
  // Neither unit's parameter sets were cached: the stream still waits for good ones.
  out = gate.Offer("h264", idr, 0.0);
  EXPECT_EQ(out.fault, H264Fault::kWaitingForParameterSets);
}

// --- Changes at an IDR ---------------------------------------------------------------------------

// size_change_64x48_96x64.h264: five frames at 64x48, then five at 96x64, each from an IDR.
TEST(H264Input, ANewSizeAtAnIdrOpensAGopWithItsOwnAvcc) {
  const std::vector<std::string> units = Units("size_change_64x48_96x64.h264");
  ASSERT_EQ(units.size(), 10u);
  H264InputGate gate;
  std::vector<std::string> avccs;
  for (std::size_t i = 0; i < units.size(); ++i) {
    SCOPED_TRACE(i);
    const H264InputUnit out = gate.Offer("h264", units[i], 0.0);
    ASSERT_EQ(out.action, H264Action::kForward) << out.problem;
    EXPECT_EQ(out.gop, i / 5 + 1);
    EXPECT_EQ(out.width, i < 5 ? 64 : 96);
    EXPECT_EQ(out.height, i < 5 ? 48 : 64);
    if (out.keyframe) avccs.push_back(out.avcc);
  }
  ASSERT_EQ(avccs.size(), 2u);
  EXPECT_NE(avccs[0], avccs[1]);
  EXPECT_EQ(gate.stats().parameter_set_changes, 1u);
}

// The same change inside a GOP is a fault: the 96x64 SPS on a 64x48 P frame.
TEST(H264Input, ANewSizeInsideAGopIsAFault) {
  const std::vector<std::string> units = Units("size_change_64x48_96x64.h264");
  const c3d::H264AccessUnitInfo big = c3d::InspectH264AccessUnit(units[5]);
  H264InputGate gate;
  gate.Offer("h264", units[0], 0.0);
  const H264InputUnit out = gate.Offer("h264", kStartCode + big.sps + units[1], 0.0);
  EXPECT_EQ(out.fault, H264Fault::kParameterSetsChanged);
}

TEST(H264Input, EveryFaultHasItsOwnName) {
  std::set<std::string> names;
  for (int i = 0; i < c3d::kH264FaultKinds; ++i) {
    const std::string name = c3d::H264FaultName(static_cast<H264Fault>(i));
    EXPECT_NE(name, "unknown") << i;
    EXPECT_EQ(name.find("experimental"), std::string::npos);
    names.insert(name);
  }
  EXPECT_EQ(names.size(), static_cast<std::size_t>(c3d::kH264FaultKinds));
  EXPECT_STREQ(c3d::H264FaultName(H264Fault::kWaitingForParameterSets),
               "waiting_for_parameter_sets");
}

}  // namespace
