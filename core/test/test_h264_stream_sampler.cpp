// The stream sampler `doctor` and the start-up line report from, on libx264 streams from
// fixtures/h264 (fixtures/h264/README.md says how each was made). Units are padded with filler
// data to sizes the test chooses, so the bitrate, chunk and seek figures are known exactly.
#include <gtest/gtest.h>

#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "c3d/h264_inspect.hpp"
#include "c3d/h264_stream_sampler.hpp"

using c3d::FormatH264StreamReport;
using c3d::H264CheckStatus;
using c3d::H264ContractItem;
using c3d::H264ParameterSetPlacement;
using c3d::H264SamplerOptions;
using c3d::H264StreamReport;
using c3d::H264StreamSampler;

namespace {

const std::string kAud("\x00\x00\x00\x01\x09\xF0", 6);

std::vector<std::string> Units(const std::string& name) {
  std::ifstream in(std::string(C3D_H264_FIXTURES) + "/" + name, std::ios::binary);
  EXPECT_TRUE(in.good()) << name;
  return c3d::SplitH264AccessUnits(
      std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()));
}

// `unit` opening on an AUD, so the gate forwards it as it is, and padded with a filler data NAL
// unit (type 12: 0xFF bytes, then the stop bit) to exactly `size` bytes.
std::string Padded(const std::string& unit, std::size_t size) {
  std::string out = kAud + unit;
  const std::size_t filler_overhead = 4 + 1 + 1;  // start code, NAL header, 0x80
  EXPECT_GE(size, out.size() + filler_overhead);
  out += std::string("\x00\x00\x00\x01\x0C", 5);
  out += std::string(size - out.size() - 1, '\xFF');
  out += '\x80';
  return out;
}

const c3d::H264ContractCheck& Check(const H264StreamReport& report, H264ContractItem item) {
  return report.contract.at(static_cast<std::size_t>(item));
}

bool HasWarning(const H264StreamReport& report, const std::string& part) {
  for (const std::string& warning : report.warnings) {
    if (warning.find(part) != std::string::npos) return true;
  }
  return false;
}

// gop5_64x48.h264's first 10 units are two whole GOPs of 5 (IDRs at 0 and 5, SPS and PPS on
// each); played over and over they make a stream of GOPs of 5 frames.
std::vector<std::string> Gop5Loop() {
  std::vector<std::string> units = Units("gop5_64x48.h264");
  units.resize(10);
  return units;
}

}  // namespace

TEST(H264StreamSampler, KnownGopSizeAndRateGiveKnownFigures) {
  const std::vector<std::string> loop = Gop5Loop();
  H264StreamSampler sampler;
  // 4 GOPs of 5 frames at 4 fps: a keyframe every 1.25 s. Each frame 187,500 bytes, so a GOP is
  // 937,500, except the second, whose frames are twice that.
  for (int i = 0; i < 20; ++i) {
    const std::size_t size = i / 5 == 1 ? 375000 : 187500;
    sampler.Offer("h264", Padded(loop[i % 10], size), 0.25 * i, 100.0 + 0.25 * i + 0.01);
  }
  const H264StreamReport r = sampler.Report();
  EXPECT_EQ(r.units, 20u);
  EXPECT_EQ(r.frames, 20u);
  EXPECT_EQ(r.keyframes, 4u);
  // The fourth GOP has no IDR after it yet.
  EXPECT_EQ(r.complete_gops, 3u);
  EXPECT_TRUE(r.enough);
  EXPECT_FALSE(r.timing_from_receive);
  EXPECT_DOUBLE_EQ(r.duration_s, 4.75);
  EXPECT_DOUBLE_EQ(r.fps_stamps, 4.0);
  EXPECT_NEAR(r.fps_receive, 4.0, 1e-9);
  EXPECT_DOUBLE_EQ(r.keyframe_interval_frames, 5.0);
  EXPECT_DOUBLE_EQ(r.keyframe_interval_s, 1.25);
  EXPECT_EQ(r.keyframe_interval_max_frames, 5u);
  EXPECT_DOUBLE_EQ(r.keyframe_interval_max_s, 1.25);
  // (937,500 + 1,875,000 + 937,500) bytes over 3.75 s.
  EXPECT_DOUBLE_EQ(r.bitrate_bit_s, 8e6);
  EXPECT_DOUBLE_EQ(r.bitrate_largest_gop_bit_s, 12e6);
  EXPECT_EQ(r.chunk_median_bytes, 937500u);
  EXPECT_EQ(r.chunk_max_bytes, 1875000u);
  EXPECT_DOUBLE_EQ(r.mb_per_minute, 60.0);
  EXPECT_EQ(r.spool_max_bytes, 1024ull * 1024 * 1024);
  // As the spool keeps a camera chunk: base64, 4 bytes for every 3.
  EXPECT_DOUBLE_EQ(r.spool_minutes, 1073741824.0 / (60e6 * 4.0 / 3.0));
  // chunk bytes / 15 Mbit/s.
  EXPECT_DOUBLE_EQ(r.viewer_bandwidth_bit_s, 15e6);
  EXPECT_DOUBLE_EQ(r.cold_seek_median_s, 0.5);
  EXPECT_DOUBLE_EQ(r.cold_seek_max_s, 1.0);

  EXPECT_FALSE(r.b_frames);
  EXPECT_EQ(r.parameter_sets, H264ParameterSetPlacement::kEveryIdr);
  EXPECT_TRUE(r.sps_seen);
  EXPECT_EQ(r.profile, "High");
  EXPECT_FALSE(r.level.empty());
  EXPECT_EQ(r.width, 64u);
  EXPECT_EQ(r.height, 48u);
  EXPECT_TRUE(r.resolution_changes.empty());
  ASSERT_EQ(r.contract.size(), static_cast<std::size_t>(c3d::kH264ContractItems));
  for (const c3d::H264ContractCheck& check : r.contract) {
    EXPECT_EQ(check.status, H264CheckStatus::kPass) << c3d::H264ContractItemName(check.item);
  }
  EXPECT_FALSE(r.contract_failed);
  // 1.9 MB chunks, 1.25 s, 64 wide: nothing to warn about.
  EXPECT_TRUE(r.warnings.empty());
  EXPECT_EQ(r.gate.forwarded, 20u);

  const std::string text = FormatH264StreamReport(r, "wrist");
  EXPECT_EQ(text.rfind("wrist: 64x48 High ", 0), 0u) << text;
  EXPECT_NE(text.find("offline, a 1024 MiB spool keeps the last 13 min of this camera alone"),
            std::string::npos)
      << text;
  EXPECT_NE(text.find("8.0 Mbit/s mean, 12 Mbit/s in the largest GOP"), std::string::npos) << text;
  EXPECT_NE(text.find("60 MB a minute"), std::string::npos) << text;
  EXPECT_NE(text.find("0.94 MB median, 1.9 MB max"), std::string::npos) << text;
  EXPECT_NE(text.find("about 0.50 s, 1.0 s for the largest, at 15 Mbit/s"), std::string::npos)
      << text;
  EXPECT_NE(text.find("contract: passes; parameter sets on every IDR; no B-frames"),
            std::string::npos)
      << text;
  EXPECT_EQ(text.find("PROVISIONAL"), std::string::npos) << text;
}

TEST(H264StreamSampler, OptionsSetTheSpoolAndTheViewersBandwidth) {
  const std::vector<std::string> loop = Gop5Loop();
  H264SamplerOptions options;
  options.spool_max_bytes = 120000000;
  options.viewer_bandwidth_bit_s = 50e6;
  H264StreamSampler sampler(options);
  for (int i = 0; i < 11; ++i) sampler.Offer("h264", Padded(loop[i % 10], 187500), 0.25 * i, 0);
  const H264StreamReport r = sampler.Report();
  EXPECT_EQ(r.complete_gops, 2u);
  EXPECT_DOUBLE_EQ(r.bitrate_bit_s, 6e6);
  EXPECT_DOUBLE_EQ(r.mb_per_minute, 45.0);
  EXPECT_DOUBLE_EQ(r.spool_minutes, 2.0);
  EXPECT_DOUBLE_EQ(r.cold_seek_max_s, 937500 * 8 / 50e6);
  // No receive times: no rate by arrival.
  EXPECT_EQ(r.fps_receive, 0.0);
}

TEST(H264StreamSampler, BigChunksAndLongIntervalsWarnButPass) {
  const std::vector<std::string> loop = Gop5Loop();
  H264StreamSampler sampler;
  // 1 fps: a keyframe every 5 s, and 2.5 MB chunks.
  for (int i = 0; i < 11; ++i) sampler.Offer("h264", Padded(loop[i % 10], 500000), i, i);
  const H264StreamReport r = sampler.Report();
  EXPECT_DOUBLE_EQ(r.keyframe_interval_s, 5.0);
  EXPECT_EQ(r.chunk_max_bytes, 2500000u);
  EXPECT_FALSE(r.contract_failed);
  EXPECT_TRUE(HasWarning(r, "chunks reach 2.5 MB (over ~2.0 MB)"));
  EXPECT_TRUE(HasWarning(r, "keyframes up to 5.0 s apart (over ~2.0 s; mean 5.0 s over 2 "
                            "complete GOPs)"));
  // 64 wide is not HD.
  EXPECT_FALSE(HasWarning(r, "advice for HD"));
  EXPECT_FALSE(r.hd_keyframe_advice);
  EXPECT_EQ(r.warnings.size(), 2u);
}

TEST(H264StreamSampler, HdWithALongIntervalIsAdvisedOneSecond) {
  // crop_1920x1080.h264: 2 IDRs, so every frame opens a GOP of its own.
  const std::vector<std::string> units = Units("crop_1920x1080.h264");
  ASSERT_EQ(units.size(), 2u);
  H264StreamSampler sampler;
  // 2 s apart: at the interval warning's line, not over it, and over the HD advice's.
  for (int i = 0; i < 4; ++i) sampler.Offer("h264", units[i % 2], 2.0 * i, 2.0 * i);
  const H264StreamReport r = sampler.Report();
  EXPECT_EQ(r.width, 1920u);
  EXPECT_EQ(r.height, 1080u);
  EXPECT_DOUBLE_EQ(r.keyframe_interval_s, 2.0);
  EXPECT_DOUBLE_EQ(r.keyframe_interval_frames, 1.0);
  EXPECT_FALSE(HasWarning(r, "keyframes up to"));
  EXPECT_TRUE(HasWarning(r, "advice for HD (1920x1080): a keyframe interval of about 1.0 s "
                            "(1 frame at 0.50 fps)"));
  EXPECT_TRUE(r.hd_keyframe_advice);
  EXPECT_EQ(r.warnings.size(), 1u);
}

// HD alone is not advised: keyframes a sixth of a second apart need no advice on their interval,
// whatever the chunks weigh.
TEST(H264StreamSampler, HdWithAShortIntervalIsNotAdvised) {
  const std::vector<std::string> units = Units("gop5_1280x720.h264");
  ASSERT_EQ(units.size(), 6u);
  H264StreamSampler sampler;
  // 30 fps, GOPs of 5 frames of 0.5 MB: 2.5 MB chunks, 0.17 s apart.
  for (int i = 0; i < 11; ++i) {
    sampler.Offer("h264", Padded(units[i % 5], 500000), i / 30.0, i / 30.0);
  }
  const H264StreamReport r = sampler.Report();
  EXPECT_EQ(r.width, 1280u);
  EXPECT_TRUE(HasWarning(r, "chunks reach 2.5 MB (over ~2.0 MB)"));
  EXPECT_FALSE(HasWarning(r, "advice for HD"));
  EXPECT_FALSE(r.hd_keyframe_advice);
}

TEST(H264StreamSampler, BFramesFailTheContract) {
  const std::vector<std::string> units = Units("bframes_64x48.h264");
  H264StreamSampler sampler;
  for (std::size_t i = 0; i < units.size(); ++i) {
    sampler.Offer("h264", units[i], 0.1 * static_cast<double>(i), 0);
  }
  const H264StreamReport r = sampler.Report();
  EXPECT_TRUE(r.b_frames);
  EXPECT_TRUE(r.contract_failed);
  EXPECT_TRUE(r.gate.stopped);
  const c3d::H264ContractCheck& b = Check(r, H264ContractItem::kNoBFrames);
  EXPECT_EQ(b.status, H264CheckStatus::kFail);
  EXPECT_EQ(b.faults, 1u);
  EXPECT_NE(b.reason.find("the stream has B-frames"), std::string::npos) << b.reason;
  // The stream is still measured: every frame, the GOPs and their sizes.
  EXPECT_EQ(r.frames, units.size());
  EXPECT_GE(r.complete_gops, 1u);
  EXPECT_GT(r.chunk_max_bytes, 0u);
  EXPECT_EQ(Check(r, H264ContractItem::kProfile).status, H264CheckStatus::kPass);

  const std::string text = FormatH264StreamReport(r, "cam");
  EXPECT_NE(text.find("contract: FAILS"), std::string::npos) << text;
  EXPECT_NE(text.find("  FAIL no B-frames (1x): the stream has B-frames"), std::string::npos)
      << text;
}

TEST(H264StreamSampler, ParameterSetsSentOncePass) {
  // headers_once_64x48.h264: SPS and PPS on the first IDR only; IDRs at 0, 5 and 10.
  const std::vector<std::string> units = Units("headers_once_64x48.h264");
  ASSERT_EQ(units.size(), 12u);
  H264StreamSampler sampler;
  for (std::size_t i = 0; i < units.size(); ++i) {
    sampler.Offer("h264", units[i], 0.1 * static_cast<double>(i), 0);
  }
  const H264StreamReport r = sampler.Report();
  EXPECT_EQ(r.parameter_sets, H264ParameterSetPlacement::kOnce);
  EXPECT_FALSE(r.contract_failed);
  EXPECT_EQ(Check(r, H264ContractItem::kParameterSets).status, H264CheckStatus::kPass);
  EXPECT_EQ(r.gate.parameter_sets_inserted, 2u);
  EXPECT_EQ(r.complete_gops, 2u);
  EXPECT_TRUE(r.enough);
  EXPECT_EQ(r.width, 64u);
  EXPECT_NE(FormatH264StreamReport(r, "cam").find("parameter sets once;"), std::string::npos);
}

// The same stream joined after its only SPS and PPS went by. The contract allows that, and no
// sample can tell it from a camera that never sends them, so it is not checked rather than failed.
TEST(H264StreamSampler, ParameterSetsThatWentByBeforeTheSampleAreNotChecked) {
  const std::vector<std::string> units = Units("headers_once_64x48.h264");
  H264StreamSampler sampler;
  for (std::size_t i = 5; i < units.size(); ++i) {
    sampler.Offer("h264", units[i], 0.1 * static_cast<double>(i), 0);
  }
  const H264StreamReport r = sampler.Report();
  EXPECT_EQ(r.parameter_sets, H264ParameterSetPlacement::kMissing);
  const c3d::H264ContractCheck& ps = Check(r, H264ContractItem::kParameterSets);
  EXPECT_EQ(ps.status, H264CheckStatus::kNotChecked);
  EXPECT_EQ(ps.faults, 2u);
  EXPECT_EQ(ps.reason, "2 IDRs sampled referred to parameter sets that no message before them in "
                       "the sample carried: within the contract if the camera sent them before "
                       "the sample began");
  EXPECT_FALSE(r.contract_failed);
  EXPECT_FALSE(r.sps_seen);
  EXPECT_EQ(Check(r, H264ContractItem::kProfile).status, H264CheckStatus::kNotChecked);
  const std::string text = FormatH264StreamReport(r, "cam");
  EXPECT_NE(text.find("contract: passes; parameter sets not in the sample;"), std::string::npos)
      << text;
  EXPECT_NE(text.find("not checked yet: profile: no SPS sampled; parameter sets: 2 IDRs sampled "
                      "referred to"),
            std::string::npos)
      << text;
}

TEST(H264StreamSampler, TooFewGopsIsProvisional) {
  const std::vector<std::string> loop = Gop5Loop();
  H264StreamSampler sampler;
  for (int i = 0; i < 7; ++i) sampler.Offer("h264", Padded(loop[i], 4000), 0.25 * i, 0);
  const H264StreamReport r = sampler.Report();
  EXPECT_EQ(r.complete_gops, 1u);
  EXPECT_FALSE(r.enough);
  EXPECT_DOUBLE_EQ(r.keyframe_interval_s, 1.25);
  EXPECT_FALSE(r.contract_failed);
  EXPECT_NE(FormatH264StreamReport(r, "cam").find("1 complete GOP: PROVISIONAL"),
            std::string::npos);
}

TEST(H264StreamSampler, NoKeyframeYetIsNotChecked) {
  const std::vector<std::string> loop = Gop5Loop();
  H264StreamSampler sampler;
  // Joined just after an IDR: four P frames.
  for (int i = 1; i < 5; ++i) sampler.Offer("h264", Padded(loop[i], 4000), 0.25 * i, 0);
  const H264StreamReport r = sampler.Report();
  EXPECT_EQ(r.keyframes, 0u);
  EXPECT_EQ(r.complete_gops, 0u);
  EXPECT_FALSE(r.enough);
  EXPECT_FALSE(r.contract_failed);
  const c3d::H264ContractCheck& keyframes = Check(r, H264ContractItem::kKeyframes);
  EXPECT_EQ(keyframes.status, H264CheckStatus::kNotChecked);
  EXPECT_NE(keyframes.reason.find("no IDR in 4 frames"), std::string::npos) << keyframes.reason;
  EXPECT_EQ(r.parameter_sets, H264ParameterSetPlacement::kNotSeen);
  // A bitrate from the frames alone: 3 frames' bytes over the 0.75 s they cover.
  EXPECT_DOUBLE_EQ(r.bitrate_bit_s, 8.0 * 12000 / 0.75);
  EXPECT_NE(FormatH264StreamReport(r, "cam").find("not checked yet: "), std::string::npos);
}

TEST(H264StreamSampler, SizeChangeAtAnIdrIsReported) {
  const std::vector<std::string> units = Units("size_change_64x48_96x64.h264");
  ASSERT_EQ(units.size(), 10u);
  H264StreamSampler sampler;
  for (std::size_t i = 0; i < units.size(); ++i) {
    sampler.Offer("h264", units[i], 0.1 * static_cast<double>(i), 0);
  }
  const H264StreamReport r = sampler.Report();
  EXPECT_FALSE(r.contract_failed);
  ASSERT_EQ(r.resolution_changes.size(), 1u);
  EXPECT_EQ(r.resolution_changes[0].frame, 5u);
  EXPECT_EQ(r.resolution_changes[0].from_width, 64u);
  EXPECT_EQ(r.resolution_changes[0].to_width, 96u);
  EXPECT_EQ(r.resolution_changes[0].to_height, 64u);
  EXPECT_EQ(r.width, 96u);
  const std::string text = FormatH264StreamReport(r, "cam");
  EXPECT_NE(text.find("size changed at frame 5, an IDR: 64x48 to 96x64"), std::string::npos)
      << text;
}

TEST(H264StreamSampler, AGopOverTheChunkCapFails) {
  const std::vector<std::string> loop = Gop5Loop();
  H264StreamSampler sampler;
  // 5 frames of 2,000,000 bytes: a 10 MB GOP, past the 8 MiB a chunk holds.
  for (int i = 0; i < 6; ++i) sampler.Offer("h264", Padded(loop[i], 2000000), i, 0);
  const H264StreamReport r = sampler.Report();
  const c3d::H264ContractCheck& cap = Check(r, H264ContractItem::kChunkCap);
  EXPECT_EQ(cap.status, H264CheckStatus::kFail);
  EXPECT_EQ(cap.faults, 1u);
  EXPECT_NE(cap.reason.find("a GOP outgrew the 8 MiB a chunk holds: its first 4 frames hold "
                            "8.0 MB"),
            std::string::npos)
      << cap.reason;
  EXPECT_TRUE(r.contract_failed);
}

// The chunk cap is the session's, as VideoChunkAssembler applies it: a chunk's data holds up to
// kMaxVideoChunkBytes, except that a keyframe alone may hold up to kMaxVideoFirstUnitBytes.
TEST(H264StreamSampler, TheChunkCapIsTheSessions) {
  const std::vector<std::string> loop = Gop5Loop();
  const std::vector<std::string> idrs = Units("crop_1920x1080.h264");
  const auto cap_of = [](H264StreamSampler& sampler) {
    return Check(sampler.Report(), H264ContractItem::kChunkCap);
  };
  {
    // A GOP of 5 frames of exactly 8 MiB is taken; one byte more is not.
    H264StreamSampler at, over;
    const std::size_t fifth = c3d::kMaxVideoChunkBytes / 5;
    const std::size_t first = c3d::kMaxVideoChunkBytes - 4 * fifth;
    for (int i = 0; i < 6; ++i) {
      const std::size_t size = i % 5 == 0 ? first : fifth;
      at.Offer("h264", Padded(loop[i], size), i, i);
      over.Offer("h264", Padded(loop[i], size + (i == 3 ? 1 : 0)), i, i);
    }
    EXPECT_EQ(cap_of(at).status, H264CheckStatus::kPass);
    EXPECT_EQ(cap_of(over).status, H264CheckStatus::kFail);
    EXPECT_EQ(cap_of(over).faults, 1u);
  }
  {
    // GOPs of one keyframe each, of 8.5 MiB: past the chunk's 8 MiB, under the 9 MiB a chunk's
    // first frame may hold, so the session keeps them.
    H264StreamSampler sampler;
    const std::size_t size = c3d::kMaxVideoChunkBytes + 512 * 1024;
    for (int i = 0; i < 3; ++i) sampler.Offer("h264", Padded(idrs[i % 2], size), i, i);
    const H264StreamReport r = sampler.Report();
    EXPECT_EQ(r.complete_gops, 2u);
    EXPECT_EQ(Check(r, H264ContractItem::kChunkCap).status, H264CheckStatus::kPass);
    EXPECT_FALSE(r.contract_failed);
    EXPECT_EQ(r.gate.forwarded, 3u);
  }
  {
    // A keyframe of exactly 9 MiB is kept; one byte more is dropped with its GOP.
    H264StreamSampler at, over;
    for (int i = 0; i < 3; ++i) {
      at.Offer("h264", Padded(idrs[i % 2], c3d::kMaxVideoFirstUnitBytes), i, i);
      over.Offer("h264", Padded(idrs[i % 2], c3d::kMaxVideoFirstUnitBytes + (i == 1)), i, i);
    }
    EXPECT_EQ(cap_of(at).status, H264CheckStatus::kPass);
    const c3d::H264ContractCheck cap = cap_of(over);
    EXPECT_EQ(cap.status, H264CheckStatus::kFail);
    EXPECT_EQ(cap.faults, 1u);
    EXPECT_NE(cap.reason.find("a keyframe of 9.4 MB is over the 9 MiB a chunk's first frame may "
                              "hold"),
              std::string::npos)
        << cap.reason;
  }
  {
    // An 8.5 MiB keyframe with a frame after it: the frame takes the chunk past 8 MiB.
    H264StreamSampler sampler;
    sampler.Offer("h264", Padded(loop[0], c3d::kMaxVideoChunkBytes + 512 * 1024), 0, 0);
    for (int i = 1; i < 6; ++i) sampler.Offer("h264", Padded(loop[i], 1000), i, i);
    EXPECT_EQ(cap_of(sampler).status, H264CheckStatus::kFail);
  }
}

// The last GOP, still open, is already over the cap: the session has refused its frames, so the
// contract fails, whether or not a GOP before it closed.
TEST(H264StreamSampler, AnOpenGopOverTheChunkCapFails) {
  const std::vector<std::string> loop = Gop5Loop();
  for (const bool gop_before : {true, false}) {
    H264StreamSampler sampler;
    double t = 0.0;
    if (gop_before) {
      for (int i = 0; i < 5; ++i, t += 0.25) sampler.Offer("h264", Padded(loop[i], 4000), t, t);
    }
    // Four frames of 2.5 MB after an IDR: 10 MB, and no IDR after them.
    for (int i = 5; i < 9; ++i, t += 0.25) {
      sampler.Offer("h264", Padded(loop[i], 2500000), t, t);
    }
    const H264StreamReport r = sampler.Report();
    EXPECT_EQ(r.complete_gops, gop_before ? 1u : 0u);
    const c3d::H264ContractCheck& cap = Check(r, H264ContractItem::kChunkCap);
    EXPECT_EQ(cap.status, H264CheckStatus::kFail) << gop_before;
    EXPECT_EQ(cap.faults, 1u);
    EXPECT_TRUE(r.contract_failed);
    EXPECT_NE(FormatH264StreamReport(r, "cam").find("contract: FAILS"), std::string::npos);
  }
}

// With no GOP complete, what the sample does hold still warns: the open GOP's bytes and length
// so far, marked provisional.
TEST(H264StreamSampler, AnOpenGopWarnsProvisionally) {
  const std::vector<std::string> loop = Gop5Loop();
  H264StreamSampler sampler;
  // An IDR and four frames, 1.5 s apart and 600,000 bytes each: 3 MB over 6 s, not closed.
  for (int i = 0; i < 5; ++i) sampler.Offer("h264", Padded(loop[i], 600000), 1.5 * i, 1.5 * i);
  const H264StreamReport r = sampler.Report();
  EXPECT_EQ(r.complete_gops, 0u);
  EXPECT_EQ(r.partial_gop_bytes, 3000000u);
  EXPECT_DOUBLE_EQ(r.partial_gop_s, 6.0);
  EXPECT_FALSE(r.contract_failed);
  EXPECT_TRUE(HasWarning(r, "a GOP not complete yet already holds 3.0 MB (over ~2.0 MB; "
                            "PROVISIONAL"));
  EXPECT_TRUE(HasWarning(r, "a cold seek waits at least 1.6 s"));
  EXPECT_TRUE(HasWarning(r, "no keyframe for 6.0 s so far (over ~2.0 s; PROVISIONAL, the GOP "
                            "has not closed; no complete GOP yet)"));
  EXPECT_EQ(r.warnings.size(), 2u);
}

// Joined in the middle of a GOP with no IDR since: the frames seen are a lower bound too.
TEST(H264StreamSampler, AGopJoinedInTheMiddleWarnsProvisionally) {
  const std::vector<std::string> loop = Gop5Loop();
  H264StreamSampler sampler;
  for (int i = 1; i < 5; ++i) sampler.Offer("h264", Padded(loop[i], 4000), 2.0 * i, 2.0 * i);
  const H264StreamReport r = sampler.Report();
  EXPECT_EQ(r.keyframes, 0u);
  EXPECT_DOUBLE_EQ(r.partial_gop_s, 6.0);
  EXPECT_EQ(r.partial_gop_bytes, 16000u);
  EXPECT_TRUE(HasWarning(r, "no keyframe for 6.0 s so far"));
}

// The interval warning is on the longest interval, not the mean, which hides one long GOP.
TEST(H264StreamSampler, OneLongIntervalWarnsWithTheMean) {
  const std::vector<std::string> loop = Gop5Loop();
  H264StreamSampler sampler;
  // Six GOPs of 5 frames: five of 1 s, then one of 4 s; then the IDR that closes it.
  double t = 0.0;
  for (int i = 0; i < 31; ++i) {
    sampler.Offer("h264", Padded(loop[i % 10], 4000), t, t);
    t += i / 5 == 5 ? 0.8 : 0.2;
  }
  const H264StreamReport r = sampler.Report();
  EXPECT_EQ(r.complete_gops, 6u);
  EXPECT_NEAR(r.keyframe_interval_s, 1.5, 1e-9);
  EXPECT_NEAR(r.keyframe_interval_max_s, 4.0, 1e-9);
  EXPECT_TRUE(HasWarning(r, "keyframes up to 4.0 s apart (over ~2.0 s; mean 1.5 s over 6 "
                            "complete GOPs)"));
}

// Figures with nothing to measure them on say so rather than print as zeros.
TEST(H264StreamSampler, FiguresNotYetMeasuredAreNotZeros) {
  const std::vector<std::string> loop = Gop5Loop();
  {
    H264StreamSampler sampler;
    sampler.Offer("h264", Padded(loop[0], 4000), 1.0, 1.0);
    const std::string text = FormatH264StreamReport(sampler.Report(), "cam");
    EXPECT_NE(text.find("fps not yet measured"), std::string::npos) << text;
    EXPECT_NE(text.find("bitrate not yet measured"), std::string::npos) << text;
    EXPECT_EQ(text.find("spool keeps"), std::string::npos) << text;
    EXPECT_EQ(text.find(" 0.00 "), std::string::npos) << text;
    EXPECT_NE(text.find("sampled 1 frame, 0 complete GOPs"), std::string::npos) << text;
  }
  {
    // Two IDRs with the same stamp and arrival: a GOP closed, of no length.
    H264StreamSampler sampler;
    sampler.Offer("h264", Padded(loop[0], 4000), 1.0, 1.0);
    sampler.Offer("h264", Padded(loop[5], 4000), 1.0, 1.0);
    const std::string text = FormatH264StreamReport(sampler.Report(), "cam");
    EXPECT_EQ(text.find(" 0.00 "), std::string::npos) << text;
    EXPECT_EQ(text.find("(0.00 s)"), std::string::npos) << text;
    EXPECT_EQ(text.find("spool keeps"), std::string::npos) << text;
    // A 4 KB chunk keeps two figures rather than rounding to 0.00 MB.
    EXPECT_NE(text.find("0.0040 MB median"), std::string::npos) << text;
    EXPECT_NE(text.find("bitrate not yet measured"), std::string::npos) << text;
  }
}

// HD is by the longer side: a portrait 720x1280 stream is advised as a 1280x720 one is.
TEST(H264StreamSampler, PortraitHdIsAdvisedOneSecond) {
  // portrait_720x1280.h264: 2 IDRs, so every frame opens a GOP of its own.
  const std::vector<std::string> units = Units("portrait_720x1280.h264");
  ASSERT_EQ(units.size(), 2u);
  H264StreamSampler sampler;
  for (int i = 0; i < 4; ++i) sampler.Offer("h264", units[i % 2], 2.0 * i, 2.0 * i);
  const H264StreamReport r = sampler.Report();
  EXPECT_EQ(r.width, 720u);
  EXPECT_EQ(r.height, 1280u);
  EXPECT_TRUE(HasWarning(r, "advice for HD (720x1280)"));
  EXPECT_TRUE(r.hd_keyframe_advice);
}

TEST(H264StreamSampler, StampsThatDoNotAdvanceFallBackToArrival) {
  const std::vector<std::string> loop = Gop5Loop();
  H264StreamSampler sampler;
  for (int i = 0; i < 11; ++i) sampler.Offer("h264", Padded(loop[i % 10], 4000), 0.0, 0.5 * i);
  const H264StreamReport r = sampler.Report();
  EXPECT_TRUE(r.timing_from_receive);
  EXPECT_DOUBLE_EQ(r.keyframe_interval_s, 2.5);
  EXPECT_DOUBLE_EQ(r.fps_receive, 2.0);
  EXPECT_EQ(r.fps_stamps, 0.0);
  EXPECT_TRUE(HasWarning(r, "the stamps do not advance"));
}

// A figure just over a warning's line does not round onto it: it takes more decimals, or is said
// to be just over.
TEST(H264StreamSampler, AFigureJustOverALineIsNotPrintedOnIt) {
  const std::vector<std::string> loop = Gop5Loop();
  {
    // GOPs of 5 frames of 400,001 bytes: 2,000,005 bytes, which no three more decimals separate.
    H264StreamSampler sampler;
    for (int i = 0; i < 11; ++i) {
      sampler.Offer("h264", Padded(loop[i % 10], 400001), 0.25 * i, 0.25 * i);
    }
    const H264StreamReport r = sampler.Report();
    EXPECT_EQ(r.chunk_max_bytes, 2000005u);
    EXPECT_TRUE(HasWarning(r, "chunks reach just over 2.0 MB: Session Replay"));
    EXPECT_FALSE(HasWarning(r, "(over ~2.0 MB)"));
  }
  {
    // Keyframes 2.05 s apart: one more decimal separates them.
    H264StreamSampler sampler;
    for (int i = 0; i < 11; ++i) sampler.Offer("h264", Padded(loop[i % 10], 4000), 0.41 * i, 0);
    const H264StreamReport r = sampler.Report();
    EXPECT_TRUE(HasWarning(r, "keyframes up to 2.05 s apart (over ~2.0 s; mean "));
  }
}

// A camera set to the line is at it: the stamps of the IDRs that bound a GOP err by milliseconds,
// and the longest GOP collects the worst of that. Past kH264IntervalLineTolerance it is over.
TEST(H264StreamSampler, AnIntervalAtALineWithinItsStampsErrorIsNotOverIt) {
  const std::vector<std::string> loop = Gop5Loop();
  const auto longest = [&loop](double idr_late_s) {
    // GOPs of 5 frames 0.4 s apart, 2.0 s, with the second IDR stamped `idr_late_s` late.
    H264StreamSampler sampler;
    for (int i = 0; i < 11; ++i) {
      const double t = 0.4 * i + (i == 5 ? idr_late_s : 0.0);
      sampler.Offer("h264", Padded(loop[i % 10], 4000), t, t);
    }
    return sampler.Report();
  };
  H264StreamReport r = longest(0.002);
  EXPECT_DOUBLE_EQ(r.keyframe_interval_max_s, 2.002);
  EXPECT_FALSE(HasWarning(r, "keyframes up to")) << (r.warnings.empty() ? "" : r.warnings[0]);
  r = longest(0.019);
  EXPECT_FALSE(HasWarning(r, "keyframes up to"));
  r = longest(0.03);
  EXPECT_TRUE(HasWarning(r, "keyframes up to 2.03 s apart (over ~2.0 s; mean 2.0 s over 2 "
                            "complete GOPs)"))
      << (r.warnings.empty() ? "" : r.warnings[0]);
}

// The GOP the sample joined part-way has been closed by the first IDR: its warnings say what it
// is, not that it is still open.
TEST(H264StreamSampler, AJoinedGopThatClosedIsNotCalledOpen) {
  const std::vector<std::string> loop = Gop5Loop();
  {
    // Four frames of 700,000 bytes, 1 s apart, then small GOPs of 0.5 s.
    H264StreamSampler sampler;
    for (int i = 1; i < 5; ++i) sampler.Offer("h264", Padded(loop[i], 700000), i, i);
    for (int i = 5; i < 12; ++i) {
      sampler.Offer("h264", Padded(loop[i % 10], 4000), 5 + 0.1 * (i - 5), 5 + 0.1 * (i - 5));
    }
    const H264StreamReport r = sampler.Report();
    EXPECT_TRUE(r.partial_bytes_from_lead);
    EXPECT_TRUE(r.partial_s_from_lead);
    EXPECT_TRUE(HasWarning(r, "the GOP the sample joined part-way held 2.8 MB (over ~2.0 MB; "
                              "PROVISIONAL, its frames before the sample began are not counted)"));
    EXPECT_TRUE(HasWarning(r, "the sample's first keyframe came after 4.0 s (over ~2.0 s; "
                              "PROVISIONAL, the GOP before it began before the sample; mean "));
    EXPECT_FALSE(HasWarning(r, "has not closed"));
    EXPECT_FALSE(HasWarning(r, "can only grow"));
    EXPECT_FALSE(HasWarning(r, "would be refused"));
  }
  {
    // The same with 9.6 MB of lead frames: more than a chunk holds.
    H264StreamSampler sampler;
    for (int i = 1; i < 5; ++i) sampler.Offer("h264", Padded(loop[i], 2400000), i, i);
    for (int i = 5; i < 16; ++i) {
      sampler.Offer("h264", Padded(loop[i % 10], 4000), 5 + 0.1 * (i - 5), 5 + 0.1 * (i - 5));
    }
    const H264StreamReport r = sampler.Report();
    EXPECT_FALSE(r.contract_failed);
    EXPECT_TRUE(HasWarning(r, "held 9.6 MB (over ~2.0 MB; PROVISIONAL, its frames before the "
                              "sample began are not counted), more than the 8 MiB a chunk holds, "
                              "so GOPs like it would be refused"));
  }
  {
    // An open GOP is still called open.
    H264StreamSampler sampler;
    for (int i = 0; i < 5; ++i) sampler.Offer("h264", Padded(loop[i], 600000), 1.5 * i, 0);
    const H264StreamReport r = sampler.Report();
    EXPECT_FALSE(r.partial_bytes_from_lead);
    EXPECT_FALSE(r.partial_s_from_lead);
  }
}

TEST(H264StreamSampler, TheChunkCapReasonSaysOneFrameInTheSingular) {
  const std::vector<std::string> loop = Gop5Loop();
  H264StreamSampler sampler;
  for (int i = 0; i < 3; ++i) {
    sampler.Offer("h264", Padded(loop[i], i == 0 ? 8000000 : 400000), i, 0);
  }
  const c3d::H264ContractCheck& cap = Check(sampler.Report(), H264ContractItem::kChunkCap);
  EXPECT_EQ(cap.status, H264CheckStatus::kFail);
  EXPECT_NE(cap.reason.find("its first frame holds 8.0 MB and the next took it past"),
            std::string::npos)
      << cap.reason;
}

// HD advice drawn from a GOP not complete is provisional, as the figures it comes from are.
TEST(H264StreamSampler, HdAdviceFromAGopNotCompleteIsProvisional) {
  // gop5_1280x720.h264: an IDR and 4 P frames, then the next IDR.
  const std::vector<std::string> units = Units("gop5_1280x720.h264");
  ASSERT_EQ(units.size(), 6u);
  H264StreamSampler sampler;
  // 0.5 s apart, no closing IDR: a GOP open for 2.0 s, over the advice's 1.5 s and not over the
  // interval warning's 2 s.
  for (int i = 0; i < 5; ++i) sampler.Offer("h264", units[i], 0.5 * i, 0.5 * i);
  const H264StreamReport r = sampler.Report();
  EXPECT_EQ(r.complete_gops, 0u);
  EXPECT_EQ(r.width, 1280u);
  EXPECT_DOUBLE_EQ(r.partial_gop_s, 2.0);
  EXPECT_FALSE(HasWarning(r, "keyframe for"));
  EXPECT_TRUE(HasWarning(r, "advice for HD (1280x720): a keyframe interval of about 1.0 s "
                            "(2 frames at 2.0 fps) keeps chunks small and seeks quick in Session "
                            "Replay (PROVISIONAL: drawn from a GOP not complete, 2.0 s so far)"));
  // Once GOPs like it are complete, it is not.
  H264StreamSampler whole;
  for (int i = 0; i < 11; ++i) whole.Offer("h264", units[i % 5], 0.5 * i, 0.5 * i);
  const H264StreamReport w = whole.Report();
  EXPECT_EQ(w.complete_gops, 2u);
  EXPECT_TRUE(HasWarning(w, "advice for HD (1280x720)"));
  EXPECT_FALSE(HasWarning(w, "PROVISIONAL"));
}

TEST(H264StreamSampler, CompleteGopsIsTheReportsWithoutBuildingOne) {
  const std::vector<std::string> loop = Gop5Loop();
  H264StreamSampler sampler;
  EXPECT_EQ(sampler.complete_gops(), 0u);
  for (int i = 0; i < 16; ++i) {
    sampler.Offer("h264", loop[i % 10], 0.1 * i, 0.1 * i);
    EXPECT_EQ(sampler.complete_gops(), sampler.Report().complete_gops) << i;
  }
  EXPECT_EQ(sampler.complete_gops(), 3u);
}

// The start-up line's figures: one line, no contract, no warnings.
TEST(H264StreamSampler, TheSummaryIsOneLineOfFigures) {
  const std::vector<std::string> loop = Gop5Loop();
  H264StreamSampler sampler;
  for (int i = 0; i < 20; ++i) {
    const std::size_t size = i / 5 == 1 ? 375000 : 187500;
    sampler.Offer("h264", Padded(loop[i % 10], size), 0.25 * i, 0.25 * i);
  }
  const std::string line = c3d::FormatH264StreamSummary(sampler.Report());
  EXPECT_EQ(line.find('\n'), std::string::npos) << line;
  EXPECT_EQ(line.rfind("64x48 High ", 0), 0u) << line;
  EXPECT_NE(line.find(", 4.0 fps, a keyframe every 5.0 frames ("), std::string::npos) << line;
  EXPECT_NE(line.find("8.0 Mbit/s (60 MB a minute), chunks of 0.94 MB median and 1.9 MB max; "
                      "over 3 complete GOPs"),
            std::string::npos)
      << line;
  EXPECT_EQ(line.find("PROVISIONAL"), std::string::npos) << line;

  H264StreamSampler few;
  for (int i = 0; i < 7; ++i) few.Offer("h264", loop[i], 0.25 * i, 0.25 * i);
  EXPECT_NE(c3d::FormatH264StreamSummary(few.Report()).find("over 1 complete GOP, PROVISIONAL"),
            std::string::npos);
  EXPECT_EQ(c3d::FormatH264StreamSummary(H264StreamSampler().Report()), "no frames yet");
}

// A figure that rounds up across a power of ten is printed as the larger figure is.
TEST(H264StreamSampler, AFigureThatRoundsUpToOneIsPrintedAsOne) {
  const std::vector<std::string> loop = Gop5Loop();
  H264StreamSampler sampler;
  // GOPs of 0.998 s: "(1.0 s)", not "(1.00 s)".
  for (int i = 0; i < 11; ++i) sampler.Offer("h264", loop[i % 10], 0.1996 * i, 0.1996 * i);
  const std::string text = FormatH264StreamReport(sampler.Report(), "cam");
  EXPECT_NE(text.find("keyframe every 5.0 frames (1.0 s)"), std::string::npos) << text;
}
