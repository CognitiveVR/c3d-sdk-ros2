// The inspection of access units another encoder made. The fixtures in fixtures/h264 are libx264
// streams, made with ffmpeg; each test names what its fixture holds.
#include <gtest/gtest.h>

#include <cstdint>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "c3d/h264_inspect.hpp"

namespace {

std::string Fixture(const std::string& name) {
  std::ifstream in(std::string(C3D_H264_FIXTURES) + "/" + name, std::ios::binary);
  EXPECT_TRUE(in.good()) << name;
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

// An SPS NAL unit written bit by bit, for the sizes and crops no fixture holds. High 4:4:4
// Predictive (profile 244), where a crop offset is one sample, so a crop can leave a single
// column or row. Picture order count type 2 ends the fields that precede the size.
class BitWriter {
 public:
  void Bit(bool b) {
    if (used_ % 8 == 0) bytes_.push_back(0);
    if (b) bytes_.back() = static_cast<char>(static_cast<std::uint8_t>(bytes_.back()) |
                                             (0x80u >> (used_ % 8)));
    ++used_;
  }
  void U(int bits, std::uint32_t v) {
    for (int i = bits - 1; i >= 0; --i) Bit(((v >> i) & 1u) != 0);
  }
  void Ue(std::uint32_t v) {
    const std::uint64_t coded = static_cast<std::uint64_t>(v) + 1;
    int length = 0;
    while ((coded >> length) > 1) ++length;
    for (int i = 0; i < length; ++i) Bit(false);
    for (int i = length; i >= 0; --i) Bit(((coded >> i) & 1u) != 0);
  }
  // rbsp_trailing_bits, then the bytes with emulation prevention bytes put back.
  std::string Finish() {
    Bit(true);
    std::string out;
    int zeros = 0;
    for (const char c : bytes_) {
      if (zeros >= 2 && static_cast<std::uint8_t>(c) <= 3) {
        out.push_back('\x03');
        zeros = 0;
      }
      out.push_back(c);
      zeros = c == 0 ? zeros + 1 : 0;
    }
    return out;
  }

 private:
  std::string bytes_;
  std::size_t used_ = 0;
};

struct SpsSpec {
  std::uint32_t chroma_format_idc = 3;
  std::uint32_t width_mbs_minus1 = 3;    // 64 samples
  std::uint32_t height_units_minus1 = 2; // 48 samples, 96 with frame_mbs_only false
  bool frame_mbs_only = true;
  bool cropping = false;
  std::uint32_t left = 0, right = 0, top = 0, bottom = 0;
};

std::string BuildSps(const SpsSpec& spec) {
  BitWriter w;
  w.U(8, 244);  // profile_idc
  w.U(8, 0);    // constraint flags
  w.U(8, 40);   // level_idc
  w.Ue(0);      // seq_parameter_set_id
  w.Ue(spec.chroma_format_idc);
  if (spec.chroma_format_idc == 3) w.Bit(false);  // separate_colour_plane_flag
  w.Ue(0);      // bit_depth_luma_minus8
  w.Ue(0);      // bit_depth_chroma_minus8
  w.Bit(false); // qpprime_y_zero_transform_bypass_flag
  w.Bit(false); // seq_scaling_matrix_present_flag
  w.Ue(0);      // log2_max_frame_num_minus4
  w.Ue(2);      // pic_order_cnt_type
  w.Ue(1);      // max_num_ref_frames
  w.Bit(false); // gaps_in_frame_num_value_allowed_flag
  w.Ue(spec.width_mbs_minus1);
  w.Ue(spec.height_units_minus1);
  w.Bit(spec.frame_mbs_only);
  if (!spec.frame_mbs_only) w.Bit(false);  // mb_adaptive_frame_field_flag
  w.Bit(true);  // direct_8x8_inference_flag
  w.Bit(spec.cropping);
  if (spec.cropping) {
    w.Ue(spec.left);
    w.Ue(spec.right);
    w.Ue(spec.top);
    w.Ue(spec.bottom);
  }
  return std::string(1, '\x67') + w.Finish();
}

bool ParseSps(const SpsSpec& spec, c3d::H264Sps* sps, std::string* why) {
  return c3d::ParseH264Sps(BuildSps(spec), sps, why);
}

// The uncropped SPS is the control: the cases below change only the crop or the size.
TEST(H264Inspect, ASyntheticSpsReadsAsWritten) {
  c3d::H264Sps sps;
  std::string why;
  ASSERT_TRUE(ParseSps(SpsSpec{}, &sps, &why)) << why;
  EXPECT_EQ(sps.width, 64u);
  EXPECT_EQ(sps.height, 48u);
}

TEST(H264Inspect, ACropThatLeavesOneColumnAndOneRowIsAccepted) {
  SpsSpec spec;
  spec.cropping = true;
  spec.left = 40;
  spec.right = 23;
  spec.top = 30;
  spec.bottom = 17;
  c3d::H264Sps sps;
  std::string why;
  ASSERT_TRUE(ParseSps(spec, &sps, &why)) << why;
  EXPECT_EQ(sps.width, 1u);
  EXPECT_EQ(sps.height, 1u);
}

TEST(H264Inspect, ACropEqualToTheFullWidthIsRefused) {
  SpsSpec spec;
  spec.cropping = true;
  spec.left = 40;
  spec.right = 24;
  c3d::H264Sps sps;
  std::string why;
  EXPECT_FALSE(ParseSps(spec, &sps, &why));
  EXPECT_NE(why.find("crops everything"), std::string::npos) << why;
}

TEST(H264Inspect, ACropEqualToTheFullHeightIsRefused) {
  SpsSpec spec;
  spec.cropping = true;
  spec.top = 30;
  spec.bottom = 18;
  c3d::H264Sps sps;
  std::string why;
  EXPECT_FALSE(ParseSps(spec, &sps, &why));
  EXPECT_NE(why.find("crops everything"), std::string::npos) << why;
}

// 4294967294 is the largest value ue(v) codes. Its sum with 3 is 2^32 + 1, which a 32-bit sum
// would wrap to 1: a one-sample crop of a 64-sample picture.
TEST(H264Inspect, ACropWhoseOffsetsWouldWrapAUint32IsRefusedNotReadAsSmall) {
  SpsSpec wide;
  wide.cropping = true;
  wide.left = 4294967294u;
  wide.right = 3;
  c3d::H264Sps sps;
  std::string why;
  EXPECT_FALSE(ParseSps(wide, &sps, &why)) << sps.width;
  EXPECT_NE(why.find("crops everything"), std::string::npos) << why;

  SpsSpec tall;
  tall.cropping = true;
  tall.top = 4294967294u;
  tall.bottom = 3;
  EXPECT_FALSE(ParseSps(tall, &sps, &why)) << sps.height;
  EXPECT_NE(why.find("crops everything"), std::string::npos) << why;
}

// The displayed size is a uint32, so the coded size has to fit one. 268435455 macroblocks of 16
// samples is the widest that does; a frame_mbs_only false picture is twice as tall per unit.
TEST(H264Inspect, ACodedSizeThatDoesNotFitAUint32IsRefusedNotTruncated) {
  c3d::H264Sps sps;
  std::string why;
  SpsSpec widest;
  widest.width_mbs_minus1 = 268435454u;
  ASSERT_TRUE(ParseSps(widest, &sps, &why)) << why;
  EXPECT_EQ(sps.width, 4294967280u);
  EXPECT_EQ(sps.height, 48u);
  SpsSpec too_wide;
  too_wide.width_mbs_minus1 = 268435455u;
  EXPECT_FALSE(ParseSps(too_wide, &sps, &why));
  EXPECT_NE(why.find("32 bits"), std::string::npos) << why;
  SpsSpec absurd = too_wide;
  absurd.width_mbs_minus1 = 4294967294u;
  EXPECT_FALSE(ParseSps(absurd, &sps, &why)) << sps.width;

  SpsSpec tallest;
  tallest.frame_mbs_only = false;
  tallest.height_units_minus1 = 134217726u;
  ASSERT_TRUE(ParseSps(tallest, &sps, &why)) << why;
  EXPECT_EQ(sps.height, 4294967264u);
  SpsSpec too_tall = tallest;
  too_tall.height_units_minus1 = 134217727u;
  EXPECT_FALSE(ParseSps(too_tall, &sps, &why));
  EXPECT_NE(why.find("32 bits"), std::string::npos) << why;
  SpsSpec absurd_tall = tallest;
  absurd_tall.frame_mbs_only = true;
  absurd_tall.height_units_minus1 = 4294967294u;
  EXPECT_FALSE(ParseSps(absurd_tall, &sps, &why)) << sps.height;
}

// testsrc 64x48, 12 frames, High, GOP 5, no B-frames, SPS and PPS before every IDR, no AUD.
TEST(H264Inspect, GopOfFiveReadsAsTheEncoderWroteIt) {
  const std::vector<std::string> units = c3d::SplitH264AccessUnits(Fixture("gop5_64x48.h264"));
  ASSERT_EQ(units.size(), 12u);
  c3d::H264Sps active;
  for (std::size_t i = 0; i < units.size(); ++i) {
    SCOPED_TRACE(i);
    const c3d::H264AccessUnitInfo info = c3d::InspectH264AccessUnit(units[i], &active);
    EXPECT_TRUE(info.problem.empty()) << info.problem;
    EXPECT_TRUE(info.annexb);
    EXPECT_FALSE(info.has_aud);
    EXPECT_FALSE(info.opens_on_aud);
    EXPECT_TRUE(info.has_slice);
    EXPECT_FALSE(info.has_b_slice);
    EXPECT_EQ(info.pictures, 1u);
    const bool keyframe = i % 5 == 0;
    EXPECT_EQ(info.has_idr, keyframe);
    EXPECT_EQ(info.has_sps, keyframe);
    EXPECT_EQ(info.has_pps, keyframe);
    if (keyframe) {
      ASSERT_TRUE(info.sps_parsed);
      EXPECT_EQ(info.sps_info.profile_idc, 100);
      EXPECT_EQ(info.sps_info.chroma_format_idc, 1u);
      EXPECT_EQ(info.sps_info.width, 64u);
      EXPECT_EQ(info.sps_info.height, 48u);
      EXPECT_FALSE(info.sps_info.gaps_in_frame_num_allowed);
      EXPECT_FALSE(c3d::BuildAvcC(info.sps, info.pps).empty());
      active = info.sps_info;
    }
    ASSERT_TRUE(info.slice_parsed);
    // Every frame is a reference frame, so frame_num counts from the IDR.
    EXPECT_EQ(info.first_slice.frame_num, i % 5);
    EXPECT_NE(info.first_slice.nal_ref_idc, 0);
  }
}

TEST(H264Inspect, FindsBSlices) {
  const std::vector<std::string> units =
      c3d::SplitH264AccessUnits(Fixture("bframes_64x48.h264"));
  ASSERT_EQ(units.size(), 12u);
  std::size_t with_b = 0;
  for (const std::string& unit : units) {
    const c3d::H264AccessUnitInfo info = c3d::InspectH264AccessUnit(unit);
    EXPECT_EQ(info.pictures, 1u);
    if (info.has_b_slice) ++with_b;
  }
  EXPECT_GT(with_b, 0u);
  // And none in a stream without them.
  for (const std::string& unit : c3d::SplitH264AccessUnits(Fixture("gop5_64x48.h264"))) {
    EXPECT_FALSE(c3d::InspectH264AccessUnit(unit).has_b_slice);
  }
}

// 1080p is coded as 1088 rows and cropped by 8.
TEST(H264Inspect, CroppingGivesTheDisplayedSize) {
  const std::vector<std::string> units =
      c3d::SplitH264AccessUnits(Fixture("crop_1920x1080.h264"));
  ASSERT_FALSE(units.empty());
  const c3d::H264AccessUnitInfo info = c3d::InspectH264AccessUnit(units.front());
  ASSERT_TRUE(info.sps_parsed) << info.problem;
  EXPECT_EQ(info.sps_info.width, 1920u);
  EXPECT_EQ(info.sps_info.height, 1080u);
}

// cqm=jvt writes scaling matrices into the SPS, which sit before the size.
TEST(H264Inspect, ReadsPastScalingLists) {
  const std::vector<std::string> units = c3d::SplitH264AccessUnits(Fixture("cqm_64x48.h264"));
  ASSERT_FALSE(units.empty());
  const c3d::H264AccessUnitInfo info = c3d::InspectH264AccessUnit(units.front());
  ASSERT_TRUE(info.sps_parsed) << info.problem;
  EXPECT_EQ(info.sps_info.width, 64u);
  EXPECT_EQ(info.sps_info.height, 48u);
  EXPECT_TRUE(info.slice_parsed);
}

TEST(H264Inspect, ReadsABaselineSps) {
  const std::vector<std::string> units =
      c3d::SplitH264AccessUnits(Fixture("baseline_64x48.h264"));
  ASSERT_FALSE(units.empty());
  const c3d::H264AccessUnitInfo info = c3d::InspectH264AccessUnit(units.front());
  ASSERT_TRUE(info.sps_parsed) << info.problem;
  EXPECT_EQ(info.sps_info.profile_idc, 66);
  EXPECT_EQ(info.sps_info.width, 64u);
  EXPECT_EQ(info.sps_info.height, 48u);
}

// The fields the H.264 input's contract checks: level, the constraint flags that tell
// Constrained Baseline from Baseline, and the ids that pair a slice with its PPS and SPS.
TEST(H264Inspect, ReadsLevelConstraintFlagsAndParameterSetIds) {
  const c3d::H264AccessUnitInfo baseline =
      c3d::InspectH264AccessUnit(c3d::SplitH264AccessUnits(Fixture("baseline_64x48.h264"))[0]);
  ASSERT_TRUE(baseline.sps_parsed) << baseline.problem;
  EXPECT_EQ(baseline.sps_info.level_idc, 10);
  EXPECT_TRUE(baseline.sps_info.constraint_set(0));
  EXPECT_TRUE(baseline.sps_info.constraint_set(1));
  const c3d::H264AccessUnitInfo level52 =
      c3d::InspectH264AccessUnit(c3d::SplitH264AccessUnits(Fixture("level52_64x48.h264"))[0]);
  ASSERT_TRUE(level52.sps_parsed) << level52.problem;
  EXPECT_EQ(level52.sps_info.level_idc, 52);
  EXPECT_EQ(level52.sps_info.profile_idc, 100);
  EXPECT_FALSE(level52.sps_info.constraint_set(1));

  const c3d::H264AccessUnitInfo high10 =
      c3d::InspectH264AccessUnit(c3d::SplitH264AccessUnits(Fixture("high10_64x48.h264"))[0]);
  ASSERT_TRUE(high10.sps_parsed) << high10.problem;
  EXPECT_EQ(high10.sps_info.profile_idc, 110);
  EXPECT_EQ(high10.sps_info.bit_depth_luma_minus8, 2u);
  const c3d::H264AccessUnitInfo yuv422 =
      c3d::InspectH264AccessUnit(c3d::SplitH264AccessUnits(Fixture("yuv422_64x48.h264"))[0]);
  ASSERT_TRUE(yuv422.sps_parsed) << yuv422.problem;
  EXPECT_EQ(yuv422.sps_info.profile_idc, 122);
  EXPECT_EQ(yuv422.sps_info.chroma_format_idc, 2u);

  const std::vector<std::string> units = c3d::SplitH264AccessUnits(Fixture("gop5_64x48.h264"));
  const c3d::H264AccessUnitInfo idr = c3d::InspectH264AccessUnit(units[0]);
  std::uint32_t pps_id = 99, sps_id = 99;
  std::string why;
  ASSERT_TRUE(c3d::ParseH264PpsIds(idr.pps, &pps_id, &sps_id, &why)) << why;
  EXPECT_EQ(pps_id, 0u);
  EXPECT_EQ(sps_id, 0u);
  EXPECT_FALSE(c3d::ParseH264PpsIds(idr.sps, &pps_id, &sps_id, &why));
  ASSERT_TRUE(idr.slice_parsed);
  EXPECT_EQ(idr.first_slice.pps_id, 0u);
  // A unit without an SPS still gives its slice's pps_id, which is how its PPS is found.
  const c3d::H264AccessUnitInfo p = c3d::InspectH264AccessUnit(units[1]);
  EXPECT_FALSE(p.slice_parsed);
  EXPECT_TRUE(p.first_slice_pps_id_read);
  EXPECT_EQ(p.first_slice_pps_id, 0u);
}

TEST(H264Inspect, TwoPicturesInOneMessageAreCounted) {
  const std::vector<std::string> units = c3d::SplitH264AccessUnits(Fixture("gop5_64x48.h264"));
  ASSERT_GE(units.size(), 2u);
  EXPECT_EQ(c3d::InspectH264AccessUnit(units[0] + units[1]).pictures, 2u);
}

TEST(H264Inspect, RefusesBytesThatAreNotAnnexB) {
  const std::vector<std::string> units = c3d::SplitH264AccessUnits(Fixture("gop5_64x48.h264"));
  ASSERT_FALSE(units.empty());
  // avcC-style framing: a 4-byte length in place of the start code.
  std::string length_prefixed = units[1];
  length_prefixed.replace(0, 4, std::string("\x00\x00\x01\x20", 4));
  length_prefixed.insert(0, "x");
  const c3d::H264AccessUnitInfo info = c3d::InspectH264AccessUnit(length_prefixed);
  EXPECT_FALSE(info.annexb);
  EXPECT_FALSE(info.problem.empty());
  EXPECT_FALSE(c3d::InspectH264AccessUnit("").annexb);
}

TEST(H264Inspect, AccessUnitDelimiterIsPrependedOnce) {
  const std::vector<std::string> units = c3d::SplitH264AccessUnits(Fixture("gop5_64x48.h264"));
  ASSERT_FALSE(units.empty());
  const std::string with = c3d::WithAccessUnitDelimiter(units[0]);
  EXPECT_EQ(with, std::string("\x00\x00\x00\x01\x09\xF0", 6) + units[0]);
  const c3d::H264AccessUnitInfo info = c3d::InspectH264AccessUnit(with);
  EXPECT_TRUE(info.opens_on_aud);
  EXPECT_TRUE(info.has_idr);
  EXPECT_TRUE(info.sps_parsed);
  EXPECT_EQ(c3d::WithAccessUnitDelimiter(with), with);
}

}  // namespace
