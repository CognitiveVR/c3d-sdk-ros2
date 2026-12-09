// The inspection of access units another encoder made. The fixtures in fixtures/h264 are libx264
// streams, made with ffmpeg; each test names what its fixture holds.
#include <gtest/gtest.h>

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
