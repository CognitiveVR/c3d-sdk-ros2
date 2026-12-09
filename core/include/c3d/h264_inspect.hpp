// Reading an H.264 access unit that some other encoder made, without decoding it: which NAL units
// it holds, what its sequence parameter set says about the picture, and the few slice header
// fields a pass-through needs to check a stream is one the upload format can carry. ROS-free like
// the rest of core/.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "c3d/h264_encoder.hpp"

namespace c3d {

// One NAL unit of `annexb`, without its start code, header byte included, and without the zero
// bytes that trail it (the next start code's leading zero, or trailing_zero_8bits).
std::string NalPayload(const std::string& annexb, const NalUnit& nal);

// What is read from a sequence parameter set.
struct H264Sps {
  std::uint8_t profile_idc = 0;
  // constraint_set0_flag to constraint_set5_flag and the two reserved bits, as the byte is coded:
  // constraint_set0 is the top bit. Baseline with constraint_set1 is Constrained Baseline.
  std::uint8_t constraint_flags = 0;
  bool constraint_set(int i) const { return ((constraint_flags >> (7 - i)) & 1u) != 0; }
  // Ten times the level (31 is level 3.1); 9 is level 1b, as is 11 with constraint_set3 in
  // Baseline and Main.
  std::uint8_t level_idc = 0;
  std::uint32_t sps_id = 0;
  // 1 (4:2:0) unless a High profile SPS says otherwise.
  std::uint32_t chroma_format_idc = 1;
  bool separate_colour_plane = false;
  std::uint32_t bit_depth_luma_minus8 = 0;
  std::uint32_t bit_depth_chroma_minus8 = 0;
  std::uint32_t log2_max_frame_num = 4;
  bool gaps_in_frame_num_allowed = false;
  bool frame_mbs_only = true;
  // The displayed size, after frame cropping: a 1080p stream is coded 1088 rows high and cropped.
  std::uint32_t width = 0;
  std::uint32_t height = 0;
};
// `nal` as NalPayload gives it. False, with why, for anything that is not a readable SPS.
// Scaling lists are skipped rather than kept; pic_order_cnt_type 0, 1 and 2 are all read.
bool ParseH264Sps(const std::string& nal, H264Sps* out, std::string* why);

struct H264SliceHeader {
  std::uint8_t nal_type = 0;
  std::uint8_t nal_ref_idc = 0;
  std::uint32_t first_mb_in_slice = 0;
  // 0 to 9; modulo 5 it is P 0, B 1, I 2, SP 3, SI 4.
  std::uint32_t slice_type = 0;
  // The PPS the slice refers to, which names the SPS in turn.
  std::uint32_t pps_id = 0;
  std::uint32_t frame_num = 0;
  bool b() const { return slice_type % 5 == 1; }
};
// `nal` as NalPayload gives it, a slice (type 1) or an IDR slice (type 5). `sps` is the SPS the
// slice refers to; it sizes frame_num.
bool ParseH264SliceHeader(const std::string& nal, const H264Sps& sps, H264SliceHeader* out,
                          std::string* why);

// `nal` as NalPayload gives it, a PPS: its own id (0 to 255) and the id of the SPS it refers to
// (0 to 31), which is all of it a pass-through needs to pair parameter sets. False, with why, for
// anything else.
bool ParseH264PpsIds(const std::string& nal, std::uint32_t* pps_id, std::uint32_t* sps_id,
                     std::string* why);

struct H264AccessUnitInfo {
  std::vector<NalUnit> nals;
  // A start code at offset 0, so the bytes are Annex B and nothing precedes the first NAL unit.
  bool annexb = false;
  // The first NAL unit is an access unit delimiter.
  bool opens_on_aud = false;
  bool has_aud = false;
  bool has_idr = false;
  bool has_sps = false;
  bool has_pps = false;
  bool has_slice = false;
  bool has_b_slice = false;
  // Slices whose first_mb_in_slice is 0: each begins a picture, so more than one is more than one
  // access unit in these bytes (field pictures aside, which a progressive stream does not have).
  std::size_t pictures = 0;
  // The first SPS and PPS the unit carries, as NalPayload gives them; empty when it carries none.
  std::string sps;
  std::string pps;
  // `sps` read; set only when the unit carries an SPS and it parsed.
  bool sps_parsed = false;
  H264Sps sps_info;
  // The first slice's pps_id, which needs no SPS to read: set whenever has_slice is and the
  // slice's first fields could be read.
  bool first_slice_pps_id_read = false;
  std::uint32_t first_slice_pps_id = 0;
  // The first slice's header, read with the unit's own SPS or, failing that, the one passed in.
  bool slice_parsed = false;
  H264SliceHeader first_slice;
  // Why something above could not be read; empty when everything could.
  std::string problem;
};
// Inspects one access unit. `active_sps` is the SPS in force from an earlier unit, for a unit that
// carries none; null when there is none, and then frame_num is not read.
H264AccessUnitInfo InspectH264AccessUnit(const std::string& annexb,
                                         const H264Sps* active_sps = nullptr);

// An Annex B elementary stream cut into access units (7.4.1.2.3): a new one begins at an AUD, SEI,
// SPS or PPS that follows a slice, or at a slice that begins a picture (first_mb_in_slice 0) and
// follows one. For tests and tools that hold a whole stream; the pass-through itself is handed one
// access unit per message.
std::vector<std::string> SplitH264AccessUnits(const std::string& stream);

// `annexb` with an access unit delimiter (00 00 00 01 09 F0, primary_pic_type 7: any slice type)
// in front of it, unless its first NAL unit already is one. Every access unit this SDK sends
// opens on one, which is how a reader finds where a frame starts. It goes in place when `annexb`
// has kAccessUnitDelimiterBytes of capacity to spare, so a caller that reserves them saves a copy.
constexpr std::size_t kAccessUnitDelimiterBytes = 6;
std::string WithAccessUnitDelimiter(std::string annexb);

}  // namespace c3d
