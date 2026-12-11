#include "c3d/h264_inspect.hpp"

#include <limits>
#include <utility>

namespace c3d {
namespace {

// The RBSP of a NAL unit: the header bytes dropped and every emulation prevention byte (the 03 of
// 00 00 03) removed.
std::string Rbsp(const std::string& nal, std::size_t header_bytes) {
  std::string out;
  out.reserve(nal.size());
  int zeros = 0;
  for (std::size_t i = header_bytes; i < nal.size(); ++i) {
    const auto byte = static_cast<std::uint8_t>(nal[i]);
    if (zeros >= 2 && byte == 0x03) {
      zeros = 0;
      continue;
    }
    zeros = byte == 0 ? zeros + 1 : 0;
    out.push_back(static_cast<char>(byte));
  }
  return out;
}

class BitReader {
 public:
  explicit BitReader(const std::string& bytes) : bytes_(bytes) {}
  bool U(int bits, std::uint32_t* v) {
    std::uint32_t out = 0;
    for (int i = 0; i < bits; ++i) {
      if (bit_ >= bytes_.size() * 8) return false;
      const auto byte = static_cast<std::uint8_t>(bytes_[bit_ / 8]);
      out = (out << 1) | ((byte >> (7 - bit_ % 8)) & 1u);
      ++bit_;
    }
    *v = out;
    return true;
  }
  bool Flag(bool* v) {
    std::uint32_t bit = 0;
    if (!U(1, &bit)) return false;
    *v = bit != 0;
    return true;
  }
  // Exp-Golomb, unsigned.
  bool Ue(std::uint32_t* v) {
    int zeros = 0;
    std::uint32_t bit = 0;
    while (true) {
      if (!U(1, &bit)) return false;
      if (bit) break;
      if (++zeros > 31) return false;
    }
    std::uint32_t rest = 0;
    if (zeros > 0 && !U(zeros, &rest)) return false;
    *v = static_cast<std::uint32_t>((1ull << zeros) - 1 + rest);
    return true;
  }
  // Exp-Golomb, signed.
  bool Se(std::int32_t* v) {
    std::uint32_t k = 0;
    if (!Ue(&k)) return false;
    *v = (k & 1u) ? static_cast<std::int32_t>((k + 1) / 2) : -static_cast<std::int32_t>(k / 2);
    return true;
  }

 private:
  const std::string& bytes_;
  std::size_t bit_ = 0;
};

bool SkipScalingList(BitReader* bits, int size) {
  std::int32_t last = 8, next = 8;
  for (int j = 0; j < size; ++j) {
    if (next != 0) {
      std::int32_t delta = 0;
      if (!bits->Se(&delta)) return false;
      next = (last + delta + 256) % 256;
    }
    last = next == 0 ? last : next;
  }
  return true;
}

// The profiles whose SPS carries chroma_format_idc, the bit depths and the scaling matrices.
bool HasChromaFields(std::uint8_t profile_idc) {
  switch (profile_idc) {
    case 100: case 110: case 122: case 244: case 44: case 83: case 86: case 118: case 128:
    case 138: case 139: case 134: case 135:
      return true;
    default:
      return false;
  }
}

// first_mb_in_slice, slice_type and, when asked for, pic_parameter_set_id: none needs an SPS.
bool ReadSliceStart(const std::string& rbsp, std::uint32_t* first_mb, std::uint32_t* slice_type,
                    std::uint32_t* pps_id = nullptr) {
  BitReader bits(rbsp);
  if (!bits.Ue(first_mb) || !bits.Ue(slice_type) || *slice_type > 9) return false;
  return pps_id == nullptr || (bits.Ue(pps_id) && *pps_id <= 255);
}

}  // namespace

std::string NalPayload(const std::string& annexb, const NalUnit& nal) {
  if (nal.offset + 3 > annexb.size()) return {};
  const std::size_t start_code = annexb[nal.offset + 2] == '\x01' ? 3 : 4;
  if (nal.length <= start_code) return {};
  std::string payload = annexb.substr(nal.offset + start_code, nal.length - start_code);
  while (!payload.empty() && payload.back() == '\0') payload.pop_back();
  return payload;
}

bool ParseH264Sps(const std::string& nal, H264Sps* out, std::string* why) {
  if (nal.empty() || (static_cast<std::uint8_t>(nal[0]) & 0x1F) != kNalSps) {
    *why = "not an SPS NAL unit";
    return false;
  }
  const std::string rbsp = Rbsp(nal, 1);
  BitReader bits(rbsp);
  H264Sps sps;
  std::uint32_t v = 0;
  const auto fail = [why](const char* where) {
    *why = std::string("the SPS cannot be read at ") + where;
    return false;
  };
  if (!bits.U(8, &v)) return fail("profile_idc");
  sps.profile_idc = static_cast<std::uint8_t>(v);
  if (!bits.U(8, &v)) return fail("constraint_set flags");
  sps.constraint_flags = static_cast<std::uint8_t>(v);
  if (!bits.U(8, &v)) return fail("level_idc");
  sps.level_idc = static_cast<std::uint8_t>(v);
  if (!bits.Ue(&sps.sps_id) || sps.sps_id > 31) return fail("seq_parameter_set_id");
  if (HasChromaFields(sps.profile_idc)) {
    if (!bits.Ue(&sps.chroma_format_idc) || sps.chroma_format_idc > 3) {
      return fail("chroma_format_idc");
    }
    if (sps.chroma_format_idc == 3 && !bits.Flag(&sps.separate_colour_plane)) {
      return fail("separate_colour_plane_flag");
    }
    if (!bits.Ue(&sps.bit_depth_luma_minus8) || !bits.Ue(&sps.bit_depth_chroma_minus8)) {
      return fail("bit_depth");
    }
    bool flag = false;
    if (!bits.Flag(&flag)) return fail("qpprime_y_zero_transform_bypass_flag");
    bool scaling = false;
    if (!bits.Flag(&scaling)) return fail("seq_scaling_matrix_present_flag");
    if (scaling) {
      const int lists = sps.chroma_format_idc != 3 ? 8 : 12;
      for (int i = 0; i < lists; ++i) {
        bool present = false;
        if (!bits.Flag(&present)) return fail("seq_scaling_list_present_flag");
        if (present && !SkipScalingList(&bits, i < 6 ? 16 : 64)) return fail("scaling_list");
      }
    }
  }
  std::uint32_t log2_max_frame_num_minus4 = 0;
  if (!bits.Ue(&log2_max_frame_num_minus4) || log2_max_frame_num_minus4 > 12) {
    return fail("log2_max_frame_num_minus4");
  }
  sps.log2_max_frame_num = log2_max_frame_num_minus4 + 4;
  std::uint32_t poc_type = 0;
  if (!bits.Ue(&poc_type) || poc_type > 2) return fail("pic_order_cnt_type");
  if (poc_type == 0) {
    if (!bits.Ue(&v)) return fail("log2_max_pic_order_cnt_lsb_minus4");
  } else if (poc_type == 1) {
    bool flag = false;
    std::int32_t s = 0;
    std::uint32_t cycle = 0;
    if (!bits.Flag(&flag) || !bits.Se(&s) || !bits.Se(&s) || !bits.Ue(&cycle) || cycle > 255) {
      return fail("pic_order_cnt_type 1");
    }
    for (std::uint32_t i = 0; i < cycle; ++i) {
      if (!bits.Se(&s)) return fail("offset_for_ref_frame");
    }
  }
  if (!bits.Ue(&v)) return fail("max_num_ref_frames");
  if (!bits.Flag(&sps.gaps_in_frame_num_allowed)) return fail("gaps_in_frame_num_allowed_flag");
  std::uint32_t width_mbs = 0, height_units = 0;
  if (!bits.Ue(&width_mbs) || !bits.Ue(&height_units)) return fail("pic_width/height");
  if (!bits.Flag(&sps.frame_mbs_only)) return fail("frame_mbs_only_flag");
  bool flag = false;
  if (!sps.frame_mbs_only && !bits.Flag(&flag)) return fail("mb_adaptive_frame_field_flag");
  if (!bits.Flag(&flag)) return fail("direct_8x8_inference_flag");
  bool cropping = false;
  std::uint32_t left = 0, right = 0, top = 0, bottom = 0;
  if (!bits.Flag(&cropping)) return fail("frame_cropping_flag");
  if (cropping && (!bits.Ue(&left) || !bits.Ue(&right) || !bits.Ue(&top) || !bits.Ue(&bottom))) {
    return fail("frame_crop_offsets");
  }
  // The crop is in chroma sample units (7.4.2.1.1): CropUnitX and CropUnitY.
  const std::uint32_t chroma_array_type = sps.separate_colour_plane ? 0 : sps.chroma_format_idc;
  const std::uint32_t field_factor = sps.frame_mbs_only ? 1 : 2;
  std::uint32_t crop_x = 1, crop_y = field_factor;
  if (chroma_array_type != 0) {
    crop_x = chroma_array_type == 3 ? 1 : 2;
    crop_y = (chroma_array_type == 1 ? 2 : 1) * field_factor;
  }
  const std::uint64_t full_w = (static_cast<std::uint64_t>(width_mbs) + 1) * 16;
  const std::uint64_t full_h = (static_cast<std::uint64_t>(height_units) + 1) * 16 * field_factor;
  // The displayed size is a uint32 in H264Sps, so a coded picture wider or taller than that is
  // refused rather than truncated.
  constexpr std::uint64_t kMaxSamples = std::numeric_limits<std::uint32_t>::max();
  if (full_w > kMaxSamples || full_h > kMaxSamples) return fail("pic_width/height (over 32 bits)");
  std::uint64_t crop_w = 0, crop_h = 0;
  if (cropping) {
    crop_w = static_cast<std::uint64_t>(crop_x) * (static_cast<std::uint64_t>(left) + right);
    crop_h = static_cast<std::uint64_t>(crop_y) * (static_cast<std::uint64_t>(top) + bottom);
    if (crop_w >= full_w || crop_h >= full_h) return fail("frame_crop_offsets (crops everything)");
  }
  sps.width = static_cast<std::uint32_t>(full_w - crop_w);
  sps.height = static_cast<std::uint32_t>(full_h - crop_h);
  *out = sps;
  return true;
}

bool ParseH264SliceHeader(const std::string& nal, const H264Sps& sps, H264SliceHeader* out,
                          std::string* why) {
  if (nal.empty()) {
    *why = "an empty slice NAL unit";
    return false;
  }
  H264SliceHeader slice;
  slice.nal_type = static_cast<std::uint8_t>(nal[0]) & 0x1F;
  slice.nal_ref_idc = (static_cast<std::uint8_t>(nal[0]) >> 5) & 0x3;
  // The fields read here end well inside the first 64 bytes of any slice.
  const std::string rbsp = Rbsp(nal.substr(0, 64), 1);
  BitReader bits(rbsp);
  if (!bits.Ue(&slice.first_mb_in_slice) || !bits.Ue(&slice.slice_type) ||
      slice.slice_type > 9 || !bits.Ue(&slice.pps_id) || slice.pps_id > 255) {
    *why = "a slice header cannot be read";
    return false;
  }
  std::uint32_t colour_plane = 0;
  if (sps.separate_colour_plane && !bits.U(2, &colour_plane)) {
    *why = "a slice header cannot be read at colour_plane_id";
    return false;
  }
  if (!bits.U(static_cast<int>(sps.log2_max_frame_num), &slice.frame_num)) {
    *why = "a slice header cannot be read at frame_num";
    return false;
  }
  *out = slice;
  return true;
}

bool ParseH264PpsIds(const std::string& nal, std::uint32_t* pps_id, std::uint32_t* sps_id,
                     std::string* why) {
  if (nal.empty() || (static_cast<std::uint8_t>(nal[0]) & 0x1F) != kNalPps) {
    *why = "not a PPS NAL unit";
    return false;
  }
  // The two ids are the first fields, well inside the first 16 bytes.
  const std::string rbsp = Rbsp(nal.substr(0, 16), 1);
  BitReader bits(rbsp);
  std::uint32_t pps = 0, sps = 0;
  if (!bits.Ue(&pps) || pps > 255) {
    *why = "the PPS cannot be read at pic_parameter_set_id";
    return false;
  }
  if (!bits.Ue(&sps) || sps > 31) {
    *why = "the PPS cannot be read at seq_parameter_set_id";
    return false;
  }
  *pps_id = pps;
  *sps_id = sps;
  return true;
}

H264AccessUnitInfo InspectH264AccessUnit(const std::string& annexb, const H264Sps* active_sps) {
  H264AccessUnitInfo info;
  info.nals = SplitNalUnits(annexb);
  info.annexb = !info.nals.empty() && info.nals.front().offset == 0;
  if (!info.annexb) {
    info.problem = "the bytes do not open on an Annex B start code";
    return info;
  }
  info.opens_on_aud = info.nals.front().type == kNalAud;
  std::string first_slice;
  for (const NalUnit& nal : info.nals) {
    switch (nal.type) {
      case kNalAud:
        info.has_aud = true;
        break;
      case kNalSps:
        if (!info.has_sps) info.sps = NalPayload(annexb, nal);
        info.has_sps = true;
        break;
      case kNalPps:
        if (!info.has_pps) info.pps = NalPayload(annexb, nal);
        info.has_pps = true;
        break;
      case kNalIdr:
      case kNalSlice: {
        if (nal.type == kNalIdr) info.has_idr = true;
        // A copy of the slice, and the first one is copied again below: in a real frame the slice
        // is nearly the whole unit, so these are two payload-sized allocations a unit, though the
        // header readers need only its first bytes.
        const std::string payload = NalPayload(annexb, nal);
        const bool first = !info.has_slice;
        if (first) first_slice = payload;
        info.has_slice = true;
        std::uint32_t first_mb = 0, slice_type = 0, pps_id = 0;
        if (!ReadSliceStart(Rbsp(payload.substr(0, 16), 1), &first_mb, &slice_type, &pps_id)) {
          if (info.problem.empty()) info.problem = "a slice header cannot be read";
          break;
        }
        if (first) {
          info.first_slice_pps_id_read = true;
          info.first_slice_pps_id = pps_id;
        }
        if (first_mb == 0) ++info.pictures;
        if (slice_type % 5 == 1) info.has_b_slice = true;
        break;
      }
      default:
        break;
    }
  }
  if (info.has_sps) {
    std::string why;
    info.sps_parsed = ParseH264Sps(info.sps, &info.sps_info, &why);
    if (!info.sps_parsed && info.problem.empty()) info.problem = why;
  }
  const H264Sps* sps = info.sps_parsed ? &info.sps_info : active_sps;
  if (info.has_slice && sps != nullptr) {
    std::string why;
    info.slice_parsed = ParseH264SliceHeader(first_slice, *sps, &info.first_slice, &why);
    if (!info.slice_parsed && info.problem.empty()) info.problem = why;
  }
  return info;
}

std::vector<std::string> SplitH264AccessUnits(const std::string& stream) {
  std::vector<std::string> units;
  const std::vector<NalUnit> nals = SplitNalUnits(stream);
  std::size_t open = nals.empty() ? stream.size() : nals.front().offset;
  bool slice_seen = false;
  for (const NalUnit& nal : nals) {
    const bool slice = nal.type == kNalSlice || nal.type == kNalIdr;
    bool starts = false;
    if (slice_seen) {
      if (nal.type == kNalAud || nal.type == kNalSei || nal.type == kNalSps ||
          nal.type == kNalPps) {
        starts = true;
      } else if (slice) {
        std::uint32_t first_mb = 1, slice_type = 0;
        starts = ReadSliceStart(Rbsp(NalPayload(stream, nal).substr(0, 16), 1), &first_mb,
                                &slice_type) &&
                 first_mb == 0;
      }
    }
    if (starts) {
      units.push_back(stream.substr(open, nal.offset - open));
      open = nal.offset;
      slice_seen = false;
    }
    slice_seen = slice_seen || slice;
  }
  if (open < stream.size()) units.push_back(stream.substr(open));
  return units;
}

std::string WithAccessUnitDelimiter(std::string annexb) {
  const std::vector<NalUnit> nals = SplitNalUnits(annexb);
  if (!nals.empty() && nals.front().offset == 0 && nals.front().type == kNalAud) return annexb;
  static const char kAud[kAccessUnitDelimiterBytes] = {'\x00', '\x00', '\x00',
                                                       '\x01', '\x09', '\xF0'};
  annexb.insert(0, kAud, sizeof(kAud));
  return annexb;
}

}  // namespace c3d
