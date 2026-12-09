#include "c3d/h264_input.hpp"

#include <iterator>
#include <utility>
#include <vector>

namespace c3d {
namespace {

const std::string kStartCode("\x00\x00\x00\x01", 4);

const char* kContract =
    "this input takes Constrained Baseline, Baseline, Main or High profile, 8-bit 4:2:0, at "
    "level 5.1 or lower";

// The first slice of the unit, as NalPayload gives it: a copy, so in a real frame nearly a whole
// unit's bytes, though its header is in the first few.
std::string FirstSlice(const std::string& annexb, const std::vector<NalUnit>& nals) {
  for (const NalUnit& nal : nals) {
    if (nal.type == kNalSlice || nal.type == kNalIdr) return NalPayload(annexb, nal);
  }
  return {};
}

// `annexb` with `sps` and `pps` (as NalPayload gives them; empty for one the unit carries) put
// back in. They go after an opening AUD, the SPS before the PPS, so a parser reads the PPS
// against its SPS; a PPS alone goes right after the unit's own SPS, for the same reason.
std::string WithParameterSets(const std::string& annexb, const std::vector<NalUnit>& nals,
                              bool opens_on_aud, const std::string& sps, const std::string& pps) {
  std::size_t at = 0;
  if (opens_on_aud) at = nals.front().offset + nals.front().length;
  std::string insert;
  if (!sps.empty()) {
    insert += kStartCode + sps;
  } else {
    for (const NalUnit& nal : nals) {
      if (nal.type == kNalSps) at = nal.offset + nal.length;
    }
  }
  if (!pps.empty()) insert += kStartCode + pps;
  // One payload-sized allocation, with room for the delimiter Forward adds to a unit that opens on
  // none, so that goes in place.
  std::string out;
  out.reserve(annexb.size() + insert.size() + (opens_on_aud ? 0 : kAccessUnitDelimiterBytes));
  out.append(annexb, 0, at).append(insert).append(annexb, at, std::string::npos);
  return out;
}

}  // namespace

const char* H264FaultName(H264Fault fault) {
  switch (fault) {
    case H264Fault::kFormat: return "format";
    case H264Fault::kNotAnnexB: return "not_annex_b";
    case H264Fault::kNotOneAccessUnit: return "not_one_access_unit";
    case H264Fault::kUnreadableParameterSets: return "unreadable_parameter_sets";
    case H264Fault::kUnsupportedProfile: return "unsupported_profile";
    case H264Fault::kWaitingForParameterSets: return "waiting_for_parameter_sets";
    case H264Fault::kParameterSetsChanged: return "parameter_sets_changed";
    case H264Fault::kBSlice: return "b_slice";
    case H264Fault::kFrameNumGap: return "frame_num_gap";
    case H264Fault::kBackwardStamp: return "backward_stamp";
    case H264Fault::kLostBeforeSession: return "lost_before_session";
    case H264Fault::kSessionRefused: return "session_refused";
    case H264Fault::kNoPose: return "no_pose";
    case H264Fault::kStalePose: return "stale_pose";
    case H264Fault::kPacketDisagrees: return "packet_disagrees";
  }
  return "unknown";
}

std::string H264ProfileName(const H264Sps& sps) {
  switch (sps.profile_idc) {
    case 66: return sps.constraint_set(1) ? "Constrained Baseline" : "Baseline";
    case 77: return "Main";
    case 88: return "Extended";
    case 100: return "High";
    case 110: return "High 10";
    case 122: return "High 4:2:2";
    case 244: return "High 4:4:4 Predictive";
    case 44: return "CAVLC 4:4:4 Intra";
    case 83: case 86: return "Scalable";
    case 118: case 128: return "Multiview";
    case 134: return "MFC High";
    case 135: return "MFC Depth High";
    case 138: case 139: return "Multiview Depth";
    default: return "profile_idc " + std::to_string(sps.profile_idc);
  }
}

std::string H264LevelName(const H264Sps& sps) {
  const bool level_1b =
      sps.level_idc == 9 ||
      (sps.level_idc == 11 && sps.constraint_set(3) &&
       (sps.profile_idc == 66 || sps.profile_idc == 77 || sps.profile_idc == 88));
  if (level_1b) return "1b";
  return std::to_string(sps.level_idc / 10) + "." + std::to_string(sps.level_idc % 10);
}

std::string H264InputSpsProblem(const H264Sps& sps) {
  std::string problem;
  const auto add = [&problem](const std::string& part) {
    problem += (problem.empty() ? "" : ", ") + part;
  };
  if (sps.profile_idc != 66 && sps.profile_idc != 77 && sps.profile_idc != 100) {
    add(H264ProfileName(sps) + " profile (profile_idc " + std::to_string(sps.profile_idc) + ")");
  }
  if (sps.chroma_format_idc != 1) {
    static const char* kChroma[] = {"4:0:0 (monochrome)", "4:2:0", "4:2:2", "4:4:4"};
    add(std::string(kChroma[sps.chroma_format_idc & 3u]) + " chroma (chroma_format_idc " +
        std::to_string(sps.chroma_format_idc) + ")");
  }
  if (sps.bit_depth_luma_minus8 != 0 || sps.bit_depth_chroma_minus8 != 0) {
    add(std::to_string(8 + sps.bit_depth_luma_minus8) + "-bit" +
        (sps.bit_depth_chroma_minus8 != sps.bit_depth_luma_minus8
             ? " luma, " + std::to_string(8 + sps.bit_depth_chroma_minus8) + "-bit chroma"
             : std::string()));
  }
  if (sps.level_idc > kH264MaxLevelIdc) {
    add("level " + H264LevelName(sps) + " (level_idc " + std::to_string(sps.level_idc) + ")");
  }
  return problem;
}

H264InputGate::H264InputGate(H264InputOptions options) : options_(options) {
  if (options_.gop_stride < 1) options_.gop_stride = 1;
}

void H264InputGate::Reset() {
  stats_ = H264InputStats{};
  gop_open_ = false;
  gop_kept_ = false;
  gops_ = 0;
  next_index_ = 0;
  last_stamp_s_ = 0.0;
  last_pts_known_ = false;
  last_pts_ = 0;
  prev_ref_frame_num_ = 0;
  gop_sps_info_ = H264Sps{};
  gop_sps_.clear();
  gop_pps_.clear();
  gop_pps_id_ = 0;
  avcc_.clear();
  broken_ = false;
  broken_kept_ = false;
  broken_gops_.clear();
  after_broken_gop_ = 0;
  after_broken_reason_ = H264Fault::kLostBeforeSession;
  gop_starts_.clear();
}

void H264InputGate::MarkBroken(H264Fault fault, bool kept) {
  gop_open_ = false;
  broken_ = true;
  broken_reason_ = fault;
  broken_kept_ = kept;
}

H264InputUnit H264InputGate::Fault(H264Fault fault, std::string why, bool idr) {
  const int kind = static_cast<int>(fault);
  ++stats_.faults[kind];
  const bool all = options_.keep == H264Keep::kAll;
  if (idr) {
    // The GOP this IDR would have opened is lost whole, unless gop_stride would have left it out.
    const bool kept = !all || gops_ % static_cast<std::uint64_t>(options_.gop_stride) == 0;
    if (kept) {
      ++stats_.frames_lost[kind];
      ++stats_.gops_broken[kind];
    }
    MarkBroken(fault, kept);
  } else if (gop_open_) {
    if (gop_kept_ && all) {
      ++stats_.frames_lost[kind];
      CountGopBroken(gops_, fault);
    }
    MarkBroken(fault, gop_kept_);
  } else if (broken_ && broken_kept_ && all) {
    // Its GOP had broken already: the frame was lost to that.
    ++stats_.frames_lost[static_cast<int>(broken_reason_)];
  }
  H264InputUnit unit;
  unit.action = H264Action::kFault;
  unit.fault = fault;
  unit.problem = std::move(why);
  return unit;
}

H264InputUnit H264InputGate::Plain(H264Action action, std::uint64_t* counter) {
  ++*counter;
  H264InputUnit unit;
  unit.action = action;
  return unit;
}

std::uint64_t H264InputGate::GopOf(std::uint64_t index) const {
  auto after = gop_starts_.upper_bound(index);
  if (after == gop_starts_.begin()) return 0;
  return std::prev(after)->second;
}

void H264InputGate::BreakGop(std::uint64_t first_index, std::uint64_t count, H264Fault fault) {
  if (count == 0) return;
  ++stats_.faults[static_cast<int>(fault)];
  stats_.lost_after_gate += count;
  // The run, split at each GOP it reaches into: forwarded units are numbered without gaps, so the
  // GOP starts inside it are the IDRs it lost.
  const std::uint64_t last_index = first_index + (count - 1);
  std::uint64_t at = first_index;
  for (;;) {
    auto next = gop_starts_.upper_bound(at);
    const std::uint64_t end =
        next == gop_starts_.end() || next->first > last_index ? last_index : next->first - 1;
    LoseAfterGate(GopOf(at), end - at + 1, fault);
    if (end == last_index) break;
    at = end + 1;
  }
}

void H264InputGate::LoseAfterGate(std::uint64_t gop, std::uint64_t count, H264Fault fault) {
  if (gop != 0 && gop == after_broken_gop_) {
    // The caller drops the rest of this GOP already: these were lost to whatever broke it.
    stats_.frames_lost[static_cast<int>(after_broken_reason_)] += count;
    return;
  }
  const int kind = static_cast<int>(fault);
  stats_.frames_lost[kind] += count;
  // A GOP the gate broke itself was counted then; losing more of it after only ends it sooner.
  CountGopBroken(gop, fault);
  if (gop == 0) return;
  after_broken_gop_ = gop;
  after_broken_reason_ = fault;
  // Still arriving: the rest of it stops here. With `keep: keyframes` there is no rest to stop.
  if (gop == gops_ && gop_open_ && options_.keep == H264Keep::kAll) MarkBroken(fault, true);
}

void H264InputGate::CountGopBroken(std::uint64_t gop, H264Fault fault) {
  if (gop != 0) {
    if (!broken_gops_.insert(gop).second) return;
    if (broken_gops_.size() > kGopStartsKept) broken_gops_.erase(broken_gops_.begin());
  }
  ++stats_.gops_broken[static_cast<int>(fault)];
}

void H264InputGate::CountDroppedToKeyframe(std::uint64_t gop) {
  ++stats_.dropped_to_keyframe;
  ++stats_.lost_after_gate;
  const H264Fault reason = gop != 0 && gop == after_broken_gop_ ? after_broken_reason_
                                                                 : H264Fault::kLostBeforeSession;
  ++stats_.frames_lost[static_cast<int>(reason)];
}

void H264InputGate::Cache(const ParameterSets& in_band) {
  for (const auto& sps : in_band.sps) cache_.sps[sps.first] = sps.second;
  for (const auto& pps : in_band.pps) cache_.pps[pps.first] = pps.second;
}

H264InputUnit H264InputGate::Forward(std::string annexb, bool opens_on_aud, bool keyframe) {
  H264InputUnit unit;
  unit.action = H264Action::kForward;
  if (!opens_on_aud) ++stats_.aud_inserted;
  unit.annexb = WithAccessUnitDelimiter(std::move(annexb));
  unit.keyframe = keyframe;
  unit.width = static_cast<std::uint16_t>(gop_sps_info_.width);
  unit.height = static_cast<std::uint16_t>(gop_sps_info_.height);
  unit.avcc = avcc_;
  unit.gop = gops_;
  unit.index = next_index_++;
  if (keyframe) {
    gop_starts_[unit.index] = gops_;
    if (gop_starts_.size() > kGopStartsKept) gop_starts_.erase(gop_starts_.begin());
  }
  ++stats_.forwarded;
  return unit;
}

H264InputUnit H264InputGate::Offer(const std::string& format, std::string annexb,
                                   double stamp_s, const H264PacketClaims& claims) {
  if (stats_.stopped) {
    ++stats_.frames_lost[static_cast<int>(H264Fault::kBSlice)];
    return Plain(H264Action::kDroppedToKeyframe, &stats_.dropped_to_keyframe);
  }
  // Slice headers are read below, against the SPS each one refers to.
  const H264AccessUnitInfo info = InspectH264AccessUnit(annexb);
  const bool idr = info.has_idr;
  if (format != "h264") {
    return Fault(H264Fault::kFormat, "format is '" + format + "', not 'h264'", idr);
  }
  if (!info.annexb) {
    return Fault(H264Fault::kNotAnnexB,
                 "a message's data does not open on an Annex B start code (00 00 01 or "
                 "00 00 00 01); length-prefixed (avcC) framing is not taken",
                 idr);
  }
  if (info.has_b_slice) {
    H264InputUnit unit = Fault(
        H264Fault::kBSlice,
        "the stream has B-frames. This input sends frames in decode order with no presentation "
        "order, so it takes streams without B-frames only, and the camera records nothing more "
        "this session",
        idr);
    stats_.stopped = true;
    return unit;
  }

  // Every parameter set the unit carries is read and checked, whatever else it holds.
  ParameterSets in_band;
  for (const NalUnit& nal : info.nals) {
    if (nal.type == kNalSps) {
      Sps sps;
      sps.nal = NalPayload(annexb, nal);
      std::string why;
      if (!ParseH264Sps(sps.nal, &sps.info, &why)) {
        return Fault(H264Fault::kUnreadableParameterSets, why, idr);
      }
      if (sps.info.width == 0 || sps.info.height == 0 || sps.info.width > 65535 ||
          sps.info.height > 65535) {
        return Fault(H264Fault::kUnreadableParameterSets,
                     "the SPS gives a size of " + std::to_string(sps.info.width) + "x" +
                         std::to_string(sps.info.height),
                     idr);
      }
      const std::string problem = H264InputSpsProblem(sps.info);
      if (!problem.empty()) {
        return Fault(H264Fault::kUnsupportedProfile,
                     "the stream is " + problem + "; " + kContract, idr);
      }
      in_band.sps[sps.info.sps_id] = std::move(sps);
    } else if (nal.type == kNalPps) {
      Pps pps;
      pps.nal = NalPayload(annexb, nal);
      std::string why;
      if (!ParseH264PpsIds(pps.nal, &pps.id, &pps.sps_id, &why)) {
        return Fault(H264Fault::kUnreadableParameterSets, why, idr);
      }
      in_band.pps[pps.id] = std::move(pps);
    }
  }

  if (!info.has_slice && (!in_band.sps.empty() || !in_band.pps.empty())) {
    // Parameter sets sent on their own, as some encoders do ahead of the IDR.
    Cache(in_band);
    return Plain(H264Action::kParameterSets, &stats_.parameter_sets_only);
  }
  if (!info.has_slice || info.pictures != 1 || (info.has_aud && !info.opens_on_aud)) {
    return Fault(H264Fault::kNotOneAccessUnit,
                 "a message holds " + std::to_string(info.pictures) + " picture(s)" +
                     (info.has_aud && !info.opens_on_aud
                          ? std::string(" and an access unit delimiter past its start")
                          : std::string()) +
                     "; one access unit per message is assumed",
                 idr);
  }
  if (!info.first_slice_pps_id_read) {
    return Fault(H264Fault::kNotOneAccessUnit, info.problem, idr);
  }
  // Only a unit with a picture is checked against its flag: parameter sets alone are no frame.
  if (claims.keyframe_known && claims.keyframe != idr) {
    return Fault(H264Fault::kPacketDisagrees,
                 idr ? "a packet holds an IDR slice but is not flagged a keyframe. Its bytes "
                       "decide, and a packet whose flag disagrees with them is not trusted"
                     : "a packet is flagged a keyframe, but its bytes hold no IDR slice (an "
                       "open-GOP I-frame or an intra-refresh recovery point?). Its bytes decide: "
                       "this input opens a GOP at an IDR only, and a packet whose flag disagrees "
                       "with them is not trusted",
                 idr);
  }
  if (idr) return OfferIdr(info, in_band, std::move(annexb), stamp_s, claims);

  if (!gop_open_) {
    Cache(in_band);
    if (gops_ == 0 && !broken_) {
      return Plain(H264Action::kWaitingForKeyframe, &stats_.waiting_for_keyframe);
    }
    if (broken_ && broken_kept_ && options_.keep == H264Keep::kAll) {
      ++stats_.frames_lost[static_cast<int>(broken_reason_)];
    }
    return Plain(H264Action::kDroppedToKeyframe, &stats_.dropped_to_keyframe);
  }
  if (options_.keep == H264Keep::kKeyframes || !gop_kept_) {
    Cache(in_band);
    return Plain(H264Action::kSkipped, &stats_.skipped);
  }
  for (const auto& sps : in_band.sps) {
    if (sps.second.nal != gop_sps_) {
      return Fault(H264Fault::kParameterSetsChanged,
                   "a frame inside a GOP carries an SPS unlike the one its IDR had; parameter "
                   "sets may change at an IDR only",
                   false);
    }
  }
  for (const auto& pps : in_band.pps) {
    if (pps.second.nal != gop_pps_) {
      return Fault(H264Fault::kParameterSetsChanged,
                   "a frame inside a GOP carries a PPS unlike the one its IDR had; parameter "
                   "sets may change at an IDR only",
                   false);
    }
  }
  if (info.first_slice_pps_id != gop_pps_id_) {
    return Fault(H264Fault::kParameterSetsChanged,
                 "a frame inside a GOP refers to PPS id " +
                     std::to_string(info.first_slice_pps_id) + ", and its IDR to PPS id " +
                     std::to_string(gop_pps_id_) + "; a chunk carries one PPS",
                 false);
  }
  H264SliceHeader slice;
  std::string why;
  if (!ParseH264SliceHeader(FirstSlice(annexb, info.nals), gop_sps_info_, &slice, &why)) {
    return Fault(H264Fault::kNotOneAccessUnit, why, false);
  }
  if (claims.pts_known && last_pts_known_ && claims.pts < last_pts_) {
    return Fault(H264Fault::kPacketDisagrees,
                 "a packet's pts went back from " + std::to_string(last_pts_) + " to " +
                     std::to_string(claims.pts) +
                     " inside a GOP, though its bytes hold no B slice: frames in decode order "
                     "are in presentation order, so the packet and its bytes disagree",
                 false);
  }
  if (stamp_s < last_stamp_s_) {
    return Fault(H264Fault::kBackwardStamp,
                 "a frame's timestamp is earlier than the frame's before it in the same GOP",
                 false);
  }
  // A reference picture advances frame_num by one; a non-reference one repeats the next value.
  // Anything else, unless the SPS allows gaps, is a reference frame the publisher's stream lost.
  if (!gop_sps_info_.gaps_in_frame_num_allowed) {
    const std::uint32_t max_frame_num = 1u << gop_sps_info_.log2_max_frame_num;
    const std::uint32_t expected = (prev_ref_frame_num_ + 1) % max_frame_num;
    if (slice.frame_num != expected) {
      return Fault(H264Fault::kFrameNumGap,
                   "frame_num went from " + std::to_string(prev_ref_frame_num_) + " to " +
                       std::to_string(slice.frame_num) +
                       ": a frame was lost before it reached this node",
                   false);
    }
  }
  if (slice.nal_ref_idc != 0) prev_ref_frame_num_ = slice.frame_num;
  last_stamp_s_ = stamp_s;
  last_pts_known_ = claims.pts_known;
  last_pts_ = claims.pts;
  return Forward(std::move(annexb), info.opens_on_aud, false);
}

H264InputUnit H264InputGate::OfferIdr(const H264AccessUnitInfo& info,
                                      const ParameterSets& in_band, std::string annexb,
                                      double stamp_s, const H264PacketClaims& claims) {
  // The PPS the slice names and the SPS that PPS names: the unit's own, else the last seen.
  const std::uint32_t pps_id = info.first_slice_pps_id;
  const Pps* pps = nullptr;
  bool pps_cached = false;
  if (in_band.pps.count(pps_id) != 0) {
    pps = &in_band.pps.at(pps_id);
  } else if (cache_.pps.count(pps_id) != 0) {
    pps = &cache_.pps.at(pps_id);
    pps_cached = true;
  }
  const Sps* sps = nullptr;
  bool sps_cached = false;
  if (pps != nullptr) {
    if (in_band.sps.count(pps->sps_id) != 0) {
      sps = &in_band.sps.at(pps->sps_id);
    } else if (cache_.sps.count(pps->sps_id) != 0) {
      sps = &cache_.sps.at(pps->sps_id);
      sps_cached = true;
    }
  }
  if (pps == nullptr || sps == nullptr) {
    const std::string missing = pps == nullptr ? "PPS id " + std::to_string(pps_id)
                                               : "SPS id " + std::to_string(pps->sps_id);
    return Fault(H264Fault::kWaitingForParameterSets,
                 "an IDR refers to " + missing +
                     ", which neither it nor any message before it carried. Its GOP is dropped; "
                     "send SPS and PPS in-band on every IDR or before the first",
                 true);
  }
  const std::string sps_nal = sps->nal;
  const std::string pps_nal = pps->nal;
  const H264Sps sps_info = sps->info;

  H264SliceHeader slice;
  std::string why;
  if (!ParseH264SliceHeader(FirstSlice(annexb, info.nals), sps_info, &slice, &why)) {
    return Fault(H264Fault::kNotOneAccessUnit, why, true);
  }
  std::string avcc = BuildAvcC(sps_nal, pps_nal);
  if (avcc.empty()) {
    return Fault(H264Fault::kUnreadableParameterSets,
                 "no avcC record can be built from the SPS and PPS", true);
  }
  const bool inserted = sps_cached || pps_cached;
  if (inserted) {
    annexb = WithParameterSets(annexb, info.nals, info.opens_on_aud,
                               sps_cached ? sps_nal : std::string(),
                               pps_cached ? pps_nal : std::string());
    ++stats_.parameter_sets_inserted;
  }
  if (gops_ > 0 && (sps_nal != gop_sps_ || pps_nal != gop_pps_)) ++stats_.parameter_set_changes;
  Cache(in_band);

  ++gops_;
  gop_open_ = true;
  broken_ = false;
  gop_kept_ = options_.keep == H264Keep::kKeyframes ||
              (gops_ - 1) % static_cast<std::uint64_t>(options_.gop_stride) == 0;
  gop_sps_info_ = sps_info;
  gop_sps_ = sps_nal;
  gop_pps_ = pps_nal;
  gop_pps_id_ = pps_id;
  avcc_ = std::move(avcc);
  prev_ref_frame_num_ = slice.frame_num;
  last_stamp_s_ = stamp_s;
  last_pts_known_ = claims.pts_known;
  last_pts_ = claims.pts;
  if (!gop_kept_) return Plain(H264Action::kSkipped, &stats_.skipped);
  H264InputUnit unit = Forward(std::move(annexb), info.opens_on_aud, true);
  unit.parameter_sets_inserted = inserted;
  return unit;
}

}  // namespace c3d
