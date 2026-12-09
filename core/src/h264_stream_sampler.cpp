#include "c3d/h264_stream_sampler.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <utility>

#include "c3d/sensor_blocks.hpp"

namespace c3d {
namespace {

// The contract item a gate fault belongs to. Of the faults raised after the gate, only
// session_refused comes from Offer: the sampler's own assembler raises it at the chunk cap.
// lost_before_session, no_pose and stale_pose come only from a caller's losses, which a sampler
// has none of.
H264ContractItem ItemOf(H264Fault fault) {
  switch (fault) {
    case H264Fault::kFormat:
    case H264Fault::kNotAnnexB:
    case H264Fault::kNotOneAccessUnit:
    case H264Fault::kPacketDisagrees: return H264ContractItem::kFraming;
    case H264Fault::kUnreadableParameterSets:
    case H264Fault::kUnsupportedProfile: return H264ContractItem::kProfile;
    case H264Fault::kWaitingForParameterSets: return H264ContractItem::kParameterSets;
    case H264Fault::kBSlice: return H264ContractItem::kNoBFrames;
    case H264Fault::kFrameNumGap: return H264ContractItem::kFrameNum;
    case H264Fault::kBackwardStamp: return H264ContractItem::kStamps;
    case H264Fault::kParameterSetsChanged: return H264ContractItem::kChangesAtIdr;
    case H264Fault::kLostBeforeSession:
    case H264Fault::kSessionRefused:
    case H264Fault::kNoPose:
    case H264Fault::kStalePose: return H264ContractItem::kChunkCap;
  }
  return H264ContractItem::kFraming;
}

std::string Fixed(double value, int decimals) {
  char buffer[64];
  std::snprintf(buffer, sizeof buffer, "%.*f", decimals, value);
  return buffer;
}

// Two significant figures or so: 0.0040, 0.76, 2.1, 38. Small values keep two figures rather
// than round to a zero that would read as nothing measured.
std::string Short(double value) {
  const double magnitude = std::fabs(value);
  if (magnitude > 0.0 && magnitude < 0.1) {
    return Fixed(value, std::min(9, 1 - static_cast<int>(std::floor(std::log10(magnitude)))));
  }
  const int decimals = magnitude < 1.0 ? 2 : magnitude < 10.0 ? 1 : 0;
  const std::string text = Fixed(value, decimals);
  // 0.998 rounds up to 1.00 and 9.98 to 10.0: printed as the larger figure is, "1.0" and "10".
  if (decimals > 0 && std::fabs(std::stod(text)) >= (decimals == 2 ? 1.0 : 10.0)) {
    return Fixed(value, decimals - 1);
  }
  return text;
}

std::string Mb(double bytes) { return Short(bytes / 1e6) + " MB"; }

// A figure over a warning's line, then in parentheses the line and `notes`: "2.1 MB (over
// ~2.0 MB; mean ...)". A figure just over the line would round onto it ("2.0 MB (over ~2.0 MB)"),
// so it takes up to three more decimals to differ ("2.05 s (over ~2.0 s)"), and past that it is
// said to be just over ("just over 2.0 MB"). `scale` divides both for printing, `unit` follows
// each, and `after` the figure alone ("4.7 s apart (over ~2.0 s)").
std::string OverLine(double value, double line, double scale, const std::string& unit,
                     const std::string& after, const std::vector<std::string>& notes = {}) {
  const std::string limit = Short(line / scale);
  std::string figure = Short(value / scale);
  if (figure == limit) {
    const std::size_t point = limit.find('.');
    const int decimals =
        point == std::string::npos ? 0 : static_cast<int>(limit.size() - point - 1);
    for (int more = 1; more <= 3; ++more) {
      const std::string finer = Fixed(value / scale, decimals + more);
      if (Fixed(line / scale, decimals + more) != finer) {
        figure = finer;
        break;
      }
    }
  }
  std::string parts;
  const bool just = figure == limit;
  if (!just) parts = "over ~" + limit + " " + unit;
  for (const std::string& note : notes) parts += (parts.empty() ? "" : "; ") + note;
  return (just ? "just over " + limit : figure) + " " + unit + after +
         (parts.empty() ? std::string() : " (" + parts + ")");
}

std::string Mbit(double bit_s) { return Short(bit_s / 1e6) + " Mbit/s"; }

std::string Size(std::uint32_t width, std::uint32_t height) {
  return std::to_string(width) + "x" + std::to_string(height);
}

std::string Count(std::uint64_t n, const char* one, const char* many) {
  return std::to_string(n) + " " + (n == 1 ? one : many);
}

constexpr std::uint64_t kMebibyte = 1024 * 1024;

}  // namespace

const char* H264ParameterSetPlacementName(H264ParameterSetPlacement placement) {
  switch (placement) {
    case H264ParameterSetPlacement::kNotSeen: return "not seen yet";
    case H264ParameterSetPlacement::kEveryIdr: return "on every IDR";
    case H264ParameterSetPlacement::kOnce: return "once";
    case H264ParameterSetPlacement::kMissing: return "not in the sample";
  }
  return "unknown";
}

const char* H264ContractItemName(H264ContractItem item) {
  switch (item) {
    case H264ContractItem::kFraming: return "framing";
    case H264ContractItem::kProfile: return "profile";
    case H264ContractItem::kKeyframes: return "keyframes";
    case H264ContractItem::kParameterSets: return "parameter sets";
    case H264ContractItem::kNoBFrames: return "no B-frames";
    case H264ContractItem::kFrameNum: return "frame_num";
    case H264ContractItem::kStamps: return "stamps";
    case H264ContractItem::kChangesAtIdr: return "changes at IDR";
    case H264ContractItem::kChunkCap: return "chunk cap";
  }
  return "unknown";
}

H264StreamSampler::H264StreamSampler(H264SamplerOptions options) : options_(options) {
  std::fill(std::begin(pps_to_sps_), std::end(pps_to_sps_), -1);
}

void H264StreamSampler::Offer(const std::string& format, const std::string& annexb,
                              double stamp_s, double receive_s,
                              const H264PacketClaims& claims) {
  ++units_;
  const H264AccessUnitInfo info = InspectH264AccessUnit(annexb);

  // The parameter sets it carries, by id, as the gate keeps them.
  for (const NalUnit& nal : info.nals) {
    if (nal.type == kNalSps) {
      H264Sps sps;
      std::string why;
      if (ParseH264Sps(NalPayload(annexb, nal), &sps, &why) && sps.sps_id < 32) {
        sps_by_id_[sps.sps_id] = {true, sps};
        if (idrs_in_band_ + idrs_put_back_ == 0) {
          // Until an IDR names one, the last SPS seen stands for the stream.
          sps_seen_ = true;
          sps_ = sps;
        }
      }
    } else if (nal.type == kNalPps) {
      std::uint32_t pps_id = 0, sps_id = 0;
      std::string why;
      if (ParseH264PpsIds(NalPayload(annexb, nal), &pps_id, &sps_id, &why) && pps_id < 256) {
        pps_to_sps_[pps_id] = static_cast<std::int32_t>(sps_id);
      }
    }
  }
  if (info.has_b_slice) b_frames_ = true;

  const bool picture = info.has_slice;
  if (picture && info.has_idr) {
    ++keyframes_;
    // Which SPS the IDR runs on, and whether it came with it, earlier, or not at all.
    const SpsEntry* sps = nullptr;
    if (info.first_slice_pps_id_read && info.first_slice_pps_id < 256) {
      const std::int32_t sps_id = pps_to_sps_[info.first_slice_pps_id];
      if (sps_id >= 0 && sps_id < 32 && sps_by_id_[sps_id].set) sps = &sps_by_id_[sps_id];
    }
    if (sps == nullptr) {
      ++idrs_missing_;
    } else {
      if (info.has_sps && info.has_pps) {
        ++idrs_in_band_;
      } else {
        ++idrs_put_back_;
      }
      sps_seen_ = true;
      sps_ = sps->info;
      if (width_ != 0 && (sps->info.width != width_ || sps->info.height != height_)) {
        resolution_changes_.push_back(
            {frames_, stamp_s, width_, height_, sps->info.width, sps->info.height});
      }
      width_ = sps->info.width;
      height_ = sps->info.height;
    }
  }

  // The gate's copy, with room for the delimiter it adds to a unit that opens on none.
  std::string copy;
  copy.reserve(annexb.size() + kAccessUnitDelimiterBytes);
  copy.assign(annexb);
  H264InputUnit unit = gate_.Offer(format, std::move(copy), stamp_s, claims);
  if (unit.action == H264Action::kFault) {
    std::string& reason = first_reason_[static_cast<int>(ItemOf(unit.fault))];
    if (reason.empty()) reason = unit.problem;
  }
  const std::uint64_t bytes =
      unit.action == H264Action::kForward ? unit.annexb.size() : annexb.size();
  if (unit.action == H264Action::kForward) {
    // On to the session's assembler, as the input hands it on; what it does not keep breaks the
    // GOP at the gate, as the input's refusal does (media_capture.cpp).
    VideoChunkContext context;
    context.width = unit.width;
    context.height = unit.height;
    context.codec_params = unit.avcc;
    const std::uint64_t chunk_frames = chunks_.buffered_frames();
    const std::uint64_t chunk_bytes = chunks_.buffered_bytes();
    VideoUnitFate fate = VideoUnitFate::kDropped;
    chunks_.Append(SensorEntry{}, context, std::move(unit.annexb), unit.keyframe, &fate);
    if (fate != VideoUnitFate::kAppended) {
      gate_.BreakGop(unit.index, 1, H264Fault::kSessionRefused);
      std::string& reason = first_reason_[static_cast<int>(H264ContractItem::kChunkCap)];
      if (reason.empty() && unit.keyframe) {
        reason = "a keyframe of " + Mb(static_cast<double>(bytes)) + " is over the " +
                 std::to_string(kMaxVideoFirstUnitBytes / kMebibyte) +
                 " MiB a chunk's first frame may hold; the session drops it and its GOP";
      } else if (reason.empty()) {
        reason = "a GOP outgrew the " + std::to_string(kMaxVideoChunkBytes / kMebibyte) +
                 " MiB a chunk holds: " +
                 (chunk_frames == 1 ? std::string("its first frame holds ")
                                    : "its first " + std::to_string(chunk_frames) +
                                          " frames hold ") +
                 Mb(static_cast<double>(chunk_bytes)) +
                 " and the next took it past; the session refuses the frames from there to "
                 "the next IDR";
      }
    }
  }
  if (!picture) return;

  if (frames_ == 0) {
    first_stamp_s_ = stamp_s;
    first_receive_s_ = receive_s;
  } else {
    bytes_before_last_ += last_bytes_;
  }
  last_stamp_s_ = stamp_s;
  last_receive_s_ = receive_s;
  last_bytes_ = bytes;
  ++frames_;
  if (info.has_idr) gops_.push_back({stamp_s, receive_s, 0, 0});
  if (gops_.empty()) lead_bytes_ += bytes;
  if (!gops_.empty()) {
    ++gops_.back().frames;
    gops_.back().bytes += bytes;
  }
}

H264StreamReport H264StreamSampler::Report() const {
  H264StreamReport r;
  r.units = units_;
  r.frames = frames_;
  r.keyframes = keyframes_;
  r.spool_max_bytes = options_.spool_max_bytes;
  r.viewer_bandwidth_bit_s = options_.viewer_bandwidth_bit_s;
  r.gate = gate_.stats();
  r.b_frames = b_frames_;
  r.sps_seen = sps_seen_;
  r.sps = sps_;
  if (sps_seen_) {
    r.profile = H264ProfileName(sps_);
    r.level = H264LevelName(sps_);
  }
  r.width = width_ != 0 ? width_ : (sps_seen_ ? sps_.width : 0);
  r.height = height_ != 0 ? height_ : (sps_seen_ ? sps_.height : 0);
  r.resolution_changes = resolution_changes_;
  if (idrs_missing_ > 0) {
    r.parameter_sets = H264ParameterSetPlacement::kMissing;
  } else if (idrs_put_back_ > 0) {
    r.parameter_sets = H264ParameterSetPlacement::kOnce;
  } else if (idrs_in_band_ > 0) {
    r.parameter_sets = H264ParameterSetPlacement::kEveryIdr;
  }

  // Durations on the stamps, unless they do not advance.
  const double stamp_span = last_stamp_s_ - first_stamp_s_;
  const double receive_span = last_receive_s_ - first_receive_s_;
  r.timing_from_receive = frames_ >= 2 && !(stamp_span > 0.0) && receive_span > 0.0;
  const double span = r.timing_from_receive ? receive_span : stamp_span;
  r.duration_s = frames_ >= 2 ? span : 0.0;
  if (frames_ >= 2) {
    const double intervals = static_cast<double>(frames_ - 1);
    if (stamp_span > 0.0) r.fps_stamps = intervals / stamp_span;
    if (receive_span > 0.0) r.fps_receive = intervals / receive_span;
  }

  // Complete GOPs: each but the last, which the next IDR has not closed yet.
  std::vector<std::uint64_t> chunk_bytes;
  std::uint64_t total_bytes = 0, total_frames = 0;
  double total_s = 0.0;
  std::size_t largest = 0;
  for (std::size_t i = 0; i + 1 < gops_.size(); ++i) {
    const Gop& gop = gops_[i];
    const Gop& next = gops_[i + 1];
    const double seconds = r.timing_from_receive ? next.start_receive_s - gop.start_receive_s
                                                 : next.start_stamp_s - gop.start_stamp_s;
    ++r.complete_gops;
    chunk_bytes.push_back(gop.bytes);
    total_bytes += gop.bytes;
    total_frames += gop.frames;
    total_s += seconds;
    if (gop.frames > r.keyframe_interval_max_frames) r.keyframe_interval_max_frames = gop.frames;
    if (seconds > r.keyframe_interval_max_s) r.keyframe_interval_max_s = seconds;
    if (gop.bytes > gops_[largest].bytes || r.complete_gops == 1) largest = i;
  }
  // The GOPs not complete, as far as they go: the one joined in the middle runs from the first
  // frame to the first IDR (or to the last frame, with none), the open one from its IDR to the
  // last frame.
  if (frames_ > 0) {
    const auto seconds = [&](double from_stamp, double from_receive, double to_stamp,
                             double to_receive) {
      return r.timing_from_receive ? to_receive - from_receive : to_stamp - from_stamp;
    };
    if (gops_.empty()) {
      // Joined part-way, and no IDR since: still open, so not "from the lead" in the sense of
      // the flags, which mark a partial GOP that an IDR has closed.
      r.partial_gop_bytes = lead_bytes_;
      r.partial_gop_s =
          seconds(first_stamp_s_, first_receive_s_, last_stamp_s_, last_receive_s_);
    } else {
      const Gop& open = gops_.back();
      r.partial_gop_bytes = std::max(lead_bytes_, open.bytes);
      r.partial_bytes_from_lead = lead_bytes_ > open.bytes;
      const double lead_s = lead_bytes_ == 0 ? 0.0
                                             : seconds(first_stamp_s_, first_receive_s_,
                                                       gops_.front().start_stamp_s,
                                                       gops_.front().start_receive_s);
      const double open_s =
          seconds(open.start_stamp_s, open.start_receive_s, last_stamp_s_, last_receive_s_);
      r.partial_gop_s = std::max(lead_s, open_s);
      r.partial_s_from_lead = lead_s > open_s;
    }
    if (!(r.partial_gop_s > 0.0)) r.partial_gop_s = 0.0;
  }
  r.enough = r.complete_gops >= kH264MinCompleteGops;
  if (r.complete_gops > 0) {
    const double n = static_cast<double>(r.complete_gops);
    r.keyframe_interval_frames = static_cast<double>(total_frames) / n;
    r.keyframe_interval_s = total_s / n;
    if (total_s > 0.0) r.bitrate_bit_s = 8.0 * static_cast<double>(total_bytes) / total_s;
    const double largest_s =
        r.timing_from_receive ? gops_[largest + 1].start_receive_s - gops_[largest].start_receive_s
                              : gops_[largest + 1].start_stamp_s - gops_[largest].start_stamp_s;
    if (largest_s > 0.0) {
      r.bitrate_largest_gop_bit_s = 8.0 * static_cast<double>(gops_[largest].bytes) / largest_s;
    }
    std::sort(chunk_bytes.begin(), chunk_bytes.end());
    const std::size_t mid = chunk_bytes.size() / 2;
    r.chunk_median_bytes = chunk_bytes.size() % 2 == 1
                               ? chunk_bytes[mid]
                               : (chunk_bytes[mid - 1] + chunk_bytes[mid]) / 2;
    r.chunk_max_bytes = chunk_bytes.back();
  } else if (frames_ >= 2 && span > 0.0) {
    // No GOP closed yet: the frames' bytes over the time they cover, the last frame's excluded.
    r.bitrate_bit_s = 8.0 * static_cast<double>(bytes_before_last_) / span;
  }
  const double bytes_per_minute = r.bitrate_bit_s / 8.0 * 60.0;
  r.mb_per_minute = bytes_per_minute / 1e6;
  if (bytes_per_minute > 0.0) {
    r.spool_minutes = static_cast<double>(options_.spool_max_bytes) /
                      (bytes_per_minute * kH264SpoolBytesPerByte);
  }
  if (options_.viewer_bandwidth_bit_s > 0.0) {
    r.cold_seek_median_s =
        8.0 * static_cast<double>(r.chunk_median_bytes) / options_.viewer_bandwidth_bit_s;
    r.cold_seek_max_s =
        8.0 * static_cast<double>(r.chunk_max_bytes) / options_.viewer_bandwidth_bit_s;
  }

  // The contract, item by item.
  const H264InputStats& stats = gate_.stats();
  const bool gop_opened = stats.forwarded > 0;
  for (int i = 0; i < kH264ContractItems; ++i) {
    H264ContractCheck check;
    check.item = static_cast<H264ContractItem>(i);
    for (int f = 0; f < kH264FaultKinds; ++f) {
      if (ItemOf(static_cast<H264Fault>(f)) == check.item) check.faults += stats.faults[f];
    }
    bool checked = false;
    std::string not_checked = "nothing sampled";
    switch (check.item) {
      case H264ContractItem::kFraming:
        checked = units_ > 0;
        break;
      case H264ContractItem::kProfile:
        checked = sps_seen_;
        if (units_ > 0) not_checked = "no SPS sampled";
        break;
      case H264ContractItem::kKeyframes:
        checked = keyframes_ > 0;
        if (frames_ > 0) {
          not_checked = "no IDR in " + Count(frames_, "frame", "frames") +
                        (r.duration_s > 0.0 ? " (" + Short(r.duration_s) + " s)" : "") +
                        ": sample for longer than one keyframe interval";
        }
        break;
      case H264ContractItem::kParameterSets:
        checked = keyframes_ > 0;
        if (frames_ > 0) not_checked = "no IDR sampled";
        break;
      case H264ContractItem::kNoBFrames:
        checked = frames_ > 0;
        break;
      case H264ContractItem::kFrameNum:
      case H264ContractItem::kStamps:
      case H264ContractItem::kChangesAtIdr:
        checked = gop_opened;
        if (units_ > 0) not_checked = "no GOP reached the input";
        break;
      case H264ContractItem::kChunkCap:
        // A fault is certain as soon as the session would refuse a unit, open GOP or not; a pass
        // needs a GOP that closed whole.
        checked = r.complete_gops > 0;
        if (units_ > 0) not_checked = "no complete GOP sampled";
        break;
    }
    if (check.faults > 0 && check.item == H264ContractItem::kParameterSets) {
      // The contract lets a camera send its SPS and PPS once, at its start. A sample that began
      // later sees IDRs that refer to them and nothing that carried them, exactly as it would of a
      // camera that never sends them; no length of sample tells the two apart, since a camera
      // that sends them once never sends them again. So it is not a failure: the caller says
      // what it costs.
      check.reason = Count(check.faults, "IDR", "IDRs") +
                     " sampled referred to parameter sets that no message before them in the sample "
                     "carried: within the contract if the camera sent them before the sample "
                     "began";
    } else if (check.faults > 0) {
      check.status = H264CheckStatus::kFail;
      check.reason = first_reason_[i];
      r.contract_failed = true;
    } else if (checked) {
      check.status = H264CheckStatus::kPass;
    } else {
      check.reason = not_checked;
    }
    r.contract.push_back(std::move(check));
  }

  // Advice.
  if (r.timing_from_receive) {
    r.warnings.push_back(
        "the stamps do not advance, so the times here are from arrival; the contract wants each "
        "frame stamped with its capture time");
  }
  // Chunks: the largest complete GOP, or a GOP not complete that is larger already. The open
  // GOP's chunk can only grow; the GOP the sample joined part-way has closed, and only its frames
  // before the sample began are missing from it.
  const bool chunk_partial = r.partial_gop_bytes > r.chunk_max_bytes;
  const double largest_chunk =
      static_cast<double>(chunk_partial ? r.partial_gop_bytes : r.chunk_max_bytes);
  if (largest_chunk > kH264ChunkWarnBytes) {
    const double seek_s = options_.viewer_bandwidth_bit_s > 0.0
                              ? 8.0 * largest_chunk / options_.viewer_bandwidth_bit_s
                              : 0.0;
    std::string seek;
    if (seek_s > 0.0) {
      seek = "a cold seek waits " + std::string(chunk_partial ? "at least " : "about ") +
             Short(seek_s) + " s at " + Mbit(options_.viewer_bandwidth_bit_s) + " and ";
    }
    std::string what;
    if (!chunk_partial) {
      what = "chunks reach " + OverLine(largest_chunk, kH264ChunkWarnBytes, 1e6, "MB", "");
    } else if (r.partial_bytes_from_lead) {
      what = "the GOP the sample joined part-way held " +
             OverLine(largest_chunk, kH264ChunkWarnBytes, 1e6, "MB", "",
                      {"PROVISIONAL, its frames before the sample began are not counted"});
      // A complete GOP that large fails the chunk cap; this one began before the sample did, so
      // it can only say that the camera's GOPs may be.
      if (largest_chunk > static_cast<double>(kMaxVideoChunkBytes)) {
        what += ", more than the " + std::to_string(kMaxVideoChunkBytes / kMebibyte) +
                " MiB a chunk holds, so GOPs like it would be refused";
      }
    } else {
      what = "a GOP not complete yet already holds " +
             OverLine(largest_chunk, kH264ChunkWarnBytes, 1e6, "MB", "",
                      {"PROVISIONAL, its chunk can only grow"});
    }
    r.warnings.push_back(what + ": Session Replay downloads a whole chunk before showing it, so " +
                         seek +
                         "playback may stall at chunk changes. A shorter keyframe interval or a "
                         "lower bitrate makes chunks smaller");
  }
  // The keyframe interval: the longest, not the mean, which one long GOP among short ones hides;
  // or a GOP not complete that is longer already.
  const bool interval_partial = r.partial_gop_s > r.keyframe_interval_max_s;
  const double interval_s = interval_partial ? r.partial_gop_s : r.keyframe_interval_max_s;
  const std::string mean = r.complete_gops > 0
                               ? "mean " + Short(r.keyframe_interval_s) + " s over " +
                                     Count(r.complete_gops, "complete GOP", "complete GOPs")
                               : std::string("no complete GOP yet");
  if (interval_s > kH264KeyframeIntervalWarnS * (1.0 + kH264IntervalLineTolerance)) {
    std::string what;
    if (!interval_partial) {
      what = "keyframes up to " +
             OverLine(interval_s, kH264KeyframeIntervalWarnS, 1.0, "s", " apart", {mean});
    } else if (r.partial_s_from_lead) {
      what = "the sample's first keyframe came after " +
             OverLine(interval_s, kH264KeyframeIntervalWarnS, 1.0, "s", "",
                      {"PROVISIONAL, the GOP before it began before the sample", mean});
    } else {
      what = "no keyframe for " +
             OverLine(interval_s, kH264KeyframeIntervalWarnS, 1.0, "s", " so far",
                      {"PROVISIONAL, the GOP has not closed", mean});
    }
    r.warnings.push_back(what + ": each chunk is that long, and a seek waits for its whole chunk");
  }
  if (std::max(r.width, r.height) >= kH264HdLongSide &&
      interval_s > kH264HdAdviceAboveS * (1.0 + kH264IntervalLineTolerance)) {
    r.hd_keyframe_advice = true;
    const double fps = r.fps_stamps > 0.0 ? r.fps_stamps : r.fps_receive;
    const long frames = std::max(1L, std::lround(fps * kH264HdKeyframeIntervalS));
    std::string at_fps;
    if (fps > 0.0) {
      at_fps = " (" + Count(static_cast<std::uint64_t>(frames), "frame", "frames") + " at " +
               Short(fps) + " fps)";
    }
    r.warnings.push_back("advice for HD (" + Size(r.width, r.height) +
                         "): a keyframe interval of about " + Short(kH264HdKeyframeIntervalS) +
                         " s" + at_fps + " keeps chunks small and seeks quick in Session Replay" +
                         (interval_partial ? " (PROVISIONAL: drawn from a GOP not complete, " +
                                                 Short(interval_s) + " s so far)"
                                           : std::string()));
  }
  return r;
}

std::string FormatH264StreamReport(const H264StreamReport& r, const std::string& name) {
  std::string out;
  if (r.frames == 0) {
    return name + ": no frames sampled (" + std::to_string(r.units) + " messages)\n";
  }
  // The stream.
  out += name + ": " + (r.width != 0 ? Size(r.width, r.height) : std::string("size unknown"));
  if (r.sps_seen) out += " " + r.profile + " " + r.level;
  // A figure that has nothing to be measured on yet says so, rather than reading as a zero.
  if (r.fps_stamps > 0.0) {
    out += ", " + Short(r.fps_stamps) + " fps by stamp";
    if (r.fps_receive > 0.0) out += ", " + Short(r.fps_receive) + " by arrival";
  } else if (r.fps_receive > 0.0) {
    out += ", " + Short(r.fps_receive) + " fps by arrival";
  } else {
    out += ", fps not yet measured";
  }
  if (r.complete_gops > 0) {
    out += ", keyframe every " + Short(r.keyframe_interval_frames) + " frames";
    if (r.keyframe_interval_s > 0.0) out += " (" + Short(r.keyframe_interval_s) + " s)";
  }
  out += "\n";
  for (const H264ResolutionChange& change : r.resolution_changes) {
    out += "  size changed at frame " + std::to_string(change.frame) + ", an IDR: " +
           Size(change.from_width, change.from_height) + " to " +
           Size(change.to_width, change.to_height) + "\n";
  }
  // What it costs.
  if (r.bitrate_bit_s > 0.0) {
    out += "  " + Mbit(r.bitrate_bit_s) + " mean";
    if (r.bitrate_largest_gop_bit_s > 0.0) {
      out += ", " + Mbit(r.bitrate_largest_gop_bit_s) + " in the largest GOP";
    }
    out += "; " + Short(r.mb_per_minute) + " MB a minute";
    if (r.spool_minutes > 0.0) {
      // Offline, the spool evicts the oldest camera chunks first: it keeps the latest minutes.
      out += "; offline, a " +
             Short(static_cast<double>(r.spool_max_bytes) / (1024.0 * 1024.0)) +
             " MiB spool keeps the last " + Short(r.spool_minutes) + " min of this camera alone";
    }
    out += "\n";
  } else {
    out += "  bitrate not yet measured\n";
  }
  if (r.complete_gops > 0) {
    out += "  chunks (one GOP each) " + Mb(static_cast<double>(r.chunk_median_bytes)) +
           " median, " + Mb(static_cast<double>(r.chunk_max_bytes)) +
           " max: a cold seek in Session Replay waits about " + Short(r.cold_seek_median_s) +
           " s, " + Short(r.cold_seek_max_s) + " s for the largest, at " +
           Mbit(r.viewer_bandwidth_bit_s) + "\n";
  }
  // The contract.
  std::string failed, not_checked;
  for (const H264ContractCheck& check : r.contract) {
    if (check.status == H264CheckStatus::kFail) {
      failed += "  FAIL " + std::string(H264ContractItemName(check.item)) + " (" +
                std::to_string(check.faults) + "x): " + check.reason + "\n";
    } else if (check.status == H264CheckStatus::kNotChecked) {
      not_checked += std::string(not_checked.empty() ? "" : "; ") +
                     H264ContractItemName(check.item) + ": " + check.reason;
    }
  }
  out += std::string("  contract: ") + (r.contract_failed ? "FAILS" : "passes") +
         "; parameter sets " + H264ParameterSetPlacementName(r.parameter_sets) + "; " +
         (r.b_frames ? "B-frames" : "no B-frames") + "\n";
  out += failed;
  if (!not_checked.empty()) out += "  not checked yet: " + not_checked + "\n";
  for (const std::string& warning : r.warnings) out += "  warning: " + warning + "\n";
  out += "  sampled " + Count(r.frames, "frame", "frames");
  if (r.duration_s > 0.0) out += " over " + Short(r.duration_s) + " s";
  out += ", " + Count(r.complete_gops, "complete GOP", "complete GOPs");
  if (!r.enough) {
    out += ": PROVISIONAL, the figures firm up after " +
           std::to_string(kH264MinCompleteGops) + " complete GOPs";
  }
  out += "\n";
  return out;
}

std::string FormatH264StreamSummary(const H264StreamReport& r) {
  if (r.frames == 0) return "no frames yet";
  std::string out = r.width != 0 ? Size(r.width, r.height) : std::string("size unknown");
  if (r.sps_seen) out += " " + r.profile + " " + r.level;
  const double fps = r.fps_stamps > 0.0 ? r.fps_stamps : r.fps_receive;
  out += fps > 0.0 ? ", " + Short(fps) + " fps" : std::string(", fps not yet measured");
  if (r.complete_gops > 0) {
    out += ", a keyframe every " + Short(r.keyframe_interval_frames) + " frames";
    if (r.keyframe_interval_s > 0.0) out += " (" + Short(r.keyframe_interval_s) + " s)";
  } else {
    out += ", no complete GOP yet";
  }
  if (r.bitrate_bit_s > 0.0) {
    out += ", " + Mbit(r.bitrate_bit_s) + " (" + Short(r.mb_per_minute) + " MB a minute)";
  }
  if (r.complete_gops > 0) {
    out += ", chunks of " + Mb(static_cast<double>(r.chunk_median_bytes)) + " median and " +
           Mb(static_cast<double>(r.chunk_max_bytes)) + " max";
  }
  out += "; over " + Count(r.complete_gops, "complete GOP", "complete GOPs");
  if (!r.enough) out += ", PROVISIONAL";
  return out;
}

}  // namespace c3d
