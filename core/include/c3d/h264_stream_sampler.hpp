// Sampling an H.264 camera stream to say what it costs and whether the H.264 input takes it:
// for `doctor`, which listens to a camera topic for a few seconds, and for the start-up line,
// which reports after the first GOPs. ROS-free like the rest of core/.
//
// The sampler is handed the camera's messages one access unit at a time, as the input would be,
// and runs them through an H264InputGate of its own, so its contract verdict is the one the
// running input would reach on the same units. Beside that it measures what the stream costs:
// rate, keyframe interval, bitrate, chunk size, spool time and the wait a viewer has in Session
// Replay. None of that refuses anything. The contract refuses; the rest only warns.
//
// The chunk cap is checked the way the running input meets it: each unit the gate forwards goes
// on to a VideoChunkAssembler of the sampler's own, the session's, with the same refusals.
//
// Memory: that assembler holds the open GOP's bytes, at most 9 MiB, and its buffer grows by
// doubling, so a sampler's peak is about twice the largest GOP: measured at +17 to 21 MB for
// 8 MB GOPs (reports/v4-sampler.md), plus 88 bytes a frame of the open GOP. Bounded, but meant
// for a sample of seconds per camera, as `doctor` and the start-up line keep it, not a session.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "c3d/h264_input.hpp"
#include "c3d/h264_inspect.hpp"
#include "c3d/sensor_blocks.hpp"

namespace c3d {

// Session Replay downloads a whole chunk, one keyframe interval of video, before it shows any
// frame of it, so a cold seek waits about chunk bytes / the viewer's bandwidth. Measured in
// December 2026 on a ~15 Mbit/s line: 0.2 MB chunks sought in under 0.6 s, a 1.9 MB chunk in up
// to ~3 s, 6.8 MB chunks in 3.5 to 6 s; playback froze at chunk changes once a chunk took longer
// than the ~0.8 s Session Replay fetches ahead, around 1.5 to 2 MB. So: warn above ~2 MB.
constexpr double kH264ChunkWarnBytes = 2.0e6;
// The same measurement: a long interval at a high bitrate makes big chunks, and a long interval
// at any bitrate is a long wait at a chunk's first frame. Warn above ~2 s.
constexpr double kH264KeyframeIntervalWarnS = 2.0;
// High definition starts at this many pixels on the longer side, so a portrait 720x1280 counts as
// a landscape 1280x720 does. Bitrates of several Mbit/s are usual there, and at those a keyframe
// interval of a few seconds makes chunks of megabytes, so HD streams get the advice below.
constexpr std::uint32_t kH264HdLongSide = 1280;
// The keyframe interval advised for HD: ~1 s keeps a 12 Mbit/s 1080p chunk at ~1.5 MB.
constexpr double kH264HdKeyframeIntervalS = 1.0;
// An HD stream whose interval is above this gets the ~1 s advice; up to it is close enough.
constexpr double kH264HdAdviceAboveS = 1.5;
// An interval within this fraction of one of the lines above is at the line, not over it. It is
// read from the stamps of two IDRs, each some milliseconds off its frame's capture time, and the
// longest of several GOPs collects the worst of that: a camera set to 2.0 s measured 2.002 s. 1% is
// 20 ms at the 2 s line, more than stamps err by and less than any interval worth telling apart
// from the line; 2.05 s is still over it.
constexpr double kH264IntervalLineTolerance = 0.01;
// The viewer bandwidth the seek estimate assumes, the line the measurement above ran on.
constexpr double kH264DefaultViewerBandwidthBitS = 15e6;
// A keyframe interval, a chunk size and a bitrate are read from GOPs that are complete (the next
// IDR has arrived); one GOP is a single sample and may be unusual (a first GOP after the camera
// starts often is), so fewer than this makes the report provisional.
constexpr std::uint64_t kH264MinCompleteGops = 2;
// What a camera chunk of N bytes takes in the spool: DiskSpool keeps each chunk as a JSON
// envelope, and a body that is not valid UTF-8, as packed H.264 never is, goes into it as base64,
// 4 bytes for every 3 (spool.cpp). The envelope and the chunk's frame records add a few hundred
// bytes a chunk, which this leaves out. test_binary_streams.cpp holds the spool to it.
constexpr double kH264SpoolBytesPerByte = 4.0 / 3.0;

struct H264SamplerOptions {
  // The spool's cap, for how long it holds this camera's data offline. config.hpp's default.
  std::uint64_t spool_max_bytes = 1024ull * 1024 * 1024;
  // The viewer's bandwidth the cold-seek estimate assumes.
  double viewer_bandwidth_bit_s = kH264DefaultViewerBandwidthBitS;
};

// Where the SPS and PPS travel, as the IDRs sampled show it.
enum class H264ParameterSetPlacement {
  kNotSeen,   // no IDR sampled yet
  kEveryIdr,  // in-band on every IDR
  kOnce,      // sent earlier in the stream and not repeated: the input puts them back
  kMissing,   // an IDR referred to parameter sets nothing sampled had carried: sent before the
              // sample began, which the contract allows, or never, which no sample can tell apart
};
// "not seen yet", "on every IDR", "once", "not in the sample".
const char* H264ParameterSetPlacementName(H264ParameterSetPlacement placement);

// The contract, item by item, in the order a report lists them.
enum class H264ContractItem {
  kFraming = 0,     // format "h264", Annex B, one access unit per message
  kProfile,         // Constrained Baseline, Baseline, Main or High; 8-bit 4:2:0; level <= 5.1
  kKeyframes,       // the stream has IDRs to open GOPs on
  kParameterSets,   // every IDR's SPS and PPS reached the input, in-band or earlier
  kNoBFrames,       // no B slices
  kFrameNum,        // frame_num contiguous inside a GOP
  kStamps,          // stamps do not go backwards inside a GOP
  kChangesAtIdr,    // parameter sets change at an IDR only
  kChunkCap,        // a GOP fits one chunk: VideoChunkAssembler's kMaxVideoChunkBytes, or a
                    // lone keyframe up to kMaxVideoFirstUnitBytes
};
constexpr int kH264ContractItems = 9;
// "framing", "profile", "keyframes", ... as a report line names them.
const char* H264ContractItemName(H264ContractItem item);

enum class H264CheckStatus {
  kNotChecked,  // the sample held nothing this item could be checked on (`reason` says why)
  kPass,
  kFail,
};

struct H264ContractCheck {
  H264ContractItem item = H264ContractItem::kFraming;
  H264CheckStatus status = H264CheckStatus::kNotChecked;
  // Units the gate faulted for this item (for kChunkCap, units the session would refuse: one per
  // GOP that broke on the cap).
  std::uint64_t faults = 0;
  // On a failure, the gate's reason for the first fault; when not checked, why not.
  std::string reason;
};

struct H264ResolutionChange {
  std::uint64_t frame = 0;  // the IDR's frame, counted from 0 among the units holding a picture
  double stamp_s = 0.0;
  std::uint32_t from_width = 0, from_height = 0;
  std::uint32_t to_width = 0, to_height = 0;
};

struct H264StreamReport {
  std::uint64_t units = 0;      // messages offered
  std::uint64_t frames = 0;     // of them, those holding a picture
  std::uint64_t keyframes = 0;  // of them, IDRs
  std::uint64_t complete_gops = 0;
  // At least kH264MinCompleteGops complete GOPs: otherwise every figure below is provisional.
  bool enough = false;
  // Stamps did not advance, so durations and rates come from the receive times.
  bool timing_from_receive = false;
  double duration_s = 0.0;  // first frame's stamp to the last's

  double fps_stamps = 0.0;
  double fps_receive = 0.0;
  // Over the complete GOPs: the mean and the longest.
  double keyframe_interval_frames = 0.0;
  double keyframe_interval_s = 0.0;
  std::uint64_t keyframe_interval_max_frames = 0;
  double keyframe_interval_max_s = 0.0;
  // The GOPs not complete: the open one, which no IDR has closed yet, and the one the sample
  // joined in the middle of (its frames before the first IDR). Their bytes and length so far are
  // lower bounds on a chunk and on a keyframe interval, all a short sample may have; the larger of
  // the two of each.
  std::uint64_t partial_gop_bytes = 0;
  double partial_gop_s = 0.0;
  // Whether each of the two came from the GOP the sample joined part-way, which the first IDR
  // has closed, rather than from the open one.
  bool partial_bytes_from_lead = false;
  bool partial_s_from_lead = false;

  // Bytes are as the chunk would carry them: the unit the input forwards (with the AUD and any
  // parameter sets it adds), else the message's own bytes. Messages of parameter sets alone are
  // not counted: the input puts them into the next IDR, whose bytes count them.
  // Over the complete GOPs; with none complete, over the frames sampled.
  double bitrate_bit_s = 0.0;
  // The complete GOP with the most bytes, over its own duration.
  double bitrate_largest_gop_bit_s = 0.0;
  // A chunk is one GOP. Over the complete GOPs.
  std::uint64_t chunk_median_bytes = 0;
  std::uint64_t chunk_max_bytes = 0;
  // Megabytes are 10^6 bytes throughout; mebibytes are named as such.
  double mb_per_minute = 0.0;
  std::uint64_t spool_max_bytes = 0;
  // How many minutes of this camera's video alone a spool of spool_max_bytes holds while the
  // robot is offline, at kH264SpoolBytesPerByte. At its cap the spool evicts the oldest camera
  // and lidar chunks first, so this is how far back the video it keeps reaches. Sum several
  // cameras' bytes per minute for the time they share.
  double spool_minutes = 0.0;
  // chunk bytes / the viewer's bandwidth, for the median and the largest chunk.
  double viewer_bandwidth_bit_s = 0.0;
  double cold_seek_median_s = 0.0;
  double cold_seek_max_s = 0.0;

  bool b_frames = false;
  H264ParameterSetPlacement parameter_sets = H264ParameterSetPlacement::kNotSeen;
  // The SPS of the last IDR sampled (or the last SPS seen, with no IDR resolved yet).
  bool sps_seen = false;
  H264Sps sps;
  std::string profile;  // H264ProfileName
  std::string level;    // H264LevelName
  std::uint32_t width = 0, height = 0;
  std::vector<H264ResolutionChange> resolution_changes;

  // One per H264ContractItem, in its order.
  std::vector<H264ContractCheck> contract;
  bool contract_failed = false;  // some item failed
  // Advice, never a refusal.
  std::vector<std::string> warnings;
  // Whether `warnings` holds the HD advice: an HD stream (kH264HdLongSide) whose keyframes are
  // more than kH264HdAdviceAboveS apart. A remedy that repeats the advice says it only then.
  bool hd_keyframe_advice = false;
  // The sampler's gate's own counts.
  H264InputStats gate;
};

class H264StreamSampler {
 public:
  explicit H264StreamSampler(H264SamplerOptions options = {});
  // One message: its `format` field, its data (one access unit, Annex B), the frame's stamp and
  // the time it arrived, both in seconds on any clock of the caller's. `claims`, what an
  // FFMPEGPacket says of its unit (H264PacketClaims), go to the gate with it.
  void Offer(const std::string& format, const std::string& annexb, double stamp_s,
             double receive_s, const H264PacketClaims& claims = H264PacketClaims());
  // The report as it stands; it may be asked for again after more units.
  H264StreamReport Report() const;
  // The GOPs the next IDR has closed so far: Report's complete_gops, without building a report.
  std::uint64_t complete_gops() const { return gops_.empty() ? 0 : gops_.size() - 1; }

 private:
  struct Gop {
    double start_stamp_s = 0.0;
    double start_receive_s = 0.0;
    std::uint64_t frames = 0;
    std::uint64_t bytes = 0;
  };
  struct SpsEntry {
    bool set = false;
    H264Sps info;
  };

  H264SamplerOptions options_;
  // Gate defaults: every GOP is kept, so every unit is checked, whatever a camera's keep and
  // gop_stride will be at runtime.
  H264InputGate gate_;
  // The session's chunk assembler, which the gate's forwarded units go on to as they would at
  // runtime: a GOP it refuses breaks at the gate with session_refused, as the input's does.
  VideoChunkAssembler chunks_{"sampler"};
  std::uint64_t units_ = 0;
  std::uint64_t frames_ = 0;
  std::uint64_t keyframes_ = 0;
  // Units with a picture: first and last stamp and receive time, and the bytes of all but the
  // last, for a bitrate with no complete GOP.
  double first_stamp_s_ = 0.0, last_stamp_s_ = 0.0;
  double first_receive_s_ = 0.0, last_receive_s_ = 0.0;
  std::uint64_t bytes_before_last_ = 0, last_bytes_ = 0;
  // The frames before the first IDR: their bytes.
  std::uint64_t lead_bytes_ = 0;
  // Every GOP opened; the last is still open.
  std::vector<Gop> gops_;
  bool b_frames_ = false;
  std::uint64_t idrs_in_band_ = 0, idrs_put_back_ = 0, idrs_missing_ = 0;
  // Parameter sets seen in-band, by id, to resolve each IDR's SPS the way the gate does.
  SpsEntry sps_by_id_[32];
  std::int32_t pps_to_sps_[256];
  bool sps_seen_ = false;
  H264Sps sps_;
  std::uint32_t width_ = 0, height_ = 0;
  std::vector<H264ResolutionChange> resolution_changes_;
  // The gate's reason for the first fault of each contract item.
  std::string first_reason_[kH264ContractItems];
};

// The report as a few plain lines for a person, each ending in a newline, opening with `name`
// (a camera's name, or a topic).
std::string FormatH264StreamReport(const H264StreamReport& report, const std::string& name);
// The measured figures alone, on one line with no newline, for a log: size, profile and level,
// fps, keyframe interval, bitrate and chunk size, and PROVISIONAL when the report is. No
// contract and no warnings: a caller logs report.warnings on lines of their own.
std::string FormatH264StreamSummary(const H264StreamReport& report);

}  // namespace c3d
