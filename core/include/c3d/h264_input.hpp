// H.264 input: a camera whose camera or driver encodes H.264 already, sent on without decoding or
// re-encoding it. ROS-free, so the contract is enforced and testable without a ROS graph, and so
// a non-ROS consumer of core/ gets the same checks.
//
// The publisher's access units go to the session as they came, through the same route the SDK's
// own encoder uses, so they must already be what that route carries. The contract:
//   - Annex B, one access unit per message.
//   - Closed GOPs, each opening on an IDR; no B slices; frame_num contiguous inside a GOP.
//   - Constrained Baseline, Baseline, Main or High profile; 8-bit 4:2:0; level at most 5.1.
//   - SPS and PPS either in-band on every IDR, or sent earlier in the stream. The gate keeps the
//     last ones it saw, by id, and puts them back in front of an IDR that lacks them, so every
//     chunk carries its own. An IDR before any is dropped as waiting_for_parameter_sets.
//   - A new SPS or PPS at an IDR (another size, profile or bitrate) opens a GOP with the new
//     values and its own avcC; downstream takes chunks of varying size. A change inside a GOP is
//     a fault.
// Nothing here can repair a stream outside it, so each point is CHECKED: a unit that breaks one
// is a fault, dropped together with the rest of its GOP until the next IDR that passes. Every
// fault is counted by reason, and so are the frames and GOPs it cost. A GOP is never sent with a
// hole in it.
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <string>

#include "c3d/h264_inspect.hpp"

namespace c3d {

enum class H264Keep {
  kAll,
  // Only the IDR access units, each a chunk of one frame.
  kKeyframes,
};

struct H264InputOptions {
  H264Keep keep = H264Keep::kAll;
  // Keep one GOP in this many, dropping the others whole. 1 keeps every GOP.
  int gop_stride = 1;
};

// Why a unit, and the rest of its GOP, was not sent. The caller says each once a session.
enum class H264Fault {
  kFormat = 0,                 // `format` is not "h264"
  kNotAnnexB,                  // no start code at offset 0
  kNotOneAccessUnit,           // no picture, more than one, or a slice header that cannot be read
  kUnreadableParameterSets,    // an SPS or PPS that cannot be read, a size of 0, or no avcC
  kUnsupportedProfile,         // profile, chroma format, bit depth or level outside the contract
  kWaitingForParameterSets,    // an IDR whose SPS or PPS neither it nor any earlier unit carried
  kParameterSetsChanged,       // a non-IDR carrying, or referring to, parameter sets unlike its GOP's
  kBSlice,                     // stops the camera for the rest of the session
  kFrameNumGap,                // frame_num skipped: the published stream lost a reference frame
  kBackwardStamp,              // a stamp earlier than the frame before it in the GOP
  kLostBeforeSession,          // forwarded, then lost before the session (the caller says why)
  kSessionRefused,             // the session refused it: the GOP passed 8 MiB, or the IDR 9 MiB
  kNoPose,                     // forwarded, then dropped by the caller: tf had no pose for it
  kStalePose,                  // forwarded, then dropped by the caller: tf's newest pose was too old
  kPacketDisagrees,            // the message's keyframe flag or pts disagrees with its bytes
};
constexpr int kH264FaultKinds = 15;
// The snake_case name a series and a log line use.
const char* H264FaultName(H264Fault fault);

// The highest level_idc the contract takes: level 5.1, 4096x2304 at about 26 fps.
constexpr std::uint8_t kH264MaxLevelIdc = 51;
// "Constrained Baseline", "High 10", ..., or "profile_idc N" for one this does not name.
std::string H264ProfileName(const H264Sps& sps);
// "5.1", "1b".
std::string H264LevelName(const H264Sps& sps);
// "" when `sps` is inside the contract; otherwise what was read that is not, e.g.
// "High 10 profile (profile_idc 110), 10-bit" or "level 5.2 (level_idc 52)".
std::string H264InputSpsProblem(const H264Sps& sps);

// What a message says about its unit beside the bytes, for the gate to check against them: an
// FFMPEGPacket's keyframe flag (libav's AV_PKT_FLAG_KEY) and pts. The bytes decide. A claim that
// disagrees with them means the publisher's idea of its stream is not what it sent, so the unit is
// a fault (kPacketDisagrees) rather than trusted either way. A type that carries neither
// (CompressedVideo, CompressedImage) leaves both unknown, and nothing is checked.
struct H264PacketClaims {
  bool keyframe_known = false;
  bool keyframe = false;
  // With no B slices, decode order is presentation order, so inside a GOP the pts never goes
  // back. It may repeat (a publisher that leaves it 0), and it may start over at an IDR (an encoder
  // restarted for a new size).
  bool pts_known = false;
  std::uint64_t pts = 0;
};

enum class H264Action {
  kForward,             // hand `annexb` to the session
  kWaitingForKeyframe,  // no IDR yet this session: normal at a start, counted, not said
  kParameterSets,       // a message of parameter sets alone: kept for the IDRs to come
  kSkipped,             // left out on purpose by `keep` or `gop_stride`
  kDroppedToKeyframe,   // its GOP broke earlier; dropped until the next IDR
  kFault,               // this unit broke the contract: `fault` and `problem` say how
};

struct H264InputUnit {
  H264Action action = H264Action::kFault;
  // Set when forwarded: the unit, opening on an access unit delimiter, with its GOP's SPS and PPS
  // in front of the slices when it is an IDR.
  std::string annexb;
  bool keyframe = false;
  // The SPS and PPS were not in the message and were put back from earlier ones.
  bool parameter_sets_inserted = false;
  std::uint16_t width = 0, height = 0;
  std::string avcc;            // its GOP's avcC: the same on every unit of a GOP
  std::uint64_t gop = 0;       // which GOP of the session, from 1
  std::uint64_t index = 0;     // the forwarded units numbered from 0, with no gaps
  H264Fault fault = H264Fault::kFormat;
  std::string problem;
};

struct H264InputStats {
  std::uint64_t forwarded = 0;
  std::uint64_t waiting_for_keyframe = 0;
  std::uint64_t skipped = 0;
  // Units not sent because their GOP had broken earlier, at the gate or after it.
  std::uint64_t dropped_to_keyframe = 0;
  std::uint64_t aud_inserted = 0;
  // IDRs sent with an SPS or PPS put back from an earlier unit.
  std::uint64_t parameter_sets_inserted = 0;
  // Messages that held parameter sets and no picture.
  std::uint64_t parameter_sets_only = 0;
  // IDRs whose SPS or PPS differ from the GOP before: a new size, profile or bitrate.
  std::uint64_t parameter_set_changes = 0;
  // By H264Fault. `faults`: how often each happened. `gops_broken`: GOPs that were being sent and
  // ended early because of it. `frames_lost`: units not sent because of it, the one that broke
  // the GOP and each dropped after it to the next IDR; units `keep` or `gop_stride` would have
  // left out anyway are not counted. After a B slice every unit offered counts as lost to it.
  std::uint64_t faults[kH264FaultKinds] = {};
  std::uint64_t gops_broken[kH264FaultKinds] = {};
  std::uint64_t frames_lost[kH264FaultKinds] = {};
  // Forwarded units the caller said never reached the session: lost or refused on the way
  // (BreakGop), or dropped after it as the rest of a GOP that broke so (CountDroppedToKeyframe).
  // Once none is in flight, `forwarded` is the units the session took plus this.
  std::uint64_t lost_after_gate = 0;
  bool stopped = false;  // a B slice was seen
};

// One camera's checks, in arrival order, per session. Only an IDR opens a GOP. A unit that breaks
// the contract is a fault: it is dropped, and so is the rest of its GOP, until the next IDR that
// passes. A B slice stops the camera until Reset: a stream with B-frames has them in every GOP,
// and the upload carries frames in decode order with no presentation order.
class H264InputGate {
 public:
  explicit H264InputGate(H264InputOptions options = {});
  H264InputUnit Offer(const std::string& format, std::string annexb, double stamp_s,
                      const H264PacketClaims& claims = H264PacketClaims());
  // `count` forwarded units in a row, from the one numbered `first_index` (their `index`), did not
  // reach the session, for `fault`: the caller says why. One fault, and `count` frames lost to it.
  // Each GOP the run reaches into ends there: a lost IDR costs its whole GOP, a lost tail only
  // itself. Each such GOP is counted broken once, and the one the gate has open, if the run
  // reaches it, is dropped here from now to its end. Units of a GOP the caller is already dropping
  // count to the reason it broke, and break nothing more.
  void BreakGop(std::uint64_t first_index, std::uint64_t count, H264Fault fault);
  // A unit of GOP `gop` the gate forwarded was dropped after it, as the rest of a GOP that
  // BreakGop broke. Counted as lost to that reason, or to lost_before_session when the gate
  // never heard why.
  void CountDroppedToKeyframe(std::uint64_t gop);
  // A new session: counts and GOP state start over. The parameter sets seen so far are KEPT: a
  // camera that sends them once, at its own start, goes on referring to them in the next session.
  void Reset();
  const H264InputStats& stats() const { return stats_; }
  const H264InputOptions& options() const { return options_; }

 private:
  struct Sps {
    std::string nal;  // as NalPayload gives it
    H264Sps info;
  };
  struct Pps {
    std::string nal;
    std::uint32_t id = 0;
    std::uint32_t sps_id = 0;
  };
  struct ParameterSets {
    std::map<std::uint32_t, Sps> sps;
    std::map<std::uint32_t, Pps> pps;
  };

  H264InputUnit Fault(H264Fault fault, std::string why, bool idr);
  H264InputUnit Plain(H264Action action, std::uint64_t* counter);
  H264InputUnit OfferIdr(const H264AccessUnitInfo& info, const ParameterSets& in_band,
                         std::string annexb, double stamp_s, const H264PacketClaims& claims);
  H264InputUnit Forward(std::string annexb, bool opens_on_aud, bool keyframe);
  void Cache(const ParameterSets& in_band);
  void MarkBroken(H264Fault fault, bool kept);
  // `count` units of forwarded GOP `gop` (0 when it is no longer known) lost after the gate.
  void LoseAfterGate(std::uint64_t gop, std::uint64_t count, H264Fault fault);
  // The forwarded GOP that unit `index` belongs to; 0 when it is older than gop_starts_ keeps.
  std::uint64_t GopOf(std::uint64_t index) const;

  H264InputOptions options_;
  H264InputStats stats_;
  bool gop_open_ = false;  // an IDR has opened a GOP and nothing has broken it
  bool gop_kept_ = false;
  std::uint64_t gops_ = 0;
  std::uint64_t next_index_ = 0;
  double last_stamp_s_ = 0.0;
  // The pts of the open GOP's last unit, when its message gave one.
  bool last_pts_known_ = false;
  std::uint64_t last_pts_ = 0;
  std::uint32_t prev_ref_frame_num_ = 0;
  // The open GOP's parameter sets.
  H264Sps gop_sps_info_;
  std::string gop_sps_, gop_pps_;
  std::uint32_t gop_pps_id_ = 0;
  std::string avcc_;
  // Why the units now being dropped to the next IDR are dropped, and whether they would have been
  // sent otherwise (their GOP was not one `gop_stride` leaves out).
  bool broken_ = false;
  H264Fault broken_reason_ = H264Fault::kFormat;
  bool broken_kept_ = false;
  // The forwarded GOPs counted in gops_broken, at the gate or after it, so that each is counted
  // once: a loss after the gate can be reported after the gate has faulted, or lost units of, other
  // GOPs since. The oldest are forgotten past kGopStartsKept, as gop_starts_'s are.
  std::set<std::uint64_t> broken_gops_;
  // Counts GOP `gop` broken for `fault`, unless it was already; 0, a GOP no longer known, always.
  void CountGopBroken(std::uint64_t gop, H264Fault fault);
  // The last GOP BreakGop broke and why: the caller drops the rest of it, and those units, still
  // on their way to the session when the gate moved on, are counted to that reason.
  std::uint64_t after_broken_gop_ = 0;
  H264Fault after_broken_reason_ = H264Fault::kLostBeforeSession;
  // The index each forwarded GOP opened at, so BreakGop can tell which GOPs a run of lost units
  // reaches into. The oldest are forgotten past kGopStartsKept, far more than the tf hold keeps.
  static constexpr std::size_t kGopStartsKept = 1024;
  std::map<std::uint64_t, std::uint64_t> gop_starts_;
  // Every SPS and PPS seen, by id, from units that did not fault. Survives Reset.
  ParameterSets cache_;
};

}  // namespace c3d
