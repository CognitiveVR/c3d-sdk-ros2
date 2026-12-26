#pragma once

#include <rclcpp/time.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <memory>
#include <string>
#include <vector>

#include "cognitive3d_ros/pose_topic.hpp"
#include "cognitive3d_ros/session_runner.hpp"

namespace cognitive3d_ros {

// Which axis convention a configured `gaze_frame` uses.
//
// REP-103 gives a robot body frame +X forward, +Y left, +Z up, while a camera
// OPTICAL frame is +Z forward, +X right, +Y down. A TurtleBot 4 publishes both
// `oakd_rgb_camera_frame` and `oakd_rgb_camera_optical_frame`, and the optical
// one is the one that MEANS "where the camera looks" -- so it is the one an
// operator reaches for, and reading its +X as forward turns it 90 degrees off.
enum class FrameConvention {
  // Infer from the frame name. The default, because the frame an operator names
  // is usually the optical one and the naming convention is reliable enough to
  // act on when the alternative is a silent 90 degree error.
  kAuto,
  kBodyForwardX,     // +X forward, +Y left, +Z up
  kOpticalForwardZ,  // +Z forward, +X right, +Y down
};

bool ParseFrameConvention(const std::string& text, FrameConvention* out);
const char* FrameConventionName(FrameConvention c);

// True for a frame name following the ROS convention of suffixing an optical
// frame, e.g. `oakd_rgb_camera_optical_frame` or `front_camera_optical`.
bool FrameNameLooksOptical(const std::string& frame);

// `configured` with kAuto resolved against the frame name. Never returns kAuto,
// so every caller downstream handles exactly two cases.
FrameConvention ResolveFrameConvention(const std::string& frame, FrameConvention configured);

struct PoseSamplerConfig {
  // REP-105: map is absolute but jumps on relocalisation, odom is smooth but
  // drifts. We prefer map for position and fall back to odom, and we emit an
  // event when map jumps so a spatial aggregate can exclude the discontinuity.
  // With `pose_topic` set the node puts kPoseTopicFrame here and leaves the
  // fallback empty.
  std::string preferred_reference_frame = "map";
  std::string fallback_reference_frame = "odom";
  // Read only with a pose topic: the frames that are the site's and not the robot's, which the node
  // takes from `reference_frame` and `fallback_reference_frame`. What hangs from one of them other
  // than by way of `robot_frame`, or from a frame above it, is taken not to move with the robot.
  std::vector<std::string> site_frames;
  // How long the preferred frame may still be missing, once the fallback has
  // resolved, before the fallback is adopted for good.
  //
  // The fallback resolving FIRST is the normal startup order, not a verdict:
  // `odom -> base_link` is published from the first wheel tick, while nav2_amcl
  // waits for a scan and then broadcasts `map -> odom` at 1 to 3.5 Hz. Adopting
  // the fallback inside that window costs one pose at the odom origin -- metres
  // from where the robot is -- and a `robot.reference_frame_unavailable` event
  // that is a false alarm, on every robot whose localiser is slower than its
  // odometry, which is all of them.
  //
  // Nothing is recorded while the grace runs. A robot that genuinely has no
  // localiser loses this much of the start of its timeline and then proceeds on
  // the fallback with the event recorded, which is the outcome that has to stay.
  double reference_frame_grace_s = 5.0;
  std::string robot_frame = "base_link";
  // Optional. When set, the gaze channel reports this frame's pose instead of the
  // robot's: its position and its rotation, by the gaze rotation rule, so a viewer
  // draws the viewpoint where this frame is and turns it with this frame. Both move
  // together, never one without the other. The robot body is carried separately
  // only as the dynamic object, which `robot_dynamic_object` turns on.
  //
  // Posed at the INSTANT the robot_frame pose resolved to: the body's transform
  // composed with `robot_frame -> this frame` at the body's stamp, or at that
  // joint's latest when its broadcaster has not published that far yet. Two
  // independent "latest" lookups resolve to two instants whenever the chains have
  // different newest stamps, and a turning robot then carries a viewpoint that
  // trails its own body.
  //
  // Until it first resolves, the gaze path is not recorded: for up to `reference_frame_grace_s`
  // from the session's first body pose, the gaze channel holds as it holds for the preferred frame,
  // and with it the Dynamic Object and the body position events are placed at. A
  // gaze frame is very often a link of a moving chain -- a palm at the end of an arm, a camera on
  // a pan-tilt head -- and that chain is in tf only once the first joint states have gone through
  // robot_state_publisher, seconds after the body. Recording the body in its place for those
  // seconds puts the start of every session's path and viewpoint at the wrong place and then
  // jumps. Once the frame has resolved, or the wait has run out, a lookup that fails falls back to
  // the body as before, counted: a frame that never resolves must not cost the session. The
  // reference frame is not held: it is adopted as soon as it resolves, and cameras, lidar and
  // events at a frame of their own are posed in it from then on, during this wait too. The pose
  // stream's rig waits with the gaze path (rig_reference_frame()).
  std::string gaze_frame;
  FrameConvention gaze_frame_convention = FrameConvention::kAuto;

  double rate_hz = 30.0;
  // A pose whose transform stamp has not advanced for this long, on the wire's clock, is STALE:
  // skipped and counted rather than recorded as where the robot is now. A publisher that dies
  // leaves its last transform in the buffer, and without this the robot is recorded standing
  // still for the rest of the session with no failure counted. 0 turns the check off; the node
  // sets it from `rate_hz` with StaleTransformAfterSeconds. A static transform, stamped zero, is
  // never stale.
  double stale_transform_after_s = 0.0;
  // An event placed at a frame of its publisher's own (Event.msg's `frame_id`) is placed there only
  // while the transform tf answers with for it is still advancing: its stamp must have changed
  // within this many seconds, on the node's ROS clock. One whose stamp has stood still for longer
  // falls back to the robot and is counted, as an unresolvable frame is: a broadcaster that died
  // leaves its last transform in the buffer, and without the bound every later event at that frame
  // is drawn where the frame was when it stopped, with nothing to say so.
  //
  // The same rule as the pose timeline's `stale_transform_after_s`, and for the same reason never
  // the stamp's distance from the clock: tf from a machine whose clock is behind this one, or a bag
  // replayed without simulated time, carries stamps far behind the node's clock that still
  // advance, and an absolute age would refuse every event at every moving frame while the pose
  // timeline records happily beside it. Events are sporadic, so the frames they name are watched
  // between them (see ObserveEventFrames); a frame is judged fresh on the first event that names
  // it, there being nothing yet to compare its stamp with.
  //
  // The transform's stamp is the newest instant the whole chain to the reference frame has, so its
  // slowest moving link sets the pace, a localiser's `map -> odom` included. The default is the
  // pose timeline's own floor (StaleTransformAfterSeconds): five seconds clears a localiser that
  // publishes at 0.5 Hz, while a frame that has stopped is caught seconds later rather than never.
  // A static chain, stamped zero, never stands still in this sense and always passes, as does the
  // reference frame itself. 0 turns the check off.
  double event_frame_stale_after_s = 5.0;

  // Frames watched as event frames from the moment the pose timeline has a reference frame, before
  // any event names them: the frames `diagnostics_frames` places events at. Such an event is rare
  // -- a status changing level -- and may well come from the very failure that stopped the frame's
  // broadcaster, so a frame first judged at that event would be judged fresh, there being nothing
  // yet to compare its stamp with. Watched this way, it has a history by then. Each is looked up
  // on every pose sample tick until it resolves with a moving chain, and watched like any other
  // event frame from there (see ObserveEventFrames).
  std::vector<std::string> watched_event_frames;

  // How far apart, on the wire's clock, the two poses a relocalisation check compares are: about
  // this far at a `rate_hz` of 10 or more, and consecutive samples below it (see
  // RelocalisationCheckDue). The thresholds below are sized against it, which is why it is not a
  // parameter.
  //
  // Consecutive samples are the wrong pair at a higher rate. A localiser that future-dates its
  // transform, as nav2_amcl does by its `transform_tolerance`, is interpolated by tf2 between two
  // of its updates, so one correction reaches the pose as a ramp an update period long. Behind
  // scans at 7 Hz, a 90 degree correction sampled at 30 Hz is about 25 degrees per sample, and no
  // per-sample threshold that also lets a fast turn through can see it.
  static constexpr double kRelocalisationCheckIntervalS = 0.1;

  // A map-frame position moving further than this between two relocalisation
  // checks is a relocalisation jump, not motion.
  //
  // Per CHECK, not per second, so the legitimate motion it has to clear is what a
  // base covers in one check interval: 0.1 s at 10 Hz and above, where a 0.5 m
  // step is 5 m/s, faster than any indoor base. Below 10 Hz the interval is one
  // sample, and halving the sample rate doubles what one honest sample covers.
  double relocalisation_jump_m = 0.5;

  // A map-frame ORIENTATION turning further than this between two relocalisation
  // checks is a relocalisation jump, not rotation.
  //
  // Position alone cannot see the jump this exists for. A localiser that
  // re-registers against a rotationally ambiguous room re-estimates its yaw by
  // a right angle with the robot standing still, so the positional step is
  // millimetres and the orientation step is 90 degrees. That is not a lesser
  // case of the same fault: the viewer turns the robot by the gaze ORIENTATION, so
  // an unannotated turn corrupts the spatial timeline itself rather than inflating
  // a travel metric.
  //
  // 45 degrees, per check, chosen against both sides:
  //   - Legitimate rotation has to pass underneath it. A base spinning at its own
  //     limit -- 1.90 rad/s, 109 deg/s, a TurtleBot 4 flat out -- covers 11
  //     degrees in 0.1 s, and 45 leaves room for a check that came a whole period
  //     late and for a base twice that fast. Sustained, 45 degrees per 0.1 s is
  //     450 deg/s, which no ground robot does.
  //   - A real jump has to reach it. A localiser re-registering against an
  //     ambiguous room re-estimates its yaw by a right angle, so the threshold
  //     sits at half of that with the margin on the right side. A correction that
  //     tf2 spreads over longer than one interval is split between two checks and
  //     can reach the threshold in neither, at any `rate_hz`.
  // Like `relocalisation_jump_m` this is per check, so a `rate_hz` below 10 Hz
  // requires raising this with it: each sample then covers more of a turn, and a
  // fast one would read as a jump.
  double relocalisation_jump_deg = 45.0;

  std::string robot_display_name = "Robot";
  std::string robot_mesh = "robot_placeholder";

  // Yaw offset in degrees applied to the DYNAMIC OBJECT only, never to the gaze
  // rotation, to account for a mesh whose own forward axis is not +X in the robot
  // frame.
  //
  // This is common: an artist-authored or URDF mesh is often modelled facing
  // sideways relative to base_link. The symptom is a robot that renders driving
  // crabwise while its gaze rotation correctly follows the path. Applying the
  // offset to the pose instead would turn the gaze rotation too, which just moves
  // the bug.
  double mesh_yaw_offset_deg = 0.0;
};

// How long a transform may go without its stamp advancing before the pose built from it is stale:
// ten sample periods, and never under five seconds, which clears a localiser that publishes at
// 0.5 Hz without future-dating its transform.
double StaleTransformAfterSeconds(double rate_hz);

// Whether a relocalisation check is due, `elapsed_s` after the pose it compares against. Due at
// kRelocalisationCheckIntervalS less a tenth of a sample period (of the interval, below 10 Hz),
// so a sample that arrives a little early is still the one checked: a 30 Hz timer checks every
// third sample and never slips to every sixth, and below 10 Hz every sample is checked.
//
// A check never spans less than 0.09 s, which keeps at least half of a correction tf spreads over
// a localiser period of up to about 0.18 s inside one check. Taking the sample nearest the
// interval instead spans as little as 67 ms between 13 and 15 Hz, and misses a right angle behind
// 7 Hz scans at some timings.
bool RelocalisationCheckDue(double elapsed_s, double rate_hz);

// The event-cap source key the pose channel's own events are charged to. Not a
// topic name and unable to collide with one, because these come from the tf tree.
constexpr const char* kPoseSamplerEventSource = "pose_sampler";

// Samples the tf tree on a timer and produces the two channels that make a
// session replayable: the gaze stream, which is the spatial timeline and the
// only carrier of session properties, and the robot dynamic object.
//
// Deliberately does not subscribe to /tf directly. tf2's Buffer already
// maintains the transform tree; reconstructing chains by hand from raw
// TFMessage is a classic way to get subtly wrong poses.
class PoseSampler {
 public:
  PoseSampler(std::shared_ptr<tf2_ros::Buffer> buffer, PoseSamplerConfig config);

  // Returns true when a pose was recorded.
  bool Sample(double wire_time, SessionRunner& runner, std::string* status_out);
  void Reset();

  // Where the poses come from when it is a topic rather than tf, or null, the default. Not owned,
  // and outlives this. The config's preferred reference frame is then kPoseTopicFrame.
  void set_pose_topic(const PoseTopicSource* source) { pose_topic_ = source; }

  // The tf frame `frame` has to resolve in to be posed, for a message about one that does not.
  // With a pose topic a frame of the robot is posed by way of `robot_frame`.
  std::string frame_to_resolve_in(const std::string& frame) const;
  const std::string& active_reference_frame() const { return active_reference_frame_; }
  // The active reference frame as it is shown and recorded: its name, or, with a pose topic, the
  // frame the topic's messages are in (the topic's own name when they name none).
  std::string reference_frame_label() const { return FrameLabel(active_reference_frame_); }
  // The frame anything posed beside the gaze channel is posed in: the one the gaze channel
  // adopted, the fallback when no preferred frame is configured, and "" while the gaze channel
  // is still deciding -- the `reference_frame_grace_s` window included, where it records
  // nothing and neither may anything else. NOT "" during the wait for `gaze_frame` to first
  // resolve: the reference frame is adopted before that wait, which holds the gaze path and the
  // rig (rig_reference_frame()) alone.
  std::string reference_frame_in_force() const;
  // Whether the wait for `gaze_frame` holds at `wire_time`: `gaze_frame` is set and has not
  // resolved yet in this session, and either the session has had no body pose yet or
  // `reference_frame_grace_s` has not run out since its first one. The grace is read against
  // `wire_time`, so the wait ends at its bound whether or not a Sample() has run since. Never
  // true without `gaze_frame`; Reset() starts it again.
  bool gaze_frame_pending(double wire_time) const;
  // The frame the pose stream's rig is posed in at `wire_time`: reference_frame_in_force(), and ""
  // while gaze_frame_pending(). The rig's own start-of-session wait for a complete tree
  // (TfRigSamplerConfig::start_settle_s) starts only once this is set, so a rig whose `gaze_frame`
  // is on an arm, a palm say, waits for the arm to be in tf before it starts settling. Without
  // `gaze_frame`, reference_frame_in_force() itself.
  std::string rig_reference_frame(double wire_time) const;
  // kAuto resolved once, at construction. The node reads this back to log the
  // choice and to record it as a session property, so there is one resolution
  // site rather than two that can drift apart.
  FrameConvention resolved_gaze_frame_convention() const {
    return resolved_gaze_frame_convention_;
  }
  // Positional and rotational jumps counted TOGETHER, deliberately. This feeds
  // the shipped `c3d.localisation_jumps` series, whose meaning is "how much of
  // this timeline is the localiser rather than the robot" -- one number that
  // splitting would change the meaning of for every existing reader. A consumer
  // that needs to tell them apart reads the event, which carries `distance_m`,
  // `rotation_deg` and a `kind` naming which condition fired.
  std::uint64_t relocalisation_jumps() const { return relocalisation_jumps_; }
  std::uint64_t lookup_failures() const { return lookup_failures_; }
  // Samples skipped because the transform had stopped advancing. Reset per session.
  std::uint64_t stale_transforms() const { return stale_transforms_; }
  // True when the last Sample() recorded nothing because the transform was stale.
  bool last_sample_stale() const { return last_sample_stale_; }
  // True when the last Sample() recorded nothing because it was waiting out
  // `reference_frame_grace_s`. NOT a lookup failure and must not be counted as
  // one: a pose was available and was deliberately not taken.
  bool holding_for_preferred_frame() const { return holding_for_preferred_frame_; }
  // True when the last Sample() recorded no gaze path because `gaze_frame` has not resolved yet in
  // this session and the wait for it (`reference_frame_grace_s`) has not run out. Not a lookup
  // failure either, and not a gaze frame failure: nothing was recorded in its place. The
  // reference frame is in force by then (reference_frame_in_force()).
  bool holding_for_gaze_frame() const { return holding_for_gaze_frame_; }
  // Samples that fell back to the robot pose because `gaze_frame` could not be
  // resolved. Counted separately from lookup_failures_ because it is NOT a
  // dropped sample: the session looks healthy, every gaze record is well formed,
  // and the only symptom is a viewpoint at the wrong height. One dropped
  // character in a frame name reaches this and nothing else.
  std::uint64_t gaze_frame_lookup_failures() const { return gaze_frame_lookup_failures_; }
  // True when the `gaze_frame` lookup has failed since this last returned true.
  //
  // The bar lives HERE, beside the counter it compares against and cleared by
  // the same Reset(), because a bar on the CALLER outlives the counter: the
  // counter resets per session, so after any restart `0 > N` would be false
  // forever and the operator warning would go permanently silent on a run where
  // every gaze sample came from the wrong frame. One decision, one lifetime.
  bool ConsumeGazeFrameFailureNotice();

  // Where the robot BODY last was, in the active reference frame, or false before
  // the first successful sample (one the wait for `gaze_frame` held is not one). An
  // externally published event is stamped with this: an event at the origin is
  // indistinguishable from an event at the origin, and "where did this happen" is
  // most of what a spatial analytics platform is for. Deliberately the body and not
  // the camera -- an event is something the robot did.
  bool last_body_position(c3d::Vec3* out) const;

  // Emitted once per session: the robot's frame topology, which is the cheapest
  // useful description of what kind of machine produced the data.
  void EmitTopology(double wire_time, SessionRunner& runner);

  // The per-source event cap this channel's events are charged to, or null for
  // none. Every source the node has is capped, and this one is a source like any
  // other: a frame flapping between `map` and `odom` produces an event per sample.
  void set_event_limiter(EventRateLimiter* limiter) { event_limiter_ = limiter; }

  // An arbitrary sensor's pose in the reference frame in force, in ROS axes, for
  // the camera and lidar streams.
  //
  // It reuses the SAME frame decision the gaze channel made -- the frame already
  // adopted, and nothing until one is -- rather than resolving its own. Two frame
  // decisions in one session is how a camera frame ends up posed against `odom`
  // while the pose timeline is in `map`, which puts the pictures metres from the
  // path they were taken on with nothing on the wire to say so. That includes the
  // `reference_frame_grace_s` window, where the gaze channel is recording nothing
  // and this must record nothing either. The wait for `gaze_frame` to first resolve is not
  // such a window: the reference frame is decided by then, so a sensor on a chain from it is
  // posed during that wait.
  //
  // `stamp` is the message's own, not the latest available: a frame is posed where
  // the robot WAS when it was taken. A lookup that fails returns false and the
  // caller holds the record and asks again (see HeldRecords).
  //
  // Never waits: it runs on the node's one callback thread, beside the pose timer.
  bool LookupSensorPose(const std::string& frame, const rclcpp::Time& stamp,
                        c3d::Vec3* position, c3d::Quat* rotation) const;
  // For an h264 camera whose frame tf could not pose at its stamp in time: the newest transform tf
  // has for `frame`, and that transform's stamp in seconds -- the newest instant the whole chain
  // has, 0 for a chain of static transforms. Same reference frame rule. Never waits.
  bool LookupLatestSensorPose(const std::string& frame, c3d::Vec3* position, c3d::Quat* rotation,
                              double* transform_stamp_s) const;

  // Where `point`, given in `frame`, is now: in the reference frame in force, in ROS axes, for an
  // event a publisher placed at a frame of its own (Event.msg's `frame_id` and `point`).
  //
  // The same frame decision as LookupSensorPose, and false while there is none yet. At tf's latest
  // transform rather than at a stamp, because the robot pose an event is otherwise placed at is the
  // one current on arrival, and the two placements should describe the same moment. Never waits.
  // The reference frame itself is placed without a lookup: `point` is already in it, and tf2 would
  // stamp a self-lookup with the reference frame's own link to its parent, which is no part of the
  // event's placement.
  //
  // False on any lookup failure, on a `point` that is not finite, and on a frame whose transform's
  // stamp has not advanced for longer than `event_frame_stale_after_s` by `now` (the node's ROS
  // clock); the caller places the event at the robot instead. For the last, `stale_for_s` says for
  // how long the stamp has stood still; it is 0 on every other answer. Each call is also an
  // observation of the frame for the next (see ObserveEventFrames), which is why it is not const.
  bool LookupEventPoint(const std::string& frame, const c3d::Vec3& point, const rclcpp::Time& now,
                        c3d::Vec3* position, double* stale_for_s = nullptr);

  // Looks up, again, every frame an event has been placed at, so that a frame whose broadcaster
  // stops between two events is seen to stop. The node calls it on every pose sample tick, with
  // its ROS clock. Without it a frame named once a minute would carry a new stamp at every event,
  // and one that stopped a second after an event would be judged fresh at the next.
  //
  // Only frames that resolved with a moving chain are watched, and at most kMaxWatchedEventFrames
  // of them: the names come from whoever publishes events. Past that, the frame named longest ago
  // is forgotten, and judged fresh again the next time an event names it. Nothing is watched while
  // the check is off, or before the pose timeline has a reference frame; Reset() forgets the lot.
  //
  // It also starts watching each of the config's `watched_event_frames` that resolves with a moving
  // chain and is not watched yet, as if an event had named it, so the first event at it already has
  // a stamp to compare with.
  void ObserveEventFrames(const rclcpp::Time& now);
  static constexpr std::size_t kMaxWatchedEventFrames = 32;
  std::size_t watched_event_frames() const { return event_frames_.size(); }

 private:
  std::string FrameLabel(const std::string& frame) const;
  // The frame to look `frame` up in: reference_frame_in_force(), except with a pose topic whose
  // messages are in a frame tf has too, when `frame` is fixed to the site rather than to the
  // robot -- a landmark or a camera on a wall under `map` or `odom`. It is then posed in the
  // messages' frame directly. By way of the robot, the difference between tf's pose of the robot
  // and the topic's would move it.
  std::string ReferenceFor(const std::string& frame) const;
  // Why the pose topic gives no pose.
  std::string PoseTopicProblem() const;
  // Through the capped door, like everything else. The position is passed rather
  // than read back from `last_position_`: a frame report is stamped where the robot
  // is in the frame BEING REPORTED, which on a frame change is not where the last
  // sample put it.
  bool RecordEvent(double wire_time, SessionRunner& runner, const std::string& name,
                   const c3d::Vec3& position, bool position_known,
                   c3d::Properties properties);

  std::shared_ptr<tf2_ros::Buffer> buffer_;
  PoseSamplerConfig config_;
  const PoseTopicSource* pose_topic_ = nullptr;
  FrameConvention resolved_gaze_frame_convention_;
  std::string active_reference_frame_;
  bool have_last_ = false;
  c3d::Vec3 last_position_;
  // The pose the next relocalisation check compares against, and the wire time it was taken at.
  // Cleared wherever `have_last_` is: a pose kept across a frame change would compare `map`
  // against `odom` and report the difference between the frames as a jump, and one kept across
  // a stale stretch or a session restart would report the motion in between as one.
  bool have_jump_anchor_ = false;
  c3d::Vec3 jump_anchor_position_;
  c3d::Quat jump_anchor_rotation_;
  double jump_anchor_time_ = 0.0;
  std::uint64_t relocalisation_jumps_ = 0;
  std::uint64_t lookup_failures_ = 0;
  std::uint64_t stale_transforms_ = 0;
  bool last_sample_stale_ = false;
  // The stamp the transform in force last carried, in which frame, and the wire time it was
  // first seen at. A stamp unchanged across samples is how a stopped publisher shows itself.
  std::int64_t last_stamp_ns_ = -1;
  std::string last_stamp_frame_;
  double last_stamp_since_ = 0.0;
  std::uint64_t gaze_frame_lookup_failures_ = 0;
  std::uint64_t gaze_frame_failures_noticed_ = 0;
  bool holding_for_preferred_frame_ = false;
  // The wait for `gaze_frame`: started at the session's first body pose, over once the frame has
  // resolved or `reference_frame_grace_s` has run out, and never started again in the session.
  bool GazeFramePending() const;
  bool holding_for_gaze_frame_ = false;
  bool gaze_wait_started_ = false;
  double gaze_wait_since_ = 0.0;
  bool gaze_frame_settled_ = false;
  bool fallback_seen_ = false;
  double fallback_first_seen_ = 0.0;
  bool topology_emitted_ = false;
  EventRateLimiter* event_limiter_ = nullptr;

  // One frame an event was placed at: the stamp its chain to `reference` last carried, the ROS
  // time that stamp was first seen at, and when an event last named it, for the eviction.
  struct WatchedEventFrame {
    std::string frame;
    std::string reference;
    std::int64_t stamp_ns = 0;
    std::int64_t since_ns = 0;
    std::uint64_t last_named = 0;
  };
  // Records a lookup of `watch` and returns for how long, by `now_ns`, its stamp has stood still.
  static double ObserveStamp(WatchedEventFrame* watch, const std::string& reference,
                             std::int64_t stamp_ns, std::int64_t now_ns);
  // Starts watching `frame`, forgetting the frame named longest ago when kMaxWatchedEventFrames
  // are watched already.
  WatchedEventFrame& AddEventFrameWatch(const std::string& frame, const std::string& reference,
                                        std::int64_t stamp_ns, std::int64_t now_ns);
  std::vector<WatchedEventFrame> event_frames_;
  std::uint64_t event_frames_named_ = 0;
};

}  // namespace cognitive3d_ros
