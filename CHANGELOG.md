# Changelog

Every user-visible change to the Cognitive3D SDK for ROS 2. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html): a breaking change comes only in a
major release, and each **BREAKING** entry says how to migrate. Anything the documentation
marks as provisional may change in a minor release, and its entry here says how to migrate.

## [Unreleased]

### Added

- Clips: titled, tagged stretches of a session that Session Replay lists and plays. A node starts
  one with the new `~/start_clip` service and ends it with `~/end_clip`, or sends a finished one in
  one call with `~/send_clip`. A clip has an id (a generated UUID unless the caller gives one),
  start and end times, an optional title, tags, start and end positions in the scene, and
  properties. The node checks every limit the platform sets before it sends, and refuses a clip it
  would refuse, naming the field. A clip still open when the session ends is ended there. Clips
  upload as their own stream to `POST /v0/capnp/clips/{sceneId}`, in parts numbered from 1, and a
  part sent again after a failure keeps its clips' ids, so the platform stores each once. The
  services are new in `cognitive3d_ros_msgs` (`StartClip`, `EndClip`, `SendClip`); no existing
  interface changed. In `core/`, `c3d::Session` gains `StartClip`, `EndClip` and `RecordClip`, and
  `c3d/clip.hpp` holds the limits and `c3d::ClipProblem`. See [Clips](docs/clips.md).
- The robot's pose can come from a topic. tf on most mobile robots is planar, so a robot on a ramp
  was recorded flat unless a 6-DOF estimate replaced the robot's own transform in tf. `pose_topic`
  names a `PoseStamped`, `PoseWithCovarianceStamped` or `Odometry` topic to read the pose from
  instead, and leaves tf alone. `pose_topic_frame` names the frame it poses when that is not
  `robot_frame`. While it is set tf is not a fallback. The session records the topic as
  `c3d.ros.pose_topic` and counts the messages it could not use in `c3d.pose_topic_refused`, and
  doctor's `robot pose` and `pose channel` checks read the topic. Both parameters are empty by
  default, which changes nothing. See
  [A pose from a topic](docs/coordinates.md#a-pose-from-a-topic).
- `verify_gaze_contract.py` and `verify_dynamics_level.py` say when a session's height and tilt never
  change, which a flat floor and a planar pose source both produce, and `--require-nonplanar` fails
  the run for it. Without the flag the exit status is what it was.

### Fixed

- A publisher on `~/events` built against another version of `cognitive3d_ros_msgs` is no longer
  silent. The node warns for each one it finds, naming its node: once per session, and once when
  the node activates if the publisher is already there. It counts them in the new
  `c3d.event_publishers_mismatched` series and as `EVENT_PUBLISHERS_MISMATCHED=` on the report
  line. On Jazzy it reads the type hash each publisher carries on the ROS graph, so it finds
  one before it publishes, on Fast DDS, Cyclone DDS and Zenoh. On Humble, whose graph carries no
  type hash, it finds one by the first message whose bytes do not read as the node's `Event`, under
  any RMW that delivers them. No interface changed: every type hash is 3.0.0's. See
  [A publisher built against another version](docs/recording.md#a-publisher-built-against-another-version).
- What becomes of an older publisher's events depends on the RMW, which the 3.0.0 entry did not
  say. Fast DDS drops them, as it said. Cyclone DDS records them without `frame_id` and `point`.
  Under Zenoh an older publisher and a newer node never connect, in either direction, so a 3.0.0
  publisher does not reach a 2.0.0 node either. Measured on Humble and Jazzy with 2.0.0 and 3.0.0
  publishers in C++ and Python; Zenoh on Jazzy only.
- An H.264 input whose SPS codes a picture wider or taller than 4294967295 samples is now refused
  with a reason, where its displayed size used to be truncated to 32 bits. A frame crop that
  removes the whole picture was already refused, including offsets so large their sum would wrap a
  32-bit integer; a test now pins that.
- `autostart:=true` no longer leaves the node inactive when the launch misses the node's
  `configuring` to `inactive` transition event, or a reply from `~/change_state`, as on a busy DDS
  graph, where the node logged `failed to send response to /cognitive3d/change_state (timeout)` and
  was never activated. The launch now reads the node's state from `~/get_state` and asks for the next
  transition until the node is active. A request with no reply in 10 seconds is logged and followed
  by reading the state again, and after six without a reply autostart gives up with an error naming
  the state it left the node in. A transition the node refuses is still not asked for again, and an
  operator's later cleanup and configure is still not followed by an activate. See
  [Lifecycle](docs/sessions.md#lifecycle).
- Stopping a container that runs `ros2 launch` with `docker stop`, as the install guide's recipe
  did, lost the session's orderly end every time. `docker stop` sends SIGTERM, which the launch does
  not pass on to the node: the node is killed with the container, and its session is closed as
  `abnormalEnd` at the next start. SIGINT ends the session in order, so the recipe now has
  `--stop-signal SIGINT`, and the docs say to `exec` the launch from a shell entrypoint. Under
  systemd, the default `KillMode=control-group` signals the node itself, which ends its session in
  order; `KillMode=mixed`, which the docs recommend, and `process` signal the launch alone. The
  docs now say to set `KillSignal=SIGINT` in a unit that runs the launch, which those two need.
  SIGTERM sent to the node's own process was already orderly. See
  [Running in a container or under systemd](docs/sessions.md#running-in-a-container-or-under-systemd).
- The docs now say that a session's last seconds, typically its last camera chunks, reach the
  platform only at the next start when the node is stopped with data still spooled: uploads get up
  to 2 more seconds as the process exits, sized to fit `ros2 launch`'s 5 seconds between SIGINT and
  SIGTERM, and a longer stop grace does not extend that. Before a planned stop, such as a robot
  about to be reimaged or shipped, call `~/end_session` with the node active, and wait for
  `spooled=0` on the report line before deactivating or stopping it. See
  [Shutdown and crashes](docs/sessions.md#shutdown-and-crashes).

## [3.0.0] - 2026-12-09

A major release: `cognitive3d_ros_msgs/msg/Event` has a new definition and type hash, so every
package that publishes `Event` is rebuilt against 3.0.0 (the BREAKING entry under Changed).
No 2.0.0 parameter was removed.

### Added

- A multiplayer lobby id: the `lobby_id` parameter is recorded as the session property
  `c3d.multiplayer.lobbyId`, the one Unity's `Cognitive3D_Manager.SetLobbyId` writes, so Session
  Replay groups and aligns in time the sessions that share it, Unity and ROS sessions alike. Empty,
  the default, records nothing. A `ros2 param set` applies it to the open session at once, for an
  id known only once a teleop connection begins, and to every later session. It is trimmed; a
  value blank once trimmed or longer than 256 bytes is ignored with a warning at configure and
  refused at runtime. See [Multiplayer lobbies](docs/sessions.md#multiplayer-lobbies).
- The `replay_gaze_show_vector` parameter: `false` records the session property
  `c3d.replay.gaze.showVector` as `false`, and Session Replay does not draw that session's gaze ray;
  a viewer can still turn it on. `true`, the default, records nothing. A `ros2 param set` applies to
  the open session at once and to every later session. See
  [Hiding the gaze ray in Session Replay](docs/sessions.md#hiding-the-gaze-ray-in-session-replay).
- Camera `mode: "h264"`: a camera or driver that already encodes H.264 is recorded as it publishes
  it, with no decode, no encoder, no transcoding and no `ffmpeg`. The topic is a
  `foxglove_msgs/msg/CompressedVideo`, an `ffmpeg_image_transport_msgs/msg/FFMPEGPacket` (the
  `ffmpeg` image transport, any version) or a `sensor_msgs/msg/CompressedImage` with format `h264`
  (Isaac ROS, Isaac Sim), whichever type it has on the graph. The messages are read from their CDR
  bytes, so the SDK depends on neither message package, but the robot needs the topic's package
  installed: when it is not, the node refuses the camera as it discovers it and names the package
  to install. Each message must be one Annex B access unit, stamped with its capture time on tf's
  clock, of a stream with closed GOPs, no B-frames, Constrained Baseline to High profile, 8-bit
  4:2:0, level 5.1 at most, parameter sets in-band or sent earlier, changes at an IDR only and GOPs
  that fit a chunk: an IDR of at most 9 MiB, and a GOP that passes 8 MiB is cut there, its frames
  so far sent and the rest dropped. Whatever breaks that is dropped to the next good keyframe,
  warned once a session and counted by reason in the new `c3d.camera.<name>.h264_*` series; a B
  slice stops the camera for the session. An FFMPEGPacket's keyframe flag and `pts` are checked
  against its bytes.
  The camera is posed by its own optical frame in tf: a frame waits up to `tf_wait_s` (0.2 s) for
  tf at its stamp, then takes tf's newest pose if it is at most `max_pose_age_s` (0.5 s) old, and
  is dropped as `no_pose` or `stale_pose` otherwise; raise `max_pose_age_s` on a robot whose tf
  lags. New parameters `keep`, `gop_stride`, `tf_wait_s` and `max_pose_age_s`; `gop_stride` applies
  to `keep: "all"` only, and above 1 beside `keep: "keyframes"` is refused at configure. The subscription
  defaults to reliable and two seconds deep, so a driver that publishes best effort only records
  nothing until `qos.reliability` is set to `best_effort`. `rate_hz` drops nothing in this mode and
  should be the rate the camera publishes at. Nothing caps a stream's size: once two GOPs have
  closed in a session the node logs the stream's measured rate, keyframe interval, bitrate and
  chunk size, and `doctor` samples the topic for up to 15 s (`C3D_DOCTOR_H264_SAMPLE_S`) to report
  the same, the contract item by item and the minutes the spool keeps offline; it fails a camera
  whose message package is not installed, naming it, as the node would refuse it. Both warn of chunks
  over ~2 MB or keyframes over ~2 s apart, which are slow to seek in Session Replay, and advise a
  keyframe about every second for HD. It replaces the experimental `experimental_h264_passthrough`
  mode of earlier development builds, whose keys configure now refuses, naming what replaced each.
  See [H.264 from the camera](docs/camera-and-lidar.md#h264-from-the-camera).
- Session properties per camera for its lens, read from the CameraInfo topic:
  `c3d.ros.camera.<name>.width_pixels`, `.height_pixels`, `.fx_pixels`, `.fy_pixels`,
  `.cx_pixels`, `.cy_pixels`, `.distortion_model` and `.distortion_coefficients`. They are
  recorded whether or not `hfov_degrees` is set, so the CameraInfo is now subscribed in both cases.
  See [What the session records](docs/camera-and-lidar.md#what-the-session-records).
- The pose stream, **provisional** and off by default: `pose.enabled: true` sends the robot's tf
  tree as one rig per robot, every frame under `robot_frame` sampled together at `pose.rate_hz` (10
  by default), with a manifest naming each frame's tf parent and tagging configured camera, lidar
  and described sensor frames. It requires a Cognitive3D platform that accepts the pose stream. On a
  gateway without the pose route, pose uploads are not dropped: they stay in the spool and are
  retried, then deferred behind the other streams on a doubling interval of up to an hour ([Outages
  and refused keys](docs/sessions.md#outages-and-refused-keys)). No parameter names a model of the
  robot, and the manifest names none: the model is uploaded once per scene version, as that
  version's `body` ego, a glTF with one node per tf frame, named after the frame, parented as the tf
  tree and in `pose_convention: gltf_authored` axes, with
  `POST /v0/scenes/<sceneId>/egos/body?version=<N>` ([The robot's
  model](docs/pose.md#the-robots-model)). A viewer that reads the `body` ego can draw the rig with
  it, each part following its frame, when the model's node names cover every joint; without one, the
  robot is drawn from the pose timeline as before. New parameters `pose.enabled`, `pose.rate_hz`,
  `pose.block_interval_s`, `pose.exclude_frames` and `pose.manifest_id`, and `pose.send_log_path`
  for development. With it on, sessions also carry the `c3d.ros.pose.rate_hertz`,
  `c3d.ros.pose.frame_count` and `c3d.stream.pose.*` properties, the `c3d.pose.samples` and
  `c3d.pose.held_frames` series, and a `robot.frame_lost` event when a frame leaves the rig.
  `doctor` has a `pose stream` check. See [Pose stream](docs/pose.md).
- The pose stream reads the robot's description on `/robot_description` when something publishes
  one, as `robot_state_publisher` does (`pose.read_robot_description`, on by default). The rig then
  carries the robot's name from it, the description's SHA-256 and URDF version, and each frame that
  is a link of the description carries its joint's name, type and bounded limits; a new description
  sends the manifest again. Only those fields are read: the description itself is never uploaded or
  logged, and its `<ros2_control>`, `<transmission>` and `<gazebo>` blocks are not read at all. See
  [The robot description](docs/pose.md#the-robot-description). The `cognitive3d_ros` package now
  depends on `tinyxml2_vendor`, which every ROS 2 installation already has.
- An event published on `~/events` can be placed at a tf frame of the publisher's choosing instead
  of where the robot is: `cognitive3d_ros_msgs/msg/Event` has two new optional fields, `frame_id`
  and `point` (a `geometry_msgs/Point` in that frame, zero for the frame's origin). The frame is
  looked up in the session's reference frame at the latest transform when the event arrives, and
  converted by `pose_convention` like every other position. A frame that does not resolve, or a
  `point` without a `frame_id`, places the event where the robot is, as before, and is counted in
  the new `c3d.event_position_fallbacks` series with a warning. An event that sets neither field
  is placed exactly as before. See
  [Placing an event at a frame](docs/recording.md#placing-an-event-at-a-frame).
  `cognitive3d_ros_msgs` now depends on `geometry_msgs`; see the BREAKING entry under Changed.
- An event's `frame_id` is placed at the frame only while the frame's transform is still
  advancing: its stamp must have changed within the new `event_frame_stale_after_s` (5 seconds by
  default) on the node's ROS clock. tf keeps answering with the last transform of a frame whose
  broadcaster stopped, which would place every later event where the frame was then. A frame that
  stopped places the event where the robot is and is counted in `c3d.event_position_fallbacks`,
  with a warning that says for how long. As for the pose timeline, how far the stamps are behind
  the node's clock does not matter, so tf from a machine whose clock is behind, or a bag replayed
  without simulated time, is placed. The first event at a frame is placed; a chain of static
  transforms and the reference frame itself always are. `0` turns the check off. See
  [Placing an event at a frame](docs/recording.md#placing-an-event-at-a-frame).
- An event whose `point` is not a finite number (NaN or infinite) is placed where the robot is and
  counted in `c3d.event_position_fallbacks`, with a warning.
- Diagnostics events can be placed at a tf frame instead of where the robot is: the new
  `diagnostics_frames` parameter maps a status to a frame, by exact `hardware_id`
  (`hardware_id:gripper_driver=gripper_mount`) or by `name` prefix
  (`name:gripper/=gripper_mount`). A `hardware_id` entry wins over a `name` entry, then the longest
  prefix. The event is placed as a published event's `frame_id` is, `event_frame_stale_after_s`
  included, and falls back to the robot, counted in `c3d.event_position_fallbacks`, the same way;
  the frames named are watched from the start of the session. A malformed entry refuses configure.
  Empty, the default, places every diagnostics event where the robot is, as before. See
  [Placing diagnostics at a frame](docs/recording.md#placing-diagnostics-at-a-frame).

### Changed

- **BREAKING:** `cognitive3d_ros_msgs/msg/Event` has a new definition and type hash (the optional
  `frame_id` and `point` above). A publisher still built or run against an older
  `cognitive3d_ros_msgs` loses every event it sends to the new node, silently: none arrive, and
  none are counted or warned about. A newer publisher talking to an older node still works. To
  migrate: install the `cognitive3d_ros_msgs`, `cognitive3d_ros` and `cognitive3d_ros_nav2` debs
  from one release together, rebuild every compiled publisher of `Event` against the new
  `cognitive3d_ros_msgs`, and install the new package wherever a Python publisher runs (no code
  change needed there).
- A session's gaze path now waits for `gaze_frame` to first resolve. Until it does, for up to
  `reference_frame_grace_s` (5 seconds by default) after the first robot pose, the gaze channel
  records no sample, the Dynamic Object none, and an event placed at the robot carries
  `c3d.position_unknown`. Up to 2.0.0 the gaze channel recorded `robot_frame` in its place from the
  first sample, so a session whose gaze frame is on a chain that reaches tf later, such as a palm at
  the end of an arm, started with its path and viewpoint at the robot's base and then jumped.
  The pose stream's rig waits with it (see the next entry). Cameras, lidars and events placed at a
  frame of their own do not wait for it: they are posed in the reference frame from the moment it
  resolves, as in 2.0.0. After the wait, and once the frame has resolved, a frame that does not
  resolve falls back to `robot_frame` and is counted as before. The wait is not counted in
  `c3d.pose_failures`.
  `reference_frame_grace_s: 0` keeps the 2.0.0 behaviour. See
  [Optical and body frames](docs/coordinates.md#optical-and-body-frames).
- The pose stream's first manifest in a session now waits for the whole rig, so a replay no longer
  draws part of a robot whose tf tree is still filling. It goes out at the first sample that has
  every link the robot description has below `robot_frame`, less `pose.exclude_frames`, or,
  without one, once the rig's frames have stayed the same for a second, and at most 5 seconds after
  the first pose stream tick at which `robot_frame` resolves in the reference frame. With a
  `gaze_frame`, that wait starts only once the gaze channel's wait for it is over, so an arm the
  gaze frame is on is in the first manifest. A frame that joins later in the session is still sent
  at once. See [When a frame comes, goes or fails](docs/pose.md#when-a-frame-comes-goes-or-fails).

### Fixed

- The pose sample interval now reaches the platform. The gaze envelope sends it as
  `gazeinterval`, the key the gateway reads, as well as `interval`, the key every other
  Cognitive3D SDK sends and nothing on the platform reads. Up to 2.0.0 only `interval` was sent,
  so every session was stored with the platform's 0.1 s default interval whatever its
  `sample_rate_hz`. Sessions already recorded keep the default. See
  [The pose timeline](docs/data-format.md#the-pose-timeline).

## [2.0.0] - 2026-12-02

The platform now stores camera frames, laser scans and point clouds in the formats of this release
only. From SDK 1.x it refuses all three with a 400, and the node discards them: upgrade every
robot that records a camera or a lidar.

### Added

- A camera can be recorded as still images: `camera.<name>.mode: stills` sends JPEG stills, each
  with the camera's pose, field of view and frame, which the platform stores apart from video.
  `camera.<name>.still_rate_hz`, default 1 and at most 10, is its rate, and
  `camera.<name>.still_jpeg_quality`, default 80, the quality of a still the node encodes. A
  `CompressedImage` that is already a JPEG no wider than `max_width_px` is sent as published. A
  stills camera runs no encoder, so it needs no `ffmpeg`. See
  [Record a camera as stills](docs/camera-and-lidar.md#record-a-camera-as-stills).
- Session properties per camera `c3d.ros.camera.<name>.mode`, and for a stills camera
  `.jpeg_quality`, with `.codec` reading `jpeg`.
- `ffmpeg_path`, the encoder binary, default `ffmpeg`, and per camera `camera.<name>.preset`,
  `camera.<name>.crf` and `camera.<name>.max_bitrate_kbps`, up to 1,000,000.
- Session properties per camera `c3d.ros.camera.<name>.codec`, `.preset`, `.crf`,
  `.max_bitrate_kilobits_per_second` and `.chunk_seconds`, and per `PointCloud2` lidar
  `c3d.ros.lidar.<name>.pointcloud.encoding`, the encoding the clouds are written in.
- Health series per camera, `dropped_backlog`, `dropped_at_stop`, `encoder_restarts`,
  `gap_restarts` and `dropped_no_session`, as `c3d.camera.<name>.<series>`, and
  `c3d.camera_access_units_dropped`.
- A camera's chunk ends before it would pass 8 MiB, under the platform's 10 MiB per object: the
  encoder is restarted and the frames since encoded again from a keyframe, counted per camera in
  `size_restarts`, with `dropped_replay` for any it could not keep. `camera.<name>.replay_max_mb`,
  default 192, bounds the memory that keeps them.
- A camera whose 3 second chunk is estimated over 6 MiB gets chunks of 1 to 3 seconds, chosen when
  its encoder starts and logged once. One at which not even 1 second fits is refused at its first
  frame, counted in `refused`. `doctor`'s `camera/<name>` check prints the chunk length and fails
  such a camera.
- Without `max_bitrate_kbps`, a camera whose replay does not fit in `replay_max_mb`, 4K at the
  default, runs with a bitrate cap of 6 MiB over its chunk length. A camera whose chunks reach
  8 MiB 3 times in a session gets chunks half as long, down to 1 second, then that cap.
  `doctor` names the cap a camera would run with.
- Per camera and lidar, `backward_stamps` counts records whose time is earlier than the one
  before; they are stored as they came, and a chunk's or block's `startMs` and `endMs` are its
  least and greatest time.
- `c3d.chunks_discarded` counts the chunks the platform rejected with 400, 413, 415 or 422, which
  are deleted, and `~/diagnostics` warns once any has been.
- Per camera, `c3d.camera.<name>.rejected_too_large` counts chunks the platform refused with a 413
  as larger than its 10 MiB, which are deleted; the first in a session is logged.
- A scan block or a cloud object closes at 16,384 scans or clouds, so one whose stamps stop
  advancing stays under the platform's 10 MiB.
- Velocity commands are recorded: an allowlisted `geometry_msgs/msg/Twist` or
  `geometry_msgs/msg/TwistStamped` topic records `cmd.linear_meters_per_second`, the commanded speed
  in the plane in meters per second, and `cmd.angular_radians_per_second`, the commanded yaw rate in
  radians per second, at up to 30 Hz, beside the `odom.speed` and `odom.yaw_rate` the robot
  achieved. A second command topic records as `cmd.<topic>.*`. A command of zero that follows a
  recorded command to move is recorded even when the rate would drop it, so a publisher faster than
  the rate that ends on one stop ends its series there. No command topic is taken by its type: add
  it to `topics`. Until now such a topic was subscribed and counted, and recorded nothing. See
  [Velocity commands](docs/recording.md#velocity-commands).
- `doctor`'s `camera encoder` check, which is FATAL when a camera is configured and `ffmpeg` cannot
  run, or cannot encode two small frames with a camera's `preset`, `crf` and `max_bitrate_kbps`;
  configure refuses for the same reasons. Its `camera/<name>` check reports an estimated size and
  rate.

### Changed

- **BREAKING:** Camera frames are stored as 3 second H.264 chunks, encoded by the host's `ffmpeg`,
  not as JPEG frames. `camera.<name>.format` and `camera.<name>.jpeg_quality` are removed, and
  configure now refuses a params file that sets either, naming each, so a node configured with
  them does not start. The session properties of the same names are removed too. Migrate: delete
  both keys, set `preset` and `crf` if you want other than `ultrafast` and `28`, and install
  `ffmpeg`. A camera slower than one frame every 3 seconds starts an encoder for every frame as
  video: give it `mode: stills`.
- **BREAKING:** Laser scans are stored as blocks of 3 seconds of uint16 codes, 1 mm up to a
  `range_max` of 65 m and 1 cm beyond, delta coded, byte shuffled and compressed with zstd, and a
  scan with more than 65,535 rays is refused. With `lidar.<name>.intensities: true`, an intensity
  is stored as a whole number from 0 to 65,535, not as the float it was, so a driver that
  publishes fractions from 0 to 1 stores only 0 and 1. Migrate: read `ScanBlock` as
  [Data format](docs/data-format.md#laser-scan-blocks) describes.
- **BREAKING:** Point clouds are delta coded per plane and packed into objects that close at 2 MiB or 5
  seconds, a single cloud over 2 MiB being an object of its own, and `lidar.<name>.pointcloud.zstd_level` defaults to 3, up from 1. Migrate: read
  `CloudBlock` as [Data format](docs/data-format.md#point-cloud-objects) describes, and set
  `zstd_level: 1` to keep the old level.
- **BREAKING:** `camera_flush_s`, `camera_flush_bytes`, `lidar_flush_s` and `lidar_flush_bytes` are
  removed: a chunk, a block or an object closes by its own rule, and configure refuses a params
  file that sets any, naming each. Migrate: delete them.
- **BREAKING:** `lidar.<name>.pointcloud.max_points` is bounded so one cloud encodes to at most
  8 MiB, about 1.39 million points at the defaults, and configure refuses a larger value, naming
  the bound. Migrate: set `max_points` to the bound or less.
- **BREAKING:** Configure refuses a camera or lidar name longer than 256 bytes, the longest id the
  platform takes: every object of a longer one would be refused. Migrate: shorten the name.
- **BREAKING:** The camera and lidar payloads carry `formatVersion` `"2.0"`, under the schemas
  `CameraPayload` with `FrameMeta`, and `LidarPayload` with `ScanBlock` and `CloudBlock`. Migrate:
  nothing on the robot. The Cognitive3D platform reads them; a gateway of your own, set with
  `gateway`, has to read them too.
- The `cognitive3d-ros` deb recommends `ffmpeg`, the camera encoder, and does not depend on it:
  a robot with a camera installs it with the SDK, as [Install](docs/install.md) shows.
- A camera on a `CompressedImage` topic is decoded and encoded again as H.264. Its JPEG is no
  longer stored as published, so a compressed topic now costs the CPU of a decode as well as the
  encode.
- `doctor` no longer warns about an encoded camera or lidar record over 900 KiB: a chunk, a block
  or an object closes by its own rule.

## [1.1.0] - 2026-10-13

### Changed

- The pose timeline is sampled at 30 Hz by default (`sample_rate_hz`), up from 10.
- Odometry, joint state, IMU, `std_msgs/msg/Float32` and `std_msgs/msg/Int32MultiArray` topics
  record at up to 30 Hz by default, up from 10 Hz for odometry, 5 Hz for joint states and 1 Hz for
  the rest. Batteries and laser scan summaries stay at 1 Hz.
- Cameras and lidars record at up to 30 frames or scans per second by default (`rate_hz`), up from
  1 and 2.
- Recorded data volume rises with these rates. A source slower than its rate is recorded at its own
  rate. At the defaults the pose timeline is about 2.5 KB per second, one 640 x 480 camera about
  1.7 MB per second (about 6 GB per hour), and a depth point cloud of 20,000 points about 1.8 MB per
  second, up to about 9 MB per second at `max_points`; see
  [What it costs](docs/camera-and-lidar.md#what-it-costs).
- `spool_max_mb` defaults to 1024, up from 512.
- `robot.localisation_jump` compares poses about 0.1 seconds apart rather than consecutive samples,
  so detection does not weaken as `sample_rate_hz` rises: a correction that tf spreads over several
  samples, as it does behind AMCL, is no longer cut into steps too small to detect. Below 10 Hz it
  compares consecutive samples, as before. A localizer slower than 10 Hz can still spread a
  correction across two comparisons, as in 1.0.0.
- `c3d.pose_failures`, `c3d.stale_poses` and `c3d.gaze_frame_failures` count samples, so at 30 Hz
  the same failure counts three times as many as at 10 Hz.
- To keep 1.0.0's rates and spool, set `sample_rate_hz: 10.0`, `camera.<name>.rate_hz: 1.0`,
  `lidar.<name>.rate_hz: 2.0` and `spool_max_mb: 512`, and `topic_config.<key>.rate_hz` on each
  allowlisted topic: `10.0` for odometry, `5.0` for joint states, and `1.0` for IMU, `Float32` and
  `Int32MultiArray` topics.

### Fixed

- Posing a camera frame or lidar scan no longer blocks the node's callback thread. A record whose
  transform has not arrived yet, such as one from a driver that stamps as it publishes, or one whose
  frame tf cannot resolve, used to wait up to 50 ms on that thread, delaying pose sampling with it.
  It is now held for up to 0.2 s of ROS time, simulated time under `use_sim_time`, and retried while
  the node does other work; a record that still has no pose is dropped and counted as before.

## [1.0.0] - 2026-10-08

The first public release of the Cognitive3D SDK for ROS 2. It records a robot's runs as Cognitive3D
sessions: its path through a 3D scene of the site, its sensors, events and action outcomes, and
optionally its camera frames and lidar scans, which you replay in Session Replay and analyze on the
Cognitive3D dashboard. Start with the [Quickstart](docs/quickstart.md).

### Highlights

- Prebuilt Debian packages for ROS 2 Humble (Ubuntu 22.04) and Jazzy (Ubuntu 24.04), on amd64 and
  arm64, with a `SHA256SUMS` file. See [Install](docs/install.md).
- `doctor` checks a configuration before you record, without opening a session, and finds most
  integration mistakes.
- Records the robot's pose from tf, the sensor topics you allowlist, batteries and diagnostics,
  action outcomes as objectives, and your own events on `~/events`.
- Camera frames, laser scans and point clouds, posed in the scene, for Session Replay.
- `cognitive3d_ros_nav2`, an optional package that records Nav2's behavior tree.
- Remote variables and A/B tests.
- An agent skill, `integrate-cognitive3d-ros2`, that guides a coding agent through adding the SDK
  to a robot.

### Known limitations

- Height and tilt read zero on a standard mobile robot: neither `odom` from wheel odometry nor
  `map` from AMCL carries them. See [Planar poses](docs/coordinates.md#planar-poses).
- Two allowlisted odometry, IMU, joint-state or laser-scan topics of the same type record into one
  series. Allowlist one topic per type for these four.
- `topic_config.<key>.ingest`: only `refuse`, and `full_ingest` for a bulk type, have an effect.
- The verifiers are diagnostics on an unversioned API, and the installed C++ headers are not a
  supported API: either can change in any release.

[3.0.0]: https://github.com/CognitiveVR/c3d-sdk-ros2/releases/tag/v3.0.0
[2.0.0]: https://github.com/CognitiveVR/c3d-sdk-ros2/releases/tag/v2.0.0
[1.1.0]: https://github.com/CognitiveVR/c3d-sdk-ros2/releases/tag/v1.1.0
[1.0.0]: https://github.com/CognitiveVR/c3d-sdk-ros2/releases/tag/v1.0.0
