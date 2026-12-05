# Changelog

Every user-visible change to the Cognitive3D SDK for ROS 2. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html): a breaking change comes only in a
major release, and each **BREAKING** entry says how to migrate. Anything the documentation
marks as provisional may change in a minor release, and its entry here says how to migrate.

## [Unreleased]

### Added

- Session properties per camera for its lens, read from the CameraInfo topic:
  `c3d.ros.camera.<name>.width_pixels`, `.height_pixels`, `.fx_pixels`, `.fy_pixels`,
  `.cx_pixels`, `.cy_pixels`, `.distortion_model` and `.distortion_coefficients`. They are
  recorded whether or not `hfov_degrees` is set, so the CameraInfo is now subscribed in both cases.
  See [What the session records](docs/camera-and-lidar.md#what-the-session-records).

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

[2.0.0]: https://github.com/CognitiveVR/c3d-sdk-ros2/releases/tag/v2.0.0
[1.1.0]: https://github.com/CognitiveVR/c3d-sdk-ros2/releases/tag/v1.1.0
[1.0.0]: https://github.com/CognitiveVR/c3d-sdk-ros2/releases/tag/v1.0.0
