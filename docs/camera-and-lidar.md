# Camera and lidar

Beside the pose timeline, the node can record two streams of sensor data: camera frames, encoded
as H.264 in chunks of 3 seconds, and lidar scans, stored either as a `LaserScan` in blocks of 3
seconds or as a `PointCloud2` that is downsampled, delta coded and packed into objects. Every frame
and every scan carries the pose of its sensor in the scene, so Session Replay can show what the
robot saw from where it saw it. Both streams are off by default.

A camera can be recorded as still images instead of video: JPEG stills at a low rate, which the
platform stores apart from video. See [Record a camera as stills](#record-a-camera-as-stills).

[Data format](data-format.md#camera-chunks) describes what is stored.

## Record a camera

Name each camera in `cameras` and give it a topic. The name is a label you choose: it is the camera
id on every stored chunk and keys the camera's counters, so a robot whose topic is renamed keeps
its history joined. It must not be empty, contain `.` or `/`, or be longer than 256 bytes.

```yaml
/**:
  ros__parameters:
    cameras: ["front"]
    camera:
      front:
        topic: "/oakd/rgb/preview/image_raw"
        rate_hz: 30.0         # frames recorded per second
        max_width_px: 640     # wider frames are scaled down; 0 never resizes
        preset: "ultrafast"   # or "veryfast": more CPU for fewer bytes
        crf: 28               # 24 to 32; lower is higher quality and more bytes
```

[Configuration](configuration.md) lists every camera parameter with its default and range. The
topic's type is read from the ROS graph, and must be `sensor_msgs/msg/Image` or
`sensor_msgs/msg/CompressedImage` (a camera that publishes H.264 already is [mode
`h264`](#h264-from-the-camera)):

- **An `Image`** in `rgb8`, `bgr8`, `rgba8`, `bgra8` or `mono8` is scaled down to `max_width_px`
  when it is wider, with its aspect ratio kept, and fed to the H.264 encoder. The depth encodings
  `32FC1`, `16UC1` and `mono16` are refused, because a depth image encoded as video is a grey
  picture: point the camera at the color topic instead. Any other encoding is refused too.
- **A `CompressedImage`** is decoded, scaled to `max_width_px` when it is wider, and fed to the
  encoder like an `Image`. Nothing is stored as the camera published it, whatever its format.

The encoder needs even dimensions, so a frame with an odd width or height loses its last column or
row. The stored width and height are the frame's own, after any scaling and cropping.

### Record a camera as stills

Set `mode: "stills"` on a camera to record it as JPEG still images instead of video. Each
message the camera's rate lets through becomes one still, sent with the camera's pose, its field
of view and its tf frame.

```yaml
/**:
  ros__parameters:
    cameras: ["front", "left"]
    camera:
      front:
        topic: "/front/image_raw"          # video, as above
      left:
        topic: "/left/image_raw/compressed"
        mode: "stills"
        still_rate_hz: 1.0        # stills per second, at most 10
        still_jpeg_quality: 80    # 1 to 100, for a still the node encodes
        max_width_px: 640         # wider pictures are scaled down; 0 never resizes
```

- **A `CompressedImage` that is already a JPEG** no wider than `max_width_px` is sent as the
  camera published it, byte for byte. Nothing is decoded, so it costs almost no CPU, and any
  metadata in the file, EXIF included, is stored with it. Strip what must not be uploaded at the
  source.
- **Anything else**, a wider JPEG, a `CompressedImage` in another format or an `Image`, is
  converted and scaled as a video frame is, then encoded as JPEG at `still_jpeg_quality`. So is
  a JPEG its driver padded with more than about a megabyte of zeros, which the platform does not
  take as published. The depth encodings are refused, as for video.

A stills camera uses `still_rate_hz` in place of `rate_hz`, and none of `preset`, `crf`,
`max_bitrate_kbps` or `replay_max_mb`. Configure still checks every camera setting in either mode,
so a value left over from the other mode has to be a valid one. A stills camera runs no encoder,
so a robot whose cameras all record stills needs no `ffmpeg`.

The platform stores each still as a record of its own, where a video chunk holds every frame of 3
seconds. That is why the rate is capped at 10 stills per second and defaults to 1: use stills for
a view you want to look at now and then, and video for one you want to play back. The platform
takes a still of at most 12,451,840 bytes. A published JPEG larger than that is encoded again at
`still_jpeg_quality`, and a still that is larger once encoded is dropped and counted in the
camera's `refused` series; `doctor` fails such a camera.

Stills are numbered per camera from 0 each session and sent in batches: a batch closes 3 seconds
after its first still, at 100 stills, or before it would pass 8 MiB. A still's number is never
used twice in a session, and a batch sent twice replaces itself.

### How a camera is encoded

Frames are encoded as H.264 by the host's `ffmpeg`, which the node runs as a child process, using
x264. The node never links the encoder. `ffmpeg` is a package the node's deb recommends, installed
by name on a robot with a camera: see [Install](install.md). `ffmpeg_path` names another binary
when `ffmpeg` is not on the node's `PATH`; it defaults to `ffmpeg`. With a camera configured,
configure refuses when that binary cannot run, or cannot encode two small frames with the
arguments each camera's `preset`, `crf` and `max_bitrate_kbps` give it, naming the package to
install, and `doctor`'s `camera encoder` check says the same before a session opens.

A chunk is 3 seconds of real time, one closed group of pictures, whatever the camera delivers, and
every chunk starts on a keyframe. The node's own timing of the encoder, the quiet gap and wedge
rules below and the 5-second wait after a crash, is real time too, so a paused simulation is a
quiet gap. A camera whose 3-second chunk the node estimates at more than
6 MiB gets shorter chunks: the longest length, in tenths of a second down to 1 second, whose
estimate fits, chosen when its encoder starts from the size of the frame it starts on and logged
once. The estimate is `doctor`'s, from the frame size, `crf` and `rate_hz`, capped by
`max_bitrate_kbps` when that is set; `preset` is not in it. A camera at which not even a 1-second
chunk fits is refused at its first frame: the node logs it once and counts its frames in
`refused`. Configure cannot refuse it sooner, because `max_width_px` is a ceiling and a narrower
camera is never scaled up to it. The message names `max_width_px`, `crf` and
`max_bitrate_kbps`, the parameters that make the chunks smaller. Under `sim_time_on_wire`, 3 seconds of real time is 3 x the
real-time factor seconds on the wire. `rate_hz` caps the frames fed to the encoder, as it caps
every sensor's records: it does not set a chunk's length, so a camera that delivers 15 frames a
second with `rate_hz: 30` makes chunks of about 45 frames. A camera slower than one frame every 3
seconds gets one chunk per frame and a new encoder process for each, so
[record it as stills](#record-a-camera-as-stills) instead. A camera whose field of view changes records the angle of each
chunk's first frame. The encoder times a chunk's 3 seconds by the wall clock, so when the wall
clock steps by more than a second while a camera records, as when NTP corrects a stale clock, the
node restarts that camera's encoder, which starts a new chunk, and logs it once per session.

A chunk also ends before its encoded frames would pass 8 MiB, because the platform refuses an
object larger than 10 MiB, and an object it refuses is deleted. The node then restarts the
camera's encoder and encodes again, from a keyframe that opens the next chunk, every frame from the
one that did not fit on, so no frame is lost and each keeps its `time`, `seq` and pose. Each such
restart counts in `size_restarts` and is logged once per session. To do this the node keeps every
frame it feeds the encoder until that frame is in a chunk, as yuv420p at 1.5 bytes a pixel, in up
to `replay_max_mb` of memory per camera, 192 MiB by default: a frame that finds that memory full is
not kept, and is dropped and counted in `dropped_replay` if it has to be encoded again. A chunk's
first frame, a keyframe, is never encoded again: up to 9 MiB it is kept as a chunk of its own, and
a larger one is dropped and counted in `c3d.camera_access_units_dropped`.

Where 28 frames of the camera's size, as yuv420p, do not fit in `replay_max_mb`, a restart could
lose the frames that memory cannot keep, so the encoder caps its bitrate by default at 6 MiB over
the chunk's length, 16,777 kilobits per second for a 3-second chunk, with a buffer of 1.5 MiB
whatever the chunk's length, so a chunk reaches about 7.5 MiB at most. At the default 192 MiB that is
a frame of more than about 4.8 million pixels, so a 4K camera recorded with `max_width_px: 0` is
capped and a 1440p one is not.
`max_bitrate_kbps` always wins over the default. A camera whose chunks reach 8 MiB 3 times in a
session gets chunks half as long from its next restart, down to 1 second, and after 3 more at
1 second its bitrate is capped too; the first of these is logged once per session, and a new
session starts from the full length again.

Three parameters set the encoder's trade of bytes against quality and CPU:

| parameter | default | what |
| -- | -- | -- |
| `preset` | `ultrafast` | x264's speed preset: `ultrafast` or `veryfast`. `veryfast` spends more CPU for fewer bytes, at somewhat lower quality at the same `crf` |
| `crf` | `28` | The constant rate factor, 24 to 32. It sets the quality the encoder holds, and the bytes follow the scene: lower is higher quality and more bytes, and the size roughly doubles every 4 steps lower. Measured at the default 3-second chunks: `24` is about 1.6 to 2.2 times the bytes of `28` depending on the footage, and `32` about 0.55 to 0.6 times |
| `max_bitrate_kbps` | `0` | A cap on the stream's bitrate in kilobits per second, held over a 2-second window by lowering quality when a scene needs more. A default cap the node sets holds over 1 second. `0` sets no cap, unless the node sets one by default, as below |

Measured on a 20-second clip of a robot's 640 x 480 camera at 15 frames a second, `ultrafast`,
encoded in 2-second chunks, against the uncompressed frames. The table shows quality, not bytes: VMAF is a video quality score out of 100, and the keypoint columns are the
share of the source's keypoints, up to 1,000 per frame, that the video still detects and still
matches by descriptor, a measure of what a vision model can still find:

| `crf` | VMAF mean | ORB keypoints detected / matched | SIFT keypoints detected / matched |
| -- | -- | -- | -- |
| 24 | 95.7 | 97% / 90% | 80% / 76% |
| 28 | 93.8 | 96% / 87% | 74% / 70% |
| 32 | 90.2 | 95% / 83% | 69% / 63% |

About 94 at `crf: 28` holds for the robot and for an indoor sequence from a Kinect on a wheeled
robot, where `crf: 24` reaches 98 and `crf: 32` 86. On an outdoor street sequence VMAF saturates:
99.8 at `crf: 28`, and only the keypoint columns separate `crf: 24` from `crf: 28` there (ORB
matched 88% against 84%). Keep `crf: 28` unless you know what reads the video. `veryfast` is the
opt-in for fewer bytes at the same VMAF: `veryfast` at `crf: 24` matched `ultrafast` at `crf: 28`
(93.9 against 93.8 on the robot footage) for about 14 percent fewer bytes, and costs about three
times the CPU, 19 percent of a Pi 5 core against 6 to 7 percent at 640 x 480 and 15 frames a
second.

A frame held for its transform, as [Poses and frames](#poses-and-frames) describes, is held as a raw
image, so one camera holds at most 8 x 3 x width x height bytes while it waits for a pose: 7.4 MB
at 640 x 480.

### A camera's field of view

Every chunk can carry the camera's field of view, as two full angles in degrees, horizontal and
vertical. Session Replay draws the camera's frustum from it. It travels with each chunk rather than
once per session, so a camera that zooms can record a different angle in each chunk. Scaling a
frame down to `max_width_px` does not change it.

By default the node computes it from the camera's `sensor_msgs/msg/CameraInfo`, on the image
topic's sibling by image_transport's convention: for `/oakd/rgb/image_raw` or
`/oakd/rgb/image_raw/compressed`, that is `/oakd/rgb/camera_info`. Each chunk carries the field of
view of the latest CameraInfo when its first frame arrived, so a driver that republishes it as it
zooms changes it chunk by chunk. A chunk whose first frame arrives before the first CameraInfo carries none. It is computed from the calibration matrix `K`, the image size and any region of interest,
and binning changes no angle:

```text
hfov = atan(cx / fx) + atan((width - cx) / fx)
vfov = atan(cy / fy) + atan((height - cy) / fy)
```

This is the pinhole model's field of view, so a wide lens with strong barrel distortion sees
further at its edges than it says. A driver with no calibration publishes `K` as zeros, which
gives no field of view; the node says so once, naming the two parameters below. Set
`camera_info_topic` to read another topic, or to `""` to read none.

To set it yourself, from the lens datasheet or a measurement, use `hfov_degrees` and
`vfov_degrees`. They win over the CameraInfo for the field of view; it is still read for the
[lens properties](#what-the-session-records):

```yaml
    camera:
      front:
        topic: "/image_raw/compressed"
        hfov_degrees: 61.0
        vfov_degrees: 45.0
```

Set both or neither. Each must be greater than 0 and less than 180; anything else refuses
configure. With neither set and no usable CameraInfo, chunks carry no field of view, stored as 0
by 0, and Session Replay draws no frustum for the camera. `doctor`'s `camera/<name> field of view`
check says which source a camera has. During a run, the node warns once per session when a
camera's first frame finds its CameraInfo topic with no publisher, naming the topic and the two
parameters.

## H.264 from the camera

A camera, or its driver, that already encodes H.264 can be recorded as it publishes it: set
`mode: "h264"`. Each message's access unit is sent as published, through the same chunks as video
the node encodes, with no decode, no encoder and no `ffmpeg`. The stream keeps its own size and
bitrate, so `preset`, `crf`, `max_bitrate_kbps`, `replay_max_mb`, `max_width_px` and the stills
settings do not apply, and the camera is left out of the `ffmpeg` checks of configure and `doctor`.
They are still checked, as in every mode: a value out of its range refuses configure.
The node never transcodes: a stream that is too large, or outside the contract below, has to be
changed at the camera, or recorded in mode `video` from a raw or JPEG topic instead.

```yaml
/**:
  ros__parameters:
    cameras: ["wrist"]
    camera:
      wrist:
        topic: "/capture/camera0/color/video"   # foxglove_msgs/msg/CompressedVideo
        mode: "h264"
        rate_hz: 30.0                           # the rate the camera publishes at
        max_pose_age_s: 0.5                     # raise it when tf lags; see "Where the camera is"
```

Set `rate_hz` to the rate the camera really publishes at. It drops nothing in this mode, since
dropping one frame would break the rest of its GOP, but it is the chunks' nominal frame rate, it
sizes the subscription's queue, and it sizes how many frames can wait for tf at once (see [Where
the camera is](#where-the-camera-is)). A camera that publishes much faster than its `rate_hz`
overflows that wait, and frames are given up on before their time.

### The message types

The topic is one of three message types, and the node takes whichever the topic has on the graph;
there is no parameter for it:

| Type | Published by | Read as |
|---|---|---|
| `foxglove_msgs/msg/CompressedVideo` | Foxglove's schema; camera drivers that publish it | `format` must be `h264`; the stamp is `timestamp` |
| `ffmpeg_image_transport_msgs/msg/FFMPEGPacket` | `ffmpeg_image_transport` (the `ffmpeg` image transport), any version | `encoding` must name the H.264 codec (`h264;yuv420p;...` from 3.x, or an H.264 encoder such as `libx264` or `h264_nvenc` from 1.x and 2.x); the stamp is `header.stamp` |
| `sensor_msgs/msg/CompressedImage` | Isaac ROS's H.264 encoder, Isaac Sim | `format` must be `h264`; the stamp is `header.stamp` |

The node reads the messages from their serialized bytes, so the SDK does not build against
`foxglove_msgs` or `ffmpeg_image_transport_msgs`. **The robot still needs the topic's message
package installed at runtime**, because subscribing to a type loads its type support. When the
topic appears on the graph with a type whose package is not installed, the node refuses the camera
once, records nothing from it, and logs the line that installs the package:

```bash
sudo apt install ros-$ROS_DISTRO-foxglove-msgs                 # CompressedVideo
sudo apt install ros-$ROS_DISTRO-ffmpeg-image-transport-msgs   # FFMPEGPacket
```

`sensor_msgs` is always there. A topic of another type is refused when it appears on the graph,
saying which type it found. A CompressedImage of another format (a JPEG or PNG camera) is refused
at every message and counted in `refused`; the warning, naming the format it carried, comes with
the first such message once the session's pose timeline has decided its reference frame (see
[Where the camera is](#where-the-camera-is)). Such a camera is mode `video` or `stills`,
which take CompressedImage as before, and a camera in either of those modes given H.264 in a
CompressedImage is told to use mode `h264`.

An FFMPEGPacket also carries a keyframe flag and a `pts`. Neither is trusted over the bytes: the
node reads the keyframes from the stream itself, and a packet whose flag disagrees with its bytes,
or whose `pts` goes back inside a GOP (which, with no B-frames, it cannot), is a fault
(`packet_disagrees`). `ffmpeg_image_transport` sends the SPS and PPS in-band on every keyframe. A
publisher that opens its encoder with a global header (libav's `AV_CODEC_FLAG_GLOBAL_HEADER`) keeps
them in the encoder's extradata instead, which an FFMPEGPacket has no field for: its stream never
carries them, and every IDR is dropped as `waiting_for_parameter_sets`, said once with that reason.

### The subscription

**The subscription is reliable by default**, keep-last and two seconds of frames at `rate_hz` deep
(at least 60), unless the camera's own `qos` says otherwise. A message lost to a best-effort queue
costs the rest of its GOP, so the node asks the publisher not to drop any. The cost is that **a
driver that publishes best effort only records nothing** until you set the camera's
`qos.reliability` to match it. The node logs an error naming the line to set
([QoS](#qos) shows it):

```yaml
      wrist:
        qos:
          reliability: "best_effort"
```

`doctor` subscribes with the same profile, so it reports such a camera as having published nothing.
With best effort, a message lost on the way shows as a `frame_num_gap` and costs the rest of its
GOP.

### What is sent

Each chunk is one GOP, from an IDR to the frame before the next: Session Replay decodes a chunk on
its own, from its first frame, and fetches the whole chunk before it shows any frame of it. Every
frame the node sends opens on an access unit delimiter, which the node puts in front of a unit that
has none, and every IDR carries its SPS and PPS, put back from earlier messages when it came
without them. Two settings send less, for a camera whose full stream is more than you need:

- `keep: "keyframes"` sends the IDRs alone, each a chunk of one frame. Its bitrate is the IDRs'
  alone, one picture a keyframe interval.
- `gop_stride: N` sends one GOP in N and drops the others whole: the first GOP of the session, then
  the (N+1)th, and so on. It applies with `keep: "all"` only: `keep: "keyframes"` sends every IDR,
  and a `gop_stride` above 1 beside it is refused at configure rather than ignored.

Frames left out on purpose are counted in `h264_skipped`, not lost.

### Where the camera is

**The camera must be its own optical frame in tf**, published by a static transform or the robot's
URDF: z forward, x right, y down. Its frames are posed and recorded at that frame: the message's
frame id, or `frame` when it is set. Session Replay takes a camera's viewing axis from its frame's
name, an optical frame looking along +z and any other along +x, so the node warns once when the
frame's name does not contain `optical`. A frame with no frame id, and no `frame` set, has no pose
and is dropped as `no_pose`.

**Each message's stamp must be the frame's capture time, on the clock tf uses.** The frame is
posed at that stamp. Frames are held for tf, in order, for up to `tf_wait_s` (0.2 s by default, at
most 1 s) for the pose at their stamp, which covers a chain published a little after the camera.
A frame tf still cannot pose then is recorded with the newest pose tf has for its frame, as long as
that pose is at most `max_pose_age_s` old (0.5 s by default, at most 10; 0 takes no newest pose).
The age is the frame's arrival at the node less the stamp of that newest transform, both on the
node's ROS clock, and never less than 0; a chain of static transforms is never old. A frame whose
newest pose is older is dropped as `stale_pose`, and one tf has no pose for at all as `no_pose`;
the rest of its GOP is dropped with it. The series `h264_pose_waited`, `h264_pose_newest` and
`h264_pose_age_ms_max` say which rule posed a camera's frames and how old the newest poses were.

At most `max(8, ceil(2 x rate_hz x tf_wait_s) + 2)` frames are held at once: 14 at 30 Hz and the
default wait. When one more arrives, the oldest is given up on at once, by the newest-pose rule. So
a camera that publishes well above its `rate_hz` loses the end of its wait, which is one more
reason to set `rate_hz` to the real rate.

**A robot whose tf lags behind its camera** loses frames to `stale_pose`. A camera on an arm is
posed through the arm's joint states, and an arm driver that publishes them late, or in bursts,
leaves tf's newest pose of the camera older than the 0.5 s default. On one real arm station the
wrist camera's newest pose was 0.8 to 1.5 s old while the arm moved under teleoperation. There,
set `max_pose_age_s` to about 2: each such frame is then recorded with tf's newest pose, up to
that old, where the camera was at its last transform rather than when it took the frame, instead
of being dropped with its GOP. Raising
`tf_wait_s` towards 1 s instead poses more frames at their own stamp, at the cost of holding every
frame that long, and of a larger hold. Fixing the lag at its source is better than either: read
`h264_pose_age_ms_max` and `h264_frames_lost.stale_pose` after a session to see how large it is.

At the start of a session nothing is posed until the pose timeline has decided its reference frame
(see [pose](pose.md)), and an h264 camera's frames before then are counted in
`h264_waiting_for_pose`, not lost; a fault in that time is counted in `refused` only. The parameter
sets it saw meanwhile are kept, and sending begins at the next keyframe. When a session ends,
frames still held for their pose are posed if tf can, and counted otherwise.

### What the stream must be

The node checks each of these on every message, with the reason it counts a break under:

- **One Annex B access unit per message.** `format` is `h264`, or an FFMPEGPacket's `encoding` names
  the H.264 codec (`format`). `data` opens on a start code: length-prefixed (avcC) framing is not
  taken (`not_annex_b`). It holds exactly one picture, and an access unit delimiter, if any, comes
  first (`not_one_access_unit`).
- **Closed GOPs, each opening on an IDR, and no B-frames.** The chunks carry frames in decode order
  with no presentation order. A B slice (`b_slice`) stops the camera for the rest of the session,
  since a stream with B-frames has them in every GOP.
- **Constrained Baseline, Baseline, Main or High profile, 8-bit 4:2:0, level at most 5.1**
  (`unsupported_profile`). An SPS or PPS that cannot be read is `unreadable_parameter_sets`.
- **The SPS and PPS either on every IDR or sent earlier in the stream.** The node keeps the last
  ones it saw, across sessions, and puts them in front of an IDR that lacks them, so every chunk
  carries its own. An IDR before any is dropped (`waiting_for_parameter_sets`). A camera that sends
  them once, at its own start, before the node subscribed, is never taken: make its encoder repeat
  them on every IDR.
- **Changes at an IDR only.** A new size, profile or bitrate starts at an IDR, with its own SPS and
  PPS, and a new chunk with it; chunks of different sizes in one session are fine. A change inside
  a GOP is a fault (`parameter_sets_changed`).
- **No lost frames.** `frame_num` must follow from the previous reference frame (`frame_num_gap`),
  which catches a frame lost before it reached the node.
- **Stamps are capture times, on tf's clock, and do not go backwards inside a GOP**
  (`backward_stamp`).
- **An FFMPEGPacket's keyframe flag says what its bytes say**, and its `pts` does not go back
  inside a GOP (`packet_disagrees`).
- **A GOP fits a chunk: at most 8 MiB, its IDR at most 9 MiB** (`session_refused`). A GOP that
  passes 8 MiB is cut there: its frames so far go out as a chunk that still decodes, and the rest
  is dropped, logged with the bitrate it implies.

Frames before the session's first IDR are not a fault: they are counted in
`h264_waiting_for_keyframe`.

### When a stream breaks the contract

A message that breaks the contract is dropped together with the rest of its GOP, and sending
resumes at the next IDR that passes: a GOP is never sent with a hole in it. Nothing is lost
silently. For each reason, the node:

- **warns once a session**, naming the camera, the topic, what it found and the series it counts in,
  for example, from the capture tier's test of a missing frame:

  ```text
  [WARN] [1796763300.843094716] [cognitive3d]: camera 'frame_num_gap' (h264) on /refusal/frame_num_gap/video: frame_num went from 3 to 5: a frame was lost before it reached this node. That frame and the rest of its GOP are dropped, and sending resumes at the next good keyframe; counted in c3d.camera.frame_num_gap.h264_frames_lost.frame_num_gap
  ```

- **counts** the frames and the GOPs it cost in `c3d.camera.<name>.h264_frames_lost.<reason>` and
  `c3d.camera.<name>.h264_gops_broken.<reason>`, beside their totals `h264_frames_lost`,
  `h264_gops_broken` and `h264_faults`, and the message in `refused`;
- **drops to the next good IDR**, counting the frames in between in `h264_dropped_to_keyframe` and
  under the reason that broke their GOP.

A B slice is the one exception to recovering: the camera records nothing more that session, and
says so, because the next GOP would have B-frames too. A new session tries the stream again.

| Reason | What breaks it |
|---|---|
| `format` | A CompressedVideo or CompressedImage whose `format` is not `h264`; an FFMPEGPacket whose `encoding` names another codec |
| `not_annex_b` | `data` that does not open on a start code: length-prefixed (avcC) framing |
| `not_one_access_unit` | No picture, more than one, a slice header that cannot be read, or an access unit delimiter past the start |
| `unreadable_parameter_sets` | An SPS or PPS that cannot be read; an SPS that gives a width or height of 0 or over 65535; or an SPS and PPS that no avcC record can be built from |
| `unsupported_profile` | A profile, chroma format, bit depth or level outside the contract, such as High 10, 4:2:2 or level 5.2 |
| `waiting_for_parameter_sets` | An IDR whose SPS or PPS neither it nor any earlier message carried |
| `parameter_sets_changed` | A frame inside a GOP carrying, or referring to, parameter sets unlike its IDR's |
| `b_slice` | A B slice: the camera stops for the session |
| `frame_num_gap` | A reference frame missing before the node: lost by the driver, the network or a best-effort queue |
| `backward_stamp` | A stamp earlier than the frame before it in the GOP |
| `packet_disagrees` | An FFMPEGPacket flagged a keyframe without an IDR (an open-GOP I-frame or intra-refresh point), an IDR not flagged, or a `pts` that goes back |
| `session_refused` | A GOP past 8 MiB, or an IDR past 9 MiB |
| `no_pose` | No frame id, or a frame tf has no pose for |
| `stale_pose` | tf's newest pose of the frame older than `max_pose_age_s` |
| `lost_before_session` | Lost between arrival and the session for a reason the node could not name; it should not happen |

`doctor` checks the same contract on a sample of the topic before a session, item by item, so a
stream that breaks it is FATAL there first, with one exception. IDRs whose SPS and PPS no message
in the sample carried are a note, not a failure: no sample can tell a camera that sent them once,
before `doctor` subscribed, from one that never sends them. The note says how to find out
([doctor and verification](doctor-and-verification.md)).

### What is not supported

These streams are outside the contract, and each is refused with its reason rather than recorded:

- **B-frames**, at any setting: the camera stops at the first B slice. Turn them off at the
  encoder (`bframes=0`, or a Baseline or Constrained Baseline profile).
- **Open GOPs and intra refresh.** A chunk can begin only at an IDR. A stream that recovers at
  I-frames that are not IDRs, or by refreshing a band of each picture, has nowhere else to begin
  one: between its IDRs, a GOP has to fit 8 MiB, and with no IDR after its first, nothing is sent
  once that GOP passes the cap. Set the encoder to send IDRs at a fixed interval.
- **H.265** and every codec but H.264: refused as `format`.
- **Length-prefixed (avcC or MP4-style) framing**: refused as `not_annex_b`.
- **Parameter sets sent only out of band**, in extradata, a separate topic or a CameraInfo: every
  IDR waits for parameter sets that never come.
- **High 10, 4:2:2, 4:4:4, and levels above 5.1**: refused as `unsupported_profile`.
- **Transcoding.** The node never decodes, scales or re-encodes an h264 camera's stream. To record
  a smaller picture or a lower bitrate, set the camera's encoder, or record its raw or JPEG topic in
  mode `video`, which encodes with x264 to `max_width_px` and `crf`.

### What the stream costs

The node caps no camera's size or bitrate: uploads are charged by usage, and the node says what
each camera costs instead, at start-up and in `doctor`. Once a session's stream has closed two
GOPs, the node logs one line with what it measured, from the session's first message and before
`keep` or `gop_stride` leave anything out: the size, profile and level, the frame rate, the keyframe
interval, the bitrate and the chunk sizes. It logs it after a minute with whatever it has, marked
`PROVISIONAL`, when two GOPs take longer. From the capture tier's 848 x 480 test stream:

```text
camera 'wrist' (h264) on /capture/camera0/color/video, as published at the start of this session: 848x480 High 3.1, 30 fps, a keyframe every 30 frames (1.0 s), 0.55 Mbit/s (4.1 MB a minute), chunks of 0.068 MB median and 0.070 MB max; over 2 complete GOPs. Uploads are charged by these bytes; doctor reports the same in full
```

`doctor` samples the topic for up to 15 seconds and reports the same figures, the contract item by
item, and how long the spool holds the camera's video offline (see
[doctor and verification](doctor-and-verification.md)). From the same test run, for a 1080p camera
with a keyframe every 4.5 seconds:

```text
  [note] camera/scene                             /capture/camera1/color/video [foxglove_msgs/msg/CompressedVideo] qos=reliable/volatile/keep_last(60) frame=camera1_color_optical_frame, h264 sent as published, sampled for up to 15 s:
         scene: 1920x1080 High 4.0, 6.6 fps by stamp, 6.6 by arrival, keyframe every 30 frames (4.5 s)
           0.27 Mbit/s mean, 0.29 Mbit/s in the largest GOP; 2.1 MB a minute; offline, a 1024 MiB spool keeps the last 391 min of this camera alone
           chunks (one GOP each) 0.16 MB median, 0.16 MB max: a cold seek in Session Replay waits about 0.083 s, 0.087 s for the largest, at 15 Mbit/s
           contract: passes; parameter sets on every IDR; no B-frames
           warning: keyframes up to 4.5 s apart (over ~2.0 s; mean 4.5 s over 2 complete GOPs): each chunk is that long, and a seek waits for its whole chunk
           warning: advice for HD (1920x1080): a keyframe interval of about 1.0 s (7 frames at 6.6 fps) keeps chunks small and seeks quick in Session Replay
           sampled 76 frames over 11 s, 2 complete GOPs
         -> the stream is taken as it is: these are what it costs. Session Replay downloads a whole chunk, one keyframe interval, before it shows any frame of it, so for HD set the camera's keyframe interval to about 1 s. See "What the stream costs" in docs/camera-and-lidar.md.
```

Both warn, and never refuse, when a stream will be slow to watch. Session Replay downloads a whole
chunk, one GOP, before it shows any frame of it, so a chunk of `N` megabytes costs a cold seek
about `8 x N / 15` seconds on a 15 Mbit/s line, and playback freezes at a chunk boundary when the
next chunk takes longer to download than the ~0.8 s ahead Session Replay fetches it. They warn when
a chunk is over about 2 MB or keyframes are more than about 2 seconds apart, and advise **a
keyframe about every second for a high-definition stream** (1280 pixels or more on its longer
side) whose keyframes are more than 1.5 seconds apart. At 12 Mbit/s, a keyframe a second makes
chunks of 1.5 MB, which seek in about a second; a keyframe every 4.5 s makes chunks of 6.8 MB,
which took 3.5 to 6 seconds to seek in a measurement on such a line. Set the keyframe interval at
the camera (its GOP size, or "keyframe interval", in frames: the frame rate for one second).

### When the robot is offline

Chunks wait in the spool on the robot's disk while there is no network, and upload when it returns.
The spool is shared by every stream and capped by `spool_max_mb` (1 GiB by default). At the cap it
evicts camera, stills and lidar chunks first, oldest first, before any pose, gaze, sensor or event
data ([the size cap](sessions.md#the-size-cap)). A new camera chunk evicts older camera and lidar
chunks, never poses or events, so an offline robot keeps its most recent video and the spatial
timeline it belongs to, and the poses and events of a long outage slowly take room from the video.
A camera chunk takes about a third more on disk than its bytes, because it is stored as base64: a
1 GiB spool holds the last 18 minutes or so of a 6 Mbit/s camera alone, and every camera and lidar
shares those minutes. `doctor` gives the figure for your cameras. Evicted video never uploads; it
is counted in `c3d.chunks_evicted`. Size `spool_max_mb` for the longest time the robot runs offline.

### The series

Every count is for the session so far, under `c3d.camera.<name>.`:

| Series | What it counts |
|---|---|
| `h264_forwarded` | Access units that passed the checks. Each reached the session (`frames`) or was lost after the checks (`h264_lost_after_gate`). |
| `h264_skipped` | Left out on purpose by `keep` or `gop_stride`. |
| `h264_waiting_for_keyframe` | Before the session's first IDR. |
| `h264_waiting_for_pose` | Before the session's pose timeline decided its reference frame. |
| `h264_dropped_to_keyframe` | Dropped because their GOP had broken earlier. |
| `h264_lost_after_gate` | Passed the checks, then never reached the session: no pose, a stale pose, the session refused it, or lost on the way for a reason the node could not name (`lost_before_session`); and the frames of the same GOP already past the checks when it lost one of those. |
| `h264_parameter_sets_inserted` | IDRs sent with an SPS or PPS put back from an earlier message. |
| `h264_parameter_set_changes` | IDRs whose SPS or PPS differ from the previous GOP's, as a change of size or profile makes them. A bitrate that changes under the same parameter sets is not counted. |
| `h264_faults` | Faults of every reason. |
| `h264_frames_lost`, `h264_gops_broken` | Frames and GOPs lost, every reason together; and by reason, as `h264_frames_lost.<reason>` and `h264_gops_broken.<reason>`, each once it is not 0. |
| `h264_pose_waited` | Frames held for tf, then posed at their own stamp. |
| `h264_pose_newest` | Frames recorded with tf's newest pose, at most `max_pose_age_s` old. |
| `h264_pose_age_ms_max`, `h264_pose_age_ms_mean` | How old those newest poses were, over the last report period. |

The reasons are those of [When a stream breaks the contract](#when-a-stream-breaks-the-contract).
Each count is recorded every report period and once more as the session ends, after the frames
still held for their pose are posed or counted, so at a session's last sample `h264_forwarded` is
`frames` plus `h264_lost_after_gate`.

### Moving from the experimental build

A station that ran the experimental build before this mode changes its params file:

- `mode: "experimental_h264_passthrough"` is `mode: "h264"`.
- `experimental_passthrough_keep` is `keep`, and `experimental_passthrough_gop_stride` is
  `gop_stride`.
- `experimental_offset` is gone. Publish the camera's optical frame in tf instead, for example
  `ros2 run tf2_ros static_transform_publisher --frame-id wrist3_Link --child-frame-id
  camera0_color_optical_frame --x ... --qw ...` with the offset's numbers, and set `frame` to it if
  the messages' `frame_id` is not that frame.
- `experimental_pose_fallback` is gone: `tf_wait_s` and `max_pose_age_s` say how long a frame waits
  for tf and how old a pose it takes after that.
- The series `experimental_passthrough_*` and `experimental_pose_*` are `h264_*`.
- The QoS lines the experimental build needed can go: the mode's default is reliable and deep.
- The robot needs the message package installed at runtime, `ros-$ROS_DISTRO-foxglove-msgs` for a
  CompressedVideo topic: the SDK no longer builds against it.
- A station whose arm's tf lags its cameras sets `max_pose_age_s` to about 2, as in [Where the
  camera is](#where-the-camera-is): under the experimental build such frames took the newest pose
  whatever its age, and under the 0.5 s default they would be dropped with their GOPs.

Configure refuses each old key by name and says what replaced it.

## Record a lidar

Name each lidar in `lidars` and give it a topic, with the same naming rule as a camera:

```yaml
/**:
  ros__parameters:
    lidars: ["scan", "depth"]
    lidar:
      scan:
        topic: "/scan"
        rate_hz: 30.0
      depth:
        topic: "/oakd/rgb/preview/depth/points"
        rate_hz: 1.0
        pointcloud:
          voxel_leaf_m: 0.05
          position: "int16_mm"
          color: "rgb565"
```

The topic's type must be `sensor_msgs/msg/LaserScan` or `sensor_msgs/msg/PointCloud2`.

**A `LaserScan`** is stored in blocks of 3 seconds of scans. Each range becomes a 16-bit code, in
millimeters when the sensor's `range_max` is 65 meters or less and in centimeters otherwise, with
codes of their own for `+inf`, `-inf` and NaN, so a sensor's no-return survives. A block's header
holds the geometry every scan in it shares, and every scan keeps its own `time_increment` and
`scan_time` on its entry, because drivers such as RPLIDAR's change them on every sweep. The block is
then delta coded within each scan, byte shuffled and compressed with zstd. A scan with different
geometry or a different number of rays starts a new block. Intensities are stored only with
`lidar.<name>.intensities: true`, as 16-bit values in the same layout, which doubles the size of a
scan. Each is the driver's value rounded to a whole number from 0 to 65,535 and is not scaled, so
a driver that publishes intensities as fractions from 0 to 1 stores only 0 and 1. A scan with no ranges is skipped. One with more than 65,535 rays is refused and counted in the
lidar's `refused`.

**A `PointCloud2`** is read, converted to the scene's axes and encoded. The node reads clouds that
are little-endian, with `x`, `y` and `z` as `FLOAT32`; color from an `rgb` or `rgba` field
(`FLOAT32` or `UINT32`, packed `0x00RRGGBB`) or from `r`, `g` and `b` (`UINT8`); and intensity from
an `intensity` field (`FLOAT32`, `UINT8` or `UINT16`). Then:

- Points with a non-finite coordinate are dropped.
- With `pointcloud.voxel_leaf_m` above 0 (default 0.05 meters), the points in each cube of that
  size are averaged into one. `0` keeps every point.
- A cloud with more than `pointcloud.max_points` points after downsampling (default 100000) is
  dropped whole and counted in `dropped_oversize`. It is never cut short.
- `pointcloud.position` is `int16_mm` (the default) or `float32`. `int16_mm` stores millimeters and
  reaches 32.767 meters from the sensor on each axis; a point further out is dropped and counted in
  `dropped_range`. For a long-range outdoor lidar, use `float32`, which costs about three times as
  much.
- `pointcloud.color` is `none` (the default), `rgb565`, `rgb332` or `rgb888`. A cloud with no color
  field is stored without color whatever this says, and the node warns once per session, naming the
  lidar and the color it asked for. `c3d.ros.lidar.<name>.pointcloud.color` still records the
  request.
- `pointcloud.intensity` is `none` (the default) or `uint8`. A `FLOAT32` intensity whose values are
  all 1.0 or less is scaled to 0 to 255; any other intensity is clamped to 0 to 255, so a 16-bit
  or wide-range intensity saturates at 255.
- `pointcloud.zstd_level` (default 3) compresses the result; `0` stores it uncompressed.

With `int16_mm` positions and a `zstd_level` above 0, each position plane is delta coded and byte
shuffled before zstd, which leaves about two thirds of the bytes of the plain planar block. Clouds are packed into objects:
an object closes at 2 MiB or 5 seconds of clouds, whichever comes first, and a cloud larger than
2 MiB is an object of its own, at most 8 MiB because `max_points` is bounded to that. `float32` positions are compressed without the delta.

A cloud the node cannot read, such as a big-endian one or one whose `x`, `y` and `z` are not
`FLOAT32`, is refused and counted in `refused`, with one warning naming the reason.

A lidar entry and an allowlist entry are independent. Listing `/scan` in `topics` records summary
series such as the nearest and mean range ([Recording](recording.md)); a `lidars` entry records the
scans themselves. Image and point-cloud topics belong in `cameras` and `lidars`: the allowlist
refuses those types.

## How often frames are recorded

`rate_hz` is the most records per second a sensor stores: 30 for a camera or a lidar unless you
set it. The limit runs on the time each message arrives at the node, never on its header
stamp. A source publishing at exactly `rate_hz` is recorded in full, a faster one is held to
`rate_hz`, and a pause in the source does not let a burst through afterwards. A driver that leaves
stamps at zero, two publishers on one topic, or a simulator reset neither stops nor opens the
limit.

Under `sim_time_on_wire`, the limit runs on the session's simulated clock, so `rate_hz` counts per
simulated second; see [Sessions](sessions.md).

A camera in stills mode is limited the same way by `still_rate_hz`, 1 unless you set it. A camera
in mode `h264` is not limited at all, since a dropped frame would break the rest of its GOP: its
`rate_hz` should be the rate it publishes at ([H.264 from the camera](#h264-from-the-camera)).

A message the limit drops costs a deserialization, not an encode. Nothing else limits these streams
on the way to the platform: the configuration is the limit, so size it as described in
[What it costs](#what-it-costs).

## Poses and frames

Every frame and scan carries the pose of a tf frame in the session's reference frame, at the
message's header stamp, with `pose_convention` applied. It is the same reference frame the pose
timeline uses, including its fallback; [Coordinates](coordinates.md) describes both. The tf frame is
`camera.<name>.frame` or `lidar.<name>.frame` when set, and otherwise the message's
`header.frame_id`.

A record whose transform has not arrived yet, as with a driver that stamps its frames as it
publishes them, is held for up to 0.2 seconds and posed at its own stamp when the transform arrives.
The 0.2 seconds are the node's ROS time, the clock tf runs on, so under `use_sim_time` they are
simulated seconds, however slowly the simulation runs. A record still without a pose then is
dropped and counted in `pose_failures`, because a frame with no place in the scene cannot be drawn.
So is every record while the pose timeline is still waiting for its preferred reference frame. A
sensor whose frame never resolves therefore records nothing while the run looks configured;
`doctor` checks each configured sensor's frame before a session opens
([doctor and verification](doctor-and-verification.md)).

A camera in mode `h264` has rules of its own, because losing one frame costs the rest of its GOP.
It waits `camera.<name>.tf_wait_s` for tf, not 0.2 seconds; a frame still without a pose at its
stamp then can take tf's newest pose of its frame, at most `camera.<name>.max_pose_age_s` old; and
a frame that cannot be posed is counted as `no_pose` or `stale_pose` under
`c3d.camera.<name>.h264_frames_lost`, with the rest of its GOP. Its frames from before the pose
timeline has decided its reference frame are counted in `h264_waiting_for_pose`, not as pose
failures. See [Where the camera is](#where-the-camera-is).

A message whose header stamp is zero is placed at the time it arrived and posed at the latest
transform, and the node warns once. A message with an empty `header.frame_id` and no configured
frame is not recorded, and the node warns once.

### A point cloud whose header names the wrong frame

> [!WARNING]
> A `PointCloud2`'s header can name a frame its points are not in. The node poses the cloud against
> the named frame, and the stored cloud lies on its side. Every point is present and nothing
> reports it.

Gazebo's `rgbd_camera` sensor does this: it writes its optical frame into the cloud's header and
leaves the points in the frame the sensor is attached to. Set `lidar.<name>.frame` to the link the
sensor is attached to:

```yaml
lidar:
  depth:
    topic: "/oakd/rgb/preview/depth/points"
    frame: "oakd_rgb_camera_frame"    # the header says oakd_rgb_camera_optical_frame
```

`doctor` samples one cloud from each `PointCloud2` lidar whose frame ends in `_optical_frame` or
`_optical`, and warns when its points have depth along +X, as a body frame does, instead of +Z, as
an optical frame does. A real depth camera that publishes its points in its optical frame needs no
override, so keep this one in the simulation's parameter file.

### A laser scan's pose is the scan plane's

A camera frame and a point cloud carry the sensor's own rotation, carried into the scene's axes. A
`LaserScan` is different: its rays are stored unconverted, so its pose carries the rotation of the
scan plane instead. A `LaserScan` and a camera on the same tf frame at the same instant therefore
have the same position and, under `unity` and `gltf_authored`, different rotations. Under `rep103`
the two rotations are the same.

| record | its rotation is | so a stored point lands at |
| -- | -- | -- |
| camera frame | the sensor's rotation in scene axes | (a frame stores no points) |
| point cloud | the sensor's rotation in scene axes | `rotate(q, p) + position`, where `p` is a stored point, already in scene axes |
| `LaserScan` | the scan plane's rotation | `rotate(q, (r cos t, r sin t, 0)) + position`, where `r` is a range and `t` its angle |

A reader that applies the point cloud rule to a scan draws the scan turned out of place.
[Data format](data-format.md#reading-a-sensor-pose) gives both rules in full.

## QoS

When the node subscribes to a camera or lidar topic, it reads the publishers' QoS and requests a
profile they can all serve: reliable only if every publisher offers reliable, transient-local only
if every publisher offers it, and a depth of at least 10. A topic with no publisher yet is requested
best-effort and volatile, which connects to any publisher.

A camera accepts an override, under `camera.<name>.qos`: `reliability` (`reliable` or
`best_effort`), `durability` (`volatile` or `transient_local`), `history` (`keep_last` or
`keep_all`) and `depth` (1 or more, or `-1` to follow the publishers). Any other value refuses
configure, naming the parameter; a `depth` of 0 is refused too. A lidar takes no override.

When a publisher and the node's subscription are incompatible, no data arrives from that publisher,
and the node logs an error naming the policy and, for a camera, the override that matches the
publisher:

```text
camera:front: QoS incompatibility on /oakd/rgb/preview/image_raw: 3 so far, last on the RELIABILITY_QOS_POLICY. No data arrives from an incompatible publisher until the profiles match; a compatible publisher on the same topic still delivers. Set camera.front.qos.reliability: best_effort to match a best-effort publisher.
```

For a lidar, the error asks you to compare the publisher's profile, from
`ros2 topic info --verbose <topic>`, with the node's.

A camera in mode `h264` does not follow its publishers: unset, its `qos` is reliable, keep-last
and at least 60 deep, so a driver that publishes best effort only records nothing until its
`qos.reliability` is `best_effort` ([the subscription](#the-subscription)).

## What it costs

### Bandwidth

What a stream costs is the bytes of what it stores each second, and that depends on resolution,
settings and what the sensor sees. These sizes were measured on recorded footage from a robot, a
Kinect on a wheeled robot and a car, and on lidar recordings from an RPLIDAR, a Velodyne and a
simulated TurtleBot 4 in Gazebo:

| record | stored size |
| -- | -- |
| camera chunk, 3 seconds at 640 wide, `ultrafast`, `crf: 28` | 225 to 280 KB median on every source measured; at most 319 KB at 15 frames a second on a robot, 437 KB at 10 on a car, 645 KB at 22 on the wheeled robot's Kinect |
| a camera over 10 minutes, the same settings | 44 MB for a robot driving at 15 frames a second, 68 MB for the indoor footage at 22 |
| `LaserScan` block, 3 seconds | 18 KB median for 720 rays at 10 Hz; 36 KB median, 45 KB at most, for 640 rays at 30 Hz; 57 to 59 KB when the ranges carry 2 centimeters of noise |
| depth point cloud, 0.05 meter voxels, `int16_mm`, no color | 60 KB median and 90 KB at most per cloud for the simulated TurtleBot 4; 270 KB median per cloud for a Velodyne scan of a street |
| point cloud object | closes at 2 MiB: about 1 second of the TurtleBot 4's clouds, 30 clouds at 30 Hz; 7 of the Velodyne's. An object of slow or sparse clouds reaches 5 seconds at 1.5 to 1.8 MB |
| the same cloud with `rgb565` color | about 20 percent more, measured on the plain `int16_mm` block |
| the same cloud with `float32` positions | about 3 times as much, measured on the plain `int16_mm` block, and `float32` is not delta coded |

A camera at 640 x 480 therefore stores about 260 to 410 MB per hour at 15 to 22 frames a second, and
more at 30. The same footage as JPEG at quality 80 is 271 to 329 MB per 10 minutes for the robot and
421 MB for the indoor sequence, so a chunk is about 13 to 16 percent of the JPEG bytes. A `LaserScan` block is a sixth to a quarter of what its scans stored one by one. A
point cloud takes about two thirds of the bytes it took without delta coding, for up to 6 percent
more CPU.

`doctor` sizes each configured camera from an estimate, from its resolution, `crf` and `rate_hz`,
and each lidar by encoding one real message with the encoder the run uses and multiplying by
`rate_hz`; both overstate a source slower than `rate_hz`. It warns when all sensors together
exceed 2 MiB per second, as a depth point cloud at 30 Hz can. To record less, lower `rate_hz`,
`max_width_px` or raise `crf`, or raise a point cloud's `voxel_leaf_m`.

### Uplink and disk

Camera and lidar objects go to the spool before they upload, and share its `spool_max_mb` budget
with every other stream. When the spool is full, the oldest camera and lidar data is evicted before
any pose, sensor or event data. When the uplink is slower than the data rate, the spool grows by
the difference for as long as the session lasts. On disk an object takes about a third more than it
uploads, so the default 1 GiB holds about two hours of the camera above with no uplink at all.
[Sessions](sessions.md) describes the spool, recording with uploads paused, and draining it later
over a faster link.

### CPU

Every message published on a configured topic is delivered to the node and deserialized, including
the ones the rate limit drops. A raw high-resolution image topic at 30 Hz is copied into the node
30 times a second. Where your robot publishes a compressed or reduced-resolution topic, record that
one.

The encoder runs in its own process, so a camera's encoding does not delay the node's other work.
For each recorded message, the node's own work is, from cheapest to most expensive:

- a `LaserScan`: held as published until its block closes, then converted to codes, delta coded
  and compressed on the node's worker thread, a few microseconds per scan
- an `Image`, or a `CompressedImage` of any format: converted, scaled and written to the encoder's
  input
- a `PointCloud2`: converted, voxel-downsampled, sorted and compressed

On a Raspberry Pi 5, the `ffmpeg` process alone costs 6 to 7 percent of one core at `ultrafast` and
`crf: 28` for a 640 x 480 camera at 15 frames a second, and 19 percent at `veryfast` and
`crf: 24`. That was measured with the robot's own software running and the SDK not, so the node's
own conversion, scaling and writes to the encoder are not in it.

The node handles its callbacks one at a time, so a slow conversion delays its other work, including
the next pose sample. At the default 30 records a second, a `PointCloud2` is a heavy load for a
small CPU: record a reduced-resolution topic there, or lower the point cloud's size or `rate_hz`.

A record held for its transform, as [Poses and frames](#poses-and-frames) describes, costs the node
no time: the node goes on with its other work and retries the held records every 10 milliseconds,
and whenever the sensor's next record arrives. Once a sensor has 8 records waiting, the oldest is
dropped and counted in `pose_failures`. When a session ends, deactivate and shutdown included, a
camera's frames still held are posed if tf can and counted otherwise; a lidar's records still
held are discarded and not counted.

What the encoder costs the node, and what it loses, is bounded:

- **A stop or a restart blocks the node for at most 1.25 seconds.** That is the time the node
  waits for the encoder to finish what it has accepted, then to be killed and collected. A healthy
  encoder finishes in milliseconds. Stopping several cameras waits once, not once per camera.
- **A wedged encoder is killed without waiting** when the camera is fast enough to show that it has
  refused every frame for a chunk's length, and the node starts a new one 5 seconds later. On a camera too
  slow to show the refusals, the wedge is found as a quiet gap and costs 1.25 seconds once and then
  0.5 seconds every 5 seconds, for as long as the cause lasts.
- **The measured envelope is `ultrafast` and `veryfast` at 640 wide on a Pi 5.** A configuration
  that saturates the encoder, such as `veryfast` at 1080p there, drops frames while it runs, counted
  in `dropped_backlog`, and at a stop it may lose up to about 18 frames the encoder had accepted,
  counted in `dropped_at_stop` and said once in the log.
- **A camera that stops publishing keeps up to 3 seconds of frames in memory**, unspooled, until
  its next keyframe or the end of the session. A crash or SIGKILL in that time loses them.

A camera that delivers fewer frames than `rate_hz` makes a chunk of fewer frames, not a chunk
shorter than 3 seconds.

## What gets refused

Configure refuses, naming the parameter:

- a name in `cameras` or `lidars` that is empty, contains `.` or `/`, is longer than 256 bytes,
  or appears twice
- a `camera.<name>.*` or `lidar.<name>.*` key whose name is not in `cameras` or `lidars`, or whose
  field is not one the camera or lidar has, such as `hfov_deg` for `hfov_degrees` or a lidar
  `qos.*` key
- a camera or lidar with no `topic`
- a `rate_hz` of 0 or less
- a negative `camera.<name>.max_width_px`, a `preset` other than `ultrafast` or `veryfast`, a `crf`
  outside 24 to 32, or a `max_bitrate_kbps` that is negative or above 1,000,000
- a `camera.<name>.mode` other than `video`, `stills` or `h264`, a `keep` other than `all` or
  `keyframes`, a `gop_stride` outside 1 to 1,000 or above 1 with `keep: "keyframes"`, a
  `tf_wait_s` outside 0 to 1, a `max_pose_age_s` outside 0 to 10, a `still_rate_hz` of 0 or less
  or above 10, or a `still_jpeg_quality` outside 1 to 100
- a key of the experimental h264 build (`experimental_offset` and the like), saying what replaced
  it
- a `camera.<name>.format` or `camera.<name>.jpeg_quality`, or any of `camera_flush_s`,
  `camera_flush_bytes`, `lidar_flush_s` and `lidar_flush_bytes`: the refusal names each one the
  file sets and says it was removed
- a camera that records video configured while the binary named by `ffmpeg_path` cannot run,
  lists no `libx264` encoder, or cannot encode two frames with a camera's `preset`, `crf` and `max_bitrate_kbps`: the
  refusal names the binary, the camera and what `ffmpeg` said, and says `sudo apt install ffmpeg`
- a `pointcloud.voxel_leaf_m` below 0 or above 65 meters, a `pointcloud.max_points` below 1 or
  above the most points whose worst case encoding stays under 8 MiB, so that one cloud never
  makes an object the platform refuses (about 1.39 million at the defaults), or a
  `pointcloud.zstd_level` outside 0 to 22
- a `pointcloud.position`, `pointcloud.color` or `pointcloud.intensity` that is not one of the values
  above
- a camera `qos` value that is not one of those under [QoS](#qos)

`camera_flush_s`, `camera_flush_bytes`, `lidar_flush_s` and `lidar_flush_bytes` no longer exist: a
chunk, a block or an object closes by its own rule.

Four refusals come later, because they depend on what the robot publishes. Each is logged once per
sensor:

- A topic whose type is not one the sensor takes is refused when the node subscribes, and nothing
  from it is recorded. The node reads the type from the graph when the topic appears, so a camera
  driver that starts after the node is picked up then.
- A frame in a depth or unsupported encoding is refused and counted in `refused`.
- A point cloud the node cannot read is refused and counted in `refused`.
- A `LaserScan` with more than 65,535 rays is refused and counted in `refused`, because a block
  stores the ray count in 16 bits.

A camera in mode `h264` is also refused when its topic's message package is not installed, as the
topic appears on the graph; and each message is checked against the stream contract, as
[When a stream breaks the contract](#when-a-stream-breaks-the-contract) describes.

The platform also validates every camera and lidar upload. It rejects an object whose scene id and
scene version it cannot resolve for your application key, and the object is discarded with every
record in it. Check the scene id, the version number and the project as [Scenes](scenes.md)
describes.

## What the session records

Every session with a camera or lidar configured says which sensors ran and how, as session
properties:

| property | value |
| -- | -- |
| `c3d.ros.cameras`, `c3d.ros.lidars` | The configured names, comma-separated |
| `c3d.ros.camera.<name>.topic` | The camera's topic |
| `c3d.ros.camera.<name>.mode` | `video`, `stills` or `h264` |
| `c3d.ros.camera.<name>.rate_hertz`, `.max_width_pixels` | The camera's settings, defaults included. For a stills camera the rate is its `still_rate_hz`. A camera in mode `h264` records its `max_width_px` too, though nothing of it is resized |
| `c3d.ros.camera.<name>.codec`, `.jpeg_quality` | For a stills camera: `jpeg`, and its `still_jpeg_quality`. It records none of the properties in the next row |
| `c3d.ros.camera.<name>.codec`, `.preset`, `.crf`, `.max_bitrate_kilobits_per_second`, `.chunk_seconds` | How the camera is encoded: `h264`, the preset and `crf` in force, the bitrate cap with 0 for none, and the chunk length in seconds. The last two are the configured values when the session starts, and the ones the encoder runs with once the node chooses others. Each chunk's `encoderSettings` names its own |
| `c3d.ros.camera.<name>.codec`, `.keep`, `.gop_stride`, `.tf_wait_seconds`, `.max_pose_age_seconds`, `.frame` | For an h264 camera: `h264`, and its settings in force. It records none of the encoder's properties |
| `c3d.ros.camera.<name>.hfov_degrees`, `.vfov_degrees` | The field of view parameters, 0 when unset. Each chunk carries its own field of view; see [A camera's field of view](#a-cameras-field-of-view) |
| `c3d.ros.camera.<name>.fov_source` | The source the camera is configured to take its chunks' field of view from: `parameter`, `camera_info`, or `none`. `camera_info` does not say that a CameraInfo arrived: a chunk whose first frame precedes the first one carries none |
| `c3d.ros.camera.<name>.camera_info_topic` | The CameraInfo topic, resolved; empty when switched off |
| `c3d.ros.camera.<name>.width_pixels`, `.height_pixels` | The image size the CameraInfo was calibrated at, its `width` and `height`. A reader rescales the intrinsics to a frame narrower than this, such as one `max_width_pixels` scaled down |
| `c3d.ros.camera.<name>.fx_pixels`, `.fy_pixels`, `.cx_pixels`, `.cy_pixels` | The pinhole intrinsics, `K[0]`, `K[4]`, `K[2]` and `K[5]`, as the CameraInfo gives them: a region of interest is not applied |
| `c3d.ros.camera.<name>.distortion_model`, `.distortion_coefficients` | The CameraInfo's `distortion_model` and `D`, comma-separated at whatever length the driver publishes it. Empty when the driver publishes none |
| `c3d.ros.lidar.<name>.topic`, `.rate_hertz` | The lidar's topic and rate |
| `c3d.ros.lidar.<name>.message_type` | `sensor_msgs/msg/LaserScan` or `sensor_msgs/msg/PointCloud2`, once the topic is subscribed |
| `c3d.ros.lidar.<name>.intensities` | For a `LaserScan`: whether intensities are stored |
| `c3d.ros.lidar.<name>.pointcloud.voxel_leaf_meters`, `.max_points`, `.position`, `.color`, `.intensity`, `.zstd_level` | For a `PointCloud2`: the settings in force |
| `c3d.ros.lidar.<name>.pointcloud.encoding` | For a `PointCloud2`: how its position planes are coded, `planarDeltaShuffleZstd` or `planarZstd` |

A lidar whose topic never appears records neither `message_type` nor the settings that depend on it.

The lens properties are recorded from the latest CameraInfo with usable intrinsics, whether or not
`hfov_degrees` is set. A change during a session rewrites them, so the session holds the lens as of
its last CameraInfo, not one per stretch of the session. A camera whose driver publishes none, or
only zeros or non-finite values, records no lens.

Every 5 seconds, the session also records what each sensor did since the session started, as sensor
series, except where a row says otherwise:

| series | counts |
| -- | -- |
| `c3d.camera.<name>.frames`, `c3d.lidar.<name>.scans` | Frames or stills, and scans or clouds, stored |
| `c3d.camera.<name>.bytes`, `c3d.lidar.<name>.bytes` | Bytes of encoded video, stills, scan or cloud data stored |
| `c3d.camera.<name>.pose_failures`, `c3d.lidar.<name>.pose_failures` | Records dropped because their pose could not be looked up |
| `c3d.camera.<name>.refused`, `c3d.lidar.<name>.refused` | Messages the node would not encode or could not read, and stills the session did not take |
| `c3d.camera.<name>.dropped_backlog` | Frames the encoder could not take: its queue was full, no encoder could start, or the frame came during the 5 seconds after an encoder crashed or was killed, when none is started |
| `c3d.camera.<name>.dropped_at_stop` | Frames the encoder had accepted and could not finish when it was stopped. Counted since the node was configured, not since the session started, because the stop that ends a session comes after that session's last sample |
| `c3d.camera.<name>.dropped_no_session` | Encoded frames that arrived when no session was open. Counted since the node was configured, for the same reason. It reads 0 when the node stops the encoder before it ends a session, as it does on every path |
| `c3d.camera.<name>.encoder_restarts` | Encoders replaced after one died, or after a wedged one was killed |
| `c3d.camera.<name>.gap_restarts` | Encoders replaced after the camera was quiet for a chunk's length or more. A time-lapse camera, slower than a frame every 3 seconds, adds one for every frame, and that means nothing is wrong |
| `c3d.camera.<name>.size_restarts` | Encoders replaced because a chunk reached 8 MiB before its time was up; see [How a camera is encoded](#how-a-camera-is-encoded) |
| `c3d.camera.<name>.rejected_too_large` | Chunks the platform refused as larger than its 10 MiB, which were deleted. Counted since the node was configured. It reads 0 while the 8 MiB rule above holds, and the first one in a session is logged |
| `c3d.camera.<name>.dropped_replay` | Frames a size restart could not encode again, because `replay_max_mb` had no room for them or the replacement encoder could not start |
| `c3d.camera.<name>.backward_stamps`, `c3d.lidar.<name>.backward_stamps` | Frames, scans or clouds whose time is earlier than the one before them, as a simulator's clock, a stamp the clock rule replaced with its arrival, or a clock step makes. Each is stored where it came with its own time, never sorted or clamped |
| `c3d.camera.<name>.h264_*` | An h264 camera's checks and losses by reason, and how its frames were posed: see [The series](#the-series). Recorded once more as the session ends, with the frames still held for their pose counted |
| `c3d.lidar.<name>.dropped_oversize` | Clouds dropped whole for exceeding `max_points` |
| `c3d.lidar.<name>.dropped_range` | Points dropped for being out of `int16_mm` range |

Messages the rate limit drops are not counted. A low frame count with `refused` at zero is the rate
limit doing its job; a rising `refused` is a configuration to fix. A restart after a change of image
size or of the camera's tf frame, after a wall-clock step, at a session's start or at a stop counts in
none of `encoder_restarts`, `gap_restarts` and `size_restarts`.

These counts reach the session only. The report line and `~/diagnostics` carry nothing for a camera
or lidar; see [The report line](sessions.md#the-report-line).
