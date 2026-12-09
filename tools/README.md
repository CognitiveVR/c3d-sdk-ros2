# Development, test and release tools

Three test tiers, in increasing cost. Use the cheapest one that can find the bug you are looking
for. `tools/build_and_test.sh` runs each of them in a container, so a host with no ROS runs the
whole suite; [CONTRIBUTING.md](../CONTRIBUTING.md) covers the selectors and when to run which.

## Unit tests. Every push, in CI

```bash
tools/build_and_test.sh core      # core/ alone, with no ROS in the environment
tools/build_and_test.sh ros       # the ament packages, on Jazzy
tools/build_and_test.sh humble    # core/ and the ament packages, on Humble
```

No ROS graph, no simulator, no network. This is where the coordinate conversion, the wire
conformance, the spool recovery and every translator edge case live. In a sourced ROS workspace,
`colcon test && colcon test-result --verbose` runs the ament half directly.

### The pose encoder and upload queue against conformance vectors. By hand

The pose block encoder (`core/include/c3d/pose.hpp`) and the pose upload queue implement formats
and rules the platform owns. They can be checked against externally supplied conformance vectors,
which are not in this repository, so CI skips the core tests that read them. Set `POSE_VECTORS`
to a directory of them:

```bash
POSE_VECTORS=/path/to/pose-vectors tools/build_and_test.sh core
```

`PoseVectors.*` then encode every stored vector and compare each uncompressed body with the
expected one byte for byte, cut the six `generated/` recipes, and check the tests' own decoder
against `bad/` and `codec_variants/`. `PoseQueueVectors.EveryQueueCasePasses` drives the queue
class alone, on a fake clock, through every `queue/` case. The `PoseBlock*`, `PoseQueue.*` and
`PoseSessionTest.*` tests need no vectors and run everywhere.

An external checker can also drive this encoder through `c3d_pose_encode_vector` (`core/tools/`,
built with the core tests, never installed): one vector's `input.json` on stdin, every block on
stdout as a 4-byte little-endian length and its bytes, exit status 1 with the reason on stderr
when the input is malformed or the encoder refuses it. To build it into a host directory with the
test image:

```bash
IMAGE=$(docker images c3d-sdk-ros2-test --format '{{.Repository}}:{{.Tag}}' | head -n1)
mkdir -p /tmp/c3d-pose
docker run --rm -v "$PWD":/src:ro -v /tmp/c3d-pose:/b "$IMAGE" bash -c \
  'cmake -S /src/core -B /b >/dev/null && cmake --build /b -j"$(nproc)" --target c3d_pose_encode_vector >/dev/null'
```

`POSE_CAPTURE=<dir>` makes `PoseSessionTest.PoseEndToEnd`, which drives two objects through
manifests, re-sends, timer sends, cap sends and `End`, write every body it posted, as
`part_<n>.bin`, and its send log, as `send_log.json`, for an external upload check:

```bash
POSE_CAPTURE=/tmp/c3d-pose-uploads tools/build_and_test.sh core
```

The session writes its send log (`Config::pose_send_log_path`) one JSON line per block part; the
test wraps the lines in a JSON list. The test session's `pose_block_interval_s` is 1 s.

## The Python suites. Every push, in CI

```bash
for suite in tools/test_*.py; do python3 "$suite"; done
```

Standard library only, with no dependency step, so an operator verifying a session never needs a
virtual environment. CI finds the suites by glob, so a new `tools/test_*.py` runs without being
listed anywhere.

## The capture tier. Every PR, in CI

`run_synthetic_integration.sh` stands up the fakes, the node and the stub gateway, drives a
session, and then asserts on what would actually have been transmitted:

- `stub_gateway.py` stands in for `data.cognitive3d.com`. It answers 200 with the
  `cvr-request-time` header the client checks for and writes every payload to
  disk as `<NNNNNN>-<stream>.json`, so a test can assert on the real wire bytes.
  It records `auth_present`, `auth_scheme`, `auth_credential_present` and
  **never the Authorization header's value**: that value is a live API key, and
  a capture directory is something people attach to bug reports.

  A body announced as `application/octet-stream` (the camera and lidar routes)
  lands as **two** files instead: the bytes as `<NNNNNN>-<stream>.bin`, and the
  usual `.json` record beside it naming that file and its size. The dispatch is
  on the content type rather than on the route, because that is what the real
  gateway dispatches on: a JSON body announced as octet-stream is a defect at the
  sender, and this tool should show it rather than hide it by re-reading the URL.
  The body is written and renamed **before** the record that names it, so a
  reader that found a record found a complete body.

  Captures are written to `<name>.partial` and renamed into place, so a reader
  globbing `*-<stream>.json` never sees a half-written file; SIGTERM and SIGINT
  are caught so a capture already in flight finishes its rename rather than
  becoming an orphan. On SIGKILL, or a write error, a `.partial` can still be
  left behind. Treat one as a failure, not as noise: it means a capture is
  missing, and a set that is silently short by one is worse than a corrupt file.
  Covered by `test_stub_gateway.py`.
- `fake_tf_publisher.py` publishes a moving `map`→`odom`→`base_link` chain with a
  deliberate relocalisation jump, and with `--mount-frame` a static tilted sensor
  mount under `map` for the scan-plane passes below.
- `fake_nav_server.py` is a scripted `NavigateToPose` server, plus battery, joint
  and diagnostics publishers with a fault that appears and clears.
- `fake_goal_driver.py` drives goals and cancels one mid-flight.
- `fake_camera_publisher.py`, `fake_pointcloud_publisher.py` and
  `fake_laserscan_publisher.py` feed the two binary streams, each faster than the
  node is configured to take so the rate gate is exercised rather than merely
  satisfied. They publish the awkward cases on purpose: a raw and a JPEG image, a
  scan carrying infinities and NaNs, and a cloud whose drawn positions repeat
  inside one voxel leaf, because a downsample pass that merges nothing cannot be
  shown to have run at all.
- `fake_compressed_video_publisher.py` publishes H.264, one access unit a message, for the four
  `h264` cameras: as `foxglove_msgs/msg/CompressedVideo` for wrist and scene, as
  `ffmpeg_image_transport_msgs/msg/FFMPEGPacket` (3.x's encoding, keyframe flag and pts) for
  packet, and as `sensor_msgs/msg/CompressedImage` with format `h264` for isaac (`--message`).
  `ffmpeg_image_transport_msgs` is a test dependency for this alone. Each stream is High profile,
  a GOP of 30, no B-frames, SPS and PPS before every IDR and no access unit delimiter. It encodes
  a `testsrc` clip with the container's ffmpeg at start-up, so a chunk shows a running frame
  counter, and loops it with wall-clock stamps. Each publishes its camera's optical frame as a
  static transform; the wrist's hangs under a mount that moves in `map`, published 50 ms late and
  silent for 1.2 s in every 6. The tier asserts that each camera's chunks are whole GOPs at the
  published size with no frame missing inside them, that the scene, packet and isaac cameras lose
  nothing, fault nothing and carry their static transforms as their poses, that packet and isaac
  needed no parameter set put back, that the wrist's frames show all three pose rules in its
  `h264_*` series (posed after a wait, posed with the newest pose, dropped as `stale_pose`), that
  every unit the checks passed was recorded or counted lost, and that the node logs the wrist's
  start-up line.
- `fake_h264_refusal_publisher.py` publishes one short stream for each way an h264 camera refuses
  part of a running stream, for the h264 refusals pass below. It cuts them from the libx264
  fixtures in `core/test/fixtures/h264` and logs every message with what the contract says becomes
  of it.
- `synthetic_params.yaml` and `scan_plane_params.yaml` configure the node for the
  session and for the scan-plane passes, and `event_frame_params.yaml` for the event-frame
  pass: events published with a `frame_id` and a `point` at a static frame under `map`, under
  `unity`, whose stored points the tier checks against the transform it published; three
  events that fall back to the robot (a frame that does not resolve, one whose broadcaster stopped
  more than `event_frame_stale_after_s` earlier, and a NaN point) counted in
  `c3d.event_position_fallbacks`; events at a frame broadcast with every stamp 30 seconds
  behind the clock, which still advances and so is placed; and two diagnostics statuses
  `diagnostics_frames` places, one at the static frame and one at a frame that does not resolve,
  which falls back counted.
  `h264_refusal_params.yaml` configures the h264 refusals pass, one camera per refusal.
- `verify_scan_plane.py` is the scan-plane passes' verdict; the section below is
  what it checks.
- `capnp_dump.py` decodes the `.bin` captures into one JSON document on stdout,
  `{"files": [...]}` with an entry per input, so an assertion reads the lot in a
  single `json.load`. It is the **one** tool in `tools/` with a third-party
  dependency: a hand-written packed Cap'n Proto reader does not survive a schema
  change, and the schemas are vendored copies (`core/capnp/README.md`). The
  dependencies are declared inline (PEP 723), so

  ```bash
  uv run tools/capnp_dump.py capture/000012-camera.bin
  ```

  resolves them into a throwaway environment and the interpreter every other tool
  runs on stays clean. Everything that does not need the schemas (the planar
  point decoder, the color decoders, the inverse scan and cloud transforms, the
  NAL unit splitter, the JPEG frame header reader, the name-to-stream rule) is a
  plain function there, and
  `test_capnp_dump.py` covers that half unconditionally and skips the rest when
  `pycapnp` is absent. That is what keeps the standard-library-only CI job
  honest rather than merely green.

  A camera chunk is described with its frames, and each frame carries the
  chunk's camera, tf frame, size and field of view; a scan block with its
  entries, each carrying the block's lidar, tf frame, `angleMin` and
  `angleIncrement`. So a reader that walks frames or scans, as
  `verify_scan_plane.py` does, needs nothing from the object around them.

  `--scan-ranges` adds each scan's decoded ranges, in meters with the three
  sentinels restored as `inf`, `NaN` and `-inf`, and its intensities to the
  document. Off by default because a 640-ray sweep is most of the document and
  almost no assertion needs it; a reader placing a ray does. `--extract-h264 DIR`
  writes each camera chunk's `data` to DIR as `<sessionId>-<cameraId>-<seq>.h264`,
  a raw Annex-B stream that `ffmpeg -f h264 -i` reads as it is.

**Why a fake action server rather than a simulator.** A simulator hands you
`SUCCEEDED` almost every time. An objective translator's bugs live in `ABORTED`,
`CANCELED`, preemption, and goals that vanish from the status array without ever
reaching a terminal state. Those are only reachable by scripting the server, so
this tier is not a poor substitute for a simulator; it is the better tool for
this particular job.

The script is its own container entry point: it resolves the same image
`build_and_test.sh` uses, re-runs itself inside it, and builds the workspace there,
so a host with no ROS runs this tier without installing anything. There is no list
of files to stage anywhere: the repository is mounted read-only and everything is
read from it. It asserts on the decoded payloads itself rather than leaving a
directory for a human to read:

- record counts against the configured rates, and one camera chunk and one scan
  block per 3 seconds of the run;
- every record time inside the run's own window, `seq` running from 0 with none
  missing per camera and per lidar, `formatVersion` 2.0, and the JSON and binary
  streams carrying one `sessionId`;
- each camera's frames continuous across its chunks: their frame `seq` with none
  missing, and no more than twice the gate's worst spacing between one chunk's last
  frame and the next chunk's first;
- every camera chunk opening on a keyframe, its frames' access units tiling its
  `data`, each opening on an access unit delimiter and flagged a keyframe exactly
  when it carries an IDR slice, and the chunk decoding with ffmpeg on its own to
  exactly its frames' worth of pixels; the field of view the parameters or the
  zooming `CameraInfo` set, per chunk;
- every scan decoding to the publisher's ray count, with the rays the publisher
  made `inf` or `NaN` coming back as that, read from `fake_laserscan_publisher.py`'s
  own constants, and every other ray finite, inside the published range and
  smooth from one ray to the next; every intensity the publisher's own for its ray;
- every cloud decoding from its own slice to the point count its entry claims,
  with the points inside the publisher's box.

It runs on Jazzy only.

```bash
tools/build_and_test.sh synthetic                                  # how CI runs it
bash tools/run_synthetic_integration.sh                            # captures die with the container
CAPTURE=/tmp/c3d_capture bash tools/run_synthetic_integration.sh   # keep them
```

With a capture directory kept, the same bytes are readable by hand:

```bash
uv run tools/capnp_dump.py /tmp/c3d_capture/*-camera.bin | head -40
uv run tools/capnp_dump.py --extract-h264 /tmp/c3d_h264 /tmp/c3d_capture/*-camera.bin > /dev/null
ffplay -f h264 "$(ls /tmp/c3d_h264/*.h264 | head -1)"     # one chunk, decoded on its own
uv run tools/capnp_dump.py --extract-stills /tmp/c3d_stills /tmp/c3d_capture/*-cameraStills.bin | head -40
python3 - <<'PY'
import json, glob, collections
c = collections.Counter()
for f in glob.glob('/tmp/c3d_capture/*-events.json'):   # not *events*: that also matches an in-flight .partial
    for r in json.load(open(f))['body'].get('data', []): c[r['name']] += 1
print(c)
PY
```

### The scan-plane passes

The first pass runs `pose_convention: rep103`, where every axis map is the identity, so it cannot
tell the pose a `LaserScan` record carries from the pose a camera frame carries: under `rep103`
they are the same numbers. Under `unity` and `gltf_authored` the position map is a REFLECTION and
they are not: a laserscan's rays reach the wire unconverted, in the sensor's own frame, so its
record carries the scan plane's rotation and a reader rebuilds a ray as
`rotate(pose.q, (r cos t, r sin t, 0)) + pose.position` ([data format](../docs/data-format.md)).

So the tier drives the session twice more, under `gltf_authored` and then `unity`, with the camera
and the laserscan publishing on ONE tf frame: a static `map` → `sensor_mount` from
`fake_tf_publisher.py --mount-frame`, rotated in roll, pitch AND yaw, because a level scan plane
stays level under a rule that is wrong about everything else. Its parent is the reference frame
rather than `base_link` so that the sensor's world pose is the transform that was published and
nothing else; a mount that moved with the robot would be knowable only at each record's own stamp.

`verify_scan_plane.py` then decodes both streams with `capnp_dump.py --scan-ranges` and checks, per
convention:

- the session reports the `pose_convention` the pass claims. Session properties ride the gaze
  stream, so this is read off the wire rather than trusted from the params file;
- every record places the sensor at the mapped mount position;
- the laserscan rotation is not the camera rotation on that same frame, by at least 5 degrees;
- **and the one that matters:** every sampled ray, rebuilt by the reader rule from the record
  alone, lands within 1 mm of where the published transform puts it. The expectation is computed
  from a rotation matrix written out from roll, pitch and yaw and mapped into scene axes by the
  convention's own position map, with no SDK code anywhere in it;
- as a control, that the camera's rotation would have put those same rays meters away, so a pass
  cannot come from the two rules having quietly become the same thing.

Both ends of each ray are built from the range as decoded, so these passes pin the rotation a
record carries and not its ranges: a range decode that is wrong passes them, and the capture
assertions above are what catch it.

This is the only check in the tree on the CALL SITE rather than on the conversion: `colcon test`
pins the rule in `cognitive3d_ros/test/test_media.cpp` and cannot see which rule
`SessionRunner::RecordLaserScan` calls, because the generated Cap'n Proto readers are private to
`core/` and no ament test can decode a payload. Swapping that call for `ScenePose` passes the whole
ament suite and fails here.

`verify_scan_plane.py` refuses `--convention rep103` outright: a pass that cannot tell the two
rules apart would be green for a reason that has nothing to do with the rules.

With `CAPTURE` set, each pass keeps its own `scan_plane_<convention>/` subdirectory of it.

### The h264 refusals pass

A camera in mode `h264` takes a stream it did not encode, so the node has to refuse, with the
reason, whatever part of it breaks the stream contract
([docs](../docs/camera-and-lidar.md#when-a-stream-breaks-the-contract)). The unit tests drive the
gate and the capture without a ROS graph. This pass is the one check that a refusal is visible
where a user looks for it, end to end: in the node's log, in the session's series, and as chunks
that hold none of the broken frames and all of the good ones after them.

`fake_h264_refusal_publisher.py` publishes thirteen cameras side by side, all static under `map`,
one for each way the stream can break once it runs: a `format` other than h264, avcC framing, two
pictures in a message and a delimiter past a message's start, High 10, 4:2:2 and level 5.2, an SPS
that cannot be read, an IDR before any parameter sets, an SPS changed inside a GOP, a missing
frame, a stamp that goes back, a GOP past 8 MiB and an IDR past 9 MiB (padded with filler NAL
units), B-frames, a frame with no frame id and one in a frame tf never has, and an FFMPEGPacket
whose keyframe flag, `pts` or `encoding` disagrees with its bytes. Each is good GOPs, the broken
stretch, then good GOPs again. They start once the node has subscribed to every topic, and take
about 6 seconds at 20 messages a second. The publisher logs each message's stamp and whether the
contract says it is `sent` or `lost`, and with what reason; the assertions then check, camera by
camera, against that log:

- no frame it says is lost is in any chunk, every chunk frame is one it says is sent, and every
  frame it says is sent after the first loss was recorded: the camera starts again at the next
  good IDR, every time. The B-frame camera records nothing after its first B slice;
- `h264_frames_lost.<reason>` and `h264_gops_broken.<reason>` are exactly the frames and the runs
  of frames it says are lost, under those reasons and no others;
- the node warned once of each reason, naming the camera, the series and what it found, and the
  B-frame camera that it records nothing more this session;
- `h264_forwarded` = `frames` + `h264_lost_after_gate`, and `frames` is what reached chunks;
- the IDRs that came without parameter sets were sent with them put back, the GOP past 8 MiB went
  out as a chunk of its first seven frames, and every chunk decodes on its own with ffmpeg.

`stale_pose` is the main pass's, from the wrist camera's lagging mount. `lost_before_session` has
no fixture: it names a loss the node could not attribute, and no stream causes one.

The pass adds about 30 seconds to the tier. With `CAPTURE` set, it keeps its `h264_refusals/`
subdirectory.

## Onboarding tools

A new integration cannot proceed without the output of these two. Both install with the
`cognitive3d_ros` package and run as `ros2 run cognitive3d_ros <tool>`, for example
`ros2 run cognitive3d_ros fetch_application_key.py`; from a checkout they run as shown here.

```bash
# an SDF world -> glTF files to upload as a scene. Needs Gazebo and assimp; no Cognitive3D code.
tools/export_world_gltf.sh my_world /tmp/scene

# your project's application key, read rather than transcribed. Needs an organization key.
uv run tools/fetch_application_key.py                 # masked listing
uv run tools/fetch_application_key.py --env-line      # C3D_APPLICATION_API_KEY=... to append
```

`export_world_gltf.sh` drives Gazebo's own `ColladaWorldExporter` and repairs the COLLADA
`<asset>`/`<up_axis>` block that it builds and never attaches
([gz-common#930](https://github.com/gazebosim/gz-common/issues/930)). That repair is the only
non-obvious step and it is the one that is unit-tested, because it is the one that can be wrong:

```bash
uv run tools/test_collada_zup_repair.py
uv run tools/test_fetch_application_key.py
```

The repair lives in `collada_zup_repair.py` rather than inline in the shell script for exactly that
reason: it can be exercised on a synthetic document, including the case no current exporter
produces (an XML declaration), which is what separates anchoring on `<COLLADA` from anchoring on
the first `>` in the file.

`gltf_bbox.py` reports orientation by walking the node hierarchy, because accessor `min`/`max` are
PRE-transform: assimp puts the Z-up correction on the root node's matrix, so a raw bounding box
calls a correctly repaired scene "on its side". Its upright verdict is a heuristic about
room-shaped geometry and says so: a near-cubic world is reported inconclusive rather than judged.

The two session verifiers, `verify_gaze_contract.py` and `verify_dynamics_level.py`, are
diagnostics that read a stored session back through an unversioned API the dashboard uses, which
may change without notice. [Doctor and verification](../docs/doctor-and-verification.md) covers
when to run them.

## Release tools

- `bump_version.sh <x.y.z>` rewrites every version declaration; `--check <x.y.z>` verifies them.
- `release/build_debs.sh <humble|jazzy> <out-dir>` builds the debs with bloom inside that distro's
  `ros-base` image, and `release/smoke_test.sh` installs them into a fresh one and checks what a
  robot would get. `release/rosdep.yaml` supplies the rosdep keys for this repository's own
  packages.
- `release/changelog_section.sh <x.y.z>` prints that version's CHANGELOG section, which becomes
  the release notes.
- `sync_capnp.sh` refreshes the vendored schemas from the canonical copies, for maintainers who
  have them (`core/capnp/README.md`).

## A note on Python in containers

Several ROS images ship a `python3` that is not the interpreter the `rclpy` C
extension was built for, which makes every Python ROS node die with
`No module named 'rclpy._rclpy_pybind11'`. Check with:

```bash
ls /opt/ros/$ROS_DISTRO/lib/python3.*/site-packages/rclpy/_rclpy_pybind11*.so
```

and match the `cpython-3XX` tag against `python3 --version`.
