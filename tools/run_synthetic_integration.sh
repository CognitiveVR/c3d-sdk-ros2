#!/usr/bin/env bash
# Tier 2: the synthetic integration run, on a host that has no ROS.
#
#   bash tools/run_synthetic_integration.sh
#
# It stands up the fakes, the node and tools/stub_gateway.py, drives a session,
# and then ASSERTS on the bytes that would actually have been transmitted -- the
# JSON streams by reading the captures, and the three binary streams by decoding
# them with tools/capnp_dump.py and every camera chunk again with ffmpeg. The pose
# stream's blocks are decoded down to their joint values.
#
# Then it does it twice more, under the two conventions whose position map is a
# REFLECTION, with a camera and a LaserScan on one tilted mount: that is the only
# place the pose a laserscan record carries is distinguishable from the pose every
# other record carries, and tools/verify_scan_plane.py is what tells them apart.
# The first pass runs rep103, where the two rules coincide and cannot be.
#
# Last, events published with a `frame_id` and a `point`, and diagnostics events `diagnostics_frames`
# places at a frame, under `unity`, checked against the static frame the pass published
# (tools/event_frame_params.yaml), and a publisher built against the 2.0.0 Event, which the node
# must name and count.
#
# The script is its own container entry point: the outer half resolves the same
# image tools/build_and_test.sh uses and re-runs this file inside it with
# `--in-container`. That is why there is no list of files to stage anywhere -- the
# repository is mounted read-only at /src and everything is read from there.
#
# CAPTURE=/some/dir keeps the capture directory afterwards by bind-mounting it;
# without it the captures live and die inside the container.
set -euo pipefail

if [ "${1:-}" != "--in-container" ]; then
  REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
  digest() {
    if command -v shasum >/dev/null 2>&1; then shasum -a 256; else sha256sum; fi
  }
  if [ -z "${IMAGE:-}" ]; then
    # Identical derivation to tools/build_and_test.sh, so the two share one image
    # rather than building a second copy of the same thing.
    IMAGE_INPUTS=("$REPO/docker/Dockerfile.test")
    while IFS= read -r manifest; do IMAGE_INPUTS+=("$manifest"); done < <(
      find "$REPO" -mindepth 2 -maxdepth 2 -name package.xml -not -path '*/.git/*' | sort
    )
    IMAGE="c3d-sdk-ros2-test:$(cat "${IMAGE_INPUTS[@]}" | digest | cut -c1-12)"
  fi
  if [ -n "${REBUILD_IMAGE:-}" ] || ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    echo "=== building $IMAGE (first run takes a few minutes) ==="
    docker build -f "$REPO/docker/Dockerfile.test" -t "$IMAGE" "$REPO"
  fi
  MOUNTS=(-v "$REPO":/src:ro)
  if [ -n "${CAPTURE:-}" ]; then
    mkdir -p "$CAPTURE"
    MOUNTS+=(-v "$CAPTURE":/tmp/c3d_capture)
  fi
  exec docker run --rm "${MOUNTS[@]}" "$IMAGE" \
    bash /src/tools/run_synthetic_integration.sh --in-container
fi

# ---------------------------------------------------------------------------
# Inside the container from here.
# ---------------------------------------------------------------------------
set +u
source /opt/ros/jazzy/setup.bash
set -u

# Its own domain, and LOCALHOST discovery: this run serves /cognitive3d for real,
# and a second one on the same machine would bind the same names.
export ROS_DOMAIN_ID=91
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# The node reads its key from the environment only. A placeholder: the stub records the scheme of
# the Authorization header and never the value.
export C3D_APPLICATION_API_KEY=SYNTHETICTESTKEY

CAPTURE=/tmp/c3d_capture
SPOOL=/tmp/c3d_synth_spool
# The two scan-plane passes share this one, because it is named in their params file.
SCAN_PLANE_SPOOL=/tmp/c3d_scan_plane_spool
LOGS=/tmp/c3d_synth_logs
rm -rf "$SPOOL" "$LOGS"
mkdir -p "$CAPTURE" "$LOGS"
rm -f "$CAPTURE"/*.json "$CAPTURE"/*.bin "$CAPTURE"/*.partial "$CAPTURE"/*.jsonl 2>/dev/null || true

# Each camera chunk's stream, extracted by capnp_dump for ffmpeg to decode on its own.
H264="$LOGS/h264"
# Each camera still's JPEG, extracted the same way.
STILLS="$LOGS/stills"

echo "=== building the workspace ==="
mkdir -p /tmp/ws/src
find /src -mindepth 2 -maxdepth 2 -name package.xml -not -path "*/.git/*" \
  -exec dirname {} \; | xargs -I{} cp -r {} /tmp/ws/src/
cp -r /src/core /src/tools /src/THIRD_PARTY_NOTICES.md /tmp/ws/src/
touch /tmp/ws/src/tools/COLCON_IGNORE
cd /tmp/ws
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release > "$LOGS/build.log" 2>&1 || {
  echo "workspace build failed"; tail -40 "$LOGS/build.log"; exit 1; }

# cognitive3d_ros_msgs as 2.0.0 defined Event, in a workspace of its own, for the event pass's
# publisher built against another version. Fields only: a type hash covers the fields' names and
# types and none of the comments, so these four lines hash exactly as the 2.0.0 package's
# Event.msg does, which the pass checks against the hash 2.0.0 shipped with. Built on /opt/ros
# alone, so nothing of this workspace's 3.0.0 package is in it.
echo "=== building cognitive3d_ros_msgs with the 2.0.0 Event ==="
mkdir -p /tmp/ws_msgs_2_0_0/src/cognitive3d_ros_msgs/msg
cat > /tmp/ws_msgs_2_0_0/src/cognitive3d_ros_msgs/msg/Event.msg <<'MSG'
string name
string properties_json
string dynamic_object_id
builtin_interfaces/Time stamp
MSG
cat > /tmp/ws_msgs_2_0_0/src/cognitive3d_ros_msgs/package.xml <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>cognitive3d_ros_msgs</name>
  <version>2.0.0</version>
  <description>The 2.0.0 Event, for the synthetic tier only.</description>
  <maintainer email="support@cognitive3d.com">Cognitive3D</maintainer>
  <license>LicenseRef-Cognitive3D-SDK</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <depend>builtin_interfaces</depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export><build_type>ament_cmake</build_type></export>
</package>
XML
cat > /tmp/ws_msgs_2_0_0/src/cognitive3d_ros_msgs/CMakeLists.txt <<'CMAKE'
cmake_minimum_required(VERSION 3.16)
project(cognitive3d_ros_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} msg/Event.msg DEPENDENCIES builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
CMAKE
(cd /tmp/ws_msgs_2_0_0 && colcon build > "$LOGS/build_msgs_2_0_0.log" 2>&1) || {
  echo "the 2.0.0 message build failed"; tail -40 "$LOGS/build_msgs_2_0_0.log"; exit 1; }

set +u
source /tmp/ws/install/setup.bash
set -u

PIDS=()
start() {
  local name="$1"; shift
  "$@" > "$LOGS/$name.log" 2>&1 &
  PIDS+=($!)
}
cleanup() {
  for pid in "${PIDS[@]:-}"; do kill "$pid" 2>/dev/null || true; done
  sleep 1
  for pid in "${PIDS[@]:-}"; do kill -9 "$pid" 2>/dev/null || true; done
  PIDS=()
}
trap cleanup EXIT

# The scan-plane passes' sensor mount, in one place: the harness publishes this
# transform and the verifier rebuilds the ray endpoints from it, so a second copy
# anywhere would be a way for the two to agree about the wrong thing. Roll and
# pitch as well as yaw, because a level scan plane stays level under a rule that
# is wrong about everything else.
MOUNT_FRAME=sensor_mount
MOUNT_XYZ=0.35,-0.12,0.47
MOUNT_RPY_DEG=20,35,55

# The camera publisher's rate. The assertions bound the time between two stored frames with it.
CAMERA_PUBLISH_HZ=5.0
# The h264 cameras' publishers' rates, which synthetic_params.yaml gives as each camera's rate_hz.
H264_WRIST_HZ=30.0
H264_SCENE_HZ=6.6
H264_PACKET_HZ=15.0
H264_ISAAC_HZ=10.0
# The GOP both publish, in frames.
H264_GOP=30
# The scene camera's optical frame in map, the reference frame: x,y,z,qx,qy,qz,qw.
H264_SCENE_POSE=1.5,2.0,1.2,0.5,-0.5,0.5,-0.5
# The packet and isaac cameras' optical frames in map: the scene's rotation, elsewhere. Passed as
# --pose=..., since argparse reads a value opening on "-1.0," as an option.
H264_PACKET_POSE=-1.0,0.5,1.4,0.5,-0.5,0.5,-0.5
H264_ISAAC_POSE=0.5,-1.5,0.9,0.5,-0.5,0.5,-0.5

echo "=== starting the stub gateway and the fakes ==="
start stub_gateway python3 /src/tools/stub_gateway.py 8931 "$CAPTURE"
# With a camera on a panning gimbal: a moving joint for the pose stream's rig. And a robot
# description, latched before the node starts, which decorates the rig. The gimbal's two frames
# join 0.4 s and 0.8 s after something starts listening on /tf, which the node does only once it
# is active, so the session starts with a tree that is still filling.
start tf_publisher python3 /src/tools/fake_tf_publisher.py --gimbal --stagger-gimbal-on-listener \
  --robot-description /src/tools/synthetic_robot_description.urdf
start nav_server python3 /src/tools/fake_nav_server.py
# The three the binary streams need. Rates above what the node is configured to
# take, so the rate gate is exercised rather than merely satisfied.
start camera_publisher python3 /src/tools/fake_camera_publisher.py --rate "$CAMERA_PUBLISH_HZ"
start pointcloud_publisher python3 /src/tools/fake_pointcloud_publisher.py --rate 2.0
start laserscan_publisher python3 /src/tools/fake_laserscan_publisher.py --rate 5.0
# Two H.264 streams for the h264 cameras, in the shape of the station's: one access unit a message,
# no AUD, SPS and PPS before every IDR, a GOP of 30, no B-frames. Each encodes its clip before it
# publishes, and publishes its camera's optical frame as a static transform: the wrist's under a
# mount that moves in map and is published late, with a 1.2 s silence every 6 s; the scene's
# straight under map.
start video_publisher_0 python3 /src/tools/fake_compressed_video_publisher.py --camera 0 \
  --size 848x480 --rate "$H264_WRIST_HZ" --kbps 6000 \
  --parent wrist_mount --lagging-parent --pose 0.1,0.0,0.05,-0.5,0.5,-0.5,0.5
start video_publisher_1 python3 /src/tools/fake_compressed_video_publisher.py --camera 1 \
  --size 1920x1080 --rate "$H264_SCENE_HZ" --kbps 3600 --parent map --pose "$H264_SCENE_POSE"
# The same stream shape in the h264 mode's two other message types, each static under map: an
# FFMPEGPacket as ffmpeg_image_transport publishes it, and a CompressedImage of format h264 as
# Isaac ROS's encoder does.
start video_publisher_2 python3 /src/tools/fake_compressed_video_publisher.py --camera 2 \
  --message ffmpeg_packet --size 640x360 --rate "$H264_PACKET_HZ" --kbps 1500 \
  --parent map --pose="$H264_PACKET_POSE"
start video_publisher_3 python3 /src/tools/fake_compressed_video_publisher.py --camera 3 \
  --message compressed_image --size 640x360 --rate "$H264_ISAAC_HZ" --kbps 1000 \
  --parent map --pose="$H264_ISAAC_POSE"
sleep 8
# A fake that died before the node starts shows only as a sensor with nothing recorded, far below;
# its own log says why (a traceback, or argparse's usage error), so it is printed here.
for log in "$LOGS"/*_publisher*.log; do
  if grep -q -e Traceback -e '^usage:' "$log"; then
    echo "--- $(basename "$log") died:"; tail -15 "$log"
  fi
done

# doctor against the same graph, before the node holds its name. Only its field of view lines are
# asserted: the rest of its report is about a gateway and a scene this stub does not model.
echo "=== doctor ==="
timeout 90 /tmp/ws/install/cognitive3d_ros/lib/cognitive3d_ros/doctor \
  --ros-args --params-file /src/tools/synthetic_params.yaml > "$LOGS/doctor.log" 2>&1 || true
grep -e 'field of view' -e 'pose stream' "$LOGS/doctor.log" || echo "(doctor printed no field of view or pose stream line)"

echo "=== starting the node ==="
start node /tmp/ws/install/cognitive3d_ros/lib/cognitive3d_ros/cognitive3d_node \
  --ros-args --params-file /src/tools/synthetic_params.yaml

for _ in $(seq 1 30); do
  if timeout 10 ros2 lifecycle get /cognitive3d >/dev/null 2>&1; then break; fi
  sleep 1
done
echo "--- configure"; timeout 30 ros2 lifecycle set /cognitive3d configure
# The window the records must fall inside. Read AFTER activate and before
# deactivate, so "every time is wall clock" is checked against this run rather
# than against the century.
RUN_START=$(date +%s)
echo "--- activate";  timeout 30 ros2 lifecycle set /cognitive3d activate
sleep 3
echo "--- driving goals"
timeout 45 python3 /src/tools/fake_goal_driver.py > "$LOGS/goal_driver.log" 2>&1 || true
echo "--- recording"; sleep 10
echo "--- deactivate"; timeout 30 ros2 lifecycle set /cognitive3d deactivate
RUN_END=$(date +%s)
sleep 4
cleanup
trap - EXIT
sleep 1

echo
echo "=== assertions ==="
RUN_START="$RUN_START" RUN_END="$RUN_END" CAPTURE="$CAPTURE" LOGS="$LOGS" H264="$H264" \
  STILLS="$STILLS" CAMERA_PUBLISH_HZ="$CAMERA_PUBLISH_HZ" \
  H264_WRIST_HZ="$H264_WRIST_HZ" H264_SCENE_HZ="$H264_SCENE_HZ" H264_GOP="$H264_GOP" \
  H264_SCENE_POSE="$H264_SCENE_POSE" H264_PACKET_HZ="$H264_PACKET_HZ" H264_ISAAC_HZ="$H264_ISAAC_HZ" \
  H264_PACKET_POSE="$H264_PACKET_POSE" H264_ISAAC_POSE="$H264_ISAAC_POSE" python3 - <<'PY'
import glob
import hashlib
import importlib.util
import json
import math
import os
import re
import subprocess
import sys

capture = os.environ['CAPTURE']
run_start = int(os.environ['RUN_START'])
run_end = int(os.environ['RUN_END'])
duration = run_end - run_start
# camera.<name>.rate_hz in synthetic_params.yaml, the same for front and zoom.
CAMERA_RATE_HZ = 2.0
CAMERA_PUBLISH_HZ = float(os.environ['CAMERA_PUBLISH_HZ'])

failures = []


def check(condition, message):
    print(('  ok   ' if condition else '  FAIL ') + message)
    if not condition:
        failures.append(message)


def publisher(name):
    """One of the fakes, imported for its constants and its argparse defaults, so an expectation
    here cannot drift from what was published: the run passes neither a ray count nor a range.
    Importing runs nothing, because each fake spins only under __main__."""
    spec = importlib.util.spec_from_file_location(name, f'/src/tools/{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


camera_files = sorted(glob.glob(os.path.join(capture, '*-camera.bin')))
still_files = sorted(glob.glob(os.path.join(capture, '*-cameraStills.bin')))
lidar_files = sorted(glob.glob(os.path.join(capture, '*-lidar.bin')))
partials = glob.glob(os.path.join(capture, '*.partial'))
# A leftover `.partial` matches no reader's glob, so the capture would be silently
# short by one -- which is worse than a corrupt file, because a wrong aggregate
# still looks measured.
check(not partials, f'no .partial orphans left behind ({len(partials)} found)')
check(bool(camera_files), f'camera chunks captured: {len(camera_files)}')
check(bool(lidar_files), f'lidar blocks captured: {len(lidar_files)}')
check(bool(still_files), f'camera still batches captured: {len(still_files)}')
if not camera_files or not lidar_files or not still_files:
    sys.exit(1)

document = json.loads(subprocess.check_output(
    [sys.executable, '/src/tools/capnp_dump.py', '--scan-ranges',
     '--extract-h264', os.environ['H264'], '--extract-stills', os.environ['STILLS'],
     *camera_files, *lidar_files, *still_files]))
entries = document['files']
still_batches = [e for e in entries if e['stream'] == 'cameraStills']
cameras = [e for e in entries if e['stream'] == 'camera']
lidars = [e for e in entries if e['stream'] == 'lidar']
front = [c for c in cameras if c['cameraId'] == 'front']
zoom = [c for c in cameras if c['cameraId'] == 'zoom']
wrist = [c for c in cameras if c['cameraId'] == 'wrist']
scene = [c for c in cameras if c['cameraId'] == 'scene']
packet = [c for c in cameras if c['cameraId'] == 'packet']
isaac = [c for c in cameras if c['cameraId'] == 'isaac']
scan_blocks = [e for e in lidars if e['sensorId'] == 'scan']
depth_objects = [e for e in lidars if e['sensorId'] == 'depth']
frames = [f for c in cameras for f in c['frames']]
scans = [s for b in scan_blocks for s in b['entries']]
clouds = [c for o in depth_objects for c in o['entries']]


# Rate x duration, with a wide tolerance: the session opens after activate and an
# exact count would be a flaky test rather than a stricter one. So only a gross loss
# shows here; the continuity checks on each camera's frames below are what see one
# lost frame.
def within(count, rate, name):
    expected = rate * duration
    check(0.4 * expected <= count <= 1.2 * expected + 4,
          f'{name}: {count} records for {rate} Hz over {duration}s (expected about {expected:.0f})')


# A chunk and a scan block each span 3 s of real time; the upper bound allows the
# short one that ends the session and one more.
def one_per_three_seconds(count, name):
    check(0.4 * duration / 3 <= count <= duration / 3 + 2,
          f'{name}: {count} over {duration}s, at one per 3 s')


check(len(front) + len(zoom) + len(wrist) + len(scene) + len(packet) + len(isaac) == len(cameras),
      'every chunk carries a configured camera name')
check(len(scan_blocks) + len(depth_objects) == len(lidars),
      'every lidar block carries a configured lidar name')
within(len([f for c in front for f in c['frames']]), CAMERA_RATE_HZ, 'camera front frames')
within(len([f for c in zoom for f in c['frames']]), CAMERA_RATE_HZ, 'camera zoom frames')
within(len(scans), 2.0, 'lidar scan')
within(len(clouds), 1.0, 'lidar depth')
one_per_three_seconds(len(front), 'camera front chunks')
one_per_three_seconds(len(zoom), 'camera zoom chunks')
one_per_three_seconds(len(scan_blocks), 'lidar scan blocks')

# seq counts one sensor's objects from 0, so it is checked per sensor, and a missing
# number is an object lost. Capture order is upload order, and the uploader sends the
# oldest object first.
for name, group in (('camera front', front), ('camera zoom', zoom), ('lidar scan', scan_blocks),
                    ('lidar depth', depth_objects)):
    seqs = [e['seq'] for e in group]
    check(bool(seqs) and seqs == list(range(len(seqs))),
          f'{name} seq runs from 0 with none missing: {seqs}')

# Continuity, frame by frame, across chunk boundaries. Every frame the node poses takes the
# camera's next frame seq whether or not it is stored, so a frame lost anywhere -- dropped as
# backlog, or held by the encoder when a chunk is closed by force -- leaves a gap in seq. A
# frame lost after the last one stored leaves none, so a loss at the session's end does not
# show here.
#
# And in time, which catches a hole no posed frame was taken for. The gate takes the first
# frame at or after its deadline, and its deadline is at most one gate period after the frame
# it took last, so two stored frames are at most 1/rate_hz + 1/publisher rate apart:
# 1/2.0 + 1/5.0 = 0.7 s, here 0.4 or 0.6 s, at a chunk boundary as anywhere else. The bound is
# twice the 0.7 s, which a loss of about three frames in a row at a boundary exceeds and a
# loss of one does not.
boundary_bound = 2 * (1 / CAMERA_RATE_HZ + 1 / CAMERA_PUBLISH_HZ)
for name, group in (('front', front), ('zoom', zoom)):
    chunks = sorted(group, key=lambda c: c['seq'])
    frame_seqs = [f['seq'] for c in chunks for f in c['frames']]
    check(bool(frame_seqs) and frame_seqs == list(range(len(frame_seqs))),
          f'camera {name} frame seq runs from 0 across its chunks with none missing '
          f'({len(frame_seqs)} frames; missing '
          f'{sorted(set(range(max(frame_seqs, default=0) + 1)) - set(frame_seqs))[:8]})')
    gaps = [(b['frames'][0]['time'] - a['frames'][-1]['time']) / 1000.0
            for a, b in zip(chunks, chunks[1:]) if a['frames'] and b['frames']]
    check(bool(gaps) and all(0 < gap <= boundary_bound for gap in gaps),
          f'camera {name}: from each chunk\'s last frame to the next chunk\'s first is at most '
          f'{boundary_bound:.1f} s (largest {max(gaps, default=0.0):.3f} s, '
          f'smallest {min(gaps, default=0.0):.3f} s, over {len(gaps)} boundaries)')

# The four h264 cameras: wrist and scene on CompressedVideo, packet on FFMPEGPacket, isaac on a
# CompressedImage of format h264. Each chunk is one GOP of the published stream, sent as it came:
# the stream's own size, from its IDR with no frame missing inside it and at most H264_GOP frames
# long. The generic chunk checks below (keyframe first, tiling, an AUD on every frame though the
# publisher sent none, decoding on its own) cover them too.
H264_GOP = int(os.environ['H264_GOP'])
for name, group, rate, size, frame_id in (
        ('wrist', wrist, float(os.environ['H264_WRIST_HZ']), (848, 480),
         'camera0_color_optical_frame'),
        ('scene', scene, float(os.environ['H264_SCENE_HZ']), (1920, 1080),
         'camera1_color_optical_frame'),
        ('packet', packet, float(os.environ['H264_PACKET_HZ']), (640, 360),
         'camera2_color_optical_frame'),
        ('isaac', isaac, float(os.environ['H264_ISAAC_HZ']), (640, 360),
         'camera3_color_optical_frame')):
    chunks = sorted(group, key=lambda c: c['seq'])
    check(bool(chunks), f'h264 camera {name}: {len(chunks)} chunks')
    if not chunks:
        continue
    within(len([f for c in chunks for f in c['frames']]), rate, f'h264 camera {name} frames')
    check(all((c['width'], c['height']) == size for c in chunks),
          f'h264 camera {name}: every chunk is the published {size[0]}x{size[1]}')
    check(all(c['frameId'] == frame_id for c in chunks),
          f'h264 camera {name}: every chunk records its own optical frame {frame_id}')
    check([c['seq'] for c in chunks] == list(range(len(chunks))),
          f'h264 camera {name}: chunk seq runs from 0 with none missing')
    lengths = [len(c['frames']) for c in chunks]
    check(all(0 < n <= H264_GOP for n in lengths),
          f'h264 camera {name}: every chunk is at most one GOP of {H264_GOP} frames: {lengths}')
    check(all([f['seq'] for f in c['frames']] ==
              list(range(c['frames'][0]['seq'], c['frames'][0]['seq'] + len(c['frames'])))
              for c in chunks),
          f'h264 camera {name}: no chunk has a frame missing inside it')
    check(all(abs(c['nominalFps'] - rate) < 1e-3 for c in chunks),
          f'h264 camera {name}: nominal rate is rate_hz {rate}')
# The scene, packet and isaac cameras' chains are static, so tf poses every frame at once: none is
# lost, whole GOPs from the session's first keyframe on. Under rep103 the pose each frame carries is
# its optical frame's static transform in map.
for name, group, pose_env in (('scene', scene, 'H264_SCENE_POSE'),
                              ('packet', packet, 'H264_PACKET_POSE'),
                              ('isaac', isaac, 'H264_ISAAC_POSE')):
    static_pose = [float(v) for v in os.environ[pose_env].split(',')]
    seqs = [f['seq'] for c in group for f in c['frames']]
    check(bool(seqs) and seqs == list(range(len(seqs))),
          f'h264 camera {name}: {len(seqs)} frames sent from seq 0 with none missing')
    poses = [f['pose'] for c in group for f in c['frames']]
    check(bool(poses) and all(
              all(abs(a - b) < 1e-4 for a, b in zip(pose, static_pose)) for pose in poses),
          f'h264 camera {name}: every frame carries its optical frame\'s static transform in map '
          f'({poses[:1]})')
wrist_positions = {tuple(round(v, 3) for v in f['pose'][:3]) for c in wrist for f in c['frames']}
check(len(wrist_positions) > 1,
      f'h264 camera wrist: its pose follows its moving mount ({len(wrist_positions)} positions)')

# The h264 series, read at their last sample: the one the node records as the session ends, after
# the frames still held for their pose were posed or counted. Each is a count for the session, so
# its largest value is its last.
sensor_series = {}
for path in sorted(glob.glob(os.path.join(capture, '*-sensors.json'))):
    for series in json.load(open(path))['body'].get('data', []):
        sensor_series.setdefault(series['name'], []).extend(v for _, v in series['data'])


def last(name):
    values = sensor_series.get(name)
    return max(values) if values else None


for name in ('wrist', 'scene', 'packet', 'isaac'):
    prefix = f'c3d.camera.{name}.'
    # Not `frames`, which the checks below still read as every camera frame captured.
    forwarded, recorded = last(prefix + 'h264_forwarded'), last(prefix + 'frames')
    lost_after_gate = last(prefix + 'h264_lost_after_gate')
    check(None not in (forwarded, recorded, lost_after_gate) and forwarded > 0 and
          forwarded == recorded + lost_after_gate,
          f'h264 camera {name}: every unit that passed the checks was recorded or counted lost '
          f'after them: forwarded {forwarded} = frames {recorded} + lost after the gate '
          f'{lost_after_gate}')
    reasons = sorted(n[len(prefix + 'h264_frames_lost.'):] for n in sensor_series
                     if n.startswith(prefix + 'h264_frames_lost.'))
    check(set(reasons) <= {'no_pose', 'stale_pose'},
          f'h264 camera {name}: no frame lost to the stream itself, only to its pose: {reasons}')
    check(last(prefix + 'h264_waiting_for_pose') is not None and
          last(prefix + 'h264_pose_age_ms_max') is not None,
          f'h264 camera {name}: records h264_waiting_for_pose and h264_pose_age_ms_max')
for name in ('scene', 'packet', 'isaac'):
    check(last(f'c3d.camera.{name}.h264_frames_lost') == 0 and
          last(f'c3d.camera.{name}.h264_faults') == 0,
          f'h264 camera {name}: nothing lost or faulted (h264_frames_lost '
          f'{last(f"c3d.camera.{name}.h264_frames_lost")}, h264_faults '
          f'{last(f"c3d.camera.{name}.h264_faults")})')
# The FFMPEGPacket camera's keyframe flags and pts agreed with its bytes on every packet, and both
# adapters' streams carried their parameter sets in-band on every IDR, so none was put back.
for name in ('packet', 'isaac'):
    check(last(f'c3d.camera.{name}.h264_parameter_sets_inserted') == 0,
          f'h264 camera {name}: every IDR carried its own SPS and PPS '
          f'({last(f"c3d.camera.{name}.h264_parameter_sets_inserted")} put back)')
# The wrist's mount is late and falls silent: each of the three pose rules shows.
waited = last('c3d.camera.wrist.h264_pose_waited')
newest = last('c3d.camera.wrist.h264_pose_newest')
stale = last('c3d.camera.wrist.h264_frames_lost.stale_pose')
stale_gops = last('c3d.camera.wrist.h264_gops_broken.stale_pose')
age_max = last('c3d.camera.wrist.h264_pose_age_ms_max')
check(waited is not None and waited > 0,
      f'h264 camera wrist: frames waited for tf and were posed at their stamp: {waited}')
check(newest is not None and newest > 0 and age_max is not None and 0 < age_max <= 500.0,
      f'h264 camera wrist: frames took the newest pose, at most max_pose_age_s old: {newest}, '
      f'oldest {age_max} ms')
check(stale is not None and stale > 0 and stale_gops is not None and stale_gops > 0,
      f'h264 camera wrist: frames whose newest pose was too old were dropped as stale_pose, with '
      f'their GOPs: {stale} frames, {stale_gops} GOPs')
with open(os.path.join(os.environ['LOGS'], 'node.log')) as f:
    h264_log = f.read()
check('h264_frames_lost.stale_pose' in h264_log and '.h264_pose_newest' in h264_log,
      'the node says once that the wrist took a newest pose and that it dropped a stale one')
check('experimental' not in h264_log.lower(),
      'the node logs no experimental name')
# Each h264 camera's start-up line: what the node measured of the stream once two GOPs closed.
startup = [line for line in h264_log.splitlines() if 'as published at the start of this session' in line]
for line in startup:
    print('  ' + line[line.find("camera '"):])
check(any("camera 'wrist' (h264) on /capture/camera0/color/video, as published at the start of "
          "this session: 848x480 High" in line and 'over 2 complete GOPs' in line
          for line in startup),
      'the node logs the wrist camera\'s start-up line: its size, rate, keyframes and bitrate')

# A chunk is one closed group of pictures, which is what lets it decode on its own.
check(all(c['frames'] and c['frames'][0]['keyframe'] for c in cameras),
      'every chunk opens on a keyframe')
check(all(c['offsetsTile'] for c in cameras),
      "every chunk's frames are its data, back to back from byte 0 to the last")
check(all(c['keyframesMatchNalTypes'] for c in cameras),
      'every frame flagged keyframe carries an IDR slice, and no other frame does')
check(all(f['startsWithAud'] for f in frames),
      f"every frame's access unit opens on a delimiter ({len(frames)} frames)")
check(all(c['width'] <= 160 for c in front),
      f'every front chunk is at or below max_width_px 160 (widest {max(c["width"] for c in front)})')
# The field of view the parameters set, on every chunk, exactly: both are Float32-exact. The
# camera's sibling CameraInfo, which "front" has too, does not override them.
fovs = sorted({(c['hfovDegrees'], c['vfovDegrees']) for c in front})
check(fovs == [(61.0, 45.5)], f'every front chunk carries its parameters, 61 x 45.5: {fovs}')
# "zoom" has no parameters, so each chunk carries the latest CameraInfo's field of view at its
# first frame, and the publisher's focal length alternates between half the 320 x 240 image's
# width and all of it. Which of the two a chunk opens on is not something to assert.
zoom_fovs = [
    (2 * math.degrees(math.atan(160 / f)), 2 * math.degrees(math.atan(120 / f)))
    for f in (160.0, 320.0)]


def zoom_level(chunk):
    for i, (h, v) in enumerate(zoom_fovs):
        if abs(chunk['hfovDegrees'] - h) < 1e-3 and abs(chunk['vfovDegrees'] - v) < 1e-3:
            return i
    return None


# A chunk that opened before the first CameraInfo arrived carries none (0 by 0): the two
# subscriptions connect independently. That is allowed for the first chunk and no other.
levels = [zoom_level(c) for c in sorted(zoom, key=lambda c: c['seq'])]
unknown = [c for c in zoom if c['hfovDegrees'] == 0.0 and c['vfovDegrees'] == 0.0]
leading = next((i for i, level in enumerate(levels) if level is not None), len(levels))
check(zoom and leading <= 1 and None not in levels[leading:] and len(unknown) == leading,
      f'every zoom chunk after the first CameraInfo carries one of its two levels '
      f'({leading} before it): {levels}')

# Each chunk decodes on its own, to exactly the frames it lists. `-vsync passthrough` because a
# raw stream carries no timestamps and ffmpeg's constant-rate default can drop a frame of one.
undecodable = []
for chunk in cameras:
    decoded = subprocess.run(
        ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-f', 'h264', '-i', chunk['extracted'],
         '-vsync', 'passthrough', '-f', 'rawvideo', '-pix_fmt', 'gray', '-'],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    want = len(chunk['frames']) * chunk['width'] * chunk['height']
    if decoded.returncode != 0 or len(decoded.stdout) != want:
        undecodable.append((chunk['cameraId'], chunk['seq'], decoded.returncode,
                            len(decoded.stdout), want, decoded.stderr.decode()[-200:]))
check(not undecodable,
      f'every chunk decodes with ffmpeg to frames x width x height grey bytes '
      f'({len(cameras)} chunks): {undecodable[:3]}')

# doctor names each camera's source: the parameters for front, the zooming CameraInfo for zoom.
doctor_lines = [line for line in open(os.path.join(os.environ['LOGS'], 'doctor.log'))
                if 'field of view' in line]
check(any('[ok  ] camera/front field of view' in line and
          '61.0 x 45.5 degrees, from camera.front.hfov_degrees' in line for line in doctor_lines),
      'doctor says front takes its field of view from its parameters')
check(any('[ok  ] camera/zoom field of view' in line and 'from /fake/camera/camera_info' in line
          for line in doctor_lines),
      'doctor says zoom takes its field of view from /fake/camera/camera_info')

# doctor samples each h264 camera's topic, through the parser the node uses, until two GOPs have
# closed (or its 15 s cap), and prints the stream sampler's report under the camera's check.
doctor_text = open(os.path.join(os.environ['LOGS'], 'doctor.log')).read().split('\n')
def doctor_block(name):
    """The camera/<name> check's lines: its own, and the indented ones under it."""
    for i, line in enumerate(doctor_text):
        if re.match(r'  \[(ok  |note|FAIL)\] camera/' + name + r' ', line):
            block = [line]
            for more in doctor_text[i + 1:]:
                if not more.startswith('         '):
                    break
                block.append(more)
            return '\n'.join(block)
    return ''
wrist_doctor = doctor_block('wrist')
scene_doctor = doctor_block('scene')
print(wrist_doctor)
print(scene_doctor)
check(wrist_doctor.startswith('  [ok  ] camera/wrist') and
      'h264 sent as published, sampled for up to 15 s:' in wrist_doctor and
      'wrist: 848x480 High' in wrist_doctor and
      'contract: passes; parameter sets on every IDR; no B-frames' in wrist_doctor and
      'keyframe every 30 frames (' in wrist_doctor and
      'PROVISIONAL' not in wrist_doctor,
      'doctor samples the wrist camera: 848x480 at a keyframe a second, inside the contract')
# 1080p at 6.6 fps with a keyframe every 30 frames: 4.5 s, so it is noted and advised ~1 s. Two
# GOPs can take up to 13.6 s to close after doctor subscribes, so it may still be provisional.
check(scene_doctor.startswith('  [note] camera/scene') and
      'scene: 1920x1080 High' in scene_doctor and
      'contract: passes; parameter sets on every IDR; no B-frames' in scene_doctor and
      'warning: keyframes up to' in scene_doctor and
      'warning: advice for HD (1920x1080): a keyframe interval of about 1.0 s (7 frames at '
      in scene_doctor,
      'doctor samples the scene camera: 1080p with 4.5 s GOPs, noted and advised a 1 s interval')
# The two adapters' cameras are sampled through their own message types the same way: an
# FFMPEGPacket's keyframe flags agree with its bytes, and a CompressedImage carries format h264.
for name in ('packet', 'isaac'):
    block = doctor_block(name)
    print(block)
    check(not block.startswith('  [FAIL]') and f'{name}: 640x360 High' in block and
          'contract: passes; parameter sets on every IDR; no B-frames' in block,
          f'doctor samples the {name} camera: 640x360, inside the contract')
spool_doctor = [line for line in doctor_text if '] h264 cameras/spool' in line]
check(len(spool_doctor) == 1 and '[ok  ]' in spool_doctor[0] and
      'keeps the last' in spool_doctor[0] and 'min of the h264 cameras\' video (wrist ' in
      spool_doctor[0], f'doctor says how long the spool holds the h264 cameras: {spool_doctor}')

# The stills cameras: "left" takes the JPEG stream, each still narrower than its max_width_px
# and so sent as published; "rear" takes the raw stream, resized and encoded here. Neither
# sends a video chunk, and the video cameras send no still.
STILL_RATE_HZ = 1.0
stills = [s for b in still_batches for s in b['stills']]
left = [s for s in stills if s['cameraId'] == 'left']
rear = [s for s in stills if s['cameraId'] == 'rear']
check(len(left) + len(rear) == len(stills) and not [c for c in cameras
                                                   if c['cameraId'] in ('left', 'rear')],
      'stills come from the stills cameras alone, and those cameras send no video')
within(len(left), STILL_RATE_HZ, 'camera left stills')
within(len(rear), STILL_RATE_HZ, 'camera rear stills')
check(all(b['header']['formatVersion'] == '1.0' for b in still_batches),
      'every batch of stills carries formatVersion 1.0, the stills payload\'s own')
check(all(1 <= len(b['stills']) <= 100 for b in still_batches),
      f'every batch holds 1 to 100 stills: {[len(b["stills"]) for b in still_batches]}')
for name, group in (('left', left), ('rear', rear)):
    seqs = [s['seq'] for s in group]
    check(bool(seqs) and seqs == list(range(len(seqs))),
          f'camera {name} stills are numbered from 0 with none missing or repeated: {seqs[:6]}...')
check(all(s['format'] == 'jpeg' and s['sizeMatchesJpeg'] for s in stills),
      'every still is a JPEG whose stated size is the one in its frame header')
check(left and all((s['width'], s['height']) == (320, 240) for s in left),
      f'left stills are the published 320x240: {sorted({(s["width"], s["height"]) for s in left})}')
check(rear and all((s['width'], s['height']) == (160, 120) for s in rear),
      f'rear stills are resized to 160x120: {sorted({(s["width"], s["height"]) for s in rear})}')
check(all(s['pose'] is not None and s['frameId'] == 'base_link' for s in stills),
      'every still carries its pose and its frame id')
check(all(s['properties'] == 0 for s in stills), 'no still carries a property')
# Each still decodes on its own to width x height pixels.
undecodable = []
for still in stills:
    decoded = subprocess.run(
        ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-i', still['extracted'],
         '-f', 'rawvideo', '-pix_fmt', 'gray', '-'],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    want = still['width'] * still['height']
    if decoded.returncode != 0 or len(decoded.stdout) != want:
        undecodable.append((still['cameraId'], still['seq'], decoded.returncode,
                            len(decoded.stdout), want, decoded.stderr.decode()[-200:]))
check(not undecodable,
      f'every still decodes with ffmpeg to width x height grey bytes ({len(stills)} stills): '
      f'{undecodable[:3]}')

# The clock rule. Under sim time a stamp starts near zero, and a session whose
# record timestamps do that is accepted with a 200 and never appears -- so this is
# the assertion that would catch ROS time reaching the wire.
times = [r['time'] for r in frames + scans + clouds] + [s['timeMs'] for s in stills]
check(all(run_start * 1000 - 5000 <= t <= run_end * 1000 + 5000 for t in times),
      f'every record time is inside the run window ({min(times)} .. {max(times)})')

for stream, group in (('camera', cameras), ('lidar', lidars)):
    check(all(e['header']['sdkVersion'] == group[0]['header']['sdkVersion'] for e in group),
          f'{stream} carries one sdkVersion: {group[0]["header"]["sdkVersion"]}')
    check(all(e['header']['sessionId'] == group[0]['header']['sessionId'] for e in group),
          f'{stream} carries one sessionId: {group[0]["header"]["sessionId"]}')
    check(all(e['header']['formatVersion'] == '2.0' for e in group),
          f'{stream} formatVersion is 2.0')

# The JSON streams join the binary ones on sessionId. This is the whole point of
# sending the same value: rows from six streams describe one session.
gaze = sorted(glob.glob(os.path.join(capture, '*-gaze.json')))
check(bool(gaze), f'gaze parts captured: {len(gaze)}')
if gaze:
    gaze_session = json.load(open(gaze[0]))['body']['sessionid']
    check(gaze_session == cameras[0]['header']['sessionId'],
          f'the camera stream joins the gaze stream on {gaze_session}')
    check(gaze_session == lidars[0]['header']['sessionId'],
          f'the lidar stream joins the gaze stream on {gaze_session}')
    check(all(b['header']['sessionId'] == gaze_session for b in still_batches),
          f'the camera stills stream joins the gaze stream on {gaze_session}')
    # A robot has no eyes: a gaze record is a position and a rotation, and a gaze point would be
    # counted by the platform's gaze analytics as somewhere the robot looked.
    records = [r for path in gaze for r in json.load(open(path))['body'].get('data', [])]
    check(bool(records), f'gaze records captured: {len(records)}')
    check(all(sorted(r) == ['p', 'r', 'time'] for r in records),
          'every gaze record is time, p and r, with no gaze point')

check(bool(scan_blocks) and all(b['kind'] == 'scans' for b in scan_blocks),
      f'lidar scan is stored as scan blocks: {len(scan_blocks)}')
check(bool(depth_objects) and all(o['kind'] == 'clouds' for o in depth_objects),
      f'lidar depth is stored as cloud objects: {len(depth_objects)}')
if scan_blocks:
    laserscan = publisher('fake_laserscan_publisher')
    published = laserscan.parse_args([])
    check(all(b['rays'] == published.rays for b in scan_blocks),
          f"every scan block carries the publisher's {published.rays} rays")
    # docs/data-format.md: millimetres when rangeMax is 65 m or less, centimetres above it.
    unit = 'millimetre' if published.range_max <= 65.0 else 'centimetre'
    check(all(b['rangeUnit'] == unit for b in scan_blocks),
          f'every scan block is in {unit}s, for a {published.range_max} m rangeMax')
    check(all(b['encoding'] == 'deltaShuffleZstd' for b in scan_blocks),
          'every scan block is deltaShuffleZstd')
    check(all(len(s['ranges']) == published.rays for s in scans),
          f'every scan decodes to {published.rays} ranges')

    # Which rays the publisher made non-finite, by its own constants and in its own order: a
    # sentinel has to come back as the same kind of nothing, not merely as some kind.
    def published_kind(ray):
        if ray % laserscan.NO_RETURN_EVERY == 0:
            return 'inf'
        if ray % laserscan.INVALID_EVERY == laserscan.INVALID_PHASE:
            return 'nan'
        return 'finite'

    def kind(value):
        if math.isnan(value):
            return 'nan'
        if math.isinf(value):
            return 'inf' if value > 0 else '-inf'
        return 'finite'

    wrong = [(s['seq'], ray, kind(value)) for s in scans for ray, value in enumerate(s['ranges'])
             if kind(value) != published_kind(ray)]
    check(not wrong, f'every ray the publisher made inf or NaN is that after the round trip, and '
                     f'every other ray is finite: {len(wrong)} wrong, first {wrong[:4]}')
    # Half a millimetre either side: a range is stored as the nearest whole millimetre.
    finite = [v for s in scans for v in s['ranges'] if math.isfinite(v)]
    check(bool(finite) and published.range_min - 0.0005 <= min(finite)
          and max(finite) <= published.range_max + 0.0005,
          f'every finite range is inside [{published.range_min}, {published.range_max}] m '
          f'({min(finite, default=None)} .. {max(finite, default=None)})')

    # The publisher draws a smooth sine across the sweep, so neighbouring rays are millimetres
    # apart. Its own message counter is not on the wire, so its formula cannot be evaluated here.
    def steepest_step(ranges):
        values = [v for v in ranges if math.isfinite(v)]
        return max((abs(b - a) for a, b in zip(values, values[1:])), default=0.0)

    steepest = max((steepest_step(s['ranges']) for s in scans), default=math.inf)
    check(steepest < 0.1,
          f'scan by scan, consecutive finite rays differ by under 0.1 m (largest {steepest:.4f} m)')
    check(all(len(s['intensities']) == published.rays for s in scans),
          'intensities are present on every scan, because this lidar asked for them')
    # A ray's intensity does not depend on the publisher's counter, so the publisher's own
    # function gives every one, and each is stored as its nearest whole code.
    _ranges, intensities = laserscan.ranges_and_intensities(
        published.rays, published.range_min, published.range_max, 0)
    off = [(s['seq'], ray, code) for s in scans
           for ray, (code, want) in enumerate(zip(s['intensities'], intensities))
           if abs(code - want) > 0.5 + 1e-3]
    check(not off, f'every intensity is the published one for its ray, to the nearest whole code, '
                   f'{min(intensities):.0f} to {max(intensities):.0f}: '
                   f'{len(off)} off, first {off[:4]}')

if depth_objects:
    pointcloud = publisher('fake_pointcloud_publisher')
    check(all(o['encoding'] == 'planarDeltaShuffleZstd' for o in depth_objects),
          'every cloud object is planarDeltaShuffleZstd')
    check(all(o['zstdLevel'] == 1 for o in depth_objects),
          'every cloud object carries the configured zstd_level 1')
    check(all(o['position'] == 'int16_mm' and o['color'] == 'rgb565' for o in depth_objects),
          'every cloud object carries the configured position and colour')
    check(all(o['voxelLeafMm'] == 50 for o in depth_objects), 'the voxel leaf is recorded as 50 mm')
    check(all(c['pointCount'] <= 100000 for c in clouds),
          f'every cloud is at or under max_points (largest {max(c["pointCount"] for c in clouds)})')
    # Each block DECODES: pointCount and the format fields describe it and nothing
    # else does, so a header that disagrees with its own bytes is exactly the
    # failure this decode catches.
    check(all(c['decoded']['consistent'] for c in clouds),
          'every cloud decodes from its own slice to the point count its entry claims')
    check(all(c['decoded']['points'] == c['pointCount'] for c in clouds),
          'the decoded point count matches the entry')
    # A wrong inverse transform still decodes to the right NUMBER of points, so the positions
    # are checked as well: each is a voxel centroid of points drawn inside the publisher's box
    # with its jitter, give or take the int16 millimetre.
    slack = pointcloud.JITTER_M + 0.001
    outside = [point for c in clouds for point in c['decoded']['first']
               if not all(low - slack <= point[axis] <= high + slack
                          for axis, (low, high) in enumerate(pointcloud.BOX))]
    check(not outside, f"every decoded point reported lies inside the publisher's box "
                       f'{pointcloud.BOX}: {outside[:3]}')

# ---- The pose stream -------------------------------------------------------------------------
# The fake robot's tree under base_link: base_scan, static 0.2 m up and tagged as the depth lidar's
# frame, and camera_link panning on a gimbal with its optical frame under it.
pose_files = sorted(glob.glob(os.path.join(capture, '*-pose.bin')))
check(bool(pose_files), f'pose parts captured: {len(pose_files)}')
if pose_files:
    pose_parts = json.loads(subprocess.check_output(
        [sys.executable, '/src/tools/capnp_dump.py', *pose_files]))['files']
    numbers = [e['header']['part'] for e in pose_parts]
    check(numbers == list(range(1, len(numbers) + 1)),
          f'pose parts are numbered from 1 with none missing: {numbers}')
    if gaze:
        check(all(e['header']['sessionId'] == gaze_session for e in pose_parts),
              'the pose stream joins the gaze stream on its session id')
    check(not any(e['manifests'] and e['blocks'] for e in pose_parts),
          'no pose part carries both manifests and blocks')
    check(bool(pose_parts[0]['manifests']) and not pose_parts[0]['blocks'],
          'the first pose part is a manifest')
    manifest_parts = [e for e in pose_parts if e['manifests']]
    block_parts = [e for e in pose_parts if e['blocks']]
    check(all(e['startUs'] == 0 and e['endUs'] == 0 for e in manifest_parts),
          'a manifest part has no startUs or endUs')
    manifests = [m for e in pose_parts for m in e['manifests']]
    first = manifests[0]
    check(first['manifestId'] == 'ros2-a8ee2656b910c9c7' and first['name'] == 'sim-robot-01',
          f'the rig is named after device_id: {first["manifestId"]} {first["name"]}')
    check(first['mesh'] == '' and first['fileType'] == '' and
          first['riggingMappingType'] == 'meshName' and first['root'] == '',
          'no model, meshName mapping, no root')
    # The description is latched before the node starts, but it and the first tick race, so the
    # first manifest may be tf's alone; the last one is decorated from it.
    tier1 = {'c3d.profile': 'ros2/1', 'ros.robotName': 'sim-robot-01'}
    with open('/src/tools/synthetic_robot_description.urdf', 'rb') as f:
        description_sha = hashlib.sha256(f.read()).hexdigest()
    tier2 = {'c3d.profile': 'ros2/1', 'ros.robotName': 'synthetic_bot',
             'ros.urdfSha256': description_sha, 'c3d.model.format': 'urdf',
             'c3d.model.formatVersion': '1.2'}
    check(all(m['properties'] in (tier1, tier2) for m in manifests),
          f'every manifest carries the ros2/1 object keys, tf\'s alone or with the robot '
          f'description\'s: {[m["properties"] for m in manifests]}')
    check(manifests[-1]['properties'] == tier2,
          f'the last manifest carries the robot description\'s name, hash and version: '
          f'{manifests[-1]["properties"]}')
    last = manifests[-1]
    names = [j['meshName'] for j in last['joints']]
    check(names == ['base_link', 'base_scan', 'camera_link', 'camera_optical_frame'],
          f'the last manifest is the whole rig, parents first: {names}')
    # The first manifest waits for the tf tree to fill, so none is a stub of the rig: the session
    # starts with base_link and base_scan alone, and the gimbal's frames join 0.4 s and 0.8 s in
    # (fake_tf_publisher.py --stagger-gimbal-on-listener). The description's wheel is never in tf,
    # so this rig is complete by the settling rule.
    stubs = [[j['meshName'] for j in m['joints']] for m in manifests
             if [j['meshName'] for j in m['joints']] != names]
    check(not stubs, f'every manifest is the whole rig, the first one included: {stubs}')
    # And the tree really was filling when the session started, or the check above shows nothing:
    # the rig's first sample is a second's settling after the optical frame joined, so at least
    # 1.3 s after the session's first gaze sample. A tree complete at the start puts it about 1 s
    # after.
    gaze_times = [r['time'] for path in gaze
                  for r in json.load(open(path))['body'].get('data', [])]
    first_rig_s = min([b['startUs'] for e in block_parts for b in e['blocks']] or [0]) / 1e6
    first_gaze_s = min(gaze_times or [first_rig_s])
    check(bool(gaze_times) and first_rig_s - first_gaze_s >= 1.3,
          f'the session started with the tf tree still filling: the rig\'s first sample is '
          f'{first_rig_s - first_gaze_s:.2f} s after the first gaze sample')
    check([j['j'] for j in last['joints']] == list(range(len(names))), 'joints are 0..J-1')
    by_name = {j['meshName']: j['properties'] for j in last['joints']}
    check('ros.parent' not in by_name.get('base_link', {}), 'the root names no parent')
    check(by_name.get('base_scan', {}).get('ros.parent') == 'base_link' and
          by_name.get('camera_link', {}).get('ros.parent') == 'base_link' and
          by_name.get('camera_optical_frame', {}).get('ros.parent') == 'camera_link',
          f'every other joint names its tf parent: {by_name}')
    check(by_name.get('base_scan', {}).get('c3d.kind') == 'lidar',
          'base_scan, the depth lidar\'s configured frame, is tagged lidar')
    check(by_name.get('base_link') == {},
          f'the root carries no joint keys: {by_name.get("base_link")}')
    check(by_name.get('camera_link') == {'ros.parent': 'base_link', 'ros.jointName': 'gimbal_pan',
                                         'ros.jointType': 'revolute', 'ros.limit.lower': -0.8,
                                         'ros.limit.upper': 0.8, 'ros.limit.velocity': 3.0},
          f'camera_link carries its URDF joint and only its bounded limits: '
          f'{by_name.get("camera_link")}')
    check(by_name.get('base_scan', {}).get('ros.jointName') == 'scan_mount' and
          by_name.get('base_scan', {}).get('ros.jointType') == 'fixed' and
          by_name.get('camera_optical_frame', {}).get('ros.jointName') == 'camera_optical_joint',
          'the fixed joints are named and typed')
    check('wheel_left_link' not in by_name, 'a URDF link tf does not publish is no joint')
    # The description's <ros2_control> holds an address and a serial port. Nothing that left the
    # node, and nothing it logged, may carry them: every capture's bytes and every log are searched.
    leaked = []
    for path in sorted(glob.glob(os.path.join(capture, '*')) +
                       glob.glob(os.path.join(os.environ['LOGS'], '*.log'))):
        if os.path.isfile(path) and not path.endswith(('tf_publisher.log', 'build.log')):
            with open(path, 'rb') as f:
                body = f.read()
            if b'192.0.2.55' in body or b'SECRET' in body:
                leaked.append(os.path.basename(path))
    check(not leaked, f'nothing of the description\'s <ros2_control> reached a capture or a log: '
                      f'{leaked}')
    with open(os.path.join(os.environ['LOGS'], 'node.log')) as f:
        node_log = f.read()
    check("robot description read: robot 'synthetic_bot', URDF 1.2" in node_log,
          'the node logs the description it read by name and version')

    blocks = [b for e in block_parts for b in e['blocks']]
    check(bool(blocks), f'pose blocks captured: {len(blocks)}')
    seqs = [b['seq'] for b in blocks]
    check(seqs == list(range(len(seqs))), f'block seq runs 0.. with none missing ({len(seqs)})')
    first_seqs = {m['firstSeq'] for m in manifests}
    reset = {b['seq'] for b in blocks if b['resetBefore']}
    check(reset == {s for s in first_seqs if s < len(blocks)},
          f'resetBefore is set exactly at each manifest send\'s firstSeq: {sorted(reset)}')
    check(blocks[0]['decoded']['keyframe'], 'the first block is a keyframe')
    check(all(b['decoded']['consistent'] for b in blocks), 'every block body decodes whole')
    check(all(b['sampleCount'] == b['decoded']['sampleCount'] and
              b['startUs'] == b['decoded']['startUs'] for b in blocks),
          'every envelope copies its block header')
    for e in block_parts:
        starts = [b['startUs'] for b in e['blocks']]
        ends = [b['decoded']['times'][-1] for b in e['blocks']]
        if e['startUs'] != min(starts) or e['endUs'] != max(ends):
            check(False, f'pose part {e["header"]["part"]} startUs/endUs span its blocks')
            break
    else:
        check(True, 'every block part\'s startUs and endUs span its blocks')
    times = [t for b in blocks for t in b['decoded']['times']]
    check(all(run_start * 1e6 - 5e6 <= t <= run_end * 1e6 + 5e6 for t in times),
          f'every pose sample time is wall clock inside the run ({min(times)} .. {max(times)})')
    check(len(times) >= 5 * duration,
          f'{len(times)} pose samples over {duration}s at 10 Hz')

    # The manifest each block decodes with: the latest whose firstSeq is at or before its seq.
    def in_force(seq):
        chosen = None
        for m in manifests:
            if m['firstSeq'] <= seq:
                chosen = m
        return chosen
    scan_heights, pans, root_x = [], [], []
    for b in blocks:
        m = in_force(b['seq'])
        joints = [j['meshName'] for j in m['joints']]
        if b['decoded']['jointCount'] != len(joints):
            check(False, f'block {b["seq"]} has {b["decoded"]["jointCount"]} joints, its manifest '
                         f'{len(joints)}')
        written = b['decoded']['joints']
        if 'base_scan' in joints and 'p' in written.get(str(joints.index('base_scan')), {}):
            scan_heights += written[str(joints.index('base_scan'))]['p']
        if 'camera_link' in joints and 'r' in written.get(str(joints.index('camera_link')), {}):
            pans += [q[2] for q in written[str(joints.index('camera_link'))]['r']]
        if 'p' in written.get('0', {}):
            root_x += [p[0] for p in written['0']['p']]
    check(bool(scan_heights) and all(abs(p[0]) < 1e-4 and abs(p[1]) < 1e-4 and
                                     abs(p[2] - 0.2) < 1e-4 for p in scan_heights),
          f'base_scan is 0.2 m above base_link in every sample that writes it '
          f'({len(scan_heights)} samples, rep103)')
    check(bool(pans) and max(pans) - min(pans) > 0.2,
          f'camera_link pans on its gimbal: rotation z from {min(pans or [0]):.3f} '
          f'to {max(pans or [0]):.3f}')
    check(bool(root_x) and root_x[-1] > root_x[0] + 1.0,
          f'the root drives forward in the reference frame: x {root_x[:1]} .. {root_x[-1:]}')

    properties = {}
    for path in gaze:
        properties.update(json.load(open(path))['body'].get('properties', {}))
    check(properties.get('c3d.ros.pose.rate_hertz') == 10.0,
          f'c3d.ros.pose.rate_hertz: {properties.get("c3d.ros.pose.rate_hertz")}')
    check(properties.get('c3d.ros.pose.frame_count') == 4,
          f'c3d.ros.pose.frame_count: {properties.get("c3d.ros.pose.frame_count")}')
    check(properties.get('c3d.stream.pose.blockIntervalMs') == 1000,
          f'c3d.stream.pose.blockIntervalMs: {properties.get("c3d.stream.pose.blockIntervalMs")}')
    check(isinstance(properties.get('c3d.stream.pose.heldFrames'), int),
          f'c3d.stream.pose.heldFrames: {properties.get("c3d.stream.pose.heldFrames")}')
    pose_doctor = [line for line in open(os.path.join(os.environ['LOGS'], 'doctor.log'))
                   if 'pose stream' in line]
    check(any('[ok  ] pose stream' in line and '4 frame(s) under base_link' in line and
              'base_link, base_scan, camera_link, camera_optical_frame' in line
              for line in pose_doctor),
          f'doctor names the rig it would send: {pose_doctor}')
    send_log = os.path.join(capture, 'pose_send_log.jsonl')
    lines = [json.loads(line) for line in open(send_log)] if os.path.exists(send_log) else []
    check(len(lines) == len(block_parts),
          f'the send log has one line per block part: {len(lines)} for {len(block_parts)}')

print()
if failures:
    print(f'{len(failures)} assertion(s) FAILED')
    sys.exit(1)
print('synthetic integration: every capture assertion passed')
PY

# ---------------------------------------------------------------------------
# The scan-plane passes.
# ---------------------------------------------------------------------------
#
# A camera and a LaserScan on ONE tf frame, tilted in all three axes, under a
# convention whose position map is a reflection. The laserscan's rays reach the
# wire as the sensor published them, so its record carries the scan plane's
# rotation while the camera's carries the dynamic rule; under rep103 -- the pass
# above -- those are the same numbers, which is why a laserscan call site using
# ScenePose passes everything else in this repository.
scan_plane_pass() {
  local convention="$1"
  local capture="$CAPTURE/scan_plane_$convention"
  rm -rf "$capture"
  mkdir -p "$capture"
  # The spool as well as the capture: a chunk the first pass left behind is uploaded
  # by the second one's recovery pass, into the second one's capture, and the
  # verifier then checks the second convention's rule against the first's records.
  rm -rf "$SCAN_PLANE_SPOOL"

  echo
  echo "=== the scan plane under $convention ==="
  trap cleanup EXIT
  start "$convention-stub_gateway" python3 /src/tools/stub_gateway.py 8932 "$capture"
  # The mount is static under `map` rather than under `base_link`: a sensor that
  # moves with the robot has a world pose only at its own stamp, and this one is
  # the transform that was published, at every stamp.
  start "$convention-tf_publisher" python3 /src/tools/fake_tf_publisher.py --gimbal \
    --mount-frame "$MOUNT_FRAME" --mount-xyz "$MOUNT_XYZ" --mount-rpy-deg "$MOUNT_RPY_DEG"
  start "$convention-camera_publisher" python3 /src/tools/fake_camera_publisher.py \
    --rate 4.0 --frame "$MOUNT_FRAME"
  start "$convention-laserscan_publisher" python3 /src/tools/fake_laserscan_publisher.py \
    --rate 4.0 --frame "$MOUNT_FRAME"
  sleep 5

  start "$convention-node" \
    /tmp/ws/install/cognitive3d_ros/lib/cognitive3d_ros/cognitive3d_node \
    --ros-args --params-file /src/tools/scan_plane_params.yaml \
    -p pose_convention:="$convention" -p pose.enabled:=true -p pose.block_interval_s:=1.0
  for _ in $(seq 1 30); do
    if timeout 10 ros2 lifecycle get /cognitive3d >/dev/null 2>&1; then break; fi
    sleep 1
  done
  echo "--- configure"; timeout 30 ros2 lifecycle set /cognitive3d configure
  echo "--- activate";  timeout 30 ros2 lifecycle set /cognitive3d activate
  echo "--- recording"; sleep 10
  echo "--- deactivate"; timeout 30 ros2 lifecycle set /cognitive3d deactivate
  sleep 3
  cleanup
  trap - EXIT
  sleep 1

  python3 /src/tools/verify_scan_plane.py --capture "$capture" --convention "$convention" \
    --frame "$MOUNT_FRAME" --lidar scan --camera mount \
    --mount-xyz "$MOUNT_XYZ" --mount-rpy-deg "$MOUNT_RPY_DEG"

  # The pose stream under a convention whose position map is a reflection, read off the wire at
  # its two static joints: base_scan 0.2 m up, and camera_optical_frame's fixed turn under
  # camera_link. Every joint takes the position map and the Dynamic Object rotation rule, written
  # out here rather than taken from the SDK.
  CAPTURE_DIR="$capture" CONVENTION="$convention" python3 - <<'PY'
import glob
import json
import os
import subprocess
import sys

convention = os.environ['CONVENTION']
files = sorted(glob.glob(os.path.join(os.environ['CAPTURE_DIR'], '*-pose.bin')))
if not files:
    print(f'  FAIL no pose parts captured under {convention}')
    sys.exit(1)
parts = json.loads(subprocess.check_output([sys.executable, '/src/tools/capnp_dump.py', *files]))
manifests = [m for e in parts['files'] for m in e['manifests']]
blocks = [b for e in parts['files'] for b in e['blocks']]
# Position map M and the Dynamic Object rule, per convention (docs/data-format.md).
position = {'unity': lambda x, y, z: (-y, z, x),
            'gltf_authored': lambda x, y, z: (-x, z, -y)}[convention]
rotation = {'unity': lambda x, y, z, w: (-y, z, x, -w),
            'gltf_authored': lambda x, y, z, w: (x, -z, y, w)}[convention]
want_scan = position(0.0, 0.0, 0.2)
want_optical = rotation(-0.5, 0.5, -0.5, 0.5)
failures = []
seen_scan = seen_optical = 0
for block in blocks:
    joints = None
    for m in manifests:
        if m['firstSeq'] <= block['seq']:
            joints = [j['meshName'] for j in m['joints']]
    written = block['decoded']['joints']
    if 'base_scan' in joints:
        for p in written.get(str(joints.index('base_scan')), {}).get('p', []):
            seen_scan += 1
            if max(abs(a - b) for a, b in zip(p, want_scan)) > 1e-4:
                failures.append(f'base_scan at {p}, want {want_scan}')
    if 'camera_optical_frame' in joints:
        for q in written.get(str(joints.index('camera_optical_frame')), {}).get('r', []):
            seen_optical += 1
            sign = 1 if sum(a * b for a, b in zip(q, want_optical)) >= 0 else -1
            if max(abs(sign * a - b) for a, b in zip(q, want_optical)) > 1e-4:
                failures.append(f'camera_optical_frame turned {q}, want {want_optical}')
if not seen_scan or not seen_optical:
    failures.append(f'samples read: base_scan {seen_scan}, camera_optical_frame {seen_optical}')
for failure in failures[:5]:
    print('  FAIL ' + failure)
if failures:
    sys.exit(1)
print(f'  ok   the pose stream under {convention}: base_scan at {want_scan} in {seen_scan} samples, '
      f'camera_optical_frame turned {want_optical} in {seen_optical}')
PY
}

scan_plane_pass gltf_authored
scan_plane_pass unity

# ---------------------------------------------------------------------------
# The event-frame pass.
# ---------------------------------------------------------------------------
#
# Events published with a `frame_id` and a `point`, read back off the wire. The frame is a static
# mount under `map` that this tier typed, so where the event belongs is arithmetic on numbers
# written here, and the pass runs under `unity`, whose position map is a reflection: a point that
# skipped the conversion, or took the offset in the reference frame's axes rather than the frame's
# own, lands somewhere else. Three more events must fall back to the robot, counted: a frame that
# does not resolve, a frame whose broadcaster stopped more than event_frame_stale_after_s (5 s by
# default) before the event, and a point that is not a number. A frame broadcast throughout with
# every stamp 30 s behind the clock, as a machine whose clock is behind would, is live and placed,
# before and after that wait. Two diagnostics statuses go through `diagnostics_frames` beside them:
# one at the mount's origin, one at a frame that does not resolve, which falls back counted too.
EVENT_FRAME=event_fixture
EVENT_FRAME_XYZ=-3.0,4.0,1.5
EVENT_FRAME_RPY_DEG=10,-20,70
EVENT_POINT=0.3,-0.2,0.1
# Both under map, untilted, and high above the robot's path, so a fallback cannot land on them.
EVENT_STOPPING_XYZ=1.0,-2.0,2.0
EVENT_LAGGING_XYZ=2.0,3.0,2.5
EVENT_SPOOL=/tmp/c3d_event_frame_spool

event_frame_pass() {
  local capture="$CAPTURE/event_frame"
  rm -rf "$capture" "$EVENT_SPOOL"
  mkdir -p "$capture"

  echo
  echo "=== events at a frame, under unity ==="
  trap cleanup EXIT
  start event-stub_gateway python3 /src/tools/stub_gateway.py 8933 "$capture"
  # `=`, because a value that opens with a minus sign is otherwise read as an option.
  start event-tf_publisher python3 /src/tools/fake_tf_publisher.py \
    --mount-frame "$EVENT_FRAME" --mount-xyz="$EVENT_FRAME_XYZ" \
    --mount-rpy-deg="$EVENT_FRAME_RPY_DEG"
  sleep 3

  start event-node /tmp/ws/install/cognitive3d_ros/lib/cognitive3d_ros/cognitive3d_node \
    --ros-args --params-file /src/tools/event_frame_params.yaml
  for _ in $(seq 1 30); do
    if timeout 10 ros2 lifecycle get /cognitive3d >/dev/null 2>&1; then break; fi
    sleep 1
  done
  echo "--- configure"; timeout 30 ros2 lifecycle set /cognitive3d configure
  echo "--- activate";  timeout 30 ros2 lifecycle set /cognitive3d activate
  sleep 3
  echo "--- publishing events"
  # One publisher process for the lot: the two dynamic frames on /tf at 20 Hz, the first events
  # once the node's subscriptions have matched and it has the frames, then the stopping frame goes
  # quiet while the lagging one carries on, and the last two events come 6.5 s later.
  EVENT_FRAME="$EVENT_FRAME" EVENT_POINT="$EVENT_POINT" EVENT_STOPPING_XYZ="$EVENT_STOPPING_XYZ" \
    EVENT_LAGGING_XYZ="$EVENT_LAGGING_XYZ" timeout 60 python3 - \
    > "$LOGS/event-publisher.log" 2>&1 <<'PY' || echo "  (the event publisher failed; its log follows)"
import os
import time

import rclpy
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from cognitive3d_ros_msgs.msg import Event
from cognitive3d_ros_msgs.srv import EndClip, SendClip, StartClip
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus

rclpy.init()
node = rclpy.create_node('event_frame_publisher')
tf = node.create_publisher(TFMessage, '/tf', 100)
events = node.create_publisher(Event, '/cognitive3d/events', 100)
diagnostics = node.create_publisher(DiagnosticArray, '/diagnostics', 10)
deadline = time.monotonic() + 20.0
while (tf.get_subscription_count() == 0 or events.get_subscription_count() == 0 or
       diagnostics.get_subscription_count() == 0) and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
print(f'subscribers: /tf {tf.get_subscription_count()}, '
      f'/cognitive3d/events {events.get_subscription_count()}, '
      f'/diagnostics {diagnostics.get_subscription_count()}', flush=True)


def transform(child, xyz_env, behind_s):
    t = TransformStamped()
    t.header.frame_id = 'map'
    t.header.stamp = (node.get_clock().now() - Duration(seconds=behind_s)).to_msg()
    t.child_frame_id = child
    (t.transform.translation.x, t.transform.translation.y,
     t.transform.translation.z) = (float(v) for v in os.environ[xyz_env].split(','))
    t.transform.rotation.w = 1.0
    return t


def broadcast_for(seconds, stopping):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        transforms = [transform('lagging_fixture', 'EVENT_LAGGING_XYZ', 30.0)]
        if stopping:
            transforms.append(transform('stopping_fixture', 'EVENT_STOPPING_XYZ', 0.0))
        tf.publish(TFMessage(transforms=transforms))
        rclpy.spin_once(node, timeout_sec=0.05)


def call(service_type, name, request):
    client = node.create_client(service_type, name)
    if not client.wait_for_service(timeout_sec=10.0):
        print(f'{name}: no service', flush=True)
        return None
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    response = future.result()
    print(f'{name}: {response}', flush=True)
    return response


def publish(name, frame_id, point):
    event = Event()
    event.name = name
    event.frame_id = frame_id
    event.point.x, event.point.y, event.point.z = point
    events.publish(event)
    print(f'published {name} at {frame_id!r} {point}', flush=True)


point = tuple(float(v) for v in os.environ['EVENT_POINT'].split(','))
broadcast_for(1.5, stopping=True)
publish('test.at_frame', os.environ['EVENT_FRAME'], point)
clip = StartClip.Request(title='Pick at the fixture', tags=['pick', 'fixture'],
                         properties_json='{"attempt":1}', frame_id=os.environ['EVENT_FRAME'])
clip.point.x, clip.point.y, clip.point.z = point
started = call(StartClip, '/cognitive3d/start_clip', clip)
publish('test.unknown_frame', 'no_such_frame', point)
publish('test.nan_point', os.environ['EVENT_FRAME'], (float('nan'), 0.0, 0.0))
publish('test.stopping_frame_live', 'stopping_fixture', (0.0, 0.0, 0.0))
publish('test.lagging_frame_first', 'lagging_fixture', (0.0, 0.0, 0.0))
diagnostics.publish(DiagnosticArray(status=[
    DiagnosticStatus(level=DiagnosticStatus.ERROR, name='gripper: motor',
                     hardware_id='gripper_driver', message='overcurrent'),
    DiagnosticStatus(level=DiagnosticStatus.WARN, name='arm/elbow', message='warm')]))
print('published diagnostics: gripper: motor (gripper_driver), arm/elbow', flush=True)
broadcast_for(0.5, stopping=True)
print('stopping_fixture stops', flush=True)
broadcast_for(6.5, stopping=False)
publish('test.stopped_frame', 'stopping_fixture', (0.0, 0.0, 0.0))
publish('test.lagging_frame_later', 'lagging_fixture', (0.0, 0.0, 0.0))
if started is not None and started.ok:
    call(EndClip, '/cognitive3d/end_clip', EndClip.Request(clip_id=started.clip_id))
now = node.get_clock().now()
call(SendClip, '/cognitive3d/send_clip',
     SendClip.Request(clip_id='test.sent_clip', title='Sent whole',
                      start_stamp=(now - Duration(seconds=3.0)).to_msg(),
                      end_stamp=(now - Duration(seconds=1.0)).to_msg()))
broadcast_for(2.0, stopping=False)
node.destroy_node()
rclpy.shutdown()
PY
  cat "$LOGS/event-publisher.log"
  head -3 "$LOGS/event-tf_publisher.log"
  echo "--- publishing from a node built against the 2.0.0 Event"
  # In an environment of its own, with the 2.0.0 package on /opt/ros and nothing of this
  # workspace's, as on a robot whose mission node was never rebuilt.
  env -i HOME="$HOME" PATH=/usr/sbin:/usr/bin:/sbin:/bin ROS_DOMAIN_ID="$ROS_DOMAIN_ID" \
    ROS_AUTOMATIC_DISCOVERY_RANGE="$ROS_AUTOMATIC_DISCOVERY_RANGE" bash -c '
      set +u; source /opt/ros/jazzy/setup.bash; source /tmp/ws_msgs_2_0_0/install/setup.bash
      timeout 30 python3 -' > "$LOGS/event-publisher-2_0_0.log" 2>&1 <<'PY' || echo "  (failed)"
import time

import rclpy
from cognitive3d_ros_msgs.msg import Event

rclpy.init()
node = rclpy.create_node('event_publisher_2_0_0')
events = node.create_publisher(Event, '/cognitive3d/events', 100)
print('Event fields:', list(Event.get_fields_and_field_types()), flush=True)
deadline = time.monotonic() + 4.0
count = 0
while time.monotonic() < deadline:
    events.publish(Event(name='test.from_2_0_0'))
    count += 1
    rclpy.spin_once(node, timeout_sec=0.5)
print(f'published {count} events, /cognitive3d/events matched {events.get_subscription_count()}',
      flush=True)
node.destroy_node()
rclpy.shutdown()
PY
  cat "$LOGS/event-publisher-2_0_0.log"
  # Past a report period, so the fallback series is recorded after every event arrived.
  echo "--- recording"; sleep 4
  echo "--- deactivate"; timeout 30 ros2 lifecycle set /cognitive3d deactivate
  sleep 3
  cleanup
  trap - EXIT
  sleep 1

  CAPTURE_DIR="$capture" LOGS="$LOGS" EVENT_FRAME_XYZ="$EVENT_FRAME_XYZ" \
    EVENT_FRAME_RPY_DEG="$EVENT_FRAME_RPY_DEG" EVENT_POINT="$EVENT_POINT" \
    EVENT_STOPPING_XYZ="$EVENT_STOPPING_XYZ" EVENT_LAGGING_XYZ="$EVENT_LAGGING_XYZ" \
    python3 - <<'PY'
import glob
import importlib.util
import json
import math
import os
import sys

capture = os.environ['CAPTURE_DIR']
failures = []


def check(condition, message):
    print(('  ok   ' if condition else '  FAIL ') + message)
    if not condition:
        failures.append(message)


def triple(name):
    return tuple(float(v) for v in os.environ[name].split(','))


def bodies(stream):
    return [json.load(open(path))['body']
            for path in sorted(glob.glob(os.path.join(capture, f'*-{stream}.json')))]


# The mount's rotation as the fake published it: its own function, imported, because the
# transform tf holds IS what it sent. The rotation of the point by it is written out here.
spec = importlib.util.spec_from_file_location('fake_tf_publisher', '/src/tools/fake_tf_publisher.py')
fake_tf = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fake_tf)
qx, qy, qz, qw = fake_tf.quaternion_from_rpy(*(math.radians(a) for a in triple('EVENT_FRAME_RPY_DEG')))


def rotate(v):
    """v rotated by the unit quaternion (qx, qy, qz, qw): v + 2w(q x v) + 2 q x (q x v)."""
    tx = 2 * (qy * v[2] - qz * v[1])
    ty = 2 * (qz * v[0] - qx * v[2])
    tz = 2 * (qx * v[1] - qy * v[0])
    return (v[0] + qw * tx + qy * tz - qz * ty,
            v[1] + qw * ty + qz * tx - qx * tz,
            v[2] + qw * tz + qx * ty - qy * tx)


# docs/coordinates.md: under unity a ROS position (x, y, z) is sent as (-y, z, x).
def unity(p):
    return (-p[1], p[2], p[0])


origin, offset = triple('EVENT_FRAME_XYZ'), rotate(triple('EVENT_POINT'))
want = unity(tuple(o + d for o, d in zip(origin, offset)))

records = [r for body in bodies('events') for r in body.get('data', [])]
by_name = {}
for record in records:
    by_name.setdefault(record['name'], []).append(record)
names = ('test.at_frame', 'test.unknown_frame', 'test.stopped_frame', 'test.nan_point')
placed = {'test.stopping_frame_live': unity(triple('EVENT_STOPPING_XYZ')),
          'test.lagging_frame_first': unity(triple('EVENT_LAGGING_XYZ')),
          'test.lagging_frame_later': unity(triple('EVENT_LAGGING_XYZ'))}
every = names + tuple(placed)
check(all(len(by_name.get(name, [])) == 1 for name in every),
      f'each published event was recorded once: {[(n, len(by_name.get(n, []))) for n in every]}')
if any(len(by_name.get(name, [])) != 1 for name in every):
    sys.exit(1)

at_frame = by_name['test.at_frame'][0]['point']
check(max(abs(a - b) for a, b in zip(at_frame, want)) < 1e-3,
      f'the event at {os.environ["EVENT_POINT"]} in the frame is at the frame\'s pose plus the '
      f'offset in its own axes, in unity axes: {at_frame}, want {[round(v, 5) for v in want]}')

# The stopping frame while it was live, and the frame 30 s behind the clock throughout, which
# advances and so is live: both at their frame's origin.
for name, at in placed.items():
    p = by_name[name][0]['point']
    check(max(abs(a - b) for a, b in zip(p, at)) < 1e-3,
          f'{name} is at its frame: {p}, want {list(at)}')

# The robot's positions, from the pose timeline in the same axes: a fallback is where the robot
# was when the event arrived, within a sample or so of travel (0.5 m/s at 10 Hz).
robot = [tuple(r['p']) for body in bodies('gaze') for r in body.get('data', [])]
check(bool(robot), f'gaze records captured: {len(robot)}')
for name in names[1:]:
    p = by_name[name][0]['point']
    nearest = min((math.dist(p, q) for q in robot), default=math.inf)
    check(nearest < 0.1 and math.dist(p, want) > 1.0,
          f'{name} falls back to where the robot was: {p}, {nearest:.3f} m from the pose timeline')
check(not any('c3d.position_unknown' in r.get('properties', {}) for r in records),
      'no event is marked c3d.position_unknown: the robot had a pose for every one')

# The diagnostics statuses: the gripper's at the mount's origin, the elbow's at the robot.
diagnostic = {r.get('properties', {}).get('component'): r['point'] for r in records
              if r['name'] == 'robot.diagnostic.degraded'}
check(set(diagnostic) == {'gripper: motor', 'arm/elbow'},
      f'both diagnostics statuses were recorded once each: {sorted(diagnostic)}')
mount = unity(triple('EVENT_FRAME_XYZ'))
if 'gripper: motor' in diagnostic:
    p = diagnostic['gripper: motor']
    check(max(abs(a - b) for a, b in zip(p, mount)) < 1e-3,
          f'the gripper status is at the frame diagnostics_frames gives it: {p}, want {list(mount)}')
if 'arm/elbow' in diagnostic:
    p = diagnostic['arm/elbow']
    nearest = min((math.dist(p, q) for q in robot), default=math.inf)
    check(nearest < 0.1, f'the elbow status, at a frame that does not resolve, falls back to where '
          f'the robot was: {p}, {nearest:.3f} m from the pose timeline')

# The clips: one started at the frame and ended at the robot through the services, one sent whole.
import subprocess
clip_records = [json.load(open(path)) for path in sorted(glob.glob(os.path.join(capture, '*-clips.json')))]
check(len(clip_records) == 1 and
      clip_records[0]['path'] == '/v0/capnp/clips/a1b2c3d4-0000-4000-8000-000000000015?version=3' and
      clip_records[0]['content_type'] == 'application/octet-stream',
      f'one clips part, on the clips route for the scene: '
      f'{[(r["path"], r["content_type"]) for r in clip_records]}')
clip_parts = json.loads(subprocess.check_output(
    [sys.executable, '/src/tools/capnp_dump.py',
     *[os.path.join(capture, r['body_file']) for r in clip_records]]))['files']
clips = {c['id']: c for part in clip_parts for c in part['clips']}
check([part['header']['part'] for part in clip_parts] == [1] and
      all(part['header']['userId'] == 'sim-robot-01' for part in clip_parts),
      f'the clips part is part 1, from the device: {[part["header"] for part in clip_parts]}')
picked = [c for c in clips.values() if c['title'] == 'Pick at the fixture']
sent = clips.get('test.sent_clip')
check(len(clips) == 2 and len(picked) == 1 and sent is not None,
      f'both clips were sent: {sorted(clips)}')
if picked:
    c = picked[0]
    check(len(c['id']) == 36 and c['tags'] == ['pick', 'fixture'] and
          c['properties'] == {'attempt': 1.0},
          f'the started clip has a generated id, its tags and its property: {c}')
    check(c['start'] is not None and max(abs(a - b) for a, b in zip(c['start'], want)) < 1e-3,
          f'the started clip starts at the frame, as the event there is: {c["start"]}')
    nearest = min((math.dist(c['end'], q) for q in robot), default=math.inf) if c['end'] else math.inf
    check(nearest < 0.1, f'the clip ended with no frame ends where the robot was: {c["end"]}')
    check(c['endMs'] - c['startMs'] > 6000,
          f'the clip spans the 6.5 s between its start and end: {c["endMs"] - c["startMs"]} ms')
if sent is not None:
    check(abs(sent['endMs'] - sent['startMs'] - 2000) < 50 and sent['start'] is None and
          sent['end'] is None and sent['tags'] == [],
          f'the clip sent whole spans its two stamps, 2 s, with no positions: {sent}')

fallbacks = [s for body in bodies('sensors') for series in body.get('data', [])
             if series['name'] == 'c3d.event_position_fallbacks' for s in series['data']]
last = max(fallbacks, key=lambda s: s[0])[1] if fallbacks else None
check(last == 4, f'c3d.event_position_fallbacks ends at 4, one per fallback: {last}')

with open(os.path.join(os.environ['LOGS'], 'event-node.log')) as f:
    node_log = f.read()
check("frame_id 'stopping_fixture' has had no new transform in 'map'" in node_log,
      'the node warns that the stopped frame\'s transform has stood still, naming it')
check("frame_id 'no_such_frame' does not resolve in 'map'" in node_log,
      'the node warns that the unknown frame does not resolve, naming it')
check('is not a finite number' in node_log, 'the node warns about the NaN point')

# The publisher built against 2.0.0: named, its 2.0.0 hash quoted, counted once. Its events reach
# nothing under Fast DDS, this tier's RMW, which is why the warning is the point.
EVENT_HASH_2_0_0 = 'RIHS01_afb8e299d6ab4eb601b891f7d9d04bdbc09a8bcf16c40d3aed948488b93fa0bc'
warnings = [l for l in node_log.splitlines()
            if 'different version of cognitive3d_ros_msgs' in l]
check(len(warnings) == 1 and '(/event_publisher_2_0_0)' in warnings[0],
      f'the node warns once about the 2.0.0 publisher, naming its node: {warnings}')
check(any(f'its Event type hash is {EVENT_HASH_2_0_0}' in l for l in warnings),
      'the warning quotes the type hash 2.0.0 shipped with, so the publisher was the 2.0.0 Event')
mismatched = [s for body in bodies('sensors') for series in body.get('data', [])
              if series['name'] == 'c3d.event_publishers_mismatched' for s in series['data']]
last = max(mismatched, key=lambda s: s[0])[1] if mismatched else None
check(last == 1, f'c3d.event_publishers_mismatched ends at 1, the one publisher: {last}')
print(f'  info the 2.0.0 publisher\'s events recorded: {len(by_name.get("test.from_2_0_0", []))}')
check("diagnostics_frames frame 'no_such_frame' does not resolve in 'map'" in node_log,
      'the node warns that the elbow status\'s frame does not resolve, naming it as a '
      'diagnostics_frames frame')

if failures:
    # The logs live and die inside the container, so what explains a failure is printed here.
    print('  --- the node\'s event and pose lines:')
    for line in [l for l in node_log.splitlines() if "event '" in l or 'pose' in l][-15:]:
        print('  ' + line)
    print(f'{len(failures)} event-frame assertion(s) FAILED')
    sys.exit(1)
print('  ok   events and diagnostics at a frame: placed, converted, and the fallbacks counted')
PY
}

event_frame_pass

# ---------------------------------------------------------------------------
# The h264 refusals pass.
# ---------------------------------------------------------------------------
#
# One camera in mode h264 for each way a running stream can break the contract (the gate's faults in
# core's h264_input.hpp, a chunk past the session's caps, a frame tf cannot pose), each from
# tools/fake_h264_refusal_publisher.py, which logs every message it sends with what the contract
# says becomes of it. Read back off the wire against that log: the frames it says are lost are not
# in any chunk, every frame it says is sent after them is, so the camera starts again at the next
# good IDR (and a B slice stops it for good); each loss is counted under its reason's series, in
# frames and in GOPs, and warned once by name; and forwarded = recorded + lost after the gate.
# Its stamp-based checks need the node and the publisher on one clock, which they are here.
REFUSAL_SPOOL=/tmp/c3d_h264_refusal_spool

h264_refusal_pass() {
  local capture="$CAPTURE/h264_refusals"
  local started=$SECONDS
  rm -rf "$capture" "$REFUSAL_SPOOL"
  mkdir -p "$capture"

  echo
  echo "=== h264 refusals ==="
  trap cleanup EXIT
  start refusal-stub_gateway python3 /src/tools/stub_gateway.py 8934 "$capture"
  start refusal-tf_publisher python3 /src/tools/fake_tf_publisher.py
  sleep 3

  start refusal-node /tmp/ws/install/cognitive3d_ros/lib/cognitive3d_ros/cognitive3d_node \
    --ros-args --params-file /src/tools/h264_refusal_params.yaml
  for _ in $(seq 1 30); do
    if timeout 10 ros2 lifecycle get /cognitive3d >/dev/null 2>&1; then break; fi
    sleep 1
  done
  echo "--- configure"; timeout 30 ros2 lifecycle set /cognitive3d configure
  echo "--- activate";  timeout 30 ros2 lifecycle set /cognitive3d activate
  # The session's pose reference is decided within a second of this, from tf already flowing, and
  # each stream begins only once the node has subscribed to it: every message counts.
  sleep 2
  echo "--- publishing the streams"
  timeout 90 python3 /src/tools/fake_h264_refusal_publisher.py \
    --log "$LOGS/h264_refusals_published.jsonl" > "$LOGS/refusal-publisher.log" 2>&1 ||
    { echo "  (the refusal publisher failed; its log follows)"; tail -20 "$LOGS/refusal-publisher.log"; }
  echo "--- deactivate"; timeout 30 ros2 lifecycle set /cognitive3d deactivate
  sleep 4
  cleanup
  trap - EXIT
  sleep 1

  CAPTURE_DIR="$capture" LOGS="$LOGS" python3 - <<'PY'
import glob
import json
import os
import subprocess
import sys

capture = os.environ['CAPTURE_DIR']
logs = os.environ['LOGS']
failures = []


def check(condition, message):
    print(('  ok   ' if condition else '  FAIL ') + message)
    if not condition:
        failures.append(message)


published = {}
with open(os.path.join(logs, 'h264_refusals_published.jsonl')) as f:
    for line in f:
        entry = json.loads(line)
        published.setdefault(entry['camera'], []).append(entry)
with open(os.path.join(logs, 'refusal-node.log')) as f:
    node_log = f.read()

# What each camera's warning says, beside the reason's name: a phrase of the gate's own text, so a
# loss counted under the right name for the wrong cause shows.
SAYS = {
    'format': "format is 'h265', not 'h264'",
    'not_annex_b': 'length-prefixed (avcC) framing is not taken',
    'not_one_access_unit': 'a message holds 2 picture(s)',
    'unsupported_profile': 'High 10 profile (profile_idc 110)',
    'unreadable_parameter_sets': 'the SPS cannot be read at constraint_set flags',
    'waiting_for_parameter_sets': 'which neither it nor any message before it carried',
    'parameter_sets_changed': 'carries an SPS unlike the one its IDR had',
    'frame_num_gap': 'frame_num went from 3 to 5',
    'backward_stamp': "is earlier than the frame's before it in the same GOP",
    'session_refused': 'a GOP passed the 8 MiB a chunk holds after 7 frames',
    'b_slice': 'the stream has B-frames',
    'no_pose': 'a frame has no frame_id',
    'packet_disagrees': 'a packet is flagged a keyframe, but its bytes hold no IDR slice',
}
# bad_packet's format loss is its hevc GOP, said in FFMPEGPacket's own terms.
SAYS_FOR = {('bad_packet', 'format'): "encoding 'hevc;yuv420p;bgr8;bgr8' names the codec 'hevc'"}

files = sorted(glob.glob(os.path.join(capture, '*-camera.bin')))
check(bool(files), f'camera chunks captured: {len(files)}')
if not files:
    sys.exit(1)
extract = os.path.join(logs, 'h264_refusals')
chunks = json.loads(subprocess.check_output(
    [sys.executable, '/src/tools/capnp_dump.py', '--extract-h264', extract, *files]))['files']
chunks = [c for c in chunks if c['stream'] == 'camera']
series = {}
for path in sorted(glob.glob(os.path.join(capture, '*-sensors.json'))):
    for s in json.load(open(path))['body'].get('data', []):
        series.setdefault(s['name'], []).extend(v for _, v in s['data'])


def last(name):
    """A count for the session so far, so its largest sample is its last."""
    values = series.get(name)
    return max(values) if values else None


check(set(c['cameraId'] for c in chunks) <= set(published),
      'every chunk carries one of the refusal cameras\' names')
for camera in published:
    sent = [e for e in published[camera] if e['expect'] == 'sent']
    lost = [e for e in published[camera] if e['expect'] == 'lost']
    mine = sorted((c for c in chunks if c['cameraId'] == camera), key=lambda c: c['seq'])
    times = [f['time'] for c in mine for f in c['frames']]

    def recorded(entry):
        # The wire time is the stamp mapped through the node's clock, to the millisecond.
        ms = entry['stamp_ns'] / 1e6
        return any(abs(t - ms) <= 3 for t in times)

    first_lost = min(e['step'] for e in lost)
    stray = [e['step'] for e in lost if recorded(e)]
    check(not stray, f'{camera}: no frame the stream broke reached a chunk ({len(lost)} lost; '
                     f'recorded anyway: {stray[:6]})')
    unknown = [t for t in times if not any(abs(t - e['stamp_ns'] / 1e6) <= 3 for e in sent)]
    check(not unknown, f'{camera}: every recorded frame is one published as good '
                       f'({len(times)} recorded; others: {unknown[:4]})')
    missing = [e['step'] for e in sent if e['step'] > first_lost and not recorded(e)]
    check(not missing, f'{camera}: every good frame after the first broken one was recorded, '
                       f'from the next good IDR on ({missing[:6]} missing)')
    # Each run of lost frames ends at an IDR that is sent: the camera starts again there.
    stream = published[camera]
    resumes = [b for a, b in zip(stream, stream[1:])
               if a['expect'] == 'lost' and b['expect'] == 'sent']
    if camera == 'b_frames':
        broke_at = next(e for e in stream if e['step'] == first_lost)['stamp_ns'] / 1e6
        check(not resumes and not any(t > broke_at for t in times),
              f'{camera}: nothing is recorded after the first B slice, good GOPs included')
        check(f"camera '{camera}' (h264) on /refusal/{camera}/video: the stream has B-frames"
              in node_log and 'Nothing more is sent from it this session' in node_log,
              f'{camera}: the node says the camera records nothing more this session')
    else:
        check(bool(resumes) and all(e['idr'] and recorded(e) for e in resumes),
              f'{camera}: after each broken stretch, sending starts again at an IDR '
              f'({len(resumes)} times)')

    prefix = f'c3d.camera.{camera}.h264_'
    want_frames, want_gops = {}, {}
    previous = None
    for e in stream:
        if e['expect'] == 'lost':
            want_frames[e['reason']] = want_frames.get(e['reason'], 0) + 1
            if previous is None or previous['expect'] != 'lost':
                want_gops[e['reason']] = want_gops.get(e['reason'], 0) + 1
        previous = e
    counted = sorted(n[len(prefix + 'frames_lost.'):] for n in series
                     if n.startswith(prefix + 'frames_lost.'))
    check(counted == sorted(want_frames),
          f'{camera}: losses counted under {sorted(want_frames)} alone: {counted}')
    for reason in want_frames:
        frames = last(prefix + 'frames_lost.' + reason)
        gops = last(prefix + 'gops_broken.' + reason)
        check(frames == want_frames[reason] and gops == want_gops[reason],
              f'{camera}: {prefix}frames_lost.{reason} {frames} and gops_broken.{reason} {gops}, '
              f'for {want_frames[reason]} frames lost in {want_gops[reason]} GOPs')
        lines = [line for line in node_log.splitlines()
                 if f"camera '{camera}' (h264)" in line and
                 f'counted in {prefix}frames_lost.{reason}' in line]
        says = SAYS_FOR.get((camera, reason), SAYS[reason])
        check(len(lines) == 1 and says in lines[0],
              f'{camera}: warned once of {reason}, saying "{says}" ({len(lines)} warnings)')
    forwarded, frames, after = (last(prefix + 'forwarded'), last(f'c3d.camera.{camera}.frames'),
                                last(prefix + 'lost_after_gate'))
    check(None not in (forwarded, frames, after) and forwarded == frames + after and
          frames == len(times),
          f'{camera}: forwarded {forwarded} = recorded {frames} + lost after the gate {after}, '
          f'and {len(times)} frames reached chunks')
    check([c['seq'] for c in mine] == list(range(len(mine))) and
          all(c['frames'] and c['frames'][0]['keyframe'] for c in mine),
          f'{camera}: {len(mine)} chunks, numbered from 0, each opening on a keyframe')

# The IDRs of no_parameter_sets that carried no SPS, once the camera had seen one, went out with the
# cached SPS and PPS put back in front of them.
put_back = [e for e in published['no_parameter_sets']
            if e['expect'] == 'sent' and e['idr'] and not e['sps']]
check(last('c3d.camera.no_parameter_sets.h264_parameter_sets_inserted') == len(put_back),
      f'no_parameter_sets: {len(put_back)} IDRs sent with their parameter sets put back: '
      f'{last("c3d.camera.no_parameter_sets.h264_parameter_sets_inserted")}')
# big_gop's padded GOP was cut where it passed the cap, not dropped: its chunk of 7 frames is sent.
big = [c for c in chunks if c['cameraId'] == 'big_gop']
check(any(len(c['frames']) == 7 for c in big),
      f'big_gop: the GOP that passed 8 MiB went out as a chunk of its first 7 frames: '
      f'{[len(c["frames"]) for c in big]}')

# Every chunk is still a closed GOP that decodes on its own, to exactly its frames.
undecodable = []
for chunk in chunks:
    decoded = subprocess.run(
        ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-f', 'h264', '-i', chunk['extracted'],
         '-vsync', 'passthrough', '-f', 'rawvideo', '-pix_fmt', 'gray', '-'],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    want = len(chunk['frames']) * chunk['width'] * chunk['height']
    if decoded.returncode != 0 or len(decoded.stdout) != want:
        undecodable.append((chunk['cameraId'], chunk['seq'], decoded.returncode,
                            len(decoded.stdout), want))
check(not undecodable and all(c['keyframesMatchNalTypes'] for c in chunks),
      f'every refusal camera\'s chunk decodes with ffmpeg to its frames ({len(chunks)} chunks): '
      f'{undecodable[:3]}')

if failures:
    print('  --- the node\'s h264 warnings:')
    for line in [l for l in node_log.splitlines() if '(h264)' in l][-20:]:
        print('  ' + line[:400])
    print(f'{len(failures)} h264 refusal assertion(s) FAILED')
    sys.exit(1)
print('  ok   h264 refusals: each warned once, counted by reason, and recovered at the next good IDR')
PY
  echo "  (the h264 refusals pass took $((SECONDS - started)) s)"
}

h264_refusal_pass

echo
echo "synthetic integration: captures, the scan plane under gltf_authored and unity, events at a frame, and h264 refusals"
