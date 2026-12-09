"""Publishes H.264, one access unit a message, for a camera in mode h264, a CameraInfo beside it,
and the camera's optical frame in tf. In any of the three message types the mode takes
(--message):

  compressed_video   foxglove_msgs/msg/CompressedVideo, format "h264", on .../video (the default)
  ffmpeg_packet      ffmpeg_image_transport_msgs/msg/FFMPEGPacket as ffmpeg_image_transport 3.x
                     publishes it, on .../image_raw/ffmpeg: encoding "h264;yuv420p;bgr8;bgr8", the
                     keyframe flag (AV_PKT_FLAG_KEY) on each IDR, pts counting frames from 0
  compressed_image   sensor_msgs/msg/CompressedImage, format "h264", as Isaac ROS's encoder
                     publishes it, on .../image_compressed

The stream has the shape a station's cameras were read to have: High profile, a GOP of --gop frames
with no B-frames, SPS and PPS repeated before every IDR, NO access unit delimiter, Annex B. It is
encoded once at start-up by the container's ffmpeg from `testsrc`, whose burnt-in frame counter
shows a human that a chunk plays, then published in a loop from its first IDR at --rate, stamped
with the wall clock as it is published.

  python3 fake_compressed_video_publisher.py                   # camera0: 848x480, 30 Hz, 6 Mbit/s
  python3 fake_compressed_video_publisher.py --camera 1 --size 1920x1080 --rate 6.6 --kbps 3600
  python3 fake_compressed_video_publisher.py --camera 2 --message ffmpeg_packet

The camera is its own optical frame, `cameraN_color_optical_frame`, the messages' frame_id, and
this publishes it as a static transform from `--parent` at `--pose` (x,y,z,qx,qy,qz,qw).
`--lagging-parent` publishes the parent itself under `map`, as a moving mount, the way
a slow localiser or arm driver publishes it: at 20 Hz, stamped 50 ms in the past, and silent for
`--pause-s` once every `--pause-every-s`. A frame then waits for tf at its stamp, takes the newest
pose early in a silence, and is dropped as its pose grows too old later in one.

Runs inside the ROS test container; nothing imports it. Standard library, rclpy, tf2_ros and the
message package of the type it publishes (foxglove_msgs, ffmpeg_image_transport_msgs or
sensor_msgs).
"""
import argparse
import array
import math
import os
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

# Each message type: the topic under /capture/cameraN/color it is published on.
TOPICS = {
    'compressed_video': 'video',
    'ffmpeg_packet': 'image_raw/ffmpeg',
    'compressed_image': 'image_compressed',
}
# libav's AV_PKT_FLAG_KEY, which ffmpeg_image_transport copies into FFMPEGPacket.flags.
AV_PKT_FLAG_KEY = 0x1

# The horizontal field of view the CameraInfo describes, in degrees.
HFOV_DEGREES = 69.0
# The lagging mount: its rate, how far behind its stamps are, and the circle it moves on in map.
MOUNT_HZ = 20.0
MOUNT_LAG_S = 0.05
MOUNT_RADIUS_M = 0.5


def transform(parent, child, stamp, xyz, quaternion):
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
    (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
     t.transform.rotation.w) = quaternion
    return t


def mount_silent(elapsed, pause_s, pause_every_s):
    """Whether the lagging mount publishes nothing `elapsed` seconds after the publisher started:
    the last `pause_s` of every `pause_every_s`."""
    return pause_s > 0 and elapsed % pause_every_s >= pause_every_s - pause_s


def nal_units(stream):
    """(offset of the start code, NAL type, offset of the header byte) of every NAL unit."""
    out = []
    i, n = 0, len(stream)
    while i + 2 < n:
        if stream[i] == 0 and stream[i + 1] == 0 and stream[i + 2] == 1:
            offset = i - 1 if i > 0 and stream[i - 1] == 0 else i
            out.append((offset, stream[i + 3] & 0x1F if i + 3 < n else 0, i + 3))
            i += 3
        else:
            i += 1
    return out


def access_units(stream):
    """The stream cut into access units: a new one begins at an AUD, SEI, SPS or PPS after a
    slice, or at a slice beginning a picture (first_mb_in_slice 0, whose ue(v) is the single bit 1,
    so the byte after the header has its top bit set) after a slice."""
    nals = nal_units(stream)
    units, start, has_slice = [], None, False
    for offset, kind, header in nals:
        is_slice = kind in (1, 5)
        if has_slice and (kind in (6, 7, 8, 9) or
                          (is_slice and header + 1 < len(stream) and stream[header + 1] & 0x80)):
            units.append(stream[start:offset])
            start, has_slice = None, False
        if start is None:
            start = offset
        has_slice = has_slice or is_slice
    if start is not None:
        units.append(stream[start:])
    return units


def is_keyframe(unit):
    return any(kind == 5 for _, kind, _ in nal_units(unit))


def encode(width, height, rate, gop, kbps, seconds):
    """The clip, as bytes: --seconds of testsrc rounded to whole GOPs."""
    frames = max(1, round(seconds * rate / gop)) * gop
    with tempfile.TemporaryDirectory() as directory:
        path = os.path.join(directory, 'clip.h264')
        subprocess.run(
            ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-y', '-f', 'lavfi',
             '-i', f'testsrc=size={width}x{height}:rate={rate}', '-frames:v', str(frames),
             '-c:v', 'libx264', '-preset', 'veryfast', '-profile:v', 'high',
             '-pix_fmt', 'yuv420p', '-bf', '0', '-g', str(gop), '-keyint_min', str(gop),
             '-sc_threshold', '0', '-b:v', f'{kbps}k', '-maxrate', f'{kbps}k',
             '-bufsize', f'{2 * kbps}k', '-x264-params', 'repeat-headers=1:aud=0',
             '-an', '-f', 'h264', path],
            check=True)
        with open(path, 'rb') as handle:
            return handle.read()


def message_type(kind):
    """The message class for --message, imported only when asked for, so a host without one
    package can still publish the others."""
    if kind == 'compressed_video':
        from foxglove_msgs.msg import CompressedVideo
        return CompressedVideo
    if kind == 'ffmpeg_packet':
        from ffmpeg_image_transport_msgs.msg import FFMPEGPacket
        return FFMPEGPacket
    return CompressedImage


def video_message(kind, cls, unit, stamp, frame_id, width, height, pts):
    """One access unit as a message of `kind`."""
    message = cls()
    data = array.array('B', unit)
    if kind == 'compressed_video':
        message.timestamp = stamp
        message.frame_id = frame_id
        message.format = 'h264'
    else:
        message.header.stamp = stamp
        message.header.frame_id = frame_id
    if kind == 'ffmpeg_packet':
        message.width = width
        message.height = height
        message.encoding = 'h264;yuv420p;bgr8;bgr8'
        message.pts = pts
        message.flags = AV_PKT_FLAG_KEY if is_keyframe(unit) else 0
        message.is_bigendian = False
    elif kind == 'compressed_image':
        message.format = 'h264'
    message.data = data
    return message


def camera_info(width, height, frame_id, stamp):
    info = CameraInfo()
    info.header.stamp = stamp
    info.header.frame_id = frame_id
    info.width = width
    info.height = height
    focal = width / 2.0 / math.tan(math.radians(HFOV_DEGREES) / 2.0)
    info.k = [focal, 0.0, width / 2.0, 0.0, focal, height / 2.0, 0.0, 0.0, 1.0]
    info.p = [focal, 0.0, width / 2.0, 0.0, 0.0, focal, height / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.distortion_model = 'plumb_bob'
    info.d = [0.0] * 5
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--camera', type=int, default=0, help='N in /capture/cameraN/color/...')
    parser.add_argument('--message', choices=sorted(TOPICS), default='compressed_video',
                        help='the message type to publish (default: %(default)s)')
    parser.add_argument('--size', default='848x480')
    parser.add_argument('--rate', type=float, default=30.0, help='messages a second')
    parser.add_argument('--gop', type=int, default=30, help='frames from one IDR to the next')
    parser.add_argument('--kbps', type=int, default=6000)
    parser.add_argument('--seconds', type=float, default=10.0, help='length of the looped clip')
    parser.add_argument('--parent', default='map',
                        help='the optical frame\'s tf parent (default: %(default)s)')
    parser.add_argument('--pose', default='0,0,0,-0.5,0.5,-0.5,0.5',
                        help='the optical frame in --parent: x,y,z,qx,qy,qz,qw (default: the '
                             'optical rotation, at the origin)')
    parser.add_argument('--lagging-parent', action='store_true',
                        help='publish --parent itself under map, moving, late and with silences')
    parser.add_argument('--pause-s', type=float, default=1.2,
                        help='how long each silence of the lagging parent lasts')
    parser.add_argument('--pause-every-s', type=float, default=6.0,
                        help='one silence of the lagging parent in this many seconds')
    args, ros_args = parser.parse_known_args()
    pose = [float(v) for v in args.pose.split(',')]
    if len(pose) != 7:
        print('--pose wants x,y,z,qx,qy,qz,qw', file=sys.stderr)
        return 2
    width, height = (int(v) for v in args.size.split('x'))

    units = access_units(encode(width, height, args.rate, args.gop, args.kbps, args.seconds))
    if not units or not is_keyframe(units[0]):
        print('the clip has no access units, or its first is not an IDR', file=sys.stderr)
        return 2

    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = Node(f'fake_compressed_video_publisher_{args.camera}')
    base = f'/capture/camera{args.camera}/color'
    frame_id = f'camera{args.camera}_color_optical_frame'
    qos = QoSProfile(depth=60, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST)
    cls = message_type(args.message)
    topic = f'{base}/{TOPICS[args.message]}'
    video_publisher = node.create_publisher(cls, topic, qos)
    info_publisher = node.create_publisher(CameraInfo, f'{base}/camera_info', qos)
    statics = StaticTransformBroadcaster(node)
    statics.sendTransform(transform(args.parent, frame_id, node.get_clock().now().to_msg(),
                                    pose[:3], pose[3:]))
    started = time.monotonic()
    if args.lagging_parent:
        mount = TransformBroadcaster(node)

        def publish_mount():
            elapsed = time.monotonic() - started
            if mount_silent(elapsed, args.pause_s, args.pause_every_s):
                return
            angle = 0.4 * elapsed
            stamp = (node.get_clock().now() - Duration(seconds=MOUNT_LAG_S)).to_msg()
            mount.sendTransform(transform(
                'map', args.parent, stamp,
                (MOUNT_RADIUS_M * math.cos(angle), MOUNT_RADIUS_M * math.sin(angle), 1.0),
                (0.0, 0.0, math.sin(angle / 2.0), math.cos(angle / 2.0))))

        node.create_timer(1.0 / MOUNT_HZ, publish_mount)
    node.get_logger().info(
        f'{len(units)} access units, {sum(1 for u in units if is_keyframe(u))} keyframes, '
        f'{width}x{height} as {args.message} on {topic} at {args.rate} Hz')

    period = 1.0 / args.rate
    next_time = time.monotonic()
    published = 0
    try:
        while rclpy.ok():
            for unit in units:
                if not rclpy.ok():
                    break
                next_time += period
                # Spun, not slept, so the lagging mount's timer runs between frames.
                while True:
                    delay = next_time - time.monotonic()
                    if delay <= 0:
                        break
                    rclpy.spin_once(node, timeout_sec=delay)
                stamp = node.get_clock().now().to_msg()
                video_publisher.publish(video_message(args.message, cls, unit, stamp, frame_id,
                                                      width, height, published))
                if published % max(1, round(args.rate)) == 0:
                    info_publisher.publish(camera_info(width, height, frame_id, stamp))
                published += 1
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
