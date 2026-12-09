"""Publishes one short H.264 stream for each way a camera in mode h264 refuses part of a stream, for
the capture tier's refusals pass (tools/h264_refusal_params.yaml names the cameras).

Every stream is cut from the small libx264 fixtures in core/test/fixtures/h264 (64x48, GOPs of 10
and smaller): good GOPs, then a stretch that breaks the contract one way, then good GOPs again,
where the camera must start sending at the first good IDR. A B slice is the exception: it stops its
camera for the session, so everything after it is lost.

  camera                 type           what breaks
  bad_format             CompressedVideo  a GOP whose messages say format "h265"
  bad_framing            CompressedVideo  a GOP in length-prefixed (avcC) framing, not Annex B
  bad_access_unit        CompressedVideo  a message with two pictures; one with an AUD at its end
  bad_profile            CompressedVideo  GOPs in High 10, in 4:2:2 and at level 5.2
  bad_parameter_sets     CompressedVideo  an IDR whose SPS is cut short
  no_parameter_sets      CompressedVideo  the first IDR carries no SPS or PPS and none came before;
                                          later IDRs without them get the cached ones put back
  parameter_set_change   CompressedVideo  a P frame carrying an SPS unlike its IDR's
  frame_num_gap          CompressedVideo  a P frame never published
  backward_stamp         CompressedVideo  a P frame stamped earlier than the one before it
  big_gop                CompressedVideo  a GOP of P frames padded past the 8 MiB a chunk holds; an
                                          IDR padded past the 9 MiB a chunk's first frame may be
  b_frames               CompressedVideo  a GOP with B-frames
  no_pose                CompressedVideo  a GOP with no frame_id; a GOP whose frame tf never has
  bad_packet             FFMPEGPacket     a P frame flagged a keyframe; an IDR not flagged; a pts
                                          that goes back; a GOP whose encoding names hevc

Each publishes on /refusal/<camera>/video and is its own optical frame, `<camera>_optical_frame`,
static under map. The publisher waits until the node subscribes to every topic, then plays every
stream once, side by side, at --rate, stamped with the clock as each message goes out.

Every message is logged as one JSON line in --log: the camera, its stamp, whether its bytes hold an
IDR and an SPS, and what the contract says becomes of it, `sent`, or `lost` with the reason the
node must count it under. The pass's assertions read the capture against that log, so what is
expected of each stream is written once, here, beside the bytes that break it.

Runs inside the ROS test container; nothing imports it. Standard library, rclpy, tf2_ros,
foxglove_msgs and ffmpeg_image_transport_msgs.
"""
import argparse
import array
import json
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import StaticTransformBroadcaster

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fake_compressed_video_publisher import (  # noqa: E402
    AV_PKT_FLAG_KEY, access_units, is_keyframe, message_type, nal_units, transform)

FIXTURES = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'core', 'test',
                        'fixtures', 'h264')
START_CODE = b'\x00\x00\x00\x01'
# An access unit delimiter, primary_pic_type 7 (any slice type), and its stop bit.
AUD = START_CODE + b'\x09\xf0'
MIB = 1024 * 1024
# The session's caps (core's sensor_blocks.hpp): a GOP's chunk holds at most 8 MiB, and a chunk's
# first frame may be at most 9 MiB.
CHUNK_CAP = 8 * MIB
FIRST_UNIT_CAP = 9 * MIB
# The size of each padded P frame of big_gop: six fit under the cap with 0.8 MiB to spare, the
# seventh passes it by 0.4 MiB, so neither side of the line is a matter of a few bytes.
BIG_P_FILLER = int(1.2 * MIB)
BIG_IDR_FILLER = int(9.2 * MIB)
FFMPEG_ENCODING = 'h264;yuv420p;bgr8;bgr8'
# The least time between two stamps of one camera, but where a stamp is meant to go back.
MIN_STAMP_SPACING_NS = 10_000_000


def fixture(name):
    with open(os.path.join(FIXTURES, name + '.h264'), 'rb') as handle:
        return access_units(handle.read())


def nal_spans(unit):
    """(start, end, type) of each NAL unit, start at its start code."""
    nals = nal_units(unit)
    return [(offset, nals[i + 1][0] if i + 1 < len(nals) else len(unit), kind)
            for i, (offset, kind, _) in enumerate(nals)]


def nal_of(unit, kind):
    """The first NAL unit of `kind`, with its start code."""
    return next(unit[start:end] for start, end, k in nal_spans(unit) if k == kind)


def has_nal(unit, kind):
    return any(k == kind for _, _, k in nal_spans(unit))


def length_prefixed(unit):
    """The unit in avcC framing: each NAL unit after a 4-byte big-endian length, no start codes."""
    out = b''
    for (_, end, _), (_, _, header) in zip(nal_spans(unit), nal_units(unit)):
        payload = unit[header:end]
        out += len(payload).to_bytes(4, 'big') + payload
    return out


def with_short_sps(unit):
    """The unit with its SPS cut to its header and profile_idc: unreadable."""
    out = b''
    for start, end, kind in nal_spans(unit):
        out += START_CODE + b'\x67\x64' if kind == 7 else unit[start:end]
    return out


def filler(size):
    """A filler data NAL unit (type 12) of about `size` bytes: 0xFF, then the stop bit."""
    return START_CODE + b'\x0c' + b'\xff' * size + b'\x80'


class Streams:
    """The fixtures' GOPs, handed out in turn so consecutive GOPs are not the same bytes."""

    def __init__(self):
        units = fixture('gop10_64x48')
        self.gops = [units[i:i + 10] for i in range(0, len(units), 10)]
        self.turn = 0

    def gop(self):
        gop = self.gops[self.turn % len(self.gops)]
        self.turn += 1
        return list(gop)

    def good(self, count):
        return [item(u) for _ in range(count) for u in self.gop()]


def item(unit, expect='sent', reason=None, **fields):
    return dict(unit=unit, expect=expect, reason=reason, **fields)


def lost(units, reason, **fields):
    return [item(u, 'lost', reason, **fields) for u in units]


def scenarios():
    """camera -> (message kind, the items it publishes in order)."""
    s = Streams()
    out = {}

    out['bad_format'] = ('compressed_video',
                         s.good(2) + lost(s.gop(), 'format', format='h265') + s.good(2))

    out['bad_framing'] = ('compressed_video',
                          s.good(2) + lost([length_prefixed(u) for u in s.gop()], 'not_annex_b') +
                          s.good(2))

    # Two pictures in one message, then a message whose AUD is past its start (the next access
    # unit's delimiter, cut on the wrong side): each breaks its GOP from there to the next IDR.
    two, aud = s.gop(), s.gop()
    out['bad_access_unit'] = (
        'compressed_video',
        s.good(2) + [item(u) for u in two[:4]] +
        lost([two[4] + two[5]] + two[6:], 'not_one_access_unit') + s.good(1) +
        [item(u) for u in aud[:3]] + lost([aud[3] + AUD] + aud[4:], 'not_one_access_unit') +
        s.good(2))

    out['bad_profile'] = (
        'compressed_video',
        s.good(2) + lost(fixture('high10_64x48'), 'unsupported_profile') + s.good(1) +
        lost(fixture('yuv422_64x48'), 'unsupported_profile') + s.good(1) +
        lost(fixture('level52_64x48'), 'unsupported_profile') + s.good(2))

    short = s.gop()
    out['bad_parameter_sets'] = (
        'compressed_video',
        s.good(2) + lost([with_short_sps(short[0])] + short[1:], 'unreadable_parameter_sets') +
        s.good(2))

    # SPS and PPS on the first IDR only: frames 5 to 11 carry none. Played from frame 5 first, the
    # IDR refers to parameter sets nothing has sent. Then from frame 0, which sends them, and the
    # IDRs at 5 and 10 after it get them put back from the cache.
    once = fixture('headers_once_64x48')
    out['no_parameter_sets'] = (
        'compressed_video',
        lost(once[5:10], 'waiting_for_parameter_sets') + [item(u) for u in once] +
        [item(u) for u in once[5:]])

    change = s.gop()
    main_sps = nal_of(fixture('main_64x48')[0], 7)
    out['parameter_set_change'] = (
        'compressed_video',
        s.good(2) + [item(u) for u in change[:5]] +
        lost([main_sps + change[5]] + change[6:], 'parameter_sets_changed') + s.good(2))

    # Frame 4 is never published, so frame 5's frame_num skips one.
    gap = s.gop()
    out['frame_num_gap'] = (
        'compressed_video',
        s.good(2) + [item(u) for u in gap[:4]] + lost(gap[5:], 'frame_num_gap') + s.good(2))

    back = s.gop()
    out['backward_stamp'] = (
        'compressed_video',
        s.good(2) + [item(u) for u in back[:5]] +
        [item(back[5], 'lost', 'backward_stamp', stamp_back_s=0.02)] +
        lost(back[6:], 'backward_stamp') + s.good(2))

    # A GOP whose chunk passes 8 MiB at its eighth frame: the seven before it are sent, a chunk that
    # ends the GOP early and still decodes. Then an IDR alone past 9 MiB: its whole GOP is lost.
    padded = s.gop()
    big = [item(padded[0])]
    size = len(AUD) + len(padded[0])
    for unit in padded[1:]:
        unit = unit + filler(BIG_P_FILLER)
        size += len(AUD) + len(unit)
        big.append(item(unit) if size <= CHUNK_CAP else item(unit, 'lost', 'session_refused'))
    huge = s.gop()
    huge[0] = huge[0] + filler(BIG_IDR_FILLER)
    assert len(huge[0]) > FIRST_UNIT_CAP
    out['big_gop'] = ('compressed_video',
                      s.good(2) + big + s.good(1) + lost(huge, 'session_refused') + s.good(2))

    # Decode order IDR, P, B, B, P, ...: the IDR and the first P are sent, then the B slice stops
    # the camera, and every frame after it, good GOPs included, is lost to it.
    bframes = fixture('bframes_64x48')
    out['b_frames'] = ('compressed_video',
                       s.good(2) + [item(u) for u in bframes[:2]] +
                       lost(bframes[2:] + [i['unit'] for i in s.good(2)], 'b_slice'))

    out['no_pose'] = ('compressed_video',
                      s.good(2) + lost(s.gop(), 'no_pose', frame_id='') + s.good(1) +
                      lost(s.gop(), 'no_pose', frame_id='nowhere_optical_frame') + s.good(2))

    flagged, unflagged, pts_back = s.gop(), s.gop(), s.gop()
    out['bad_packet'] = (
        'ffmpeg_packet',
        s.good(2) +
        [item(u) for u in flagged[:4]] +
        [item(flagged[4], 'lost', 'packet_disagrees', key_flag=True)] +
        lost(flagged[5:], 'packet_disagrees') + s.good(1) +
        [item(unflagged[0], 'lost', 'packet_disagrees', key_flag=False)] +
        lost(unflagged[1:], 'packet_disagrees') + s.good(1) +
        [item(u) for u in pts_back[:5]] +
        [item(pts_back[5], 'lost', 'packet_disagrees', pts_back=True)] +
        lost(pts_back[6:], 'packet_disagrees') + s.good(1) +
        lost(s.gop(), 'format', encoding='hevc;yuv420p;bgr8;bgr8') + s.good(2))
    return out


def build(kind, cls, entry, frame_id):
    """The message for one item, stamp and pts left for publishing."""
    message = cls()
    unit = entry['unit']
    if kind == 'compressed_video':
        message.frame_id = entry.get('frame_id', frame_id)
        message.format = entry.get('format', 'h264')
    else:
        message.header.frame_id = entry.get('frame_id', frame_id)
        message.width, message.height = 64, 48
        message.encoding = entry.get('encoding', FFMPEG_ENCODING)
        key = entry.get('key_flag', is_keyframe(unit))
        message.flags = AV_PKT_FLAG_KEY if key else 0
        message.is_bigendian = False
    message.data = array.array('B', unit)
    return message


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--rate', type=float, default=20.0, help='messages a second, per camera')
    parser.add_argument('--log', required=True, help='where to write one JSON line a message')
    parser.add_argument('--wait-s', type=float, default=30.0,
                        help='how long to wait for the node to subscribe to every topic')
    args, ros_args = parser.parse_known_args()

    streams = scenarios()
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = Node('fake_h264_refusal_publisher')
    qos = QoSProfile(depth=60, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST)
    statics = StaticTransformBroadcaster(node)
    statics.sendTransform([
        transform('map', f'{camera}_optical_frame', node.get_clock().now().to_msg(),
                  (0.2 * i, 1.0, 1.0), (-0.5, 0.5, -0.5, 0.5))
        for i, camera in enumerate(streams)])
    cameras = []
    for camera, (kind, items) in streams.items():
        cls = message_type(kind)
        publisher = node.create_publisher(cls, f'/refusal/{camera}/video', qos)
        messages = [build(kind, cls, entry, f'{camera}_optical_frame') for entry in items]
        cameras.append((camera, kind, items, messages, publisher))

    deadline = time.monotonic() + args.wait_s
    while any(p.get_subscription_count() == 0 for *_, p in cameras) and \
            time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    unmatched = [c for c, *_, p in cameras if p.get_subscription_count() == 0]
    node.get_logger().info(f'{len(cameras) - len(unmatched)} of {len(cameras)} topics subscribed'
                           + (f'; never: {unmatched}' if unmatched else ''))
    # A moment for the node's side of each match, then every stream at once.
    end = time.monotonic() + 1.5
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    period = 1.0 / args.rate
    next_time = time.monotonic()
    last_stamp = {}
    pts = {}
    with open(args.log, 'w') as log:
        for step in range(max(len(items) for _, _, items, _, _ in cameras)):
            next_time += period
            while True:
                delay = next_time - time.monotonic()
                if delay <= 0:
                    break
                rclpy.spin_once(node, timeout_sec=delay)
            for camera, kind, items, messages, publisher in cameras:
                if step >= len(items):
                    continue
                entry, message = items[step], messages[step]
                stamp_ns = node.get_clock().now().nanoseconds
                if entry.get('stamp_back_s'):
                    stamp_ns = last_stamp[camera] - int(entry['stamp_back_s'] * 1e9)
                elif camera in last_stamp:
                    # A 9 MiB message holds the loop up, and the steps after it go out in a burst:
                    # their stamps are kept apart, so each frame on the wire, stored to the
                    # millisecond, is still matched to one line of the log.
                    stamp_ns = max(stamp_ns, last_stamp[camera] + MIN_STAMP_SPACING_NS)
                last_stamp[camera] = stamp_ns
                stamp = Time(nanoseconds=stamp_ns).to_msg()
                if kind == 'compressed_video':
                    message.timestamp = stamp
                else:
                    message.header.stamp = stamp
                    # Frames counted from 0, as ffmpeg_image_transport does; one goes back by 1.
                    pts[camera] = pts.get(camera, -1) + 1
                    message.pts = pts[camera] - 2 if entry.get('pts_back') else pts[camera]
                publisher.publish(message)
                unit = entry['unit']
                log.write(json.dumps({
                    'camera': camera, 'step': step, 'stamp_ns': stamp_ns,
                    'idr': has_nal(unit, 5), 'sps': has_nal(unit, 7), 'bytes': len(unit),
                    'expect': entry['expect'], 'reason': entry['reason']}) + '\n')
    node.get_logger().info('every stream played')
    # Long enough for the last messages to be delivered and the last frames held for tf posed.
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
