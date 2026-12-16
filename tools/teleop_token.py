#!/usr/bin/env python3
"""Mint a room token for cognitive3d_ros_teleop, for a server you hold the API key of.

A token is what lets a robot, or an operator, into one teleop room. It names the room, the
identity and what that identity may do there, and it is signed with the server's API secret, so
it is minted where the secret lives and handed to the robot: the secret itself never goes on a
robot.

Reads `LIVEKIT_API_KEY` and `LIVEKIT_API_SECRET` from the process environment and prints the
token alone on standard output.

  ros2 run cognitive3d_ros_teleop teleop_token.py robot spot-3              # for the robot
  ros2 run cognitive3d_ros_teleop teleop_token.py operator spot-3 dana      # for an operator

The names follow one convention, which is how an operator's client finds robots: robot NAME is
identity `robot:NAME` in room `c3d-robot-NAME`, and an operator is `operator:WHO` in that room.

A robot's token is long-lived by default, because the robot presents it every time it connects.
Shorten it with --ttl-hours, and replace the file `C3D_TELEOP_TOKEN_FILE` names before it runs
out: the node reads the file again at every connection.

From a source checkout, `uv run tools/teleop_token.py` takes the same arguments. Standard library
only.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import hmac
import json
import os
import re
import sys
import time

ROOM_PREFIX = 'c3d-robot-'
NAME = re.compile(r'^[A-Za-z0-9][A-Za-z0-9._-]{0,62}$')
ROBOT_TTL_HOURS = 24 * 30
OPERATOR_TTL_HOURS = 8


def room_of(robot: str) -> str:
    return ROOM_PREFIX + robot


def grants(role: str, robot: str) -> dict:
    """What `role` may do in the robot's room. A robot publishes its camera; an operator publishes
    nothing but data, which is what commands and requests are."""
    return {
        'room': room_of(robot),
        'roomJoin': True,
        'canPublish': role == 'robot',
        'canPublishData': True,
        'canSubscribe': True,
    }


def _segment(data: bytes) -> bytes:
    return base64.urlsafe_b64encode(data).rstrip(b'=')


def mint(api_key: str, api_secret: str, identity: str, video: dict, ttl_s: int,
         now: float | None = None) -> str:
    """A LiveKit access token: a JWT signed HS256 with the API secret."""
    issued = int(time.time() if now is None else now)
    header = _segment(json.dumps({'alg': 'HS256', 'typ': 'JWT'}, separators=(',', ':')).encode())
    # nbf a little in the past, so a server whose clock is slightly behind still accepts it.
    claims = {'iss': api_key, 'sub': identity, 'nbf': issued - 30, 'exp': issued + ttl_s,
              'video': video}
    payload = _segment(json.dumps(claims, separators=(',', ':')).encode())
    signing_input = header + b'.' + payload
    signature = _segment(hmac.new(api_secret.encode(), signing_input, hashlib.sha256).digest())
    return (signing_input + b'.' + signature).decode()


def _name(value: str) -> str:
    if not NAME.match(value):
        raise argparse.ArgumentTypeError(
            f'{value!r} is not a name: letters, digits, dot, underscore and hyphen, at most 63')
    return value


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description='Mint a teleop room token. Reads LIVEKIT_API_KEY and LIVEKIT_API_SECRET '
                    'from the environment.')
    roles = parser.add_subparsers(dest='role', required=True)
    robot = roles.add_parser('robot', help='the token a robot connects with')
    robot.add_argument('robot', type=_name, help="the robot's name")
    robot.add_argument('--ttl-hours', type=float, default=ROBOT_TTL_HOURS,
                       help=f'how long it is valid (default {ROBOT_TTL_HOURS}, thirty days)')
    operator = roles.add_parser('operator', help='the token an operator connects with')
    operator.add_argument('robot', type=_name, help="the robot's name")
    operator.add_argument('who', type=_name, help="the operator's name")
    operator.add_argument('--ttl-hours', type=float, default=OPERATOR_TTL_HOURS,
                          help=f'how long it is valid (default {OPERATOR_TTL_HOURS})')
    args = parser.parse_args(argv)

    api_key = os.environ.get('LIVEKIT_API_KEY', '').strip()
    api_secret = os.environ.get('LIVEKIT_API_SECRET', '').strip()
    if not api_key or not api_secret:
        print('set LIVEKIT_API_KEY and LIVEKIT_API_SECRET in the environment', file=sys.stderr)
        return 2
    if not 0 < args.ttl_hours <= 24 * 366:
        print('--ttl-hours must be above zero and at most a year', file=sys.stderr)
        return 2
    identity = f'robot:{args.robot}' if args.role == 'robot' else f'operator:{args.who}'
    print(mint(api_key, api_secret, identity, grants(args.role, args.robot),
               int(args.ttl_hours * 3600)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
