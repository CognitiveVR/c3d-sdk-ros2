# Teleoperation

**Provisional, optional, and a separate package.** `cognitive3d_ros_teleop` lets an operator see a
robot's camera and drive its base from somewhere else. It is not part of `cognitive3d_ros`: that
node records and cannot command a robot, and it stays that way on every robot that does not
install this package. Its parameters, wire format and requests may change in a minor release; the
[changelog](../CHANGELOG.md) says how to migrate when they do.

The node keeps the robot connected to a room on a [LiveKit](https://livekit.io) server, either
LiveKit Cloud or one you host. The robot and the operator each make one outbound connection to
that server and none to each other, so it works the same behind any NAT or firewall that allows
outbound traffic, and a robot is online for as long as its node runs.

What an operator can do in this version: see one camera, and command the base's velocity. Arms,
grippers and other topics are not commanded.

## What keeps the robot safe

Every rule below is enforced on the robot, whatever the operator's client sends.

- **One operator at a time.** An operator asks for control and holds it until they give it up,
  leave, go quiet for `lease_idle_timeout_s`, or the link drops. Commands from anyone else are
  ignored. Who sent a command is the identity the server authenticated from their token, never
  something the command says about itself.
- **The robot sets the speed.** A command is a fraction of the limits in the robot's own params
  file. No client can ask for more than `max_linear_x_mps`.
- **Silence stops the robot.** With no accepted command for `deadman_timeout_s`, 0.3 s by default,
  the node publishes zero. It does the same the moment the link drops or the operator leaves.
- **Old commands are dropped.** A command that arrives out of order, or later than the best delay
  seen on this connection by more than `max_command_lateness_s`, is not acted on, so a burst that
  sat in a queue is not replayed.
- **Speed grows gradually and falls at once.** `max_linear_accel_mps2` limits how fast a speed may
  grow. Slowing down and stopping are never delayed.
- **The local stop wins.** Publishing `true` on `~/stop` stops the robot, takes control away and
  refuses every request for it until someone calls `~/clear_stop` on the robot's own graph. An
  operator can stop the robot remotely too, and cannot clear the local stop.
- **Stopping the node is the kill switch.** It publishes zero on its way out.

> [!WARNING]
> None of this is a safety-rated stop. The node gates what it publishes on one topic and nothing
> else. A robot that can hurt someone needs its stop in hardware, below that topic, and a base
> controller that stops by itself when commands stop arriving.

If anything else on the robot publishes velocity commands, such as Nav2, do not point
`cmd_vel_topic` at the topic the base obeys. Give teleop its own input on a velocity multiplexer
such as `twist_mux`, with the priority you want. While an operator holds control the node
publishes continuously, zero included.

## Install

Build the package from source, in the same workspace as the rest of the SDK. It needs the LiveKit
C++ SDK, version 1.11.0 or newer, which has no apt package: download the release for your
architecture from <https://github.com/livekit/client-sdk-cpp/releases>, unpack it, and point CMake
at it.

```bash
colcon build --packages-up-to cognitive3d_ros_teleop \
  --cmake-args -DLiveKit_DIR=/opt/livekit-sdk/lib/cmake/LiveKit
```

The build copies the SDK's two libraries beside the package's own. Without `LiveKit_DIR` the
package still builds and its tests still run, and the node it produces refuses to start and says
why.

LiveKit's prebuilt SDK for Linux needs glibc 2.39, which Ubuntu 24.04 has and Ubuntu 22.04 does
not. On ROS 2 Humble, build the LiveKit SDK from source first. The release debs do not carry this
package yet.

## Run

1. Mint a token for the robot, on a machine that holds the server's API key and secret. The secret
   never goes on the robot.

   ```bash
   export LIVEKIT_API_KEY=<key> LIVEKIT_API_SECRET=<secret>
   ros2 run cognitive3d_ros_teleop teleop_token.py robot spot-3 > spot-3.token
   ```

2. On the robot, put the token where the node reads it. It is never a parameter: a params file
   that sets `token` is refused.

   ```bash
   export C3D_TELEOP_TOKEN_FILE=/etc/cognitive3d/teleop.token
   ```

   `C3D_TELEOP_TOKEN` holds the token itself instead. The file is read again at every connection,
   so a token can be replaced without restarting the node.

3. Copy the params file, set `server_url`, your limits, `cmd_vel_topic` and `camera.topic`, and
   launch:

   ```bash
   cp "$(ros2 pkg prefix cognitive3d_ros_teleop)/share/cognitive3d_ros_teleop/config/teleop.yaml" ~/cognitive3d/teleop.yaml
   ros2 launch cognitive3d_ros_teleop teleop.launch.py params_file:="$HOME/cognitive3d/teleop.yaml"
   ```

   The node logs `online in room 'c3d-robot-spot-3' as 'robot:spot-3'` once it has joined, and
   tries again every five seconds until it has.

4. Mint an operator's token the same way, with `teleop_token.py operator spot-3 dana`, and join
   from an operator's client. Fovea's Teleop panel is one.

Robot `NAME` is identity `robot:NAME` in room `c3d-robot-NAME`, and an operator is `operator:WHO`
in that room. An operator's client finds robots by that room prefix.

## Parameters

| parameter | default | what it sets |
| -- | -- | -- |
| `server_url` | none, required | The LiveKit server. `wss://`; `ws://` is accepted for a server on this machine only |
| `allow_insecure_url` | `false` | Accept `ws://` to another host. The token then crosses the network unencrypted |
| `cmd_vel_topic` | `cmd_vel` | Where commands are published |
| `cmd_vel_stamped` | `false` | Publish `geometry_msgs/TwistStamped` instead of `Twist` |
| `cmd_vel_frame_id` | `base_link` | The `frame_id` of a stamped command |
| `publish_rate_hz` | `20.0` | How often a command is published while an operator holds control |
| `max_linear_x_mps` | `0.5` | Forward speed at full scale |
| `max_linear_x_reverse_mps` | `0.25` | Reverse speed at full scale |
| `max_linear_y_mps` | `0.0` | Sideways speed at full scale; zero disables the axis |
| `max_yaw_rate_radps` | `1.0` | Turn rate at full scale |
| `max_linear_accel_mps2` | `1.0` | How fast a linear speed may grow; zero is no limit |
| `max_yaw_accel_radps2` | `3.0` | How fast the turn rate may grow; zero is no limit |
| `deadman_timeout_s` | `0.3` | Zero is published once no command has been accepted for this long |
| `max_command_lateness_s` | `0.25` | A command later than the best delay seen by more than this is dropped |
| `lease_idle_timeout_s` | `10.0` | An operator who sends nothing for this long loses control |
| `stop_hold_s` | `0.5` | How long zero keeps being published after control ends |
| `operators` | `[]` | Identities allowed to take control; empty allows anyone the server let into the room |
| `start_stopped` | `false` | Start with the local stop latched |
| `camera.topic` | empty | The camera the operator sees; empty sends no picture |
| `camera.reliability` | `best_effort` | The camera subscription's reliability; `reliable` for a driver that offers it |
| `camera.max_bitrate_kbps` | `1500` | The most the node's own encoder may use |
| `camera.max_fps` | `30.0` | Pictures a second the node encodes at most |
| `status_rate_hz` | `5.0` | How often the robot tells the room its state |
| `recorder_node` | `/cognitive3d` | The recording node to mark with the lobby id; empty marks none |
| `lobby_id` | empty | The lobby id to use; empty makes one from the room and the start time |

Out-of-range values are refused at startup, naming the parameter.

## The camera

`camera.topic` is read according to its type on the graph.

- A `sensor_msgs/Image` in `rgb8`, `bgr8`, `rgba8`, `bgra8` or `mono8` is encoded by the node as
  H.264. The encoder follows the link: it lowers its bitrate when the path narrows and makes a
  keyframe when a viewer joins.
- A topic that already carries H.264, as `foxglove_msgs/CompressedVideo`,
  `ffmpeg_image_transport_msgs/FFMPEGPacket` or `sensor_msgs/CompressedImage` with format `h264`,
  is sent as it is, with no second encode. Each message must be one Annex B access unit, the
  stream must have no B-frames, and every keyframe must carry its SPS and PPS. The node cannot ask
  such a camera for a keyframe, so an operator who joins waits for the next one: have the camera
  make one about every second.

## Recording a teleop session

When an operator takes control, the node sets `lobby_id` on the recording node, so the robot's
session is grouped with the operator's in Session Replay, as
[Multiplayer lobbies](sessions.md#multiplayer-lobbies) describes. The robot's status tells the
operator's client the same id, to put on its own session. To record what was commanded, add the
teleop command topic to the recording node's allowlist, as for any
[velocity command](recording.md).

## Topics and services

| name | type | what it is |
| -- | -- | -- |
| `cmd_vel_topic` | `geometry_msgs/Twist` or `TwistStamped` | published: the operator's command, as the rules above allow |
| `~/stop` | `std_msgs/Bool` | subscribed: `true` latches the local stop; `false` does nothing |
| `~/clear_stop` | `std_srvs/Trigger` | service: lifts the local stop. Control is not handed back; an operator asks again |
| `camera.topic` | see above | subscribed |

## What crosses the link

For anyone writing an operator's client. The camera is the robot's video track `camera`.

- **Commands**, operator to robot: a lossy data packet on topic `c3d.teleop.cmd`, sent to the
  robot's identity about twenty times a second. Twenty-eight bytes, little-endian: the bytes
  `C3TC`, `u8` version 1, `u8` flags (bit 0 set while the operator's input is live), `u16` zero,
  `u32` sequence number, `u32` the sender's monotonic clock in milliseconds, then three `f32`
  axes in [-1, 1]: forward, left, counter-clockwise.
- **Requests**, operator to robot: LiveKit RPC calls `c3d.teleop.acquire`, `c3d.teleop.release` and
  `c3d.teleop.stop`. A refusal's message says why.
- **Status**, robot to the room: a lossy JSON data packet on topic `c3d.teleop.status`, with the
  state (`idle`, `holding`, `driving`, `deadman`, `stopped`), the holder, the limits, the velocity
  being published, the last command accepted (`ack`, from which a client measures its round
  trip), counts of dropped commands by reason, and the lobby id.
