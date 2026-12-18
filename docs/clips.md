# Clips

A clip is a stretch of a session with a title and tags: a pick that went wrong, a docking run, a
stop an operator called. Session Replay lists a session's clips beside the ones people make there,
and plays each one. A task orchestrator, or any node that knows when something worth watching
starts and ends, makes them through three services on the Cognitive3D node.

| service | what it does |
| -- | -- |
| `~/start_clip` | Starts a clip now, or at a stamp, and returns its id. |
| `~/end_clip` | Ends a clip `~/start_clip` started, and sends it. |
| `~/send_clip` | Sends a clip that has already finished, with both its times, in one call. |

Under the shipped launch file they are `/cognitive3d/start_clip`, `/cognitive3d/end_clip` and
`/cognitive3d/send_clip`. The node creates them at configure, beside `~/start_session`, and refuses
every call while no session is running.

## Starting and ending a clip

```bash
ros2 service call /cognitive3d/start_clip cognitive3d_ros_msgs/srv/StartClip \
  "{title: 'Pick from bin 3', tags: ['pick', 'bin-3'], properties_json: '{\"attempt\": 2}'}"
```

The response carries the clip's id. Pass it to `~/end_clip` when the stretch is over:

```bash
ros2 service call /cognitive3d/end_clip cognitive3d_ros_msgs/srv/EndClip \
  "{clip_id: '<the id start_clip returned>'}"
```

| `StartClip` request field | meaning |
| -- | -- |
| `clip_id` | Optional. 1 to 64 characters from `A-Z a-z 0-9 . _ : -`. Empty generates a UUID. |
| `title` | Optional. Up to 120 characters, never blank. Empty sends no title. |
| `tags` | Optional. Up to 20, each 1 to 40 characters, never blank and never starting or ending with whitespace. A tag is the tag's title, and the platform stores it as sent. |
| `properties_json` | Optional. A flat JSON object of up to 50 properties, as `~/start_session` takes them: keys of at most 128 bytes, strings of at most 256 bytes, numbers that fit a 32-bit float. Keys in the `c3d.` namespace are refused. |
| `stamp` | Optional. When the clip starts, on the caller's ROS clock. Zero means when the node receives the request. |
| `frame_id`, `point` | Optional. Where the clip starts: a tf frame and a point in it, in meters. Empty places the start where the robot is. |

`EndClip` takes the `clip_id`, and a `stamp`, `frame_id` and `point` read the same way for the
clip's end. Every response has `ok`, the `clip_id` and a `message`.

The node holds a started clip until it ends, then sends it whole: the platform has no open clip.
A clip still open when the session ends is ended at the session's end. One the platform would
refuse with that end, such as one shorter than 500 milliseconds, is discarded, with a warning
naming it. Clips are kept in memory until their part is cut, every 10 seconds and at the
session's end, then spooled like every other record. A clip still in memory when the process dies
is lost, an open one included.

## Sending a finished clip

```bash
ros2 service call /cognitive3d/send_clip cognitive3d_ros_msgs/srv/SendClip \
  "{clip_id: 'dock-7', title: 'Dock', start_stamp: {sec: 1793650000}, end_stamp: {sec: 1793650012}}"
```

`SendClip` takes the same `clip_id`, `title`, `tags` and `properties_json`, a required
`start_stamp`, and an `end_stamp` that defaults to now. It records no positions.

## Times and positions

A stamp is placed on the wire the way an event's is: as an age against the node's ROS clock, so
ROS time never reaches the wire and a simulation's stamp near zero lands in the right year. A stamp
more than an hour old, or more than a second ahead of the node's clock, is refused rather than
taken as now. A clip ends at least 500 milliseconds after it starts.

A position is converted to the scene's axes like every other position the node records. With a
`frame_id`, it is looked up in the session's reference frame at tf's latest transform, as an
event's `frame_id` is. A frame that does not resolve, or a point without a frame, places the
position where the robot is, and the response's `message` says so. Before the robot's first pose,
a clip has no position there.

## Refusals

A refused call records nothing and says why in `message`, naming the field the platform would
refuse in the platform's own words, such as `title: must not be blank; leave it unset when there
is none`. The node checks every limit before it sends, so a clip it accepts is one the platform
accepts.

| refused | when |
| -- | -- |
| Any call | No session is running. |
| `start_clip`, `send_clip` | A field breaks a limit above, or the id was used before in this session. An id names one clip for the whole session, so the id of a clip that started or was sent, ended or not, is not used again; a refused clip's id is free. |
| `start_clip`, `send_clip` | The session already has 10,000 clips, the most the platform turns into clips. |
| `end_clip` | The id is not an open clip of this session, or the end is less than 500 milliseconds after the start. The clip stays open, so end it again later. |

## A session needs gaze or events

The platform turns a session's clips into clips only when the session has gaze or events too: a
session that sends nothing but clips is never processed, and its clips never show. Every session
this node opens records events of its own, `c3d.sessionStart` and `c3d.sessionEnd` among them, so
a session from this SDK always qualifies. A tool that writes clips to the platform some other way
has to send gaze or events alongside them.

## On the wire

Clips upload as their own stream, `clips`, to `POST /v0/capnp/clips/{sceneId}?version={n}`. A part
holds up to 10,000 clips and is kept to about 4 MiB, and the parts are numbered from 1 in each
session. A part that fails with a 500, a 503 or a timeout is sent again byte for byte, so each clip
keeps its id and the platform stores it once. [Data format](data-format.md#clips) has the record.

## From C++

`c3d::Session` in `core/` has the same three calls, `StartClip`, `EndClip` and `RecordClip`, with
times in epoch milliseconds and positions already in the scene's axes. `c3d/clip.hpp` holds the
limits, `c3d::ClipProblem`, which says what the platform would refuse in a clip, and
`c3d::NewClipId`.
