# Design note: the interface plan for a later 4.0.0

Status: a plan only, written 2026-12-10 against 3.0.0. Nothing here is built, and no file in
`cognitive3d_ros_msgs` changes because of it. It is for the maintainers, not for integrators.

The SDK owns three ROS interface types: `msg/Event`, `srv/StartSession` and `srv/EndSession`.
Everything else it records comes from standard ROS topics and is configured by node parameters,
which can grow without breaking anyone. Only `Event` has changed since 1.0.0, and 3.0.0 had to be a
major release because of it: two optional fields made a publisher built against 2.0.0 incompatible
with a 3.0.0 node. The aim of this note is that the next change to these types is the last one for
a long time: one planned break, 4.0.0, that adds everything the Cognitive3D platform can carry and
the ROS side cannot yet say, so that later features need no further change.

## Why any field change is a break

A ROS 2 interface type is identified on the graph by its name and, from Iron on, by a type hash:
`RIHS01_` and a SHA-256 of the type's description. The description is the type's name, its fields'
names and types, and the same for every type it references. It leaves out comments, default
values and constants. Measured on Jazzy with `Event`: editing a comment, giving `name` a default
value or adding a constant left the hash unchanged, and adding one `uint8` field changed it.

Adding, removing, renaming or retyping a field therefore makes a different type under the same
name. The `.msg` language has no optional or appendable fields that would let an old and a new
definition interoperate by design, and what happens instead is up to each RMW. Measured on
2026-12-10 with 2.0.0 and 3.0.0 publishers in C++ and Python:

| RMW | an older publisher's `Event`s, to a newer node | a newer publisher's, to an older node |
| -- | -- | -- |
| Fast DDS, Humble and Jazzy | matched, then every message dropped, without a word | recorded |
| Cyclone DDS, Humble and Jazzy | recorded, the newer fields left empty | recorded |
| Zenoh, Jazzy | never matched | never matched |

None of them raised ROS's incompatible-type event. On Jazzy every RMW tested put each publisher's
type hash on the graph, which is how 3.0.1 finds a mismatched publisher; Humble's graph has no type
hash, and 3.0.1 finds one there by a message that does not read as the node's `Event`. See
[A publisher built against another version](../recording.md#a-publisher-built-against-another-version).

The ROS project's plan for this is REP 2011, "Evolving Message Types, and Other ROS Interface Types,
Over Time". Read on 2026-12-10 from its pull request
([ros-infrastructure/rep#358](https://github.com/ros-infrastructure/rep/pull/358), opened
2022-06-10 and still open), it is `Status: Draft`, created 30-Nov-2021. It proposes converting old
versions of a type to new ones with user-written transfer functions, using full type descriptions
sent on the wire. It leaves detecting and enforcing a version mismatch to each RMW, and every item
of its own progress list, from "detect when message versions do not match, prevent matching, notify
user" to the conversion tooling, is unchecked. The type hash and type description parts moved to
REP 2016 ([ros-infrastructure/rep#381](https://github.com/ros-infrastructure/rep/pull/381), also a
draft), and those are what Iron and later ship. So on Humble and Jazzy, and in any distro this SDK
will support soon, a field change is a break, and the only choice is how rarely to make one and how
loudly it fails.

The hash is per type. Changing `StartSession` breaks the callers of `~/start_session` and nobody
else; every `Event` publisher keeps working. The plan below is laid out per type for that reason.

## The three types today

`Event` (published on `~/events`): `string name`, `string properties_json`,
`string dynamic_object_id`, `builtin_interfaces/Time stamp`, `string frame_id`,
`geometry_msgs/Point point`.

`StartSession` (`~/start_session`): request `string session_name`, `string properties_json`,
`string participant_id`; response `bool ok`, `string session_id`, `string message`,
`string remote_variables_json`.

`EndSession` (`~/end_session`): request `string reason`; response `bool ok`, `string session_id`,
`string message`.

## What the platform can carry, field by field

The platform side below is from this SDK's [Data format](../data-format.md) and code, and from
Cognitive3D's internal notes on its ingest gateway. The platform has no session start or end
endpoint: a session's metadata travels as session properties and as its `c3d.sessionStart` and
`c3d.sessionEnd` events.

### Events

| platform | in `Event` | note |
| -- | -- | -- |
| `name`, required | `name` | |
| `time` | `stamp`, or arrival | |
| `point`, x y z, required | the robot's position, or `frame_id` and `point` | no rotation on the platform's event |
| `dynamicId`, optional | `dynamic_object_id` | |
| `properties`: string, number or boolean values | `properties_json`, a flat JSON object | |

Since 3.0.0, `Event` can say everything the platform's event can hold. The platform has no field
for a category, a severity or a duration (Unity records a duration as an ordinary property), and
nothing the ROS side lacks is waiting on the wire. What is still fixed by the node rather than
chosen by the publisher is when the position is taken: on arrival, never at `stamp`
([Publishing your own events](../recording.md#publishing-your-own-events) says so), because a
lookup at the stamp means waiting for tf.

### Session start

| platform | today | note |
| -- | -- | -- |
| session name, `c3d.sessionname` | `session_name`, or the `session_name` parameter | |
| session properties | `properties_json`, or the `session_properties` parameter | |
| participant id, `c3d.participant.id` | `participant_id` | |
| participant name, `c3d.participant.name` | none | refused: `c3d.` keys are the SDK's |
| participant properties, `c3d.participant.<key>` | none | refused, likewise |
| lobby id, `c3d.multiplayer.lobbyId` | the `lobby_id` parameter only | |
| session tags | none | the internal notes disagree on the property key; to confirm |
| scene id and version | node parameters, fixed from configure | one scene version per configure |
| device and app properties | set by the node | |
| remote variables | fetched by the node, returned in `remote_variables_json` | |

### Session end

| platform | today | note |
| -- | -- | -- |
| `Reason` on `c3d.sessionEnd` | `reason` | |
| `sessionlength` on `c3d.sessionEnd` | set by the node | not reported back |
| `ExitCode` on `c3d.sessionEnd` | none | Unity's, for an application's exit code |
| session properties, which may be sent again up to the end | none at the end | a mission's outcome is often known only then |

## The proposal for the one break

Rules for the break:

1. Add every field below in the same release, even those the node will not act on yet.
2. A field the node does not act on yet is refused when set, never ignored: a `StartSession` or
   `EndSession` request that sets one gets `ok: false` and a message naming it and opens or ends
   nothing; an `Event` that sets one is recorded without it, warned about once per session and
   counted. A later release that implements the field then changes behaviour, not the type, and a
   caller that used it early heard about it.
3. A choice among behaviours is a `uint8` with named constants. Constants are not in the type hash,
   so a later release adds a value without a break; the node refuses a value it does not know, by
   rule 2.
4. One `Event` type. Position stays in first-class fields. Nothing moves into a JSON string.

### `Event`

| add | meaning |
| -- | -- |
| `uint8 position_time`, with `POSITION_AT_ARRIVAL=0` and `POSITION_AT_STAMP=1` | When the position is taken. At the stamp means looking tf up at `stamp`, waiting a bounded time; arrival, the default, is today's rule. |

That is the whole list. Whether one field is worth breaking every `Event` publisher is the first
open question below: the alternative is to leave `Event` alone in 4.0.0 and break only the
services, whose callers are usually one orchestrator.

### `StartSession`

| add | meaning |
| -- | -- |
| request `string participant_name` | `c3d.participant.name` |
| request `string participant_properties_json` | each key as `c3d.participant.<key>`, a flat JSON object of scalars like `properties_json` |
| request `string lobby_id` | the session's lobby, in place of the parameter for this session |
| request `string[] tags` | session tags, once the platform's key is confirmed |
| request `string scene_id`, `string scene_version` | a session in another scene than the configured one; refused until built |
| response `builtin_interfaces/Time start_time` | the session's start on the wall clock, which can run a few seconds ahead of now ([Sessions](../data-format.md#sessions)) |

### `EndSession`

| add | meaning |
| -- | -- |
| request `string properties_json` | session properties recorded before the end, such as a mission's outcome |
| request `string exit_code` | `ExitCode` on `c3d.sessionEnd` |
| request `builtin_interfaces/Time stamp` | when the session ended, on the caller's ROS clock; zero for now, as for `Event` |
| response `double length_seconds` | the `sessionlength` recorded |

## What would need a new owned type

A new type in `cognitive3d_ros_msgs` breaks nothing: no existing type's hash changes, and only a
node that wants the new type needs the newer package. These are additive whenever they come:

- `srv/SetSessionProperties`: session or participant properties in the middle of a session. Today
  only the `lobby_id` and `replay_gaze_show_vector` parameters change an open session.
- `srv/SubmitExitPoll`: an ExitPoll's answers for the session, which the platform takes on its own
  route.
- A message or service for Dynamic Objects other than the robot, which the platform records and the
  SDK does not.
- A topic the node publishes with the open session's id, for nodes that tag their own logs or bags
  with it. The node publishes nothing today but its own diagnostics, so this is also a change of
  stance.

Typed properties, a key, a type and a value per property instead of `properties_json`, would also
need a new type for the element. The JSON keeps each value's type already, so this is not proposed.

## Versioning `cognitive3d_ros_msgs` on its own

Recommendation: no. Keep one version for the three packages, and say in each release's changelog
whether any interface changed.

What decides whether a publisher must be rebuilt is the type hash, not the package's version
number. An SDK release that does not change an interface needs no rebuild today, whatever its
version. A separate version would say "no interface changed" through a number. It would cost a
second version line in `tools/bump_version.sh`, the release checks and the docs; a compatibility
table between the two; and a change to the debs, which pin `cognitive3d_ros` to the exact
`cognitive3d_ros_msgs` it was built with. A line under each changelog entry, "Interfaces: unchanged
since 3.0.0" or the types that changed, says the same thing for nothing. The SDK's version also
stays the honest signal: an interface change is a major release, as 3.0.0 was.

## A client helper for publishing events

Recommendation: not now, and not as an answer to breaking changes.

A helper is built against `cognitive3d_ros_msgs` like any other publisher, so it needs the same
rebuild when a type changes, and it hides nothing ROS does not already hide: a new field is
default-initialised, so the publisher's source does not change, only its build. What a helper
would do is guard against mistakes the docs already warn about: publishing best effort, which never
connects; a number sent as a string in `properties_json`; a `c3d.` key; publishing before the
node's subscription has matched. A dozen lines of Python in the docs teach the same, and a package
for it would have its own versions to keep in step, in two languages on two distros. Worth
revisiting if support sees those mistakes in practice.

## Open questions for the maintainer

1. Is `position_time` worth breaking every `Event` publisher, or should 4.0.0 leave `Event` as it
   is and break only the services?
2. Which session-start fields matter for robots: is a participant's name and properties meaningful
   for a robot run, and is a per-session scene (a robot moving between floors) a feature to plan
   for?
3. `exit_code` on the end: does a robot mission have one, or is it the same as `reason`?
4. Session tags: which property key does the platform read? The internal notes disagree.
5. The services cannot be checked as `Event` is: no ROS 2 API lists a service's callers with their
   type hashes. What an older caller of a changed service sees is not yet measured (under Fast DDS
   probably a call that never returns). Measure it before 4.0.0 and decide whether the node can say
   anything about it.
6. Is a 3.x release that warns about a 4.0.0 publisher worth shipping before 4.0.0? A 3.0.1 node
   on Jazzy already names a publisher of any other `Event` definition, newer ones included, so a
   robot that upgrades its mission nodes before its SDK is warned.
