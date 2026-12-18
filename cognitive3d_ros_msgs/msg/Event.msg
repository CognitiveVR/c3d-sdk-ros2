# A named event for the Cognitive3D session, published by any node on the
# Cognitive3D node's `~/events` topic (`/cognitive3d/events` under the shipped
# launch file).
#
# The node derives events from the robot's own topics: diagnostics transitions,
# battery changes, action outcomes, Nav2 behavior tree recoveries. Publish this
# for the facts no topic carries: a task's own state, a mission outcome, an
# operator decision. The node places the event where the robot is, or at
# `frame_id` when that is set, and, unless `stamp` says otherwise, when it
# arrives; the publisher supplies the meaning.
#
# The subscription is reliable, so publish with reliable QoS: a best-effort
# publisher does not connect. An event published while no session is open is
# dropped and counted. One published while the node is inactive is lost,
# because deactivating destroys the subscription. Every publisher on this topic
# shares one budget of `event_rate_limit_hz` events per second, and the excess
# is discarded and counted in `c3d.events_suppressed`.

# Required. Dotted and namespaced by convention, e.g. mission.waypoint_reached.
# An event with an empty name is dropped.
string name

# Optional. A flat JSON object of scalars as text, or empty for none. Each
# value keeps its own JSON type, because the platform indexes numeric
# properties separately from text: a number sent as a string is invisible to a
# numeric filter. Spell units out in full words in property names:
# meters_per_second, not m/s. Anything that is not a flat object of scalars is
# rejected, and the event is recorded without properties. A key in the `c3d.`
# namespace is the SDK's own: it is dropped, and counted in the session's
# `c3d.event_properties_dropped`.
string properties_json

# Optional. The id of a Dynamic Object recorded in this session: the robot's,
# `robot_object_id`, when `robot_dynamic_object` is true. Empty attaches the
# event to the session rather than to an object.
string dynamic_object_id

# Optional. When the event happened, on the publisher's ROS clock -- the clock a
# message header stamp is on. Zero, the default, means when the node receives
# it. A stamp is placed on the wire the way the node places header stamps: as
# an age against the node's own ROS clock, so ROS time never reaches the wire
# and a simulation's stamp near zero lands in the right year. A stamp more than
# an hour old, or more than a second ahead, is taken as now, and one from before
# the session began is placed at the session's start, with a warning once per
# session. The position is taken when the node receives the event, not at the
# stamp: where the robot is then, or where `frame_id` is.
builtin_interfaces/Time stamp

# Optional. A tf frame to place the event at instead of the robot, such as a
# gripper's palm frame, with `point` given in it. Empty, the default, places the
# event where the robot is, exactly as when these two fields did not exist.
# Looked up in the session's reference frame (the one the pose timeline uses,
# `map` or `odom`) at the latest transform tf has when the node receives the
# event, without waiting, and converted to the scene's axes like every other
# position. A frame that does not resolve then, including before the pose
# timeline has settled on a reference frame, places the event where the robot is
# instead: the event is never dropped, and every such fallback is counted in the
# session's `c3d.event_position_fallbacks` and warned about.
string frame_id

# Optional. A point in `frame_id`, in meters, to place the event at. Zero, the
# default, is the frame's origin, so a frame alone places the event at that
# frame; a frame and a point place it at x, y, z in that frame, e.g. 0.4 m ahead
# of `base_link`. Without a `frame_id` there is nothing to read the point in: it
# is ignored, the event is placed where the robot is, and that is counted and
# warned about as a fallback too.
geometry_msgs/Point point

# Optional. Further places the event is about, each recorded as three numeric
# properties of the event: a goal, the thing being reached for, where a path
# ends. `property_point_names[i]` names `property_points[i]`, and a point named
# `goal` is recorded as `goal.x_meters`, `goal.y_meters` and `goal.z_meters`.
#
# Each point is given in the tf frame its own header names, and is recorded in
# the scene's axes: the space the event's own position and the session's pose
# timeline are in, so it can be compared with either. A number written into
# `properties_json` is recorded as written, in whatever axes its publisher used.
# The frame is looked up as `frame_id` above is, at the latest transform tf has
# when the node receives the event; the header's stamp is not read.
#
# A point is left out, and the event recorded without it, when its name is
# empty, is `c3d` or begins `c3d.`, or was already used on this event (only the
# first is read), when its header names no frame, when the frame does not resolve or
# its transform has stopped advancing, or when the point is not finite. So is
# every point when the two lists differ in length, and each one past the
# eighth. Every point left out is counted in the session's
# `c3d.event_property_points_dropped` and warned about. The three property names
# belong to the point: a property of one of those names in `properties_json` is
# removed, whether or not the point could be read. The check for a transform
# that has stopped covers at most 32 moving frames at once, and a property
# point's frame never takes the place of one an event is placed at: with the 32
# in use, it is read without the check.
string[] property_point_names
geometry_msgs/PointStamped[] property_points
