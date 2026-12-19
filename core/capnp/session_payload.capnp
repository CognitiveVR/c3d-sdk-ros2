@0xaacb16d929f7c516;
using Java = import "java.capnp";
using Cxx = import "/capnp/c++.capnp";
$Java.package("cvr.common.models.capnp");
$Java.outerClassname("SessionSerialization");
$Cxx.namespace("cvr::capnp");

# Bodies for the binary twins of the six JSON session routes: gaze, events, fixations, sensors,
# dynamics and boundary. Each payload carries what one JSON part of that stream carries, and the
# gateway handles it exactly as it handles the JSON part. The scene id and version number stay in the
# URL, as on the JSON routes. Each field's comment names the JSON key it replaces. ClipsPayload, at the
# end, is the one payload with no JSON twin.
#
# Public SDKs vendor this file, so a change adds fields with the next number only -- never renumber,
# retype or delete a field. A field added after SDK builds have shipped reads as 0 / "" / false / unset
# on uploads from those builds, so its zero value must mean "not sent" and must never be rejected.
#
# Conventions:
# - Times are epoch milliseconds as UInt64, named ...Ms. The JSON sends epoch seconds, which the gateway
#   truncates to ms; every Avro time it publishes is already epoch ms, so these need no conversion.
# - Intervals stay floating-point seconds (GazePayload.intervalSeconds). Durations already in ms stay as they are.
# - Every other number with a fraction (coordinates, rotations, media uvs, fixation radius, sensor and
#   button values, numeric properties) is Float32; the gateway widens it to the Avro double.
# - "required": the gateway rejects the part when the field is unset, or "" for Text.
# - "" is never a value: a required Text must be set and non-empty, and any other Text is "not sent"
#   when unset and rejected when set to "" (leave it unset instead). The one exception is a property's
#   string value, which may be "".
# - Any other struct field means "not sent" when unset.
# - Cap'n Proto numbers and bools can't be unset, so the required ones carry a default no real value
#   has: Float32 nan (rejected as not finite), Int64 -1 (rejected as negative), or an enum whose
#   notSent member @0 is rejected. Your Cap'n Proto library must honour schema defaults.

struct SessionHeader {
  # The top-level fields every JSON part shares.
  formatVersion      @0 :Text;     # "1.0", the version of these payloads; the gateway rejects any other value
  sessionId          @1 :Text;     # "sessionid", required: "<epochSeconds>_<deviceId>"
  userId             @2 :Text;     # "userid", required: the device id
  sessionStartMs     @3 :UInt64;   # "timestamp" (epoch seconds there), required: when the session started, epoch ms
  part               @4 :UInt32;   # "part", required: monotonic per stream from 1. Java reads it as int
  fromAndroidPlugin  @5 :Bool;     # "isFromAndroidPlugin": the part is counted by the Android plugin, not the
                                   # app; the gateway negates the part so the two counters never share a key.
                                   # A plain Bool: the Android plugin's port must set it, or its event keys
                                   # collide with the app's
  hmdType            @6 :Text;     # "hmdtype": unset = not sent
  lobbyId            @7 :Text;     # the multiplayer lobby id, a GUID string in Unity; the gateway stores it as session
                                   # property c3d.multiplayer.lobbyId; unset = not in a lobby
  properties         @8 :List(Property);  # "properties": session properties; "c3d.sessionname" also names the session.
                                          # Unset and empty mean the same
}

struct Property {
  # One entry of a JSON "properties" object: a key and a string, number or boolean value.
  key @0 :Text;  # required
  # str may be "" (stored as "")
  union {
    str  @1 :Text;
    num  @2 :Float32;
    bool @3 :Bool;
  }
}

struct Vec2 {
  # A JSON 2-element array.
  x @0 :Float32;
  y @1 :Float32;
}

struct Vec3 {
  # A JSON 3-element array.
  x @0 :Float32;
  y @1 :Float32;
  z @2 :Float32;
}

struct Quat {
  # A JSON 4-element rotation array: x, y, z, w.
  x @0 :Float32;
  y @1 :Float32;
  z @2 :Float32;
  w @3 :Float32 = 1;  # the identity rotation, so a Quat whose w was never written reads as no rotation
}

# --- gaze -----------------------------------------------------------------------------------------

struct GazePayload {
  header          @0 :SessionHeader;
  points          @1 :List(GazePoint);     # "data"
  subscriptions   @2 :List(Subscription);  # "subscriptions"
  intervalSeconds @3 :Float64;             # "gazeinterval": seconds between gaze samples; 0 or unset = variable / not
                                           # applicable. Float64, not Float32: it ends up in a decimal column
}

struct GazePoint {
  timeMs       @0 :UInt64;    # "time" (epoch seconds there), epoch ms
  position     @1 :Vec3;      # "p", required: the HMD position
  rotation     @2 :Quat;      # "r", required: the HMD rotation
  gaze         @3 :Vec3;      # "g": the gaze point, local to the object or anchor hit if any; unset = no hit
  floor        @4 :Vec3;      # "f": the floor point under the HMD
  objectId     @5 :Text;      # "o": the dynamic object hit
  roomAnchorId @6 :Text;      # "ra": the room anchor hit
  media        @7 :MediaHit;  # "mediaId", "mediatime", "uvs": unset = not looking at media
}

struct MediaHit {
  # All four are required: media is sent whole or not at all.
  mediaId @0 :Text;              # "mediaId", required
  timeMs  @1 :Int64 = -1;        # "mediatime", required: playback position, milliseconds, 0 or more
  u       @2 :Float32 = nan;     # "uvs"[0], required
  v       @3 :Float32 = nan;     # "uvs"[1], required
}

struct Subscription {
  # One entry of the JSON "subscriptions" object; the entry's key is not carried, sku is.
  sku             @0 :Text;        # "sku", required
  isActive        @1 :YesNo;       # "is_active", required
  isTrial         @2 :YesNo;       # "is_trial", required
  periodStartDate @3 :Int64 = -1;  # "period_start_date", as the store reports it; -1 (and unset) = the store had none
  periodEndDate   @4 :Int64 = -1;  # "period_end_date", as periodStartDate
  nextRenewalDate @5 :Int64 = -1;  # "next_renewal_date", as periodStartDate
}

enum YesNo {
  # A required yes/no: notSent, the value of an unset field, is rejected.
  notSent @0;
  yes     @1;
  no      @2;
}

# --- events ---------------------------------------------------------------------------------------

struct EventsPayload {
  header @0 :SessionHeader;
  events @1 :List(Event);  # "data"; at most 100,000, since an event's key is part * 100,000 + its index
}

struct Event {
  name       @0 :Text;            # "name", required
  timeMs     @1 :UInt64;          # "time" (epoch seconds there), epoch ms
  point      @2 :Vec3;            # "point", required
  dynamicId  @3 :Text;            # "dynamicId": the dynamic object it happened on
  properties @4 :List(Property);  # "properties"
}

# --- fixations ------------------------------------------------------------------------------------

struct FixationsPayload {
  header    @0 :SessionHeader;
  fixations @1 :List(Fixation);  # "data"
}

struct Fixation {
  timeMs     @0 :UInt64;         # "time" (epoch seconds there), epoch ms
  durationMs @1 :Int64 = -1;     # "duration", required: milliseconds, 0 or more
  maxRadius  @2 :Float32 = nan;  # "maxradius", required
  point      @3 :Vec3;     # "p", required: local to the object when objectId is set
  objectId   @4 :Text;     # "objectid": the dynamic object fixated on
}

# --- sensors --------------------------------------------------------------------------------------

struct SensorsPayload {
  header  @0 :SessionHeader;
  sensors @1 :List(Sensor);  # "data"
}

struct Sensor {
  name    @0 :Text;                # "name", required
  samples @1 :List(SensorSample);  # "data", required: at least one
}

struct SensorSample {
  timeMs @0 :UInt64;         # [0] (epoch seconds there), epoch ms
  value  @1 :Float32 = nan;  # [1], required
}

# --- dynamics -------------------------------------------------------------------------------------

struct DynamicsPayload {
  header    @0 :SessionHeader;
  snapshots @1 :List(Snapshot);       # "data"
  manifest  @2 :List(ManifestEntry);  # "manifest"
}

struct Snapshot {
  id                  @0 :Text;                # "id", required: the object's manifest id
  timeMs              @1 :UInt64;              # "time" (epoch seconds there), epoch ms
  position            @2 :Vec3;                # "p", required
  rotation            @3 :Quat;                # "r", required
  scale               @4 :Vec3;                # "s"
  enabled             @5 :Enabled;             # "properties": [{"enabled": true|false}]
  buttons             @6 :List(ButtonValue);   # "buttons"
  multiplayerSyncId   @7 :Text;                # "ms"
  multiplayerAvatarId @8 :Text;                # "ma"
}

enum Enabled {
  # Snapshot.enabled: notSent is allowed (stored as no value). RoomAnchorState.enabled: notSent is rejected.
  notSent  @0;
  enabled  @1;
  disabled @2;
}

struct ButtonValue {
  # One number from the JSON "buttons" object, named by the keys down to it joined with '|':
  # {"rift_joystick": {"buttonPercent": 100, "x": 1}} is ("rift_joystick|buttonPercent", 100)
  # and ("rift_joystick|x", 1).
  path  @0 :Text;           # required
  value @1 :Float32 = nan;  # required
}

struct ManifestEntry {
  # One entry of the JSON "manifest" object.
  id                  @0 :Text;            # the entry's key, required
  name                @1 :Text;            # "name", required
  mesh                @2 :Text;            # "mesh", required
  fileType            @3 :Text;            # "fileType", required
  controllerType      @4 :Text;            # "controllerType"
  multiplayerSyncId   @5 :Text;            # "multiplayerSyncId"
  multiplayerAvatarId @6 :Text;            # "multiplayerAvatarId"
  properties          @7 :List(Property);  # "properties", the object form; the one-element array form is not carried
}

# --- boundary -------------------------------------------------------------------------------------

struct BoundaryPayload {
  header        @0 :SessionHeader;
  trackingSpace @1 :List(TrackingSpaceSample);  # "data"
  shapes        @2 :List(BoundaryShape);        # "shapes"
  roomManifest  @3 :List(Room);                 # "roomManifest"
  roomData      @4 :List(RoomAnchorState);      # "roomData"
}

struct TrackingSpaceSample {
  timeMs   @0 :UInt64;   # "time" (epoch seconds there), epoch ms
  position @1 :Vec3;     # "p", required
  rotation @2 :Quat;     # "r", required
}

struct BoundaryShape {
  timeMs @0 :UInt64;      # "time" (epoch seconds there), epoch ms
  points @1 :List(Vec3);  # "points"
}

struct Room {
  id      @0 :Text;              # "id", required
  label   @1 :Text;              # "label": a friendly name, needn't be repeated on every partial manifest; stored as "" when unset
  anchors @2 :List(RoomAnchor);  # "anchors", required: at least one (storage has a row per anchor, none per room)
}

struct RoomAnchor {
  id    @0 :Text;  # "id", required
  label @1 :Text;  # "label", required: the anchor's semantic label, lowercase-dashed as Unity sends it (wall-face, table, ...)
  shape @2 :Text;  # "shape", required: plane or volume
}

struct RoomAnchorState {
  # An anchor's state. Unity's room-level toggles (id = a room id, no transform) are not anchor states:
  # leave them out, or the part is rejected for the missing position.
  anchorId @0 :Text;     # "id", required: a RoomAnchor id
  timeMs   @1 :UInt64;   # "time" (epoch seconds there), epoch ms
  enabled  @2 :Enabled;  # "enabled", required: notSent is rejected
  position @3 :Vec3;     # "p", required
  rotation @4 :Quat;     # "r", required
  scale :union {          # "s": a plane sends two numbers, a volume three
    notSent @5 :Void;     # no "s": stored as 0, 0 and no z
    plane   @6 :Vec2;     # [x, y], also for Unity's [x, y, 0]: stored with no z (readers take plane vs volume
                          # from the anchor's shape)
    volume  @7 :Vec3;     # [x, y, z]
  }
}

# --- clips ----------------------------------------------------------------------------------------
# No JSON twin: POST /v0/capnp/clips is binary only. New structs only, appended after boundary; they
# reuse SessionHeader, Vec3 and Property.

struct ClipsPayload {
  header @0 :SessionHeader;
  clips  @1 :List(Clip);  # at most 10,000 per part
}

struct Clip {
  # A named, tagged time range on the session, made by the app or robot while it runs. Send a clip once it
  # has ended: there is no open clip on the wire. The SDK holds a started clip until it ends.
  id         @0 :Text;            # required: set by the SDK, unique within the session, never reused (a UUID
                                  # is fine). 1 to 64 characters from A-Z a-z 0-9 . _ : -
                                  # A resend with the same id is the same clip
  startMs    @1 :UInt64;          # required: epoch ms
  endMs      @2 :UInt64;          # required: epoch ms; at least 500 ms after startMs
  title      @3 :Text;            # unset = untitled; at most 120 characters
  tags       @4 :List(Text);      # clip tag titles, at most 20, each 1 to 40 characters. A title the project
                                  # has no tag type for is stored as sent
  start      @5 :Vec3;            # where the clip starts, world space; unset = no position
  end        @6 :Vec3;            # where the clip ends, world space; unset = no position
  properties @7 :List(Property);  # at most 50; keys at most 128 bytes, string values at most 256 bytes.
                                  # An object the clip is about (a dynamic object, a rig) goes here
}
