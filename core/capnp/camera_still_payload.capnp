@0x82fa4433f024c902;
using Java = import "java.capnp";
using Cxx = import "/capnp/c++.capnp";
using Common = import "common_payload.capnp";
$Java.package("cvr.common.models.capnp");
$Java.outerClassname("CameraStillSerialization");
$Cxx.namespace("cvr::capnp");

# Body of POST /v0/cameraStills: one or more still photographs from one camera of one session. A
# camera still is one picture taken at one moment and uploaded on its own; it is not a frame of the
# camera's video (POST /v0/camera), and it is stored apart from it. The camera id is the one that
# camera's video stream uses, if it has one, so the two can be shown together later.
#
# The contract for SDK authors (every rule, its error message, the responses) is CAMERA_STILLS.md,
# next to this file. Vendor this file and common_payload.capnp unchanged.
#
# Public SDKs vendor this file, so a change adds fields with the next number only -- never renumber,
# retype or delete a field. A field added after SDK builds have shipped reads as 0 / "" / false / unset
# on uploads from those builds, so its zero value must mean "not sent" and must never be rejected.
#
# Conventions (as in session_payload.capnp):
# - Times are epoch milliseconds as UInt64, named ...Ms, wall clock.
# - "required": the gateway rejects the payload when the field is unset, or "" for Text.
# - "" is never a value: an optional Text is "not sent" when unset and rejected when set to "".
#   The one exception is a property's string value, which may be "".
# - An optional struct is "not sent" when unset.

struct CameraStillPayload {
  # Fields @0..@6 hold what CameraPayload's @0..@6 hold, in the same order; Cap'n Proto has no inheritance.
  userId          @0 :Text;      # required: the device id, the JSON streams' "userid", at most 256 UTF-8 bytes
  sessionId       @1 :Text;      # required: "<epochSeconds>_<deviceId>", at most 256 UTF-8 bytes
  sceneId         @2 :Text;      # required: the scene id the session runs in, at most 256 UTF-8 bytes
  sceneVersion    @3 :UInt32;    # required: the scene version NUMBER (1 or more); the gateway resolves the id
  formatVersion   @4 :Text;      # required: "1.0", the version of this payload
  sessionStartMs  @5 :UInt64;    # required: when the session started, epoch ms
  sdkVersion      @6 :Text;      # required: the SDK or plugin version, as the JSON streams' c3d.version,
                                 # at most 256 UTF-8 bytes
  cameraId        @7 :Text;      # required: which camera, at most 256 UTF-8 bytes. The id that camera's
                                 # video stream uses; a sender with one camera, or one that doesn't care,
                                 # sends a fixed id such as "main"
  stills          @8 :List(Still);   # required: 1 to 100 stills, any order
}

struct Still {
  # One picture: a JPEG, stored as sent, byte for byte. The gateway reads the JPEG's markers up to its
  # frame header (to check the signature and the size) and never decodes the image.
  timeMs      @0  :UInt64;       # required: when the picture was taken, epoch ms, wall clock
  seq         @1  :UInt32;       # required: per-camera counter from 0 at session start, at most
                                 # 2,147,483,647; unique within a payload. (cameraId, timeMs, seq) names
                                 # the still: a resend with the same three replaces it
  format      @2  :ImageFormat;  # required: the encoding of image; jpeg is the only one today
  width       @3  :UInt32;       # required: the width in the JPEG's frame header, in pixels (the encoded
                                 # size, before any EXIF orientation is applied); must match it
  height      @4  :UInt32;       # required: the height in the JPEG's frame header; must match it
  image       @5  :Data;         # required: the JPEG file, whole, from its FF D8; at most 12,451,840 bytes
                                 # (12 MiB less 128 KiB)
  pose        @6  :Common.Pose;  # optional: the camera's pose when the picture was taken; unset = not known
  hfovDegrees @7  :Float32;      # optional: full horizontal field of view; 0 = not known
  vfovDegrees @8  :Float32;      # optional: full vertical field of view; 0 = not known
  frameId     @9  :Text;         # optional: the coordinate frame the pose is in (a ROS frame id, say),
                                 # at most 256 UTF-8 bytes
  properties  @10 :List(Property);  # optional: free-form facts about this still, at most 64
}

enum ImageFormat {
  # Formats may be added later with the next number; a gateway that predates one rejects it.
  notSent @0;   # the value of an unset field: rejected
  jpeg    @1;   # image/jpeg, starts FF D8 FF
}

struct Property {
  # One free-form fact about a still, such as the aisle or what triggered the picture: a key and a value
  # of one of three types. Nothing on the backend interprets a key; keys starting "c3d." are reserved
  # for ones Cognitive3D defines. A key is 1..64 UTF-8 bytes and unique within its still; a value is set
  # (the union tag defaults to str, so a property whose writer set only the key is rejected, never
  # stored as ""); str is at most 1,024 UTF-8 bytes and may be ""; num is finite.
  key @0 :Text;
  union {
    str  @1 :Text;
    num  @2 :Float64;
    bool @3 :Bool;
  }
}
