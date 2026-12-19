#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "c3d/clip.hpp"
#include "c3d/scan_block.hpp"
#include "c3d/sensor_blocks.hpp"
#include "c3d/types.hpp"
#include "pose_queue.hpp"

namespace c3d {

// One pose manifest entry as it goes on the wire: c3d::pose::Manifest with the two fields a
// session fills in, each joint's `j` (its index) and the send's `firstSeq`.
struct PoseJointRecord {
  std::uint32_t j = 0;
  std::string mesh_name;
  Properties properties;
};
struct PoseManifestRecord {
  std::string manifest_id;
  std::string name;
  std::string mesh;
  std::string file_type;
  std::string rigging_mapping_type;
  std::vector<PoseJointRecord> joints;
  std::string root;
  Properties properties;
  std::uint32_t first_seq = 0;
};

// The seven header fields every payload shares, at the same ordinals. Written out
// once here and once per schema on the wire, because Cap'n Proto has no inheritance.
struct BinaryEnvelope {
  std::string user_id;
  std::string session_id;
  std::string scene_id;
  std::uint32_t scene_version = 0;
  std::string format_version;
  std::uint64_t session_start_ms = 0;
  std::string sdk_version;
};

// PACKED Cap'n Proto, which is the encoding the gateway reads. The result is an
// opaque byte string as far as the spool and the transport are concerned --
// including the NUL bytes packing produces, which is why the spool cannot keep it
// in a JSON string field.
//
// One payload per closed unit, as an assembler in c3d/sensor_blocks.hpp closed it:
// a record's per-entry vectors run in parallel, one element per entry.
std::string SerializeCameraChunk(const BinaryEnvelope& envelope, const CameraChunkRecord& chunk);
// `encoded` is scanblock::Encode of `block.scans`. The geometry is written once, from
// the first scan, which the assembler made every scan's; the timing goes per entry.
std::string SerializeScanBlock(const BinaryEnvelope& envelope, const ScanBlockRecord& block,
                               const scanblock::EncodedScanBlock& encoded);
std::string SerializeCloudObject(const BinaryEnvelope& envelope, const CloudObjectRecord& object);
// A CameraStillPayload. A still's pose is written only when it is one the platform takes: every
// component finite and the rotation of unit length. Its frame id is written only when not empty.
std::string SerializeCameraStills(const BinaryEnvelope& envelope,
                                  const CameraStillBatchRecord& batch);

// The cameraId of a packed CameraPayload; empty when `packed` is not one.
std::string CameraIdOfPayload(const std::string& packed);

// A pose part carries manifests or blocks, never both, so this takes one
// list or the other; `start_us` and `end_us` are the part's envelope times, 0 on a manifest
// part. Unlike the camera and lidar payloads, a pose payload carries a `part`, numbered by the
// pose upload queue. A property's int and double both travel as the schema's number.
std::string SerializePosePayload(const BinaryEnvelope& envelope, std::uint32_t part,
                                 const std::vector<PoseManifestRecord>& manifests,
                                 const std::vector<pose::QueuedBlock>& blocks,
                                 std::int64_t start_us, std::int64_t end_us);

// The header of a clips part: the session schema's SessionHeader, less what a clips part never
// sends (hmdType, lobbyId, session properties and the Android plugin's flag).
struct ClipsEnvelope {
  std::string format_version;
  std::string session_id;
  std::string user_id;
  std::uint64_t session_start_ms = 0;
  std::uint32_t part = 0;
};

// A ClipsPayload of `clips`, each written as it is: ClipProblem has held each to the gateway's
// rules already.
std::string SerializeClips(const ClipsEnvelope& envelope, const std::vector<Clip>& clips);

}  // namespace c3d
