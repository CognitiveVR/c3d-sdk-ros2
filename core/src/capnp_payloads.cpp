#include "capnp_payloads.hpp"

#include <capnp/message.h>
#include <capnp/serialize-packed.h>
#include <kj/io.h>

#include <cmath>
#include <cstring>

#include "camera_payload.capnp.h"
#include "camera_still_payload.capnp.h"
#include "lidar_payload.capnp.h"
#include "pose_payload.capnp.h"
#include "session_payload.capnp.h"

namespace c3d {
namespace {

// The ONE translation unit that sees a generated Cap'n Proto header. Everything
// above it deals in the plain structs in capnp_payloads.hpp, so the schemas'
// shape stays a private detail of this file and c3d/session.hpp stays a header a
// consumer can include without capnp on the include path.

kj::StringPtr Str(const std::string& s) { return kj::StringPtr(s.c_str(), s.size()); }

capnp::Data::Reader Bytes(const std::string& s) {
  return capnp::Data::Reader(reinterpret_cast<const kj::byte*>(s.data()), s.size());
}

void WritePose(cvr::capnp::Pose::Builder out, const Pose& pose) {
  out.setPx(static_cast<float>(pose.position.x));
  out.setPy(static_cast<float>(pose.position.y));
  out.setPz(static_cast<float>(pose.position.z));
  out.setQx(static_cast<float>(pose.rotation.x));
  out.setQy(static_cast<float>(pose.rotation.y));
  out.setQz(static_cast<float>(pose.rotation.z));
  // Written even when it is 1. `qw` DEFAULTS to 1 in the schema, and Cap'n Proto
  // stores a field equal to its default as nothing at all -- which is correct and
  // is still not something to rely on here, because the default exists to make an
  // UNWRITTEN pose readable, not to excuse a writer from stating the rotation it
  // measured. All seven components go out on every pose.
  out.setQw(static_cast<float>(pose.rotation.w));
}

template <typename Builder>
void WriteHeader(Builder payload, const BinaryEnvelope& envelope) {
  payload.setUserId(Str(envelope.user_id));
  payload.setSessionId(Str(envelope.session_id));
  payload.setSceneId(Str(envelope.scene_id));
  payload.setSceneVersion(envelope.scene_version);
  payload.setFormatVersion(Str(envelope.format_version));
  payload.setSessionStartMs(envelope.session_start_ms);
  payload.setSdkVersion(Str(envelope.sdk_version));
}

void WriteLidarHeader(cvr::capnp::LidarPayload::Builder payload, const BinaryEnvelope& envelope,
                      const std::string& sensor_id, std::uint32_t seq, std::uint64_t start_ms,
                      std::uint64_t end_ms, const std::string& frame_id) {
  WriteHeader(payload, envelope);
  payload.setSensorId(Str(sensor_id));
  payload.setSeq(seq);
  payload.setStartMs(start_ms);
  payload.setEndMs(end_ms);
  payload.setFrameId(Str(frame_id));
}

template <typename Builder>
void WriteEntry(Builder out, const SensorEntry& entry) {
  out.setTime(entry.time_ms);
  out.setSeq(entry.seq);
  WritePose(out.initPose(), entry.pose);
}

cvr::capnp::RangeUnit RangeUnitOf(scanblock::RangeUnit unit) {
  return unit == scanblock::RangeUnit::kCentimetre ? cvr::capnp::RangeUnit::CENTIMETRE
                                                   : cvr::capnp::RangeUnit::MILLIMETRE;
}

cvr::capnp::CloudEncoding CloudEncodingOf(PointCloudEncoding encoding) {
  return encoding == PointCloudEncoding::kPlanarDeltaShuffleZstd
             ? cvr::capnp::CloudEncoding::PLANAR_DELTA_SHUFFLE_ZSTD
             : cvr::capnp::CloudEncoding::PLANAR_ZSTD;
}

// The platform refuses a payload whose pose has a non-finite component or a rotation further than
// 0.01 from unit length; half that is kept here, clear of float rounding.
bool IsSendablePose(const Pose& pose) {
  const double components[] = {pose.position.x, pose.position.y, pose.position.z,
                               pose.rotation.x, pose.rotation.y, pose.rotation.z,
                               pose.rotation.w};
  for (const double component : components) {
    if (!std::isfinite(static_cast<float>(component))) return false;
  }
  const double norm = std::sqrt(pose.rotation.x * pose.rotation.x +
                                pose.rotation.y * pose.rotation.y +
                                pose.rotation.z * pose.rotation.z +
                                pose.rotation.w * pose.rotation.w);
  return std::fabs(norm - 1.0) <= 0.005;
}

// Every value is set explicitly, the empty string included: the union's tag defaults to str,
// so a property whose value was never written reads as a string with none set, which the
// gateway refuses.
void WriteProperties(capnp::List<cvr::capnp::pose::Property>::Builder list, const Properties& properties) {
  for (unsigned int i = 0; i < properties.size(); ++i) {
    auto out = list[i];
    out.setKey(Str(properties[i].first));
    const PropertyValue& value = properties[i].second;
    switch (value.kind()) {
      case PropertyValue::Kind::kString: out.setStr(Str(value.as_string())); break;
      case PropertyValue::Kind::kDouble: out.setNum(value.as_double()); break;
      case PropertyValue::Kind::kInt: out.setNum(static_cast<double>(value.as_int())); break;
      case PropertyValue::Kind::kBool: out.setBool(value.as_bool()); break;
    }
  }
}

// The session schema's Property, whose number is a Float32.
void WriteSessionProperties(capnp::List<cvr::capnp::session::Property>::Builder list,
                            const Properties& properties) {
  for (unsigned int i = 0; i < properties.size(); ++i) {
    auto out = list[i];
    out.setKey(Str(properties[i].first));
    const PropertyValue& value = properties[i].second;
    switch (value.kind()) {
      case PropertyValue::Kind::kString: out.setStr(Str(value.as_string())); break;
      case PropertyValue::Kind::kDouble: out.setNum(static_cast<float>(value.as_double())); break;
      case PropertyValue::Kind::kInt: out.setNum(static_cast<float>(value.as_int())); break;
      case PropertyValue::Kind::kBool: out.setBool(value.as_bool()); break;
    }
  }
}

void WriteVec3(cvr::capnp::session::Vec3::Builder out, const Vec3& v) {
  out.setX(static_cast<float>(v.x));
  out.setY(static_cast<float>(v.y));
  out.setZ(static_cast<float>(v.z));
}

std::string Pack(capnp::MessageBuilder& message) {
  kj::VectorOutputStream out;
  capnp::writePackedMessage(out, message);
  const kj::ArrayPtr<const kj::byte> bytes = out.getArray();
  return std::string(reinterpret_cast<const char*>(bytes.begin()), bytes.size());
}

}  // namespace

std::string CameraIdOfPayload(const std::string& packed) {
  try {
    kj::ArrayInputStream in(
        kj::ArrayPtr<const kj::byte>(reinterpret_cast<const kj::byte*>(packed.data()),
                                     packed.size()));
    capnp::PackedMessageReader reader(in);
    return reader.getRoot<cvr::capnp::CameraPayload>().getCameraId().cStr();
  } catch (const kj::Exception&) {
    return std::string();
  }
}

std::string SerializeCameraChunk(const BinaryEnvelope& envelope, const CameraChunkRecord& chunk) {
  capnp::MallocMessageBuilder message;
  auto payload = message.initRoot<cvr::capnp::CameraPayload>();
  WriteHeader(payload, envelope);

  const VideoChunkContext& context = chunk.context;
  payload.setCameraId(Str(chunk.camera_id));
  payload.setSeq(chunk.chunk_seq);
  payload.setStartMs(chunk.start_ms);
  payload.setEndMs(chunk.end_ms);
  payload.setCodec(Str(context.codec));
  payload.setCodecParams(Bytes(context.codec_params));
  payload.setWidth(context.width);
  payload.setHeight(context.height);
  payload.setNominalFps(context.nominal_fps);
  payload.setFrameId(Str(context.frame_id));
  payload.setHfovDegrees(context.hfov_deg);
  payload.setVfovDegrees(context.vfov_deg);
  payload.setEncoderSettings(Str(context.encoder_settings));

  auto frames = payload.initFrames(static_cast<unsigned int>(chunk.frames.size()));
  for (unsigned int i = 0; i < chunk.frames.size(); ++i) {
    const FrameMeta& meta = chunk.frames[i];
    auto frame = frames[i];
    frame.setTime(meta.time_ms);
    frame.setSeq(meta.seq);
    WritePose(frame.initPose(), meta.pose);
    frame.setByteOffset(meta.byte_offset);
    frame.setByteLength(meta.byte_length);
    frame.setKeyframe(meta.keyframe);
  }
  payload.setData(Bytes(chunk.data));
  return Pack(message);
}

std::string SerializeScanBlock(const BinaryEnvelope& envelope, const ScanBlockRecord& block,
                               const scanblock::EncodedScanBlock& encoded) {
  capnp::MallocMessageBuilder message;
  auto payload = message.initRoot<cvr::capnp::LidarPayload>();
  WriteLidarHeader(payload, envelope, block.sensor_id, block.block_seq, block.start_ms,
                   block.end_ms, block.frame_id);

  auto scans = payload.initScans();
  if (!block.scans.empty()) {
    const LaserScanData& first = block.scans.front();
    scans.setAngleMin(first.angle_min);
    scans.setAngleMax(first.angle_max);
    scans.setAngleIncrement(first.angle_increment);
    scans.setRangeMin(first.range_min);
    scans.setRangeMax(first.range_max);
    // At most scanblock::kMaxRaysPerScan: the assembler refuses a longer scan.
    scans.setRays(static_cast<std::uint16_t>(first.ranges.size()));
  }
  scans.setRangeUnit(RangeUnitOf(encoded.unit));
  scans.setEncoding(cvr::capnp::ScanEncoding::DELTA_SHUFFLE_ZSTD);

  auto entries = scans.initEntries(static_cast<unsigned int>(block.entries.size()));
  for (unsigned int i = 0; i < block.entries.size(); ++i) {
    auto entry = entries[i];
    WriteEntry(entry, block.entries[i]);
    entry.setTimeIncrement(block.scans[i].time_increment);
    entry.setScanTime(block.scans[i].scan_time);
  }
  scans.setRanges(Bytes(encoded.ranges));
  scans.setIntensities(Bytes(encoded.intensities));
  return Pack(message);
}

std::string SerializeCloudObject(const BinaryEnvelope& envelope, const CloudObjectRecord& object) {
  capnp::MallocMessageBuilder message;
  auto payload = message.initRoot<cvr::capnp::LidarPayload>();
  WriteLidarHeader(payload, envelope, object.sensor_id, object.object_seq, object.start_ms,
                   object.end_ms, object.frame_id);

  auto clouds = payload.initClouds();
  clouds.setPosition(PointPositionName(object.position));
  clouds.setColor(PointColorName(object.color));
  clouds.setIntensity(PointIntensityName(object.intensity));
  clouds.setVoxelLeafMm(object.voxel_leaf_mm);
  clouds.setEncoding(CloudEncodingOf(object.encoding));
  clouds.setZstdLevel(object.zstd_level);

  std::size_t total = 0;
  for (const std::string& block : object.blocks) total += block.size();
  auto entries = clouds.initEntries(static_cast<unsigned int>(object.entries.size()));
  auto data = clouds.initData(static_cast<unsigned int>(total));
  // Each cloud's block is found again from its own offset and length: a reader decodes
  // one cloud without touching the others.
  std::size_t offset = 0;
  for (unsigned int i = 0; i < object.entries.size(); ++i) {
    const std::string& block = object.blocks[i];
    auto entry = entries[i];
    WriteEntry(entry, object.entries[i]);
    entry.setPointCount(object.point_counts[i]);
    entry.setByteOffset(static_cast<std::uint32_t>(offset));
    entry.setByteLength(static_cast<std::uint32_t>(block.size()));
    if (!block.empty()) std::memcpy(data.begin() + offset, block.data(), block.size());
    offset += block.size();
  }
  return Pack(message);
}

std::string SerializeCameraStills(const BinaryEnvelope& envelope,
                                  const CameraStillBatchRecord& batch) {
  capnp::MallocMessageBuilder message;
  auto payload = message.initRoot<cvr::capnp::CameraStillPayload>();
  WriteHeader(payload, envelope);
  payload.setCameraId(Str(batch.camera_id));

  auto stills = payload.initStills(static_cast<unsigned int>(batch.stills.size()));
  for (unsigned int i = 0; i < batch.stills.size(); ++i) {
    const CameraStill& still = batch.stills[i];
    auto out = stills[i];
    out.setTimeMs(still.time_ms);
    out.setSeq(still.seq);
    out.setFormat(cvr::capnp::ImageFormat::JPEG);
    out.setWidth(still.width);
    out.setHeight(still.height);
    out.setImage(Bytes(still.jpeg));
    if (IsSendablePose(still.pose)) WritePose(out.initPose(), still.pose);
    out.setHfovDegrees(still.hfov_deg);
    out.setVfovDegrees(still.vfov_deg);
    if (!still.frame_id.empty()) out.setFrameId(Str(still.frame_id));
  }
  return Pack(message);
}

std::string SerializePosePayload(const BinaryEnvelope& envelope, std::uint32_t part,
                                 const std::vector<PoseManifestRecord>& manifests,
                                 const std::vector<pose::QueuedBlock>& blocks,
                                 std::int64_t start_us, std::int64_t end_us) {
  capnp::MallocMessageBuilder message;
  auto payload = message.initRoot<cvr::capnp::pose::PosePayload>();
  WriteHeader(payload, envelope);
  payload.setPart(part);
  payload.setStartUs(start_us);
  payload.setEndUs(end_us);

  auto entries = payload.initManifests(static_cast<unsigned int>(manifests.size()));
  for (unsigned int i = 0; i < manifests.size(); ++i) {
    const PoseManifestRecord& record = manifests[i];
    auto entry = entries[i];
    entry.setManifestId(Str(record.manifest_id));
    entry.setName(Str(record.name));
    entry.setMesh(Str(record.mesh));
    entry.setFileType(Str(record.file_type));
    entry.setRiggingMappingType(Str(record.rigging_mapping_type));
    entry.setRoot(Str(record.root));
    entry.setFirstSeq(record.first_seq);
    WriteProperties(entry.initProperties(static_cast<unsigned int>(record.properties.size())),
                    record.properties);
    auto joints = entry.initJoints(static_cast<unsigned int>(record.joints.size()));
    for (unsigned int j = 0; j < record.joints.size(); ++j) {
      joints[j].setJ(record.joints[j].j);
      joints[j].setMeshName(Str(record.joints[j].mesh_name));
      WriteProperties(
          joints[j].initProperties(static_cast<unsigned int>(record.joints[j].properties.size())),
          record.joints[j].properties);
    }
  }

  auto list = payload.initBlocks(static_cast<unsigned int>(blocks.size()));
  for (unsigned int i = 0; i < blocks.size(); ++i) {
    const pose::QueuedBlock& block = blocks[i];
    auto out = list[i];
    out.setManifestId(Str(block.manifest_id));
    out.setStartUs(block.start_us);
    out.setSampleCount(static_cast<std::uint32_t>(block.sample_count));
    out.setResetBefore(block.reset_before);
    out.setData(Bytes(block.data));
    out.setSeq(static_cast<std::uint32_t>(block.seq));
  }
  return Pack(message);
}

std::string SerializeClips(const ClipsEnvelope& envelope, const std::vector<Clip>& clips) {
  capnp::MallocMessageBuilder message;
  auto payload = message.initRoot<cvr::capnp::session::ClipsPayload>();
  auto header = payload.initHeader();
  header.setFormatVersion(Str(envelope.format_version));
  header.setSessionId(Str(envelope.session_id));
  header.setUserId(Str(envelope.user_id));
  header.setSessionStartMs(envelope.session_start_ms);
  header.setPart(envelope.part);
  auto list = payload.initClips(static_cast<unsigned int>(clips.size()));
  for (unsigned int i = 0; i < clips.size(); ++i) {
    const Clip& clip = clips[i];
    auto out = list[i];
    out.setId(Str(clip.id));
    out.setStartMs(clip.start_epoch_milliseconds);
    out.setEndMs(clip.end_epoch_milliseconds);
    // Optional Text and structs are written only when set: unset is "not sent", and a set ""
    // would be refused.
    if (clip.title) out.setTitle(Str(*clip.title));
    if (!clip.tags.empty()) {
      auto tags = out.initTags(static_cast<unsigned int>(clip.tags.size()));
      for (unsigned int j = 0; j < clip.tags.size(); ++j) tags.set(j, Str(clip.tags[j]));
    }
    if (clip.start_position) WriteVec3(out.initStart(), *clip.start_position);
    if (clip.end_position) WriteVec3(out.initEnd(), *clip.end_position);
    if (!clip.properties.empty()) {
      WriteSessionProperties(
          out.initProperties(static_cast<unsigned int>(clip.properties.size())), clip.properties);
    }
  }
  return Pack(message);
}

}  // namespace c3d
