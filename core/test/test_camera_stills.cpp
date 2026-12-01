// Camera stills: the JPEG frame header, the batch assembler, the payload writer and the session.
#include <gtest/gtest.h>
#include <unistd.h>

#include <capnp/serialize-packed.h>
#include <kj/io.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "c3d/jpeg.hpp"
#include "c3d/media.hpp"
#include "c3d/sensor_blocks.hpp"
#include "c3d/session.hpp"
#include "c3d/version.hpp"
#include "camera_still_payload.capnp.h"
#include "capnp_payloads.hpp"
#include "fake_transport.hpp"

using namespace c3d;
namespace fs = std::filesystem;

namespace {

std::string ReadFixture(const std::string& name) {
  std::ifstream in(std::string(C3D_CAMERA_STILL_FIXTURES) + "/" + name, std::ios::binary);
  std::ostringstream out;
  out << in.rdbuf();
  return out.str();
}

// The platform's own 8 x 6 test JPEG.
std::string RealJpeg() { return ReadFixture("still.jpg"); }

// SOI, an APP0 segment of `padding` bytes, then a baseline frame header naming the size. Not a
// decodable picture: nothing here or on the platform decodes one.
std::string JpegOfSize(std::uint16_t width, std::uint16_t height, std::size_t padding = 4,
                       unsigned char sof = 0xC0) {
  std::string jpeg("\xFF\xD8", 2);
  const std::size_t app_length = padding + 2;
  jpeg += std::string("\xFF\xE0", 2);
  jpeg.push_back(static_cast<char>(app_length >> 8));
  jpeg.push_back(static_cast<char>(app_length & 0xFF));
  jpeg.append(padding, 'x');
  jpeg.push_back('\xFF');
  jpeg.push_back(static_cast<char>(sof));
  const unsigned char header[] = {0x00, 0x0B, 0x08,
                                  static_cast<unsigned char>(height >> 8),
                                  static_cast<unsigned char>(height & 0xFF),
                                  static_cast<unsigned char>(width >> 8),
                                  static_cast<unsigned char>(width & 0xFF),
                                  0x01, 0x01, 0x11, 0x00};
  jpeg.append(reinterpret_cast<const char*>(header), sizeof(header));
  jpeg += std::string("\xFF\xD9", 2);
  return jpeg;
}

// A JPEG header in front of `bytes` bytes in all.
std::string JpegOfBytes(std::size_t bytes) {
  const std::string head = JpegOfSize(8, 6, 4);
  if (bytes <= head.size()) return head;
  // One APP0 segment holds at most 65533 bytes, so the rest trails the file.
  return head + std::string(bytes - head.size(), 'p');
}

Pose SomePose() {
  Pose pose;
  pose.position = Vec3{1.5, -2.25, 3.125};
  pose.rotation = Quat{0.0, 0.38268343, 0.0, 0.9238795};
  return pose;
}

CameraStill StillOf(std::string jpeg, std::uint64_t time_ms = 1700000001500ull) {
  CameraStill still;
  still.time_ms = time_ms;
  still.jpeg = std::move(jpeg);
  return still;
}

class PackedStills {
 public:
  explicit PackedStills(const std::string& body)
      : bytes_(reinterpret_cast<const kj::byte*>(body.data()), body.size()),
        stream_(bytes_),
        reader_(stream_) {}
  cvr::capnp::CameraStillPayload::Reader payload() {
    return reader_.getRoot<cvr::capnp::CameraStillPayload>();
  }

 private:
  kj::ArrayPtr<const kj::byte> bytes_;
  kj::ArrayInputStream stream_;
  capnp::PackedMessageReader reader_;
};

std::string BytesOf(capnp::Data::Reader data) {
  return std::string(reinterpret_cast<const char*>(data.begin()), data.size());
}

BinaryEnvelope FixtureEnvelope() {
  BinaryEnvelope envelope;
  envelope.user_id = "navigator-7f3a";
  envelope.session_id = "1700000000_navigator-7f3a";
  envelope.scene_id = "3f1d0c4e-8a2b-4f6e-9c1d-2b7a5e8f0a11";
  envelope.scene_version = 3;
  envelope.format_version = "1.0";
  envelope.session_start_ms = 1700000000000ull;
  envelope.sdk_version = "realwear-stills 1.0.0";
  return envelope;
}

}  // namespace

// ---------------------------------------------------------------------------
// The JPEG frame header
// ---------------------------------------------------------------------------

TEST(JpegFrameSize, ReadsTheSizeOfARealJpeg) {
  std::uint32_t width = 0, height = 0;
  ASSERT_TRUE(JpegFrameSize(RealJpeg(), &width, &height));
  EXPECT_EQ(width, 8u);
  EXPECT_EQ(height, 6u);
}

TEST(JpegFrameSize, WalksTheSegmentsBeforeTheFrameHeaderByTheirLengths) {
  std::uint32_t width = 0, height = 0;
  // 0xC0 bytes inside the padding are data, not a marker.
  std::string jpeg = JpegOfSize(640, 360, 300);
  jpeg[10] = '\xFF';
  jpeg[11] = '\xC0';
  ASSERT_TRUE(JpegFrameSize(jpeg, &width, &height));
  EXPECT_EQ(width, 640u);
  EXPECT_EQ(height, 360u);
  // A progressive frame header counts; the Huffman table marker in the same range does not.
  ASSERT_TRUE(JpegFrameSize(JpegOfSize(1920, 1080, 4, 0xC2), &width, &height));
  EXPECT_EQ(width, 1920u);
  EXPECT_EQ(height, 1080u);
  EXPECT_FALSE(JpegFrameSize(JpegOfSize(8, 6, 4, 0xC4), &width, &height));
}

TEST(JpegFrameSize, RefusesWhatIsNotAWholeJpegHeader) {
  std::uint32_t width = 7, height = 7;
  EXPECT_FALSE(JpegFrameSize("", &width, &height));
  EXPECT_FALSE(JpegFrameSize(std::string("\x89PNG\r\n\x1a\n", 8), &width, &height));
  // Image data before any frame header.
  EXPECT_FALSE(JpegFrameSize(std::string("\xFF\xD8\xFF\xDA\x00\x02", 6), &width, &height));
  // Cut inside the frame header.
  const std::string whole = JpegOfSize(8, 6);
  EXPECT_FALSE(JpegFrameSize(whole.substr(0, whole.size() - 6), &width, &height));
  // A side of 0.
  EXPECT_FALSE(JpegFrameSize(JpegOfSize(0, 6), &width, &height));
  EXPECT_FALSE(JpegFrameSize(JpegOfSize(8, 0), &width, &height));
  EXPECT_EQ(width, 7u) << "a refusal writes nothing";
  EXPECT_EQ(height, 7u);
}

// ---------------------------------------------------------------------------
// The batch assembler
// ---------------------------------------------------------------------------

TEST(StillBatchAssembler, NumbersEachStillFromZeroAndKeepsThemInOrder) {
  StillBatchAssembler stills("left");
  for (int i = 0; i < 3; ++i) {
    bool appended = false;
    EXPECT_TRUE(stills.Append(StillOf(JpegOfSize(8, 6), 1700000000000ull + i), 10.0, &appended)
                    .empty());
    EXPECT_TRUE(appended);
  }
  EXPECT_EQ(stills.buffered_stills(), 3u);
  const std::vector<CameraStillBatchRecord> closed = stills.Close();
  ASSERT_EQ(closed.size(), 1u);
  EXPECT_EQ(closed[0].camera_id, "left");
  ASSERT_EQ(closed[0].stills.size(), 3u);
  for (std::uint32_t i = 0; i < 3; ++i) {
    EXPECT_EQ(closed[0].stills[i].seq, i);
    EXPECT_EQ(closed[0].stills[i].time_ms, 1700000000000ull + i);
  }
  EXPECT_EQ(closed[0].bytes, 3 * JpegOfSize(8, 6).size());
  EXPECT_TRUE(stills.Close().empty());
  // The numbering goes on across batches: a still's number is never used twice.
  stills.Append(StillOf(JpegOfSize(8, 6)), 11.0);
  EXPECT_EQ(stills.Close()[0].stills[0].seq, 3u);
}

TEST(StillBatchAssembler, ABatchClosesAtAHundredStills) {
  StillBatchAssembler stills("left");
  std::vector<CameraStillBatchRecord> closed;
  for (std::size_t i = 0; i < kMaxStillsPerBatch + 1; ++i) {
    for (auto& batch : stills.Append(StillOf(JpegOfSize(8, 6)), 10.0)) {
      closed.push_back(std::move(batch));
    }
    if (i + 1 < kMaxStillsPerBatch) EXPECT_TRUE(closed.empty()) << "closed early at " << i;
  }
  ASSERT_EQ(closed.size(), 1u);
  EXPECT_EQ(closed[0].stills.size(), kMaxStillsPerBatch);
  EXPECT_EQ(stills.buffered_stills(), 1u);
}

TEST(StillBatchAssembler, ABatchClosesBeforeTheStillThatWouldPassItsByteCap) {
  StillBatchAssembler stills("left");
  const std::size_t half = static_cast<std::size_t>(kStillBatchMaxBytes / 2);
  EXPECT_TRUE(stills.Append(StillOf(JpegOfBytes(half)), 10.0).empty());
  // Exactly at the cap stays in the batch.
  EXPECT_TRUE(stills.Append(StillOf(JpegOfBytes(half)), 10.0).empty());
  EXPECT_EQ(stills.buffered_bytes(), kStillBatchMaxBytes);
  const std::vector<CameraStillBatchRecord> closed =
      stills.Append(StillOf(JpegOfSize(8, 6)), 10.0);
  ASSERT_EQ(closed.size(), 1u);
  EXPECT_EQ(closed[0].stills.size(), 2u);
  EXPECT_EQ(closed[0].bytes, kStillBatchMaxBytes);
  EXPECT_EQ(stills.buffered_stills(), 1u);
}

TEST(StillBatchAssembler, AStillLargerThanTheBatchCapIsABatchOfItsOwn) {
  StillBatchAssembler stills("left");
  stills.Append(StillOf(JpegOfSize(8, 6)), 10.0);
  const std::size_t large = static_cast<std::size_t>(kStillBatchMaxBytes) + 1;
  std::vector<CameraStillBatchRecord> closed = stills.Append(StillOf(JpegOfBytes(large)), 10.0);
  ASSERT_EQ(closed.size(), 1u);
  EXPECT_EQ(closed[0].stills.size(), 1u);
  closed = stills.Append(StillOf(JpegOfSize(8, 6)), 10.0);
  ASSERT_EQ(closed.size(), 1u);
  ASSERT_EQ(closed[0].stills.size(), 1u);
  EXPECT_EQ(closed[0].stills[0].jpeg.size(), large);
}

TEST(StillBatchAssembler, AStillThePlatformWouldRefuseIsNotAppendedOrNumbered) {
  StillBatchAssembler stills("left");
  bool appended = true;
  EXPECT_TRUE(stills.Append(StillOf(""), 10.0, &appended).empty());
  EXPECT_FALSE(appended);
  appended = true;
  const std::size_t too_large = static_cast<std::size_t>(kMaxStillBytes) + 1;
  EXPECT_TRUE(stills.Append(StillOf(JpegOfBytes(too_large)), 10.0, &appended).empty());
  EXPECT_FALSE(appended);
  EXPECT_EQ(stills.buffered_stills(), 0u);
  // The largest the platform takes is kept, and the refusals took no number.
  stills.Append(StillOf(JpegOfBytes(static_cast<std::size_t>(kMaxStillBytes))), 10.0, &appended);
  EXPECT_TRUE(appended);
  const std::vector<CameraStillBatchRecord> closed = stills.Close();
  ASSERT_EQ(closed.size(), 1u);
  EXPECT_EQ(closed[0].stills[0].seq, 0u);
}

TEST(StillBatchAssembler, ABatchClosesThreeSecondsAfterItsFirstStill) {
  StillBatchAssembler stills("left");
  stills.Append(StillOf(JpegOfSize(8, 6)), 100.0);
  stills.Append(StillOf(JpegOfSize(8, 6)), 102.0);
  EXPECT_TRUE(stills.CloseIfDue(100.0 + kStillBatchSeconds - 0.01).empty());
  // Measured from the first still, not the last.
  std::vector<CameraStillBatchRecord> closed = stills.CloseIfDue(100.0 + kStillBatchSeconds);
  ASSERT_EQ(closed.size(), 1u);
  EXPECT_EQ(closed[0].stills.size(), 2u);
  EXPECT_TRUE(stills.CloseIfDue(1000.0).empty()) << "nothing open";

  // The same rule on an append: the late still opens the next batch.
  stills.Append(StillOf(JpegOfSize(8, 6)), 200.0);
  closed = stills.Append(StillOf(JpegOfSize(8, 6)), 200.0 + kStillBatchSeconds);
  ASSERT_EQ(closed.size(), 1u);
  EXPECT_EQ(closed[0].stills.size(), 1u);
  EXPECT_EQ(stills.buffered_stills(), 1u);
}

// ---------------------------------------------------------------------------
// Packing
// ---------------------------------------------------------------------------

namespace {

// Cap'n Proto's own packer over `data` as whole words.
std::uint64_t PackedByCapnp(std::string data) {
  data.resize((data.size() + 7) / 8 * 8, '\0');
  kj::VectorOutputStream raw;
  {
    kj::BufferedOutputStreamWrapper buffered(raw);
    capnp::_::PackedOutputStream packed(buffered);
    packed.write(data.data(), data.size());
  }
  return raw.getArray().size();
}

// A JPEG header in front of `zeros` zero bytes, as a driver that pads its frames makes.
std::string PaddedJpeg(std::size_t zeros) { return JpegOfSize(8, 6) + std::string(zeros, '\0'); }

// What the platform reads of a body before anything else: the bytes its segment table declares.
std::uint64_t DeclaredBytes(const std::string& packed_body) {
  kj::ArrayInputStream in(kj::ArrayPtr<const kj::byte>(
      reinterpret_cast<const kj::byte*>(packed_body.data()), packed_body.size()));
  capnp::PackedMessageReader reader(in);
  std::uint64_t words = 0;
  for (unsigned int i = 0;; ++i) {
    const auto segment = reader.getSegment(i);
    if (segment == nullptr) break;
    words += segment.size();
  }
  return words * 8;
}

bool PlatformWouldRefuse(const std::string& packed_body) {
  const std::uint64_t declared = DeclaredBytes(packed_body);
  return declared > std::max<std::uint64_t>(2 * packed_body.size(), 1024ull * 1024);
}

}  // namespace

TEST(PackedBytes, IsTheLengthCapnpsPackerGives) {
  std::string mixed;
  std::uint32_t state = 7;
  for (int i = 0; i < 5000; ++i) {
    state = state * 1664525u + 1013904223u;
    // Runs of zeros, runs of noise and sparse words, at lengths that are not whole words.
    const int kind = (state >> 28) % 3;
    const std::size_t length = (state >> 8) % 37;
    for (std::size_t j = 0; j < length; ++j) {
      state = state * 1664525u + 1013904223u;
      mixed.push_back(kind == 0 ? '\0'
                                : kind == 1 ? static_cast<char>((state >> 24) | 1)
                                            : ((state >> 20) % 3 == 0 ? '\x55' : '\0'));
    }
  }
  const std::vector<std::string> cases = {
      "",
      "a",
      std::string(8, '\0'),
      std::string(8 * 300, '\0'),
      std::string(8 * 300, 'x'),
      // One word past what a single count byte covers, for each kind of run.
      std::string(8 * 257, 'x'),
      std::string(8 * 257, '\0'),
      std::string(1000, 'x') + std::string(1000, '\0') + std::string(77, 'y'),
      RealJpeg(),
      PaddedJpeg(100000),
      mixed,
  };
  for (std::size_t i = 0; i < cases.size(); ++i) {
    EXPECT_EQ(PackedBytes(cases[i]), PackedByCapnp(cases[i])) << "case " << i;
  }
}

TEST(StillBatchAssembler, AStillPaddedWithZerosPastThePlatformsRuleIsRefused) {
  EXPECT_FALSE(StillsPackTooSmall(900 * 1024, 10)) << "under the floor, whatever it packs to";
  EXPECT_TRUE(StillsPackTooSmall(2 * 1024 * 1024, 1024 * 1024));
  EXPECT_FALSE(StillsPackTooSmall(2 * 1024 * 1024, 1100 * 1024));

  StillBatchAssembler stills("left");
  bool appended = true;
  EXPECT_TRUE(stills.Append(StillOf(PaddedJpeg(2 * 1024 * 1024)), 10.0, &appended).empty());
  EXPECT_FALSE(appended);
  // The same padding under the floor is kept: the platform takes it.
  stills.Append(StillOf(PaddedJpeg(500 * 1024)), 10.0, &appended);
  EXPECT_TRUE(appended);
  EXPECT_EQ(stills.Close()[0].stills[0].seq, 0u);
}

// Stills that each pass can fail together: the batch is closed before the one that would take it
// past the platform's rule, and every body sent is one the platform reads.
TEST(StillBatchAssembler, ABatchIsClosedBeforeItWouldPackTooSmall) {
  StillBatchAssembler stills("left");
  std::vector<CameraStillBatchRecord> closed;
  for (int i = 0; i < 6; ++i) {
    for (auto& batch : stills.Append(StillOf(PaddedJpeg(400 * 1024)), 10.0)) {
      closed.push_back(std::move(batch));
    }
  }
  for (auto& batch : stills.Close()) closed.push_back(std::move(batch));
  ASSERT_EQ(closed.size(), 3u) << "two padded stills a batch";
  std::size_t total = 0;
  for (CameraStillBatchRecord& batch : closed) {
    EXPECT_EQ(batch.stills.size(), 2u);
    total += batch.stills.size();
    for (CameraStill& still : batch.stills) {
      ASSERT_TRUE(JpegFrameSize(still.jpeg, &still.width, &still.height));
    }
    EXPECT_FALSE(PlatformWouldRefuse(SerializeCameraStills(FixtureEnvelope(), batch)));
  }
  EXPECT_EQ(total, 6u);

  // Without the rule the six would have been one body, which the platform refuses.
  CameraStillBatchRecord together;
  together.camera_id = "left";
  for (CameraStillBatchRecord& batch : closed) {
    for (CameraStill& still : batch.stills) together.stills.push_back(still);
  }
  EXPECT_TRUE(PlatformWouldRefuse(SerializeCameraStills(FixtureEnvelope(), together)));
}

// ---------------------------------------------------------------------------
// The writer
// ---------------------------------------------------------------------------

TEST(CameraStillWriter, ABatchRoundTripsEveryField) {
  CameraStillBatchRecord batch;
  batch.camera_id = "left";
  CameraStill first = StillOf(RealJpeg(), 1700000061250ull);
  first.seq = 41;
  first.width = 8;
  first.height = 6;
  first.pose = SomePose();
  first.hfov_deg = 64.5f;
  first.vfov_deg = 39.75f;
  first.frame_id = "camera_left_optical_frame";
  CameraStill second = StillOf(JpegOfSize(640, 360), 1700000061250ull);
  second.seq = 42;
  second.width = 640;
  second.height = 360;
  second.pose = SomePose();
  batch.stills = {first, second};

  PackedStills packed(SerializeCameraStills(FixtureEnvelope(), batch));
  const auto payload = packed.payload();
  EXPECT_EQ(payload.getUserId().cStr(), std::string("navigator-7f3a"));
  EXPECT_EQ(payload.getSessionId().cStr(), std::string("1700000000_navigator-7f3a"));
  EXPECT_EQ(payload.getSceneId().cStr(), std::string("3f1d0c4e-8a2b-4f6e-9c1d-2b7a5e8f0a11"));
  EXPECT_EQ(payload.getSceneVersion(), 3u);
  EXPECT_EQ(payload.getFormatVersion().cStr(), std::string("1.0"));
  EXPECT_EQ(payload.getSessionStartMs(), 1700000000000ull);
  EXPECT_EQ(payload.getSdkVersion().cStr(), std::string("realwear-stills 1.0.0"));
  EXPECT_EQ(payload.getCameraId().cStr(), std::string("left"));
  ASSERT_EQ(payload.getStills().size(), 2u);

  const auto a = payload.getStills()[0];
  EXPECT_EQ(a.getTimeMs(), 1700000061250ull);
  EXPECT_EQ(a.getSeq(), 41u);
  EXPECT_EQ(a.getFormat(), cvr::capnp::ImageFormat::JPEG);
  EXPECT_EQ(a.getWidth(), 8u);
  EXPECT_EQ(a.getHeight(), 6u);
  EXPECT_EQ(BytesOf(a.getImage()), RealJpeg()) << "the JPEG is sent byte for byte";
  ASSERT_TRUE(a.hasPose());
  EXPECT_FLOAT_EQ(a.getPose().getPx(), 1.5f);
  EXPECT_FLOAT_EQ(a.getPose().getPy(), -2.25f);
  EXPECT_FLOAT_EQ(a.getPose().getPz(), 3.125f);
  EXPECT_FLOAT_EQ(a.getPose().getQy(), 0.38268343f);
  EXPECT_FLOAT_EQ(a.getPose().getQw(), 0.9238795f);
  EXPECT_FLOAT_EQ(a.getHfovDegrees(), 64.5f);
  EXPECT_FLOAT_EQ(a.getVfovDegrees(), 39.75f);
  ASSERT_TRUE(a.hasFrameId());
  EXPECT_EQ(a.getFrameId().cStr(), std::string("camera_left_optical_frame"));
  EXPECT_EQ(a.getProperties().size(), 0u);

  const auto b = payload.getStills()[1];
  EXPECT_EQ(b.getSeq(), 42u);
  EXPECT_EQ(b.getWidth(), 640u);
  EXPECT_EQ(b.getHeight(), 360u);
  EXPECT_EQ(BytesOf(b.getImage()), JpegOfSize(640, 360));
  EXPECT_FLOAT_EQ(b.getHfovDegrees(), 0.0f);
  // "" is refused by the platform; an empty frame id is left unset.
  EXPECT_FALSE(b.hasFrameId());
}

// The platform refuses the whole payload over a pose with a non-finite component or a rotation
// not of unit length, so such a pose is left out and the still is sent without one.
TEST(CameraStillWriter, APoseThePlatformWouldRefuseIsLeftUnset) {
  const auto has_pose = [](const Pose& pose) {
    CameraStillBatchRecord batch;
    batch.camera_id = "left";
    CameraStill still = StillOf(JpegOfSize(8, 6));
    still.width = 8;
    still.height = 6;
    still.pose = pose;
    batch.stills = {still};
    PackedStills packed(SerializeCameraStills(FixtureEnvelope(), batch));
    return packed.payload().getStills()[0].hasPose();
  };
  EXPECT_TRUE(has_pose(SomePose()));
  EXPECT_TRUE(has_pose(Pose{})) << "the identity";
  Pose zero_rotation;
  zero_rotation.rotation = Quat{0, 0, 0, 0};
  EXPECT_FALSE(has_pose(zero_rotation));
  Pose doubled = SomePose();
  doubled.rotation.w *= 2.0;
  EXPECT_FALSE(has_pose(doubled));
  Pose nan_position = SomePose();
  nan_position.position.y = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(has_pose(nan_position));
  Pose infinite = SomePose();
  infinite.position.x = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(has_pose(infinite));
}

// The platform's own conformance payloads, read with the vendored schema: what this writer
// produces for the same values reads back the same.
TEST(CameraStillWriter, AgreesWithThePlatformsMinimalFixture) {
  const std::string fixture = ReadFixture("valid-minimal.bin");
  ASSERT_FALSE(fixture.empty());
  PackedStills theirs(fixture);
  const auto want = theirs.payload();

  CameraStillBatchRecord batch;
  batch.camera_id = "main";
  CameraStill still = StillOf(RealJpeg(), 1700000001500ull);
  still.seq = 0;
  ASSERT_TRUE(JpegFrameSize(still.jpeg, &still.width, &still.height));
  // Left out by the writer, as the fixture leaves it out.
  still.pose.rotation = Quat{0, 0, 0, 0};
  batch.stills = {still};
  PackedStills ours(SerializeCameraStills(FixtureEnvelope(), batch));
  const auto got = ours.payload();

  EXPECT_EQ(got.getUserId().cStr(), std::string(want.getUserId().cStr()));
  EXPECT_EQ(got.getSessionId().cStr(), std::string(want.getSessionId().cStr()));
  EXPECT_EQ(got.getSceneId().cStr(), std::string(want.getSceneId().cStr()));
  EXPECT_EQ(got.getSceneVersion(), want.getSceneVersion());
  EXPECT_EQ(got.getFormatVersion().cStr(), std::string(want.getFormatVersion().cStr()));
  EXPECT_EQ(got.getSessionStartMs(), want.getSessionStartMs());
  EXPECT_EQ(got.getSdkVersion().cStr(), std::string(want.getSdkVersion().cStr()));
  EXPECT_EQ(got.getCameraId().cStr(), std::string(want.getCameraId().cStr()));
  ASSERT_EQ(want.getStills().size(), 1u);
  ASSERT_EQ(got.getStills().size(), 1u);
  const auto a = got.getStills()[0];
  const auto b = want.getStills()[0];
  EXPECT_EQ(a.getTimeMs(), b.getTimeMs());
  EXPECT_EQ(a.getSeq(), b.getSeq());
  EXPECT_EQ(a.getFormat(), b.getFormat());
  EXPECT_EQ(a.getWidth(), b.getWidth());
  EXPECT_EQ(a.getHeight(), b.getHeight());
  EXPECT_EQ(BytesOf(a.getImage()), BytesOf(b.getImage()));
  EXPECT_EQ(a.hasPose(), b.hasPose());
  EXPECT_EQ(a.hasFrameId(), b.hasFrameId());
  EXPECT_EQ(a.getHfovDegrees(), b.getHfovDegrees());
  EXPECT_EQ(a.getVfovDegrees(), b.getVfovDegrees());
}

TEST(CameraStillWriter, ThePlatformsFullFixtureReadsWithTheVendoredSchema) {
  const std::string fixture = ReadFixture("valid-full.bin");
  ASSERT_FALSE(fixture.empty());
  PackedStills theirs(fixture);
  const auto payload = theirs.payload();
  EXPECT_EQ(payload.getCameraId().cStr(), std::string("main"));
  ASSERT_EQ(payload.getStills().size(), 2u);
  const auto first = payload.getStills()[0];
  EXPECT_EQ(first.getSeq(), 41u);
  EXPECT_EQ(first.getTimeMs(), 1700000061250ull);
  EXPECT_EQ(first.getFormat(), cvr::capnp::ImageFormat::JPEG);
  EXPECT_EQ(BytesOf(first.getImage()), RealJpeg());
  EXPECT_FLOAT_EQ(first.getPose().getQy(), 0.38268343f);
  EXPECT_FLOAT_EQ(first.getHfovDegrees(), 64.5f);
  EXPECT_EQ(first.getFrameId().cStr(), std::string("world"));
  EXPECT_EQ(first.getProperties().size(), 4u);
  EXPECT_EQ(payload.getStills()[1].getSeq(), 42u);
}

// ---------------------------------------------------------------------------
// The session
// ---------------------------------------------------------------------------

namespace {

class CountingLogger : public ILogger {
 public:
  void Log(LogLevel level, const std::string& message) override {
    std::lock_guard<std::mutex> lock(mu_);
    if (level == LogLevel::kWarn) warnings_.push_back(message);
  }
  int Warnings(const std::string& fragment) const {
    std::lock_guard<std::mutex> lock(mu_);
    int n = 0;
    for (const auto& m : warnings_) n += m.find(fragment) != std::string::npos ? 1 : 0;
    return n;
  }

 private:
  mutable std::mutex mu_;
  std::vector<std::string> warnings_;
};

class CameraStillSessionTest : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() /
           ("c3d_stills_" + std::to_string(::getpid()) + "_" + std::to_string(counter_++));
    fs::create_directories(dir_);
    cfg_.application_key = "APPKEY";
    cfg_.scene_id = "SCENEGUID";
    cfg_.scene_version = "7";
    cfg_.device_id = "robot01";
    cfg_.app_version = "9.9.9-app";
    cfg_.spool_dir = dir_.string();
    cfg_.gateway = "data.example.invalid";
    cfg_.auto_send_interval_s = 3600.0;
    cfg_.worker_tick_s = 0.01;
    transport_ = std::make_shared<FakeTransport>();
    spool_ = std::make_shared<DiskSpool>(dir_.string(), 64ull * 1024 * 1024,
                                         std::make_shared<NullLogger>());
  }
  void TearDown() override {
    session_.reset();
    std::error_code ec;
    fs::remove_all(dir_, ec);
  }
  void Build() {
    std::string err;
    session_ = Session::Create(cfg_, transport_, spool_, logger_, &err);
    ASSERT_NE(session_, nullptr) << err;
    ASSERT_TRUE(session_->Begin());
  }
  std::vector<FakeTransport::Request> StillRequests() const {
    const std::string suffix = "/v0/cameraStills";
    std::vector<FakeTransport::Request> out;
    for (const auto& r : transport_->requests()) {
      if (r.url.size() >= suffix.size() &&
          r.url.compare(r.url.size() - suffix.size(), suffix.size(), suffix) == 0) {
        out.push_back(r);
      }
    }
    return out;
  }
  bool WaitForStillRequests(std::size_t at_least, double seconds) {
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                              std::chrono::duration<double>(seconds));
    while (std::chrono::steady_clock::now() < deadline) {
      if (StillRequests().size() >= at_least) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return StillRequests().size() >= at_least;
  }
  bool Record(const std::string& camera, std::string jpeg,
              std::uint64_t time_ms = 1788383013123ull, const CameraFov& fov = CameraFov{}) {
    return session_->RecordCameraStill(camera, time_ms, "camera_left_optical_frame", SomePose(),
                                       fov, std::move(jpeg));
  }

  Config cfg_;
  std::shared_ptr<FakeTransport> transport_;
  std::shared_ptr<DiskSpool> spool_;
  std::shared_ptr<CountingLogger> logger_ = std::make_shared<CountingLogger>();
  std::unique_ptr<Session> session_;
  fs::path dir_;
  static int counter_;
};
int CameraStillSessionTest::counter_ = 0;

}  // namespace

TEST_F(CameraStillSessionTest, AStillIsSentToTheStillsRouteAsItsOwnFormat) {
  Build();
  EXPECT_TRUE(Record("left", RealJpeg(), 1788383013123ull, CameraFov{61.0f, 45.5f}));
  session_->Flush();
  session_->PumpUploads();

  const auto requests = StillRequests();
  ASSERT_EQ(requests.size(), 1u);
  EXPECT_EQ(requests[0].url, "https://data.example.invalid/v0/cameraStills")
      << "the scene travels in the body, as on the camera route";
  bool octet_stream = false;
  for (const std::string& header : requests[0].headers) {
    octet_stream = octet_stream || header == "Content-Type: application/octet-stream";
  }
  EXPECT_TRUE(octet_stream);

  PackedStills packed(requests[0].body);
  const auto payload = packed.payload();
  EXPECT_EQ(payload.getFormatVersion().cStr(), std::string("1.0"))
      << "the stills payload's own version, not the camera video payload's 2.0";
  EXPECT_EQ(payload.getUserId().cStr(), std::string("robot01"));
  EXPECT_EQ(payload.getSessionId().cStr(), session_->session_id());
  EXPECT_EQ(payload.getSceneId().cStr(), std::string("SCENEGUID"));
  EXPECT_EQ(payload.getSceneVersion(), 7u);
  EXPECT_EQ(payload.getSdkVersion().cStr(), std::string(kSdkVersion));
  EXPECT_EQ(payload.getSessionStartMs(),
            static_cast<std::uint64_t>(session_->session_timestamp() * 1000.0));
  EXPECT_EQ(payload.getCameraId().cStr(), std::string("left"));
  ASSERT_EQ(payload.getStills().size(), 1u);
  const auto still = payload.getStills()[0];
  EXPECT_EQ(still.getTimeMs(), 1788383013123ull);
  EXPECT_EQ(still.getSeq(), 0u);
  // Read from the JPEG, which is what the platform checks them against.
  EXPECT_EQ(still.getWidth(), 8u);
  EXPECT_EQ(still.getHeight(), 6u);
  EXPECT_EQ(BytesOf(still.getImage()), RealJpeg());
  EXPECT_FLOAT_EQ(still.getHfovDegrees(), 61.0f);
  EXPECT_FLOAT_EQ(still.getVfovDegrees(), 45.5f);
  EXPECT_EQ(still.getFrameId().cStr(), std::string("camera_left_optical_frame"));
  EXPECT_TRUE(still.hasPose());

  const Stats stats = session_->stats();
  EXPECT_EQ(stats.camera_stills, 1u);
  EXPECT_EQ(stats.camera_still_bytes, RealJpeg().size());
  EXPECT_EQ(stats.camera_still_batches, 1u);
  EXPECT_EQ(stats.camera_frames, 0u) << "a still is not a video frame";
}

TEST_F(CameraStillSessionTest, EachCameraHasItsOwnBatchAndItsOwnNumbers) {
  Build();
  for (int i = 0; i < 3; ++i) EXPECT_TRUE(Record("left", JpegOfSize(640, 360)));
  for (int i = 0; i < 2; ++i) EXPECT_TRUE(Record("rear", JpegOfSize(320, 240)));
  session_->Flush();
  session_->PumpUploads();

  const auto requests = StillRequests();
  ASSERT_EQ(requests.size(), 2u);
  std::map<std::string, std::vector<std::uint32_t>> seqs;
  for (const auto& request : requests) {
    PackedStills packed(request.body);
    for (const auto still : packed.payload().getStills()) {
      seqs[packed.payload().getCameraId().cStr()].push_back(still.getSeq());
    }
  }
  EXPECT_EQ(seqs["left"], (std::vector<std::uint32_t>{0, 1, 2}));
  EXPECT_EQ(seqs["rear"], (std::vector<std::uint32_t>{0, 1}));
}

TEST_F(CameraStillSessionTest, WhatIsNotASendableStillIsDroppedAndCounted) {
  Build();
  const std::uint64_t dropped_before = session_->stats().records_dropped;
  EXPECT_FALSE(Record("left", std::string("\x89PNG\r\n\x1a\n", 8)));
  EXPECT_FALSE(Record("left", ""));
  EXPECT_FALSE(Record("left", JpegOfBytes(static_cast<std::size_t>(kMaxStillBytes) + 1)));
  // Padded with zeros past what the platform reads.
  EXPECT_FALSE(Record("left", JpegOfSize(8, 6) + std::string(2 * 1024 * 1024, '\0')));
  // Seconds where milliseconds belong, and a time past 2100: the platform refuses the whole
  // batch over either.
  EXPECT_FALSE(Record("left", RealJpeg(), 1788383013ull));
  EXPECT_FALSE(Record("left", RealJpeg(), 4102444800001ull));
  EXPECT_EQ(session_->stats().records_dropped, dropped_before + 6);
  EXPECT_EQ(session_->stats().camera_stills, 0u);
  session_->Flush();
  session_->PumpUploads();
  EXPECT_TRUE(StillRequests().empty()) << "nothing was kept, so nothing is sent";

  // The refusals took no number.
  EXPECT_TRUE(Record("left", RealJpeg()));
  session_->Flush();
  session_->PumpUploads();
  ASSERT_EQ(StillRequests().size(), 1u);
  PackedStills packed(StillRequests()[0].body);
  EXPECT_EQ(packed.payload().getStills()[0].getSeq(), 0u);
}

// The platform refuses a whole batch over a camera id or a frame id longer than 256 bytes. A still
// from a camera so named is not taken; one with such a frame id is sent without it.
TEST_F(CameraStillSessionTest, AnIdLongerThanThePlatformTakesNeverReachesABatch) {
  Build();
  const std::uint64_t dropped_before = session_->stats().records_dropped;
  EXPECT_FALSE(Record(std::string(kMaxSensorIdBytes + 1, 'c'), RealJpeg()));
  EXPECT_FALSE(Record("", RealJpeg()));
  EXPECT_EQ(session_->stats().records_dropped, dropped_before + 2);
  EXPECT_TRUE(Record(std::string(kMaxSensorIdBytes, 'c'), RealJpeg()));

  EXPECT_TRUE(session_->RecordCameraStill("left", 1788383013123ull,
                                          std::string(kMaxSensorIdBytes + 1, 'f'), SomePose(),
                                          CameraFov{}, RealJpeg()));
  EXPECT_TRUE(session_->RecordCameraStill("left", 1788383013223ull,
                                          std::string(kMaxSensorIdBytes, 'f'), SomePose(),
                                          CameraFov{}, RealJpeg()));
  session_->Flush();
  session_->PumpUploads();
  ASSERT_EQ(StillRequests().size(), 2u);
  for (const auto& request : StillRequests()) {
    PackedStills packed(request.body);
    const auto payload = packed.payload();
    EXPECT_LE(std::string(payload.getCameraId().cStr()).size(), kMaxSensorIdBytes);
    if (std::string(payload.getCameraId().cStr()) != "left") continue;
    ASSERT_EQ(payload.getStills().size(), 2u);
    EXPECT_FALSE(payload.getStills()[0].hasFrameId());
    ASSERT_TRUE(payload.getStills()[1].hasFrameId());
    EXPECT_EQ(std::string(payload.getStills()[1].getFrameId().cStr()).size(), kMaxSensorIdBytes);
  }
}

// A caller that has the packed length already hands it in, and it is the one the rule reads.
TEST(StillBatchAssembler, APackedLengthHandedInIsTheOneUsed) {
  StillBatchAssembler stills("left");
  CameraStill padded = StillOf(PaddedJpeg(2 * 1024 * 1024));
  padded.packed_bytes = padded.jpeg.size();  // claims it does not pack at all
  bool appended = false;
  stills.Append(std::move(padded), 10.0, &appended);
  EXPECT_TRUE(appended);
}

TEST_F(CameraStillSessionTest, AnUnusableFieldOfViewIsSentAsNoneAndSaidOnce) {
  Build();
  EXPECT_TRUE(Record("left", RealJpeg(), 1788383013123ull, CameraFov{200.0f, 45.0f}));
  EXPECT_TRUE(Record("left", RealJpeg(), 1788383013223ull, CameraFov{61.0f, 0.0f}));
  session_->Flush();
  session_->PumpUploads();
  ASSERT_EQ(StillRequests().size(), 1u);
  PackedStills packed(StillRequests()[0].body);
  ASSERT_EQ(packed.payload().getStills().size(), 2u);
  for (const auto still : packed.payload().getStills()) {
    EXPECT_EQ(still.getHfovDegrees(), 0.0f);
    EXPECT_EQ(still.getVfovDegrees(), 0.0f);
  }
  EXPECT_EQ(logger_->Warnings("field of view"), 1);
}

TEST_F(CameraStillSessionTest, NothingIsRecordedWithoutASession) {
  std::string err;
  session_ = Session::Create(cfg_, transport_, spool_, logger_, &err);
  ASSERT_NE(session_, nullptr) << err;
  EXPECT_FALSE(Record("left", RealJpeg()));
  EXPECT_EQ(session_->stats().camera_stills, 0u);
  EXPECT_EQ(session_->stats().records_dropped, 0u);
}

// The worker closes a batch three seconds after its first still, with no Flush and no further
// still to push it out.
TEST_F(CameraStillSessionTest, AnOpenBatchIsSentByTheWorkerWhenItIsDue) {
  Build();
  EXPECT_TRUE(Record("left", RealJpeg()));
  EXPECT_FALSE(WaitForStillRequests(1, 1.0)) << "sent before it was due";
  EXPECT_TRUE(WaitForStillRequests(1, kStillBatchSeconds + 3.0));
}

TEST_F(CameraStillSessionTest, EndSendsTheOpenBatchAndTheNextSessionNumbersFromZero) {
  Build();
  EXPECT_TRUE(Record("left", RealJpeg()));
  EXPECT_TRUE(Record("left", RealJpeg()));
  const std::string first_session = session_->session_id();
  session_->End();
  session_->PumpUploads();
  ASSERT_EQ(StillRequests().size(), 1u);
  {
    PackedStills packed(StillRequests()[0].body);
    EXPECT_EQ(packed.payload().getSessionId().cStr(), first_session);
    EXPECT_EQ(packed.payload().getStills().size(), 2u);
  }
  // Session ids are a second apart at least.
  std::this_thread::sleep_for(std::chrono::milliseconds(1100));
  ASSERT_TRUE(session_->Begin());
  EXPECT_TRUE(Record("left", RealJpeg()));
  session_->Flush();
  session_->PumpUploads();
  ASSERT_EQ(StillRequests().size(), 2u);
  PackedStills packed(StillRequests()[1].body);
  EXPECT_NE(std::string(packed.payload().getSessionId().cStr()), first_session);
  EXPECT_EQ(packed.payload().getStills()[0].getSeq(), 0u);
}
