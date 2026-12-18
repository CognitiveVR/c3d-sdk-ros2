// Clips: the gateway's rules, the ClipsPayload writer and the session's clips stream.
#include <gtest/gtest.h>
#include <unistd.h>

#include <capnp/serialize-packed.h>
#include <kj/io.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "c3d/clip.hpp"
#include "c3d/session.hpp"
#include "capnp_payloads.hpp"
#include "fake_transport.hpp"
#include "serialize.hpp"
#include "session_payload.capnp.h"

using namespace c3d;
namespace fs = std::filesystem;

namespace {

constexpr std::uint64_t kStart = 1793650000000ull;
constexpr std::uint64_t kNow = 1793650100000ull;

class PackedClips {
 public:
  explicit PackedClips(const std::string& body)
      : bytes_(reinterpret_cast<const kj::byte*>(body.data()), body.size()),
        stream_(bytes_),
        reader_(stream_) {}
  cvr::capnp::session::ClipsPayload::Reader payload() {
    return reader_.getRoot<cvr::capnp::session::ClipsPayload>();
  }

 private:
  kj::ArrayPtr<const kj::byte> bytes_;
  kj::ArrayInputStream stream_;
  capnp::PackedMessageReader reader_;
};

std::string ReadFile(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::ostringstream out;
  out << in.rdbuf();
  return out.str();
}

// A clip as the gateway reads it off the wire.
Clip ClipFromWire(cvr::capnp::session::Clip::Reader in) {
  Clip clip;
  clip.id = in.getId().cStr();
  clip.start_epoch_milliseconds = in.getStartMs();
  clip.end_epoch_milliseconds = in.getEndMs();
  if (in.hasTitle()) {
    clip.title = std::string(in.getTitle().begin(), in.getTitle().size());
  }
  for (auto tag : in.getTags()) clip.tags.emplace_back(tag.begin(), tag.size());
  if (in.hasStart()) {
    clip.start_position = Vec3{in.getStart().getX(), in.getStart().getY(), in.getStart().getZ()};
  }
  if (in.hasEnd()) {
    clip.end_position = Vec3{in.getEnd().getX(), in.getEnd().getY(), in.getEnd().getZ()};
  }
  for (auto property : in.getProperties()) {
    const std::string key(property.getKey().begin(), property.getKey().size());
    switch (property.which()) {
      case cvr::capnp::session::Property::STR:
        clip.properties.emplace_back(
            key, std::string(property.getStr().begin(), property.getStr().size()));
        break;
      case cvr::capnp::session::Property::NUM:
        clip.properties.emplace_back(key, static_cast<double>(property.getNum()));
        break;
      case cvr::capnp::session::Property::BOOL:
        clip.properties.emplace_back(key, property.getBool());
        break;
    }
  }
  return clip;
}

Clip ValidClip() {
  Clip clip;
  clip.id = "pick-3";
  clip.start_epoch_milliseconds = kStart;
  clip.end_epoch_milliseconds = kStart + 4000;
  clip.title = "Pick from bin 3";
  clip.tags = {"pick", "bin-3"};
  clip.start_position = Vec3{1.0, 0.5, -2.0};
  clip.end_position = Vec3{1.5, 0.5, -2.5};
  clip.properties = {{"dynamicId", std::string("arm-1")}, {"attempt", 2}, {"ok", true},
                     {"force_newtons", 3.5}};
  return clip;
}

}  // namespace

// ---------------------------------------------------------------------------
// The rules
// ---------------------------------------------------------------------------

TEST(ClipProblem, AcceptsAClipThatUsesEveryField) {
  EXPECT_EQ(ClipProblem(ValidClip(), kNow), "");
  Clip minimal;
  minimal.id = "a";
  minimal.start_epoch_milliseconds = kStart;
  minimal.end_epoch_milliseconds = kStart + kMinClipDurationMilliseconds;
  EXPECT_EQ(ClipProblem(minimal, kNow), "") << "exactly 500 ms is long enough";
}

TEST(ClipProblem, NamesEachRuleAsTheGatewayDoes) {
  struct Case {
    const char* what;
    std::function<void(Clip&)> change;
    std::string message;
  };
  const std::vector<Case> cases = {
      {"no id", [](Clip& c) { c.id.clear(); }, "id: must not be empty"},
      {"an id with a space", [](Clip& c) { c.id = "clip 7"; },
       "id: 'clip 7' has a character outside A-Z a-z 0-9 . _ : -"},
      {"a 65-character id", [](Clip& c) { c.id = std::string(65, 'a'); },
       "id: a 65-character value is longer than 64 characters"},
      {"an id that is not UTF-8", [](Clip& c) { c.id = "\xff"; }, "id: not valid UTF-8"},
      {"a start in seconds", [](Clip& c) { c.start_epoch_milliseconds = 1700000001; },
       "startMs: 1700000001 is before 2017-07-14 UTC in epoch milliseconds (an unset field, "
       "seconds instead of milliseconds, or a clock that is not the wall clock)"},
      {"499 ms long", [](Clip& c) { c.end_epoch_milliseconds = kStart + 499; },
       "endMs: 1793650000499 is less than 500 ms after startMs 1793650000000"},
      {"ending before it starts", [](Clip& c) { c.end_epoch_milliseconds = kStart - 1; },
       "endMs: 1793649999999 is less than 500 ms after startMs 1793650000000"},
      {"ending more than a day ahead",
       [](Clip& c) { c.end_epoch_milliseconds = kNow + kMaxClipEndAheadMilliseconds + 1; },
       "endMs: 1793736500001 is more than 24 hours after the gateway's clock"},
      {"an empty title", [](Clip& c) { c.title = ""; },
       "title: must not be empty; leave it unset when there is none"},
      {"a title of no-break spaces", [](Clip& c) { c.title = "\xc2\xa0\xe2\x80\x8b"; },
       "title: must not be blank; leave it unset when there is none"},
      {"a 121-character title", [](Clip& c) { c.title = std::string(121, 't'); },
       "title: a 121-character value is longer than 120 characters"},
      {"21 tags", [](Clip& c) { c.tags.assign(21, "t"); }, "tags: 21 entries, more than 20"},
      {"an empty tag", [](Clip& c) { c.tags[1] = ""; }, "tags[1]: must not be empty"},
      {"a blank tag", [](Clip& c) { c.tags[1] = " \t"; }, "tags[1]: must not be blank"},
      {"a tag ending in a no-break space", [](Clip& c) { c.tags[0] = "pick\xe2\x80\xaf"; },
       "tags[0]: must not start or end with whitespace"},
      {"a 41-character tag", [](Clip& c) { c.tags[1] = std::string(41, 'g'); },
       "tags[1]: a 41-character value is longer than 40 characters"},
      {"a start position that is not a number",
       [](Clip& c) { c.start_position->y = std::nan(""); }, "start.y: NaN must be finite"},
      {"an end position past the float range", [](Clip& c) { c.end_position->z = -1e39; },
       "end.z: -1e+39 is outside the 32-bit float range, so it would arrive as -Infinity; it "
       "must be finite"},
      {"51 properties",
       [](Clip& c) { c.properties.assign(51, {"k", PropertyValue(true)}); },
       "properties: 51 entries, more than 50"},
      {"an empty key", [](Clip& c) { c.properties[1].first.clear(); },
       "properties[1].key: must not be empty"},
      {"a 129-byte key", [](Clip& c) { c.properties[0].first = std::string(129, 'k'); },
       "properties[0].key: a 129-byte value is longer than 128 bytes"},
      {"a 257-byte string", [](Clip& c) { c.properties[0].second = std::string(257, 'v'); },
       "properties[0].str: a 257-byte value is longer than 256 bytes"},
      {"an infinite number",
       [](Clip& c) { c.properties[3].second = std::numeric_limits<double>::infinity(); },
       "properties[3].num: Infinity must be finite"},
  };
  for (const Case& c : cases) {
    Clip clip = ValidClip();
    c.change(clip);
    EXPECT_EQ(ClipProblem(clip, kNow), c.message) << c.what;
  }
}

TEST(ClipProblem, CountsCharactersNotBytes) {
  Clip clip = ValidClip();
  std::string title;
  for (int i = 0; i < 120; ++i) title += "\xc3\xa9";  // 120 two-byte characters
  clip.title = title;
  clip.tags = {std::string(40, 'g')};
  EXPECT_EQ(ClipProblem(clip, kNow), "");
}

TEST(ClipProblem, AgreesWithEveryOneOfThePlatformsFixtures) {
  int checked = 0;
  for (const auto& entry : fs::directory_iterator(C3D_CLIP_FIXTURES)) {
    if (entry.path().extension() != ".bin") continue;
    const std::string name = entry.path().stem().string();
    // Neither is a clip this SDK can make: an unreadable body, and a property with no value,
    // which PropertyValue cannot be.
    if (name == "invalid-malformed" || name == "invalid-property-without-value") continue;
    const nlohmann::json expected = nlohmann::json::parse(
        ReadFile(entry.path().parent_path() / (name + ".expected.json")));
    const std::string body = ReadFile(entry.path());
    PackedClips packed(body);
    const auto clips = packed.payload().getClips();
    std::string problem;
    std::size_t at = 0;
    for (; at < clips.size() && problem.empty(); ++at) {
      problem = ClipProblem(ClipFromWire(clips[at]), kNow);
    }
    if (expected.at("status") == 200) {
      EXPECT_EQ(problem, "") << name;
    } else {
      const std::string prefix = "clips[" + std::to_string(at - 1) + "].";
      EXPECT_EQ(prefix + problem, expected.at("message").get<std::string>()) << name;
    }
    ++checked;
  }
  EXPECT_EQ(checked, 24) << "every fixture but the two above";
}

TEST(NewClipId, IsARandomVersion4UuidThePlatformTakes) {
  const std::regex uuid("[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}");
  std::set<std::string> seen;
  for (int i = 0; i < 1000; ++i) {
    const std::string id = NewClipId();
    ASSERT_TRUE(std::regex_match(id, uuid)) << id;
    EXPECT_EQ(ClipIdProblem(id), "");
    seen.insert(id);
  }
  EXPECT_EQ(seen.size(), 1000u);
}

// ---------------------------------------------------------------------------
// The writer and the route
// ---------------------------------------------------------------------------

TEST(ClipsWriter, WritesEveryFieldAndLeavesWhatIsUnsetUnset) {
  ClipsEnvelope envelope;
  envelope.format_version = "1.0";
  envelope.session_id = "1793650000_robot01";
  envelope.user_id = "robot01";
  envelope.session_start_ms = 1793650000250ull;
  envelope.part = 3;
  Clip bare;
  bare.id = "bare";
  bare.start_epoch_milliseconds = kStart;
  bare.end_epoch_milliseconds = kStart + 500;
  PackedClips packed(SerializeClips(envelope, {ValidClip(), bare}));
  const auto payload = packed.payload();

  const auto header = payload.getHeader();
  EXPECT_EQ(header.getFormatVersion().cStr(), std::string("1.0"));
  EXPECT_EQ(header.getSessionId().cStr(), std::string("1793650000_robot01"));
  EXPECT_EQ(header.getUserId().cStr(), std::string("robot01"));
  EXPECT_EQ(header.getSessionStartMs(), 1793650000250ull);
  EXPECT_EQ(header.getPart(), 3u);
  EXPECT_FALSE(header.getFromAndroidPlugin());
  EXPECT_FALSE(header.hasHmdType());
  EXPECT_FALSE(header.hasLobbyId());
  EXPECT_EQ(header.getProperties().size(), 0u);

  ASSERT_EQ(payload.getClips().size(), 2u);
  const auto full = payload.getClips()[0];
  EXPECT_EQ(full.getId().cStr(), std::string("pick-3"));
  EXPECT_EQ(full.getStartMs(), kStart);
  EXPECT_EQ(full.getEndMs(), kStart + 4000);
  EXPECT_EQ(full.getTitle().cStr(), std::string("Pick from bin 3"));
  ASSERT_EQ(full.getTags().size(), 2u);
  EXPECT_EQ(full.getTags()[1].cStr(), std::string("bin-3"));
  EXPECT_FLOAT_EQ(full.getStart().getZ(), -2.0f);
  EXPECT_FLOAT_EQ(full.getEnd().getX(), 1.5f);
  const auto properties = full.getProperties();
  ASSERT_EQ(properties.size(), 4u);
  EXPECT_EQ(properties[0].getStr().cStr(), std::string("arm-1"));
  ASSERT_EQ(properties[1].which(), cvr::capnp::session::Property::NUM);
  EXPECT_FLOAT_EQ(properties[1].getNum(), 2.0f) << "an int travels as a number";
  EXPECT_TRUE(properties[2].getBool());
  EXPECT_FLOAT_EQ(properties[3].getNum(), 3.5f);

  const auto minimal = payload.getClips()[1];
  EXPECT_FALSE(minimal.hasTitle()) << "an untitled clip sends no title, never \"\"";
  EXPECT_FALSE(minimal.hasStart());
  EXPECT_FALSE(minimal.hasEnd());
  EXPECT_EQ(minimal.getTags().size(), 0u);
  EXPECT_EQ(minimal.getProperties().size(), 0u);

  EXPECT_EQ(ClipProblem(ClipFromWire(full), kNow), "");
  EXPECT_EQ(ClipProblem(ClipFromWire(minimal), kNow), "");
}

TEST(ClipsRoute, IsTheSceneKeyedCapnpRoute) {
  const std::string url =
      BuildUrl("https", "data.c3ddev.com", "0", Stream::kClips, "SCENE-1", "4");
  EXPECT_EQ(url, "https://data.c3ddev.com/v0/capnp/clips/SCENE-1?version=4");
  std::string host, scene, version;
  ASSERT_TRUE(ParseChunkUrl(url, &host, &scene, &version));
  EXPECT_EQ(host, "data.c3ddev.com");
  EXPECT_EQ(scene, "SCENE-1");
  EXPECT_EQ(version, "4");
  EXPECT_TRUE(IsBinaryStream(Stream::kClips));
  EXPECT_TRUE(IsSceneKeyed(Stream::kClips));
  EXPECT_EQ(PartBase(Stream::kClips), 1u);
  bool octet_stream = false;
  for (const std::string& h : BuildHeaders("KEY", Stream::kClips)) {
    octet_stream = octet_stream || h == "Content-Type: application/octet-stream";
  }
  EXPECT_TRUE(octet_stream);
}

// ---------------------------------------------------------------------------
// The session
// ---------------------------------------------------------------------------

namespace {

class WarningLogger : public ILogger {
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

std::uint64_t NowMs() {
  return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                        std::chrono::system_clock::now().time_since_epoch())
                                        .count());
}

class ClipSessionTest : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() /
           ("c3d_clips_" + std::to_string(::getpid()) + "_" + std::to_string(counter_++));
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
    cfg_.retry_min_s = 0.01;
    transport_ = std::make_shared<FakeTransport>();
    spool_ = std::make_shared<DiskSpool>(dir_.string(), 256ull * 1024 * 1024,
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
  std::vector<FakeTransport::Request> ClipRequests() const {
    std::vector<FakeTransport::Request> out;
    for (const auto& r : transport_->requests()) {
      if (r.url.find("/v0/capnp/clips/") != std::string::npos) out.push_back(r);
    }
    return out;
  }
  bool WaitForClipRequests(std::size_t at_least, double seconds = 5.0) {
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(static_cast<int>(seconds * 1000));
    while (std::chrono::steady_clock::now() < deadline) {
      if (ClipRequests().size() >= at_least) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return ClipRequests().size() >= at_least;
  }
  // Every clip sent, by part number.
  std::map<std::uint32_t, std::vector<Clip>> SentByPart() const {
    std::map<std::uint32_t, std::vector<Clip>> out;
    for (const auto& r : ClipRequests()) {
      PackedClips packed(r.body);
      auto& clips = out[packed.payload().getHeader().getPart()];
      for (auto clip : packed.payload().getClips()) clips.push_back(ClipFromWire(clip));
    }
    return out;
  }

  Config cfg_;
  std::shared_ptr<FakeTransport> transport_;
  std::shared_ptr<DiskSpool> spool_;
  std::shared_ptr<WarningLogger> logger_ = std::make_shared<WarningLogger>();
  std::unique_ptr<Session> session_;
  fs::path dir_;
  static int counter_;
};
int ClipSessionTest::counter_ = 0;

}  // namespace

TEST_F(ClipSessionTest, AFinishedClipIsSentToTheClipsRouteAsPartOne) {
  Build();
  ClipDetails details;
  details.id = "pick-3";
  details.title = "Pick from bin 3";
  details.tags = {"pick"};
  details.start_position = Vec3{1, 2, 3};
  details.properties = {{"attempt", 2}};
  std::string id;
  std::string error;
  const std::uint64_t start = NowMs() - 5000;
  ASSERT_TRUE(session_->RecordClip(start, start + 3000, details, &id, &error)) << error;
  EXPECT_EQ(id, "pick-3");
  session_->Flush();
  session_->PumpUploads();

  ASSERT_TRUE(WaitForClipRequests(1));
  const auto requests = ClipRequests();
  ASSERT_EQ(requests.size(), 1u);
  EXPECT_EQ(requests[0].url, "https://data.example.invalid/v0/capnp/clips/SCENEGUID?version=7");
  bool octet_stream = false;
  bool key = false;
  for (const std::string& header : requests[0].headers) {
    octet_stream = octet_stream || header == "Content-Type: application/octet-stream";
    key = key || header == "Authorization: APIKEY:DATA APPKEY";
  }
  EXPECT_TRUE(octet_stream);
  EXPECT_TRUE(key);

  PackedClips packed(requests[0].body);
  const auto payload = packed.payload();
  EXPECT_EQ(payload.getHeader().getFormatVersion().cStr(), std::string("1.0"));
  EXPECT_EQ(payload.getHeader().getSessionId().cStr(), session_->session_id());
  EXPECT_EQ(payload.getHeader().getUserId().cStr(), std::string("robot01"));
  EXPECT_EQ(payload.getHeader().getSessionStartMs(),
            static_cast<std::uint64_t>(session_->session_timestamp() * 1000.0));
  EXPECT_EQ(payload.getHeader().getPart(), 1u) << "the clips stream counts its parts from 1";
  ASSERT_EQ(payload.getClips().size(), 1u);
  const Clip sent = ClipFromWire(payload.getClips()[0]);
  EXPECT_EQ(sent.id, "pick-3");
  EXPECT_EQ(sent.start_epoch_milliseconds, start);
  EXPECT_EQ(sent.end_epoch_milliseconds, start + 3000);
  EXPECT_EQ(sent.title, std::optional<std::string>("Pick from bin 3"));
  EXPECT_EQ(sent.tags, std::vector<std::string>{"pick"});
  ASSERT_TRUE(sent.start_position.has_value());
  EXPECT_FALSE(sent.end_position.has_value());
  EXPECT_EQ(session_->stats().clips_recorded, 1u);
}

TEST_F(ClipSessionTest, AStartedClipIsHeldUntilItEndsAndThenSentWhole) {
  Build();
  const std::uint64_t start = NowMs() - 10000;
  ClipDetails details;
  details.title = "Dock";
  details.start_position = Vec3{0, 0, 0};
  std::string id;
  std::string error;
  ASSERT_TRUE(session_->StartClip(start, details, &id, &error)) << error;
  EXPECT_EQ(ClipIdProblem(id), "") << "a generated id: " << id;
  session_->Flush();
  session_->PumpUploads();
  EXPECT_TRUE(ClipRequests().empty()) << "the wire has no open clip";

  ASSERT_TRUE(session_->EndClip(id, start + 2000, Vec3{4, 5, 6}, &error)) << error;
  session_->Flush();
  session_->PumpUploads();
  ASSERT_TRUE(WaitForClipRequests(1));
  const auto sent = SentByPart();
  ASSERT_EQ(sent.size(), 1u);
  ASSERT_EQ(sent.begin()->first, 1u) << "the first part sent is part 1, whenever it is cut";
  const Clip& clip = sent.begin()->second.at(0);
  EXPECT_EQ(clip.id, id);
  EXPECT_EQ(clip.start_epoch_milliseconds, start);
  EXPECT_EQ(clip.end_epoch_milliseconds, start + 2000);
  ASSERT_TRUE(clip.end_position.has_value());
  EXPECT_FLOAT_EQ(static_cast<float>(clip.end_position->y), 5.0f);

  EXPECT_FALSE(session_->EndClip(id, start + 3000, std::nullopt, &error));
  EXPECT_NE(error.find("is not an open clip"), std::string::npos) << error;
}

TEST_F(ClipSessionTest, EachRefusalRecordsNothingAndSaysWhy) {
  std::string err;
  session_ = Session::Create(cfg_, transport_, spool_, logger_, &err);
  ASSERT_NE(session_, nullptr) << err;
  const std::uint64_t start = NowMs() - 10000;
  std::string error;
  EXPECT_FALSE(session_->RecordClip(start, start + 1000, {}, nullptr, &error));
  EXPECT_EQ(error, "no session is open");
  EXPECT_FALSE(session_->StartClip(start, {}, nullptr, &error));
  EXPECT_EQ(error, "no session is open");
  ASSERT_TRUE(session_->Begin());

  ClipDetails details;
  details.id = "same";
  ASSERT_TRUE(session_->StartClip(start, details, nullptr, &error)) << error;
  EXPECT_FALSE(session_->RecordClip(start, start + 1000, details, nullptr, &error));
  EXPECT_EQ(error, "id: 'same' is already a clip of this session; an id names one clip forever");

  // Too short: refused, and the clip stays open for a later end.
  EXPECT_FALSE(session_->EndClip("same", start + 100, std::nullopt, &error));
  EXPECT_EQ(error, "endMs: " + std::to_string(start + 100) + " is less than 500 ms after startMs " +
                       std::to_string(start));
  EXPECT_TRUE(session_->EndClip("same", start + 600, std::nullopt, &error)) << error;

  details.id = "titled";
  details.title = "  ";
  EXPECT_FALSE(session_->StartClip(start, details, nullptr, &error));
  EXPECT_EQ(error, "title: must not be blank; leave it unset when there is none");
  details.title.reset();
  EXPECT_TRUE(session_->StartClip(start, details, nullptr, &error))
      << "a refused id was never taken: " << error;

  session_->Flush();
  session_->PumpUploads();
  ASSERT_TRUE(WaitForClipRequests(1));
  const auto sent = SentByPart();
  ASSERT_EQ(sent.at(1).size(), 1u);
  EXPECT_EQ(sent.at(1)[0].id, "same");
  EXPECT_EQ(session_->stats().clips_recorded, 1u);
}

TEST_F(ClipSessionTest, EndClosesEveryOpenClipAtTheSessionsEnd) {
  Build();
  const double session_start = session_->session_timestamp();
  const auto end_time = session_start + 30.0;
  const auto end_ms = static_cast<std::uint64_t>(std::llround(end_time * 1000.0));
  ClipDetails long_one;
  long_one.id = "long";
  ClipDetails short_one;
  short_one.id = "short";
  std::string error;
  ASSERT_TRUE(session_->StartClip(end_ms - 20000, long_one, nullptr, &error)) << error;
  ASSERT_TRUE(session_->StartClip(end_ms - 100, short_one, nullptr, &error)) << error;
  session_->End("normal", end_time);
  session_->PumpUploads();

  ASSERT_TRUE(WaitForClipRequests(1));
  const auto sent = SentByPart();
  ASSERT_EQ(sent.size(), 1u);
  ASSERT_EQ(sent.at(1).size(), 1u);
  EXPECT_EQ(sent.at(1)[0].id, "long");
  EXPECT_EQ(sent.at(1)[0].end_epoch_milliseconds, end_ms) << "closed at the session's end";
  const Stats stats = session_->stats();
  EXPECT_EQ(stats.clips_recorded, 1u);
  EXPECT_EQ(stats.clips_discarded_at_session_end, 1u);
  EXPECT_EQ(logger_->Warnings("clip 'short'"), 1);

  error.clear();
  EXPECT_FALSE(session_->EndClip("long", end_ms + 1000, std::nullopt, &error));
  EXPECT_EQ(error, "no session is open");
}

TEST_F(ClipSessionTest, NothingTheGatewayWouldRefuseForItsClockIsStartedOrSent) {
  Build();
  const std::uint64_t now = NowMs();
  const std::uint64_t day = kMaxClipEndAheadMilliseconds;
  std::string error;
  EXPECT_FALSE(session_->StartClip(now + 2 * day, {}, nullptr, &error));
  EXPECT_EQ(error.rfind("startMs: ", 0), 0u) << error;
  EXPECT_FALSE(session_->StartClip(now * 1000, {}, nullptr, &error))
      << "microseconds, not milliseconds";

  ClipDetails details;
  details.id = "open";
  ASSERT_TRUE(session_->StartClip(now - 1000, details, nullptr, &error)) << error;
  const double end_time = static_cast<double>(now + 2 * day) / 1000.0;
  session_->End("normal", end_time);
  session_->PumpUploads();
  EXPECT_EQ(session_->stats().clips_discarded_at_session_end, 1u)
      << "an end two days ahead of the clock is one the gateway refuses";
  EXPECT_EQ(logger_->Warnings("clip 'open'"), 1);
  EXPECT_TRUE(ClipRequests().empty());
}

TEST_F(ClipSessionTest, ANewSessionNumbersFromOneAndMayReuseAnId) {
  Build();
  const std::uint64_t start = NowMs() - 10000;
  ClipDetails details;
  details.id = "trial";
  std::string error;
  ASSERT_TRUE(session_->RecordClip(start, start + 1000, details, nullptr, &error)) << error;
  session_->Flush();
  details.id = "trial-2";
  ASSERT_TRUE(session_->RecordClip(start, start + 1000, details, nullptr, &error)) << error;
  session_->End();
  ASSERT_TRUE(session_->Begin());
  details.id = "trial";
  ASSERT_TRUE(session_->RecordClip(start, start + 1000, details, nullptr, &error)) << error;
  session_->End();
  session_->PumpUploads();
  ASSERT_TRUE(WaitForClipRequests(3));

  std::map<std::string, std::vector<std::uint32_t>> parts_by_session;
  for (const auto& r : ClipRequests()) {
    PackedClips packed(r.body);
    parts_by_session[packed.payload().getHeader().getSessionId().cStr()].push_back(
        packed.payload().getHeader().getPart());
  }
  ASSERT_EQ(parts_by_session.size(), 2u);
  for (auto& kv : parts_by_session) std::sort(kv.second.begin(), kv.second.end());
  EXPECT_EQ(parts_by_session.begin()->second, (std::vector<std::uint32_t>{1, 2}));
  EXPECT_EQ(std::next(parts_by_session.begin())->second, (std::vector<std::uint32_t>{1}));
}

TEST_F(ClipSessionTest, APartSentAgainAfterA500IsTheSameBytes) {
  HttpResponse failure;
  failure.status = 500;
  failure.saw_request_time_header = true;
  // The session's worker outlives this body, so the responder owns everything it touches.
  auto failed = std::make_shared<std::atomic<bool>>(false);
  transport_->SetResponder(
      [failure, failed](const FakeTransport::Request& r) -> std::optional<HttpResponse> {
        if (r.url.find("/v0/capnp/clips/") == std::string::npos || failed->exchange(true)) {
          return std::nullopt;
        }
        return failure;
      });
  Build();
  const std::uint64_t start = NowMs() - 10000;
  std::string error;
  ASSERT_TRUE(session_->RecordClip(start, start + 1000, {}, nullptr, &error)) << error;
  session_->Flush();
  ASSERT_TRUE(WaitForClipRequests(2));
  const auto requests = ClipRequests();
  EXPECT_EQ(requests[0].body, requests[1].body)
      << "the same id, so the platform stores the clip once";
}

TEST_F(ClipSessionTest, ASessionTakesAtMostTenThousandClips) {
  Build();
  const std::uint64_t start = NowMs() - 10000;
  std::string error;
  for (std::size_t i = 0; i < kMaxClipsPerSession; ++i) {
    ASSERT_TRUE(session_->RecordClip(start, start + 1000, {}, nullptr, &error)) << i << error;
  }
  EXPECT_FALSE(session_->StartClip(start, {}, nullptr, &error));
  EXPECT_EQ(error, "this session already has 10000 clips, the most the platform turns into clips");
  session_->Flush();
  session_->PumpUploads();
  ASSERT_TRUE(WaitForClipRequests(1));
  std::size_t total = 0;
  for (const auto& kv : SentByPart()) total += kv.second.size();
  EXPECT_EQ(total, kMaxClipsPerSession);
}

TEST_F(ClipSessionTest, LargeClipsAreSplitIntoPartsWellUnderTheBodyLimit) {
  Build();
  const std::uint64_t start = NowMs() - 10000;
  ClipDetails details;
  for (int p = 0; p < 50; ++p) {
    std::string key = std::to_string(p) + std::string(128, 'k');
    key.resize(kMaxClipPropertyKeyBytes);
    details.properties.emplace_back(key, std::string(kMaxClipPropertyStringBytes, 'v'));
  }
  std::string error;
  constexpr int kClips = 400;
  for (int i = 0; i < kClips; ++i) {
    ASSERT_TRUE(session_->RecordClip(start, start + 1000, details, nullptr, &error)) << error;
  }
  session_->Flush();
  session_->PumpUploads();
  ASSERT_TRUE(WaitForClipRequests(2));
  std::set<std::string> ids;
  std::vector<std::uint32_t> parts;
  for (const auto& r : ClipRequests()) {
    EXPECT_LT(r.body.size(), 16u * 1024 * 1024);
    PackedClips packed(r.body);
    parts.push_back(packed.payload().getHeader().getPart());
    for (auto clip : packed.payload().getClips()) ids.insert(clip.getId().cStr());
  }
  std::sort(parts.begin(), parts.end());
  for (std::size_t i = 0; i < parts.size(); ++i) EXPECT_EQ(parts[i], i + 1);
  EXPECT_GE(parts.size(), 2u);
  EXPECT_EQ(ids.size(), static_cast<std::size_t>(kClips)) << "every clip, each once";
}
