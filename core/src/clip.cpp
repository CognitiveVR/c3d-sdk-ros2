// The ingest gateway's rules for a clip, in the order it checks them and in its own words, so a
// refusal here reads like the 400 the gateway would have answered.

#include "c3d/clip.hpp"

#include <cmath>
#include <cstdio>
#include <limits>
#include <random>

#include "util.hpp"

namespace c3d {
namespace {

// 2017-07-14 00:00 UTC: the platform's floor for a wall-clock time.
constexpr std::uint64_t kEarliestWallClockMilliseconds = 1500000000000ull;

// The code points of valid UTF-8.
std::vector<std::uint32_t> CodePoints(const std::string& s) {
  std::vector<std::uint32_t> out;
  for (std::size_t i = 0; i < s.size();) {
    const unsigned char lead = static_cast<unsigned char>(s[i]);
    std::size_t length = 1;
    std::uint32_t code = lead;
    if (lead >= 0xF0) {
      length = 4;
      code = lead & 0x07u;
    } else if (lead >= 0xE0) {
      length = 3;
      code = lead & 0x0Fu;
    } else if (lead >= 0xC0) {
      length = 2;
      code = lead & 0x1Fu;
    }
    for (std::size_t k = 1; k < length && i + k < s.size(); ++k) {
      code = (code << 6) | (static_cast<unsigned char>(s[i + k]) & 0x3Fu);
    }
    out.push_back(code);
    i += length;
  }
  return out;
}

// What shows as nothing or as a space, as the gateway reads it: Java whitespace, every Unicode
// space separator (the no-break spaces U+00A0, U+2007 and U+202F included), the line and paragraph
// separators, the C0 and C1 controls and DEL, the zero-width space and the byte order mark.
bool SpaceLike(std::uint32_t c) {
  return c <= 0x20 || (c >= 0x7F && c <= 0xA0) || c == 0x1680 || (c >= 0x2000 && c <= 0x200B) ||
         c == 0x2028 || c == 0x2029 || c == 0x202F || c == 0x205F || c == 0x3000 || c == 0xFEFF;
}

bool Blank(const std::vector<std::uint32_t>& code_points) {
  for (std::uint32_t c : code_points) {
    if (!SpaceLike(c)) return false;
  }
  return true;
}

// The gateway quotes a value of up to 32 UTF-16 units and otherwise gives its length.
std::string DescribeValue(const std::string& value) {
  std::size_t units = 0;
  for (std::uint32_t c : CodePoints(value)) units += c >= 0x10000 ? 2 : 1;
  return units <= 32 ? "'" + value + "'" : "a " + std::to_string(units) + "-character value";
}

std::string TooManyCharacters(std::size_t characters, std::size_t max) {
  return "a " + std::to_string(characters) + "-character value is longer than " +
         std::to_string(max) + " characters";
}

std::string TooManyBytes(std::size_t bytes, std::size_t max) {
  return "a " + std::to_string(bytes) + "-byte value is longer than " + std::to_string(max) +
         " bytes";
}

std::string TooManyEntries(std::size_t entries, std::size_t max) {
  return std::to_string(entries) + " entries, more than " + std::to_string(max);
}

// How Java prints a float that is not finite, as the gateway's messages do.
std::string NonFinite(double value) {
  if (std::isnan(value)) return "NaN";
  return value < 0 ? "-Infinity" : "Infinity";
}

// A coordinate travels as a 32-bit float, so one outside its range arrives as infinity.
std::string FloatProblem(double value, const std::string& path) {
  if (!std::isfinite(value)) return path + ": " + NonFinite(value) + " must be finite";
  if (!std::isfinite(static_cast<float>(value))) {
    char text[64];
    std::snprintf(text, sizeof(text), "%g", value);
    return path + ": " + text + " is outside the 32-bit float range, so it would arrive as " +
           NonFinite(static_cast<float>(value)) + "; it must be finite";
  }
  return "";
}

std::string PositionProblem(const Vec3& v, const std::string& path) {
  std::string problem = FloatProblem(v.x, path + ".x");
  if (problem.empty()) problem = FloatProblem(v.y, path + ".y");
  if (problem.empty()) problem = FloatProblem(v.z, path + ".z");
  return problem;
}

// Gateway order: required (empty), then valid UTF-8.
std::string RequiredTextProblem(const std::string& text, const std::string& path) {
  if (text.empty()) return path + ": must not be empty";
  if (!IsValidUtf8(text)) return path + ": not valid UTF-8";
  return "";
}

std::string TimeProblem(std::uint64_t time, const std::string& path) {
  // Above 2^63 - 1 the gateway reads a negative long, below the floor as well.
  if (time < kEarliestWallClockMilliseconds ||
      time > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
    return path + ": " + std::to_string(time) +
           " is before 2017-07-14 UTC in epoch milliseconds (an unset field, seconds instead of "
           "milliseconds, or a clock that is not the wall clock)";
  }
  return "";
}

std::string PropertiesProblem(const Properties& properties) {
  if (properties.size() > kMaxClipProperties) {
    return "properties: " + TooManyEntries(properties.size(), kMaxClipProperties);
  }
  for (std::size_t p = 0; p < properties.size(); ++p) {
    const std::string at = "properties[" + std::to_string(p) + "]";
    const std::string& key = properties[p].first;
    const PropertyValue& value = properties[p].second;
    std::string problem = RequiredTextProblem(key, at + ".key");
    if (!problem.empty()) return problem;
    switch (value.kind()) {
      case PropertyValue::Kind::kString:
        if (!IsValidUtf8(value.as_string())) return at + ".str: not valid UTF-8";
        break;
      case PropertyValue::Kind::kDouble:
        problem = FloatProblem(value.as_double(), at + ".num");
        if (!problem.empty()) return problem;
        break;
      case PropertyValue::Kind::kInt:  // every int64 is within float32 range
      case PropertyValue::Kind::kBool:
        break;
    }
    if (key.size() > kMaxClipPropertyKeyBytes) {
      return at + ".key: " + TooManyBytes(key.size(), kMaxClipPropertyKeyBytes);
    }
    if (value.kind() == PropertyValue::Kind::kString &&
        value.as_string().size() > kMaxClipPropertyStringBytes) {
      return at + ".str: " + TooManyBytes(value.as_string().size(), kMaxClipPropertyStringBytes);
    }
  }
  return "";
}

}  // namespace

std::string ClipIdProblem(const std::string& id) {
  std::string problem = RequiredTextProblem(id, "id");
  if (!problem.empty()) return problem;
  const std::size_t characters = CodePoints(id).size();
  if (characters > kMaxClipIdCharacters) {
    return "id: " + TooManyCharacters(characters, kMaxClipIdCharacters);
  }
  for (char c : id) {
    const bool allowed = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                         (c >= '0' && c <= '9') || c == '.' || c == '_' || c == ':' || c == '-';
    if (!allowed) {
      return "id: " + DescribeValue(id) + " has a character outside A-Z a-z 0-9 . _ : -";
    }
  }
  return "";
}

std::string ClipProblem(const Clip& clip, std::uint64_t now_epoch_milliseconds) {
  std::string problem = ClipIdProblem(clip.id);
  if (!problem.empty()) return problem;

  const std::uint64_t start = clip.start_epoch_milliseconds;
  const std::uint64_t end = clip.end_epoch_milliseconds;
  problem = TimeProblem(start, "startMs");
  if (!problem.empty()) return problem;
  if (end < start || end - start < kMinClipDurationMilliseconds) {
    return "endMs: " + std::to_string(end) + " is less than " +
           std::to_string(kMinClipDurationMilliseconds) + " ms after startMs " +
           std::to_string(start);
  }
  if (end > now_epoch_milliseconds + kMaxClipEndAheadMilliseconds) {
    return "endMs: " + std::to_string(end) + " is more than 24 hours after the gateway's clock";
  }

  if (clip.title) {
    const std::string& title = *clip.title;
    if (title.empty()) return "title: must not be empty; leave it unset when there is none";
    if (!IsValidUtf8(title)) return "title: not valid UTF-8";
    const std::vector<std::uint32_t> code_points = CodePoints(title);
    if (Blank(code_points)) return "title: must not be blank; leave it unset when there is none";
    if (code_points.size() > kMaxClipTitleCharacters) {
      return "title: " + TooManyCharacters(code_points.size(), kMaxClipTitleCharacters);
    }
  }

  if (clip.tags.size() > kMaxClipTags) {
    return "tags: " + TooManyEntries(clip.tags.size(), kMaxClipTags);
  }
  for (std::size_t j = 0; j < clip.tags.size(); ++j) {
    const std::string at = "tags[" + std::to_string(j) + "]";
    problem = RequiredTextProblem(clip.tags[j], at);
    if (!problem.empty()) return problem;
    const std::vector<std::uint32_t> code_points = CodePoints(clip.tags[j]);
    if (Blank(code_points)) return at + ": must not be blank";
    if (SpaceLike(code_points.front()) || SpaceLike(code_points.back())) {
      return at + ": must not start or end with whitespace";
    }
    if (code_points.size() > kMaxClipTagCharacters) {
      return at + ": " + TooManyCharacters(code_points.size(), kMaxClipTagCharacters);
    }
  }

  if (clip.start_position) {
    problem = PositionProblem(*clip.start_position, "start");
    if (!problem.empty()) return problem;
  }
  if (clip.end_position) {
    problem = PositionProblem(*clip.end_position, "end");
    if (!problem.empty()) return problem;
  }
  return PropertiesProblem(clip.properties);
}

std::string NewClipId() {
  thread_local std::mt19937_64 generator{[] {
    std::random_device device;
    std::seed_seq seed{device(), device(), device(), device(), device(), device(), device(),
                       device()};
    return std::mt19937_64(seed);
  }()};
  std::uint64_t high = generator();
  std::uint64_t low = generator();
  high = (high & ~0xF000ull) | 0x4000ull;                  // version 4
  low = (low & ~(0xC000ull << 48)) | (0x8000ull << 48);   // the RFC 4122 variant
  char text[37];
  std::snprintf(text, sizeof(text), "%08x-%04x-%04x-%04x-%012llx",
                static_cast<unsigned>(high >> 32), static_cast<unsigned>((high >> 16) & 0xFFFF),
                static_cast<unsigned>(high & 0xFFFF), static_cast<unsigned>(low >> 48),
                static_cast<unsigned long long>(low & 0xFFFFFFFFFFFFull));
  return text;
}

}  // namespace c3d
