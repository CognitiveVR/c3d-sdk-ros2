// A message package's C++ type support made unloadable for this process, for as long as one of
// these lives, as on a host where the package is not installed. A generic subscription finds a
// type's library through the ament index (rclcpp::get_typesupport_library): a prefix that
// registers the package and holds none of its libraries goes in front of AMENT_PREFIX_PATH, the
// index answers with it, and the load fails. A library already loaded, a publisher's made before,
// is untouched, so the topic stays on the graph with its type.
#pragma once

#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

class HiddenTypeSupport {
 public:
  explicit HiddenTypeSupport(const std::string& package)
      : prefix_(std::filesystem::temp_directory_path() /
                ("c3d_hidden_" + package + "_" + std::to_string(::getpid()))) {
    const std::filesystem::path index =
        prefix_ / "share" / "ament_index" / "resource_index" / "packages";
    std::filesystem::create_directories(index);
    std::ofstream(index / package).flush();
    const char* old = std::getenv("AMENT_PREFIX_PATH");
    had_ = old != nullptr;
    if (had_) old_ = old;
    const std::string value = prefix_.string() + (old_.empty() ? "" : ":" + old_);
    ::setenv("AMENT_PREFIX_PATH", value.c_str(), 1);
  }
  ~HiddenTypeSupport() {
    if (had_) {
      ::setenv("AMENT_PREFIX_PATH", old_.c_str(), 1);
    } else {
      ::unsetenv("AMENT_PREFIX_PATH");
    }
    std::error_code ec;
    std::filesystem::remove_all(prefix_, ec);
  }
  HiddenTypeSupport(const HiddenTypeSupport&) = delete;
  HiddenTypeSupport& operator=(const HiddenTypeSupport&) = delete;

 private:
  std::filesystem::path prefix_;
  bool had_ = false;
  std::string old_;
};
