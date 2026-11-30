#include "c3d/jpeg.hpp"

#include <cstddef>

namespace c3d {

bool JpegFrameSize(const std::string& jpeg, std::uint32_t* width, std::uint32_t* height) {
  const auto byte = [&jpeg](std::size_t at) {
    return static_cast<std::uint32_t>(static_cast<unsigned char>(jpeg[at]));
  };
  const std::size_t size = jpeg.size();
  if (size < 3 || byte(0) != 0xFF || byte(1) != 0xD8 || byte(2) != 0xFF) return false;
  std::size_t at = 2;
  while (at < size) {
    if (byte(at) != 0xFF) return false;
    while (at < size && byte(at) == 0xFF) ++at;  // fill bytes before a marker
    if (at >= size) return false;
    const std::uint32_t marker = byte(at++);
    // No length follows a restart marker or TEM.
    if ((marker >= 0xD0 && marker <= 0xD7) || marker == 0x01) continue;
    if (marker == 0xD9 || marker == 0xDA || at + 2 > size) return false;
    const std::size_t length = (byte(at) << 8) | byte(at + 1);
    if (length < 2 || at + length > size) return false;
    const bool frame_header =
        marker >= 0xC0 && marker <= 0xCF && marker != 0xC4 && marker != 0xC8 && marker != 0xCC;
    if (frame_header) {
      // length(2) precision(1) height(2) width(2)
      if (length < 7) return false;
      const std::uint32_t h = (byte(at + 3) << 8) | byte(at + 4);
      const std::uint32_t w = (byte(at + 5) << 8) | byte(at + 6);
      if (w == 0 || h == 0) return false;
      *width = w;
      *height = h;
      return true;
    }
    at += length;
  }
  return false;
}

}  // namespace c3d
