// The one fact a camera still needs from its JPEG without decoding it.
#pragma once

#include <cstdint>
#include <string>

namespace c3d {

// The width and height in a JPEG file's frame header, in pixels as encoded, before any EXIF
// orientation. False when `jpeg` does not start FF D8 FF, or holds no frame header (an SOF
// marker: C0 to CF except C4, C8 and CC) before its image data, its end or the end of the bytes,
// or names a side of 0. Only the marker segments up to the frame header are read.
bool JpegFrameSize(const std::string& jpeg, std::uint32_t* width, std::uint32_t* height);

}  // namespace c3d
