// Picture files that scenes refer to: TIFF, BMP, TGA, GIF and baseline JPEG.
#pragma once

#include <string>

#include "Image.hpp"

namespace rd4 {

// As RGB or RGBA. Throws std::runtime_error when the format is not supported.
Image readPicture(const std::vector<uint8_t>& file);
bool isJpeg(const std::vector<uint8_t>& file);
bool isPng(const std::vector<uint8_t>& file);

}  // namespace rd4
