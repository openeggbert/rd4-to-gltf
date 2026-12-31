// Bitmaps: the ones stored in scenes, and PNG output.
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "Chunk.hpp"
#include "Math.hpp"

namespace rd4 {

struct Image {
    int width = 0, height = 0, channels = 0;   // 1 (a mask or grey), 3 or 4; rows from the top
    std::vector<uint8_t> data;

    Image() = default;
    Image(int w, int h, int c, uint8_t fill = 0) : width(w), height(h), channels(c), data(size_t(w) * h * c, fill) {}
    uint8_t* at(int x, int y) { return &data[(size_t(y) * width + x) * channels]; }
    const uint8_t* at(int x, int y) const { return &data[(size_t(y) * width + x) * channels]; }
};

// A bitmap chunk ("w", "h", "dpth", "tils", palette and tiles) as RGB, or as a 0/1 mask when it
// has one bit a pixel. Throws std::runtime_error on damaged data.
Image decodeBitmap(const Chunk& chunk);

std::vector<uint8_t> encodePng(const Image& image);

}  // namespace rd4
