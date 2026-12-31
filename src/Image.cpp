// Ray Dream's tiled bitmaps.
//
// "TDTA" holds one "TILE $...$" per tile, row by row: hex digits, FFFFFFFF, then one PackBits
// stream for the whole tile. Older files have "tdta"/"tile" with raw length-prefixed bytes and no
// FFFFFFFF. 32-bit tiles are three planes (red, green, blue). Palettes are 00RRGGBB entries.
#include "Image.hpp"

#include <stdexcept>

namespace rd4 {
namespace {

std::vector<uint8_t> fromHex(const std::string& text) {
    std::vector<uint8_t> out;
    int high = -1;
    for (char c : text) {
        int d = c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
        if (d < 0) continue;
        if (high < 0) high = d;
        else out.push_back(uint8_t(high * 16 + d)), high = -1;
    }
    return out;
}

// "$" + 8 hex digits of length + the bytes (the reader has dropped the CR and the closing "$").
std::vector<uint8_t> fromRaw(const std::string& text) {
    size_t skip = std::min<size_t>(9, text.size());
    return {text.begin() + skip, text.end()};
}

std::vector<uint8_t> unpackBits(const std::vector<uint8_t>& in, size_t from, size_t size) {
    std::vector<uint8_t> out;
    out.reserve(size);
    for (size_t i = from; i < in.size() && out.size() < size;) {
        int n = in[i++];
        if (n < 128) {
            size_t count = std::min<size_t>(n + 1, in.size() - i);
            out.insert(out.end(), in.begin() + i, in.begin() + i + count);
            i += count;
        } else if (n > 128 && i < in.size()) {
            out.insert(out.end(), 257 - n, in[i++]);
        }
    }
    out.resize(size);
    return out;
}

}  // namespace

Image decodeBitmap(const Chunk& c) {
    int w = c.integer("w", 0), h = c.integer("h", 0), depth = c.integer("dpth", 0);
    auto tils = c.numbers("tils");
    const Chunk* tdta = c.chunk("TDTA");
    bool old = !tdta;
    if (old) tdta = c.chunk("tdta");
    if (w <= 0 || h <= 0 || w > 16384 || h > 16384 || !tdta || !tils || tils->size() < 2)
        throw std::runtime_error("bitmap without data");
    if (depth != 1 && depth != 8 && depth != 32) throw std::runtime_error("bitmap depth " + std::to_string(depth));
    int tw = int((*tils)[0]), th = int((*tils)[1]);
    if (tw <= 0 || th <= 0) throw std::runtime_error("bitmap tile size");

    std::vector<uint8_t> palette;
    if (auto* t = c.text("CTAB")) {
        std::string all = *t;
        for (auto* more : c.texts("MORE")) all += *more;
        palette = fromHex(all);
    } else if (auto* u = c.text("ctab")) {
        palette = fromRaw(*u);
    }

    auto tiles = tdta->texts(old ? "tile" : "TILE");
    int cols = (w + tw - 1) / tw, rows = (h + th - 1) / th;
    if (tiles.size() < size_t(cols) * rows) throw std::runtime_error("bitmap with missing tiles");
    Image img(w, h, depth == 1 ? 1 : 3);
    for (int k = 0; k < cols * rows; ++k) {
        int x0 = k % cols * tw, y0 = k / cols * th, cw = std::min(tw, w - x0), ch = std::min(th, h - y0);
        auto raw = old ? fromRaw(*tiles[k]) : fromHex(*tiles[k]);
        size_t from = !old && raw.size() >= 4 && raw[0] == 255 && raw[1] == 255 && raw[2] == 255 && raw[3] == 255 ? 4 : 0;
        if (depth == 32) {
            size_t plane = size_t(cw) * ch;
            auto px = unpackBits(raw, from, plane * 3);
            for (int y = 0; y < ch; ++y)
                for (int x = 0; x < cw; ++x)
                    for (int p = 0; p < 3; ++p) img.at(x0 + x, y0 + y)[p] = px[plane * p + size_t(y) * cw + x];
            continue;
        }
        size_t rowBytes = (size_t(cw) * depth + 7) / 8;
        auto px = unpackBits(raw, from, rowBytes * ch);
        for (int y = 0; y < ch; ++y)
            for (int x = 0; x < cw; ++x) {
                uint8_t* out = img.at(x0 + x, y0 + y);
                if (depth == 1) {
                    out[0] = px[rowBytes * y + x / 8] >> (7 - x % 8) & 1;
                } else {
                    size_t i = px[rowBytes * y + x];
                    for (int p = 0; p < 3; ++p)
                        out[p] = palette.size() >= i * 4 + 4 ? palette[i * 4 + 1 + p] : uint8_t(i);
                }
            }
    }
    return img;
}

}  // namespace rd4
