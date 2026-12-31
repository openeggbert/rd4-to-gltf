#include "Picture.hpp"

#include <algorithm>
#include <stdexcept>

namespace rd4 {
namespace {

struct Reader {
    const std::vector<uint8_t>& d;
    bool big = false;
    uint32_t u8(size_t at) const { return at < d.size() ? d[at] : 0; }
    uint32_t u16(size_t at) const { return big ? u8(at) << 8 | u8(at + 1) : u8(at) | u8(at + 1) << 8; }
    uint32_t u32(size_t at) const { return big ? u16(at) << 16 | u16(at + 2) : u16(at) | u16(at + 2) << 16; }
};

void checkSize(int64_t w, int64_t h) {
    if (w <= 0 || h <= 0 || w > 32768 || h > 32768) throw std::runtime_error("picture size");
}

std::vector<uint8_t> unpackLzw(const uint8_t* in, size_t size, size_t wanted) {   // TIFF's: high bits first
    std::vector<uint8_t> out;
    std::vector<std::pair<int, uint8_t>> table;     // the string before, the last byte
    std::vector<uint8_t> word;
    size_t bit = 0;
    int width = 9, before = -1;
    auto reset = [&] {
        table.clear();
        for (int i = 0; i < 258; ++i) table.push_back({-1, uint8_t(i)});
        width = 9, before = -1;
    };
    reset();
    auto spell = [&](int code) {
        word.clear();
        for (; code >= 0; code = table[size_t(code)].first) word.push_back(table[size_t(code)].second);
        std::reverse(word.begin(), word.end());
    };
    while (out.size() < wanted && bit + size_t(width) <= size * 8) {
        int code = 0;
        for (int i = 0; i < width; ++i, ++bit) code = code << 1 | (in[bit / 8] >> (7 - bit % 8) & 1);
        if (code == 256) {
            reset();
            continue;
        }
        if (code == 257) break;
        if (before < 0) {
            if (code > 255) break;
            spell(code);
        } else if (code < int(table.size())) {
            spell(code);
            table.push_back({before, word[0]});
        } else if (code == int(table.size())) {
            spell(before);
            table.push_back({before, word[0]});
            word.push_back(word[0]);
        } else {
            break;
        }
        out.insert(out.end(), word.begin(), word.end());
        before = code;
        if (table.size() >= 4095) width = 12;
        else if (table.size() >= 2047) width = 12;
        else if (table.size() >= 1023) width = 11;
        else if (table.size() >= 511) width = 10;
    }
    out.resize(wanted);
    return out;
}

std::vector<uint8_t> unpackBits(const uint8_t* in, size_t size, size_t wanted) {
    std::vector<uint8_t> out;
    for (size_t i = 0; i < size && out.size() < wanted;) {
        int n = in[i++];
        if (n < 128) {
            size_t count = std::min<size_t>(size_t(n) + 1, size - i);
            out.insert(out.end(), in + i, in + i + count);
            i += count;
        } else if (n > 128 && i < size) {
            out.insert(out.end(), size_t(257 - n), in[i++]);
        }
    }
    out.resize(wanted);
    return out;
}

Image readTiff(const std::vector<uint8_t>& d) {
    Reader r{d, d[0] == 'M'};
    size_t dir = r.u32(4), entries = r.u16(dir);
    auto values = [&](uint32_t tag, uint32_t none) {
        std::vector<uint32_t> v;
        for (size_t i = 0; i < entries; ++i) {
            size_t e = dir + 2 + 12 * i;
            if (r.u16(e) != tag) continue;
            uint32_t type = r.u16(e + 2), count = r.u32(e + 4), each = type == 3 ? 2 : type == 4 ? 4 : 1;
            size_t at = uint64_t(count) * each <= 4 ? e + 8 : r.u32(e + 8);
            if (at + uint64_t(count) * each > d.size()) throw std::runtime_error("the picture is cut off");
            for (uint32_t k = 0; k < count; ++k) v.push_back(each == 2 ? r.u16(at + 2 * k) : each == 4 ? r.u32(at + 4 * k) : r.u8(at + k));
        }
        if (v.empty()) v.push_back(none);
        return v;
    };
    int w = int(values(256, 0)[0]), h = int(values(257, 0)[0]);
    checkSize(w, h);
    uint32_t compression = values(259, 1)[0], kind = values(262, 1)[0], samples = values(277, 1)[0], bits = values(258, 1)[0];
    uint32_t rows = std::min<uint32_t>(values(278, uint32_t(h))[0], uint32_t(h)), predictor = values(317, 1)[0];
    auto offsets = values(273, 0), sizes = values(279, 0), palette = values(320, 0);
    if (values(284, 1)[0] != 1 || bits != 8 || samples < 1 || samples > 8 || kind > 3 || rows == 0 || (kind == 2 && samples < 3) ||
        (kind == 3 && palette.size() < 768))
        throw std::runtime_error("this kind of TIFF is not supported");
    bool alpha = kind == 2 ? samples > 3 : kind < 2 && samples > 1;
    Image out(w, h, alpha ? 4 : 3);
    size_t line = size_t(w) * samples;
    for (size_t s = 0; s < offsets.size(); ++s) {
        size_t first = s * rows;
        if (first >= size_t(h)) break;
        size_t count = std::min<size_t>(rows, size_t(h) - first), at = offsets[s];
        size_t size = s < sizes.size() ? sizes[s] : 0;
        if (at > d.size()) throw std::runtime_error("the picture is cut off");
        size = std::min(size ? size : d.size() - at, d.size() - at);
        std::vector<uint8_t> data;
        if (compression == 1) data.assign(d.begin() + long(at), d.begin() + long(at + size)), data.resize(line * count);
        else if (compression == 5) data = unpackLzw(&d[at], size, line * count);
        else if (compression == 32773) data = unpackBits(&d[at], size, line * count);
        else throw std::runtime_error("this compression of TIFF is not supported");
        for (size_t y = 0; y < count; ++y) {
            uint8_t* row = &data[y * line];
            if (predictor == 2)
                for (size_t i = samples; i < line; ++i) row[i] = uint8_t(row[i] + row[i - samples]);
            for (int x = 0; x < w; ++x) {
                const uint8_t* p = row + size_t(x) * samples;
                uint8_t* q = out.at(x, int(first + y));
                for (size_t c = 0; c < 3; ++c)
                    q[c] = kind == 2 ? p[c] : kind == 3 ? uint8_t(palette[p[0] + 256 * c] >> 8) : kind == 0 ? uint8_t(255 - p[0]) : p[0];
                if (alpha) q[3] = p[kind == 2 ? 3 : 1];
            }
        }
    }
    return out;
}

Image readBmp(const std::vector<uint8_t>& d) {
    Reader r{d};
    size_t at = r.u32(10), header = r.u32(14);
    int64_t w = int32_t(r.u32(18)), h = int32_t(r.u32(22));
    bool down = h < 0;
    h = down ? -h : h;
    checkSize(w, h);
    uint32_t bits = r.u16(28), compression = r.u32(30);
    if (header < 40 || compression != 0 || (bits != 1 && bits != 4 && bits != 8 && bits != 24 && bits != 32))
        throw std::runtime_error("this kind of BMP is not supported");
    size_t line = (size_t(w) * bits + 31) / 32 * 4;
    if (at + line * size_t(h) > d.size()) throw std::runtime_error("the picture is cut off");
    Image out{int(w), int(h), 3};
    for (int y = 0; y < h; ++y) {
        size_t row = at + line * size_t(down ? y : h - 1 - y);
        for (int x = 0; x < w; ++x) {
            size_t from;
            if (bits >= 24) from = row + size_t(x) * bits / 8;
            else from = 14 + header + 4 * (r.u8(row + size_t(x) * bits / 8) >> (8 - bits - size_t(x) * bits % 8) & ((1u << bits) - 1));
            for (size_t c = 0; c < 3; ++c) out.at(x, y)[c] = uint8_t(r.u8(from + 2 - c));
        }
    }
    return out;
}

Image readTga(const std::vector<uint8_t>& d) {
    Reader r{d};
    int w = int(r.u16(12)), h = int(r.u16(14)), kind = int(r.u8(2));
    checkSize(w, h);
    size_t bytes = r.u8(16) / 8, mapBytes = r.u8(7) / 8, first = r.u16(3), at = 18 + r.u8(0), map = at;
    if (r.u8(1)) at += r.u16(5) * mapBytes;
    bool packed = kind & 8;
    kind &= 7;
    if (kind < 1 || kind > 3 || (kind == 2 && bytes != 3 && bytes != 4) || (kind != 2 && bytes != 1) || (kind == 1 && mapBytes < 3))
        throw std::runtime_error("this kind of picture is not supported");
    Image out(w, h, bytes == 4 ? 4 : 3);
    int run = 0;
    bool repeat = false;
    for (int i = 0; i < w * h; ++i) {
        if (packed && run == 0) repeat = r.u8(at) & 128, run = int(r.u8(at) & 127) + 1, ++at;
        int x = i % w, y = i / w;
        uint8_t* q = out.at(r.u8(17) & 16 ? w - 1 - x : x, r.u8(17) & 32 ? y : h - 1 - y);
        size_t from = kind == 1 ? map + (r.u8(at) - first) * mapBytes : at;
        for (size_t c = 0; c < 3; ++c) q[c] = uint8_t(kind == 3 ? r.u8(from) : r.u8(from + 2 - c));
        if (bytes == 4) q[3] = uint8_t(r.u8(from + 3));
        if (!packed || !repeat || run == 1) at += bytes;
        if (packed) --run;
    }
    return out;
}

}  // namespace

bool isJpeg(const std::vector<uint8_t>& f) { return f.size() > 3 && f[0] == 0xff && f[1] == 0xd8 && f[2] == 0xff; }
bool isPng(const std::vector<uint8_t>& f) { return f.size() > 8 && f[0] == 0x89 && f[1] == 'P' && f[2] == 'N' && f[3] == 'G'; }

Image readPicture(const std::vector<uint8_t>& f) {
    if (f.size() < 26) throw std::runtime_error("no picture");
    if ((f[0] == 'I' && f[1] == 'I' && f[2] == 42) || (f[0] == 'M' && f[1] == 'M' && f[3] == 42)) return readTiff(f);
    if (f[0] == 'B' && f[1] == 'M') return readBmp(f);
    if (isJpeg(f) || isPng(f) || (f[0] == 'G' && f[1] == 'I' && f[2] == 'F')) throw std::runtime_error("this kind of picture is not supported");
    return readTga(f);
}

}  // namespace rd4
