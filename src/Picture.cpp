#include "Picture.hpp"

#include <algorithm>
#include <cmath>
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

// Baseline JPEG: Huffman coded, 8 bits, grey or YCbCr.
Image readJpeg(const std::vector<uint8_t>& d) {
    Reader r{d, true};
    struct Table {
        uint8_t counts[17] = {}, values[256] = {};
        bool set = false;
    } dc[4], ac[4];
    struct Component {
        int id = 0, h = 1, v = 1, quantization = 0, dc = 0, ac = 0, before = 0, width = 0, height = 0;
        std::vector<uint8_t> samples;
    };
    std::vector<Component> components;
    int quantization[4][64] = {}, width = 0, height = 0, restart = 0, transform = -1;
    static constexpr uint8_t kZigzag[64] = {0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,  12, 19, 26, 33, 40, 48,
                                            41, 34, 27, 20, 13, 6,  7,  14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23,
                                            30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63};
    size_t at = 2;
    for (;;) {
        while (at < d.size() && d[at] != 0xff) ++at;
        while (at < d.size() && d[at] == 0xff) ++at;
        if (at + 3 > d.size()) throw std::runtime_error("JPEG without a picture");
        int marker = d[at++];
        if (marker == 0xd8 || (marker >= 0xd0 && marker <= 0xd7) || marker == 0x01) continue;
        if (marker == 0xd9) throw std::runtime_error("JPEG without a picture");
        size_t size = r.u16(at), end = at + size, q = at + 2;
        if (size < 2 || end > d.size()) throw std::runtime_error("damaged JPEG");
        if (marker == 0xdb) {
            while (q < end) {
                int info = int(r.u8(q++));
                for (int k = 0; k < 64; ++k, q += info >> 4 ? 2 : 1) quantization[info & 3][kZigzag[k]] = int(info >> 4 ? r.u16(q) : r.u8(q));
            }
        } else if (marker == 0xc4) {
            while (q + 17 <= end) {
                int info = int(r.u8(q++)), count = 0;
                Table& t = (info >> 4 ? ac : dc)[info & 3];
                for (int k = 1; k <= 16; ++k) count += t.counts[k] = uint8_t(r.u8(q++));
                if (count > 256) throw std::runtime_error("damaged JPEG");
                for (int k = 0; k < count; ++k) t.values[k] = uint8_t(r.u8(q++));
                t.set = true;
            }
        } else if (marker == 0xdd) {
            restart = int(r.u16(q));
        } else if (marker == 0xee && size >= 14 && std::equal(d.begin() + long(q), d.begin() + long(q) + 5, "Adobe")) {
            transform = int(r.u8(q + 11));
        } else if (marker >= 0xc0 && marker <= 0xcf && marker != 0xc4 && marker != 0xc8 && marker != 0xcc) {
            if (marker > 0xc1 || r.u8(q) != 8) throw std::runtime_error("the JPEG is not a baseline one");
            height = int(r.u16(q + 1)), width = int(r.u16(q + 3));
            checkSize(width, height);
            components.resize(r.u8(q + 5));
            if (components.size() != 1 && components.size() != 3) throw std::runtime_error("JPEG with other colours than RGB");
            for (size_t k = 0; k < components.size(); ++k) {
                auto& c = components[k];
                c.id = int(r.u8(q + 6 + 3 * k)), c.h = int(r.u8(q + 7 + 3 * k) >> 4), c.v = int(r.u8(q + 7 + 3 * k) & 15), c.quantization = int(r.u8(q + 8 + 3 * k) & 3);
                if (c.h < 1 || c.h > 4 || c.v < 1 || c.v > 4) throw std::runtime_error("damaged JPEG");
            }
        } else if (marker == 0xda) {
            if (components.empty() || r.u8(q) != components.size()) throw std::runtime_error("the JPEG is not a baseline one");
            for (size_t k = 0; k < components.size(); ++k)
                for (auto& c : components)
                    if (c.id == int(r.u8(q + 1 + 2 * k))) c.dc = int(r.u8(q + 2 + 2 * k) >> 4 & 3), c.ac = int(r.u8(q + 2 + 2 * k) & 3);
            at = end;
            break;
        }
        at = end;
    }
    int mostH = 1, mostV = 1;
    for (auto& c : components) mostH = std::max(mostH, c.h), mostV = std::max(mostV, c.v);
    if (components.size() == 1) mostH = mostV = components[0].h = components[0].v = 1;
    int across = (width + 8 * mostH - 1) / (8 * mostH), down = (height + 8 * mostV - 1) / (8 * mostV);
    for (auto& c : components) {
        c.width = across * c.h * 8, c.height = down * c.v * 8;
        c.samples.resize(size_t(c.width) * size_t(c.height));
        if (!dc[c.dc].set || !ac[c.ac].set) throw std::runtime_error("damaged JPEG");
    }
    uint32_t bits = 0;
    int have = 0;
    auto bit = [&]() -> int {
        if (!have) {
            bits = r.u8(at);
            if (bits == 0xff && r.u8(at + 1) != 0) bits = 0;       // a marker: nothing but zeros follow
            else at += bits == 0xff ? 2 : 1;
            have = 8;
        }
        return int(bits >> --have & 1);
    };
    auto number = [&](int size) {                                   // of so many bits, with its sign
        int v = 0;
        for (int k = 0; k < size; ++k) v = v << 1 | bit();
        return size && v < 1 << (size - 1) ? v - (1 << size) + 1 : v;
    };
    auto symbol = [&](const Table& t) -> int {
        int code = 0, first = 0, index = 0;
        for (int size = 1; size <= 16; ++size) {
            code |= bit();
            int count = t.counts[size];
            if (code - first < count) return t.values[index + code - first];
            index += count, first = (first + count) << 1, code <<= 1;
        }
        throw std::runtime_error("damaged JPEG");
    };
    double cosine[8][8];
    for (int x = 0; x < 8; ++x)
        for (int u = 0; u < 8; ++u) cosine[x][u] = std::cos((2 * x + 1) * u * std::acos(-1.0) / 16) / 2 * (u ? 1 : std::sqrt(0.5));
    auto block = [&](Component& c, int x0, int y0) {
        double f[64] = {}, half[64];
        const int* scale = quantization[c.quantization];
        c.before += number(symbol(dc[c.dc]) & 15);
        f[0] = c.before * scale[0];
        for (int k = 1; k < 64; ++k) {
            int s = symbol(ac[c.ac]);
            if (!(s & 15) && s >> 4 != 15) break;
            k += s >> 4;
            if (k > 63) break;
            if (int v = number(s & 15)) f[kZigzag[k]] = v * scale[kZigzag[k]];
        }
        for (int v = 0; v < 8; ++v)
            for (int x = 0; x < 8; ++x) {
                double sum = 0;
                for (int u = 0; u < 8; ++u) sum += cosine[x][u] * f[v * 8 + u];
                half[v * 8 + x] = sum;
            }
        for (int y = 0; y < 8; ++y)
            for (int x = 0; x < 8; ++x) {
                double sum = 128;
                for (int v = 0; v < 8; ++v) sum += cosine[y][v] * half[v * 8 + x];
                c.samples[size_t(y0 + y) * size_t(c.width) + size_t(x0 + x)] = uint8_t(std::lround(std::clamp(sum, 0.0, 255.0)));
            }
    };
    for (int unit = 0; unit < across * down; ++unit) {
        if (restart && unit && unit % restart == 0) {
            have = 0;
            while (at + 1 < d.size() && !(d[at] == 0xff && d[at + 1] >= 0xd0 && d[at + 1] <= 0xd7)) ++at;
            at += 2;
            for (auto& c : components) c.before = 0;
        }
        for (auto& c : components)
            for (int k = 0; k < c.h * c.v; ++k) block(c, (unit % across * c.h + k % c.h) * 8, (unit / across * c.v + k / c.h) * 8);
    }
    Image out(width, height, 3);
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x) {
            double v[3] = {};
            for (size_t k = 0; k < components.size(); ++k) {
                // Between the samples of a channel that is stored smaller.
                auto& c = components[k];
                double px = (x + 0.5) * c.h / mostH - 0.5, py = (y + 0.5) * c.v / mostV - 0.5;
                int x0 = int(std::floor(px)), y0 = int(std::floor(py));
                double fx = px - x0, fy = py - y0;
                auto sample = [&](int a, int b) {
                    int right = (width * c.h + mostH - 1) / mostH - 1, bottom = (height * c.v + mostV - 1) / mostV - 1;
                    return double(c.samples[size_t(std::clamp(b, 0, bottom)) * size_t(c.width) + size_t(std::clamp(a, 0, right))]);
                };
                v[k] = fx == 0 && fy == 0 ? sample(x0, y0)
                                          : (sample(x0, y0) * (1 - fx) + sample(x0 + 1, y0) * fx) * (1 - fy) + (sample(x0, y0 + 1) * (1 - fx) + sample(x0 + 1, y0 + 1) * fx) * fy;
            }
            if (components.size() == 1) v[1] = v[2] = v[0];
            else if (transform != 0) {
                double l = v[0], b = v[1] - 128, a = v[2] - 128;
                v[0] = l + 1.402 * a, v[1] = l - 0.344136 * b - 0.714136 * a, v[2] = l + 1.772 * b;
            }
            for (int k = 0; k < 3; ++k) out.at(x, y)[k] = uint8_t(std::lround(std::clamp(v[k], 0.0, 255.0)));
        }
    return out;
}

// The first picture of a GIF.
Image readGif(const std::vector<uint8_t>& d) {
    Reader r{d};
    size_t at = 13, palette = 0;
    int colours = 0;
    if (r.u8(10) & 0x80) palette = at, colours = 2 << (r.u8(10) & 7), at += size_t(colours) * 3;
    for (;;) {
        if (at >= d.size()) throw std::runtime_error("GIF without a picture");
        uint32_t kind = d[at++];
        if (kind == ',') break;
        if (kind != '!') throw std::runtime_error("GIF without a picture");
        ++at;
        while (at < d.size() && d[at]) at += size_t(d[at]) + 1;
        ++at;
    }
    int w = int(r.u16(at + 4)), h = int(r.u16(at + 6)), info = int(r.u8(at + 8));
    checkSize(w, h);
    at += 9;
    if (info & 0x80) palette = at, colours = 2 << (info & 7), at += size_t(colours) * 3;
    int least = int(r.u8(at++));
    if (least < 2 || least > 8) throw std::runtime_error("damaged GIF");
    std::vector<uint8_t> data, indices, word;
    while (at < d.size() && d[at]) {
        size_t n = std::min(size_t(d[at]), d.size() - at - 1);
        data.insert(data.end(), d.begin() + long(at) + 1, d.begin() + long(at + 1 + n)), at += n + 1;
    }
    // LZW with the low bits first.
    std::vector<std::pair<int, uint8_t>> table;
    const int clear = 1 << least;
    int width = least + 1, before = -1;
    size_t bit = 0, wanted = size_t(w) * size_t(h);
    auto reset = [&] {
        table.clear();
        for (int i = 0; i < clear + 2; ++i) table.push_back({-1, uint8_t(i)});
        width = least + 1, before = -1;
    };
    reset();
    while (indices.size() < wanted && bit + size_t(width) <= data.size() * 8) {
        int code = 0;
        for (int i = 0; i < width; ++i, ++bit) code |= (data[bit / 8] >> bit % 8 & 1) << i;
        if (code == clear) {
            reset();
            continue;
        }
        if (code == clear + 1 || code > int(table.size()) || (before < 0 && code >= clear)) break;
        word.clear();
        bool fresh = code == int(table.size());
        for (int c = fresh ? before : code; c >= 0; c = table[size_t(c)].first) word.push_back(table[size_t(c)].second);
        std::reverse(word.begin(), word.end());
        if (fresh) word.push_back(word[0]);
        if (before >= 0 && table.size() < 4096) table.push_back({before, word[0]});
        if (table.size() == size_t(1) << width && width < 12) ++width;
        indices.insert(indices.end(), word.begin(), word.end());
        before = code;
    }
    indices.resize(wanted);
    Image out(w, h, 3);
    std::vector<int> rows;                         // interlaced ones come in four passes
    for (auto [from, step] : {std::pair{0, 8}, {4, 8}, {2, 4}, {1, 2}})
        for (int y = from; y < h; y += step) rows.push_back(y);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            size_t i = indices[size_t(y) * size_t(w) + size_t(x)];
            for (size_t k = 0; k < 3; ++k) out.at(x, info & 0x40 ? rows[size_t(y)] : y)[k] = int(i) < colours ? uint8_t(r.u8(palette + 3 * i + k)) : 0;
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
    if (isJpeg(f)) return readJpeg(f);
    if (f[0] == 'G' && f[1] == 'I' && f[2] == 'F') return readGif(f);
    if (isPng(f)) throw std::runtime_error("this kind of picture is not supported");
    return readTga(f);
}

}  // namespace rd4
