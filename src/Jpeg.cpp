// A baseline JPEG writer with Huffman tables made for each picture.
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <queue>
#include <tuple>

#include "Image.hpp"

namespace rd4 {
namespace {

constexpr int kZigzag[64] = {0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,  12, 19, 26, 33, 40, 48,
                             41, 34, 27, 20, 13, 6,  7,  14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23,
                             30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63};
// The standard's tables for a middling quality.
constexpr int kBright[64] = {16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57,
                             69, 56, 14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64,
                             81, 104, 113, 92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99};
constexpr int kColour[64] = {17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99, 24, 26, 56, 99, 99, 99,
                             99, 99, 47, 66, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
                             99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99};

struct Table {
    std::array<int, 17> perLength{};      // how many codes there are of each length
    std::vector<uint8_t> symbols;         // by length
    std::array<uint32_t, 256> code{};
    std::array<int, 256> length{};

    explicit Table(const std::array<uint32_t, 256>& counts) {
        // A symbol more keeps the code of ones only free, as the format demands.
        struct Node {
            int left, right;
        };
        std::vector<Node> nodes(257, {-1, -1});
        using Item = std::pair<uint64_t, int>;
        std::priority_queue<Item, std::vector<Item>, std::greater<>> heap;
        heap.push({0, 256});
        for (int i = 0; i < 256; ++i)
            if (counts[size_t(i)]) heap.push({counts[size_t(i)], i});
        while (heap.size() > 1) {
            auto a = heap.top();
            heap.pop();
            auto b = heap.top();
            heap.pop();
            nodes.push_back({a.second, b.second});
            heap.push({a.first + b.first, int(nodes.size()) - 1});
        }
        std::vector<int> many(300);
        std::vector<std::pair<int, int>> stack{{heap.top().second, 0}}, leaves;
        while (!stack.empty()) {
            auto [i, depth] = stack.back();
            stack.pop_back();
            if (nodes[size_t(i)].left < 0) {
                ++many[size_t(std::max(depth, 1))];
                if (i < 256) leaves.push_back({depth, i});
            } else {
                stack.push_back({nodes[size_t(i)].left, depth + 1}), stack.push_back({nodes[size_t(i)].right, depth + 1});
            }
        }
        // No code may be longer than 16 bits: pairs of too long ones move up (section K.2).
        for (size_t l = many.size() - 1; l > 16; --l)
            while (many[l] > 0) {
                size_t j = l - 2;
                while (!many[j]) --j;
                many[l] -= 2, ++many[l - 1], many[j + 1] += 2, --many[j];
            }
        size_t last = 16;
        while (last > 0 && !many[last]) --last;
        if (last) --many[last];             // the additional symbol
        std::sort(leaves.begin(), leaves.end());
        uint32_t next = 0;
        size_t k = 0;
        for (size_t l = 1; l <= 16; ++l, next <<= 1)
            for (int n = 0; n < many[l]; ++n, ++k) {
                int s = leaves[k].second;
                symbols.push_back(uint8_t(s)), ++perLength[l];
                code[size_t(s)] = next++, length[size_t(s)] = int(l);
            }
    }
};

struct Bits {
    std::vector<uint8_t>& out;
    uint32_t held = 0;
    int count = 0;
    void put(uint32_t value, int n) {
        for (int i = n - 1; i >= 0; --i) {
            held = held << 1 | (value >> i & 1);
            if (++count == 8) {
                out.push_back(uint8_t(held));
                if ((held & 255) == 255) out.push_back(0);
                held = 0, count = 0;
            }
        }
    }
    void flush() {
        while (count) put(1, 1);
    }
};

struct Plane {
    int width, height, across, down;      // blocks of a unit
    std::vector<float> values;
    std::vector<std::array<int, 64>> blocks;      // in the order of the file, zigzag
};

void transform(float* v, int step) {
    static const auto cosines = [] {
        std::array<std::array<float, 8>, 8> c{};
        for (size_t u = 0; u < 8; ++u)
            for (size_t x = 0; x < 8; ++x)
                c[u][x] = float(std::cos((2 * double(x) + 1) * double(u) * std::numbers::pi / 16) * (u ? 0.5 : std::sqrt(0.125)));
        return c;
    }();
    float r[8];
    for (size_t u = 0; u < 8; ++u) {
        r[u] = 0;
        for (size_t x = 0; x < 8; ++x) r[u] += cosines[u][x] * v[x * size_t(step)];
    }
    for (size_t u = 0; u < 8; ++u) v[u * size_t(step)] = r[u];
}

int bitsOf(int v) {
    int n = 0;
    for (v = std::abs(v); v; v >>= 1) ++n;
    return n;
}

// Calls symbol(ac table?, symbol, value, bits of the value) for a block.
template <class F>
void describe(const std::array<int, 64>& b, int& before, F symbol) {
    auto low = [](int v, int n) { return uint32_t(v < 0 ? v + (1 << n) - 1 : v); };
    int d = b[0] - before, n = bitsOf(d);
    before = b[0];
    symbol(false, n, low(d, n), n);
    int zeros = 0;
    for (size_t i = 1; i < 64; ++i) {
        if (!b[i]) {
            ++zeros;
            continue;
        }
        for (; zeros > 15; zeros -= 16) symbol(true, 0xf0, 0u, 0);
        n = bitsOf(b[i]);
        symbol(true, zeros << 4 | n, low(b[i], n), n);
        zeros = 0;
    }
    if (zeros) symbol(true, 0, 0u, 0);
}

}  // namespace

std::vector<uint8_t> encodeJpeg(const Image& img, int quality, bool halfColour) {
    const bool grey = img.channels == 1;
    const int unit = halfColour && !grey ? 2 : 1;
    const int across = (img.width + 8 * unit - 1) / (8 * unit), down = (img.height + 8 * unit - 1) / (8 * unit);
    const double factor = (quality < 50 ? 5000.0 / quality : 200 - 2.0 * quality) / 100;
    std::array<std::array<int, 64>, 2> steps{};
    for (size_t i = 0; i < 64; ++i)
        for (size_t t = 0; t < 2; ++t) steps[t][i] = std::clamp(int((t ? kColour : kBright)[i] * factor + 0.5), 1, 255);

    std::vector<Plane> planes;
    for (int c = 0; c < (grey ? 1 : 3); ++c) {
        int per = c ? 1 : unit, shrink = c ? unit : 1;      // blocks a unit, pixels a value
        Plane p{across * per * 8, down * per * 8, per, per, {}, {}};
        p.values.resize(size_t(p.width) * size_t(p.height));
        for (int y = 0; y < p.height; ++y)
            for (int x = 0; x < p.width; ++x) {
                float sum = 0;
                for (int dy = 0; dy < shrink; ++dy)
                    for (int dx = 0; dx < shrink; ++dx) {
                        const uint8_t* q = img.at(std::min(x * shrink + dx, img.width - 1), std::min(y * shrink + dy, img.height - 1));
                        float r = q[0], g = grey ? r : q[1], b = grey ? r : q[2];
                        sum += c == 0 ? (grey ? r : 0.299f * r + 0.587f * g + 0.114f * b) - 128
                               : c == 1 ? -0.168736f * r - 0.331264f * g + 0.5f * b
                                        : 0.5f * r - 0.418688f * g - 0.081312f * b;
                    }
                p.values[size_t(y) * size_t(p.width) + size_t(x)] = sum / float(shrink * shrink);
            }
        for (int uy = 0; uy < down; ++uy)
            for (int ux = 0; ux < across; ++ux)
                for (int k = 0; k < per * per; ++k) {
                    float v[64];
                    int x0 = (ux * per + k % per) * 8, y0 = (uy * per + k / per) * 8;
                    for (int i = 0; i < 64; ++i) v[i] = p.values[size_t(y0 + i / 8) * size_t(p.width) + size_t(x0 + i % 8)];
                    for (int i = 0; i < 8; ++i) transform(v + 8 * i, 1);
                    for (int i = 0; i < 8; ++i) transform(v + i, 8);
                    std::array<int, 64> b;
                    for (size_t i = 0; i < 64; ++i) b[i] = int(std::lround(v[kZigzag[i]] / float(steps[c ? 1 : 0][size_t(kZigzag[i])])));
                    p.blocks.push_back(b);
                }
        planes.push_back(std::move(p));
    }

    // Everything in the order of the file.
    auto walk = [&](auto symbol) {
        std::array<int, 3> before{};
        for (size_t u = 0; u < size_t(across) * size_t(down); ++u)
            for (size_t c = 0; c < planes.size(); ++c) {
                size_t per = size_t(planes[c].across * planes[c].down);
                for (size_t k = 0; k < per; ++k)
                    describe(planes[c].blocks[u * per + k], before[c],
                             [&](bool ac, int s, uint32_t value, int n) { symbol((c ? 2 : 0) + (ac ? 1 : 0), s, value, n); });
            }
    };
    std::array<std::array<uint32_t, 256>, 4> counts{};
    walk([&](int t, int s, uint32_t, int) { ++counts[size_t(t)][size_t(s)]; });
    std::vector<Table> tables;
    for (size_t t = 0; t < (grey ? 2 : 4); ++t) tables.emplace_back(counts[t]);

    std::vector<uint8_t> out{0xff, 0xd8};
    auto segment = [&](uint8_t kind, const std::vector<uint8_t>& data) {
        out.insert(out.end(), {0xff, kind, uint8_t((data.size() + 2) >> 8), uint8_t(data.size() + 2)});
        out.insert(out.end(), data.begin(), data.end());
    };
    segment(0xe0, {'J', 'F', 'I', 'F', 0, 1, 1, 0, 0, 1, 0, 1, 0, 0});
    for (size_t t = 0; t < (grey ? 1 : 2); ++t) {
        std::vector<uint8_t> d{uint8_t(t)};
        for (int i : kZigzag) d.push_back(uint8_t(steps[t][size_t(i)]));
        segment(0xdb, d);
    }
    std::vector<uint8_t> frame{8, uint8_t(img.height >> 8), uint8_t(img.height), uint8_t(img.width >> 8), uint8_t(img.width), uint8_t(planes.size())};
    for (size_t c = 0; c < planes.size(); ++c) frame.insert(frame.end(), {uint8_t(c + 1), uint8_t(planes[c].across << 4 | planes[c].down), uint8_t(c ? 1 : 0)});
    segment(0xc0, frame);
    for (size_t t = 0; t < tables.size(); ++t) {
        std::vector<uint8_t> d{uint8_t((t & 1) << 4 | t >> 1)};
        for (size_t l = 1; l <= 16; ++l) d.push_back(uint8_t(tables[t].perLength[l]));
        d.insert(d.end(), tables[t].symbols.begin(), tables[t].symbols.end());
        segment(0xc4, d);
    }
    std::vector<uint8_t> scan{uint8_t(planes.size())};
    for (size_t c = 0; c < planes.size(); ++c) scan.insert(scan.end(), {uint8_t(c + 1), uint8_t(c ? 0x11 : 0)});
    scan.insert(scan.end(), {0, 63, 0});
    segment(0xda, scan);
    Bits bits{out};
    walk([&](int t, int s, uint32_t value, int n) {
        const Table& table = tables[size_t(t)];
        bits.put(table.code[size_t(s)], table.length[size_t(s)]);
        bits.put(value, n);
    });
    bits.flush();
    out.insert(out.end(), {0xff, 0xd9});
    return out;
}

}  // namespace rd4
