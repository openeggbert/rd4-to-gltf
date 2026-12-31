// A small PNG writer: adaptive row filters and deflate with dynamic Huffman codes.
#include <algorithm>
#include <array>
#include <map>
#include <numeric>

#include "Image.hpp"

namespace rd4 {
namespace {

struct BitWriter {
    std::vector<uint8_t>& out;
    uint32_t bits = 0;
    int count = 0;
    void put(uint32_t value, int n) {   // least significant bit first
        bits |= value << count;
        count += n;
        while (count >= 8) out.push_back(uint8_t(bits)), bits >>= 8, count -= 8;
    }
    void flush() {
        if (count > 0) out.push_back(uint8_t(bits));
        bits = 0, count = 0;
    }
};

struct Huffman {
    std::vector<uint8_t> lengths;
    std::vector<uint16_t> codes;

    // Code lengths limited to "limit" bits by flattening the counts until they fit.
    Huffman(std::vector<uint32_t> counts, int limit) : lengths(counts.size()), codes(counts.size()) {
        for (;;) {
            struct Node {
                uint64_t count;
                int left, right;
            };
            std::vector<Node> nodes;
            std::vector<std::pair<uint64_t, int>> heap;
            auto push = [&](uint64_t c, int i) {
                heap.push_back({c, i});
                std::push_heap(heap.begin(), heap.end(), std::greater<>());
            };
            auto pop = [&] {
                std::pop_heap(heap.begin(), heap.end(), std::greater<>());
                auto r = heap.back();
                heap.pop_back();
                return r;
            };
            for (size_t i = 0; i < counts.size(); ++i) {
                nodes.push_back({counts[i], -1, -1});
                if (counts[i]) push(counts[i], int(i));
            }
            std::fill(lengths.begin(), lengths.end(), uint8_t(0));
            if (heap.size() == 1) lengths[heap[0].second] = 1;
            while (heap.size() > 1) {
                auto a = pop(), b = pop();
                nodes.push_back({a.first + b.first, a.second, b.second});
                push(a.first + b.first, int(nodes.size()) - 1);
            }
            int deepest = 1;
            if (nodes.size() > counts.size()) {
                std::vector<std::pair<int, int>> stack{{int(nodes.size()) - 1, 0}};
                while (!stack.empty()) {
                    auto [i, depth] = stack.back();
                    stack.pop_back();
                    if (nodes[i].left < 0) {
                        lengths[i] = uint8_t(std::min(depth, 255));
                        deepest = std::max(deepest, depth);
                    } else {
                        stack.push_back({nodes[i].left, depth + 1}), stack.push_back({nodes[i].right, depth + 1});
                    }
                }
            }
            if (deepest <= limit) break;
            for (auto& c : counts)
                if (c) c = c / 2 + 1;
        }
        std::array<int, 17> perLength{}, next{};
        for (auto l : lengths) ++perLength[l];
        perLength[0] = 0;
        for (int l = 1; l <= 16; ++l) next[l] = (next[l - 1] + perLength[l - 1]) << 1;
        for (size_t i = 0; i < lengths.size(); ++i)
            if (int l = lengths[i]) {
                int code = next[l]++, reversed = 0;
                for (int b = 0; b < l; ++b) reversed |= (code >> b & 1) << (l - 1 - b);
                codes[i] = uint16_t(reversed);
            }
    }
    void put(BitWriter& w, int symbol) const { w.put(codes[symbol], lengths[symbol]); }
};

constexpr int kLengthBase[29] = {3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
                                 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
constexpr int kLengthBits[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
constexpr int kDistBase[30] = {1,   2,   3,   4,   5,   7,    9,    13,   17,   25,   33,   49,   65,    97,    129,
                               193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
constexpr int kDistBits[30] = {0, 0, 0, 0, 1, 1, 2, 2,  3,  3,  4,  4,  5,  5,  6,
                               6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};

template <size_t N>
int bucket(const int (&base)[N], int v) {
    return int(std::upper_bound(base, base + N, v) - base) - 1;
}

std::vector<uint8_t> zlib(const std::vector<uint8_t>& in) {
    std::vector<uint8_t> out{0x78, 0x9C};
    BitWriter w{out};
    struct Token {
        uint16_t length, value;   // length 0: a literal
    };
    std::vector<int32_t> head(1 << 15, -1), prev(in.size(), -1);
    auto hash = [&](size_t i) { return (in[i] << 10 ^ in[i + 1] << 5 ^ in[i + 2]) & 0x7FFF; };
    auto insert = [&](size_t i) {
        if (i + 2 < in.size()) prev[i] = head[hash(i)], head[hash(i)] = int32_t(i);
    };
    auto longest = [&](size_t i) {
        std::pair<int, int> best{0, 0};
        if (i + 2 >= in.size()) return best;
        int limit = int(std::min<size_t>(258, in.size() - i));
        int32_t j = head[hash(i)];
        for (int chain = 0; j >= 0 && i - size_t(j) <= 32768 && chain < 64; j = prev[j], ++chain) {
            int n = 0;
            while (n < limit && in[j + n] == in[i + n]) ++n;
            if (n > best.first) best = {n, int(i - size_t(j))};
            if (n == limit) break;
        }
        return best;
    };
    size_t i = 0;
    bool last = false;
    while (!last) {
        std::vector<Token> tokens;
        while (i < in.size() && tokens.size() < 60000) {
            auto [n, distance] = longest(i);
            insert(i);
            if (n >= 3 && n < 32 && i + 1 < in.size()) {   // is the next match better?
                if (longest(i + 1).first > n) n = 0;
            }
            if (n >= 3) {
                tokens.push_back({uint16_t(n), uint16_t(distance)});   // 32768 fits 16 bits
                for (int k = 1; k < n; ++k) insert(i + k);
                i += n;
            } else {
                tokens.push_back({0, in[i++]});
            }
        }
        last = i >= in.size();
        std::vector<uint32_t> literals(286), distances(30);
        literals[256] = 1;
        for (auto t : tokens) {
            if (!t.length) ++literals[t.value];
            else ++literals[257 + bucket(kLengthBase, t.length)], ++distances[bucket(kDistBase, t.value)];
        }
        if (std::accumulate(distances.begin(), distances.end(), 0u) == 0) distances[0] = 1;
        Huffman lit(literals, 15), dist(distances, 15);
        std::vector<uint8_t> lengths = lit.lengths;
        lengths.insert(lengths.end(), dist.lengths.begin(), dist.lengths.end());
        std::vector<std::array<int, 3>> runs;   // symbol, extra value, extra bits
        for (size_t k = 0; k < lengths.size();) {
            size_t n = 1;
            while (k + n < lengths.size() && lengths[k + n] == lengths[k]) ++n;
            size_t used;
            if (lengths[k] == 0 && n >= 3) {
                used = std::min<size_t>(n, 138);
                runs.push_back(used <= 10 ? std::array{17, int(used) - 3, 3} : std::array{18, int(used) - 11, 7});
            } else if (k > 0 && lengths[k] == lengths[k - 1] && n >= 3) {
                used = std::min<size_t>(n, 6);
                runs.push_back({16, int(used) - 3, 2});
            } else {
                used = 1;
                runs.push_back({lengths[k], 0, 0});
            }
            k += used;
        }
        std::vector<uint32_t> runCounts(19);
        for (auto& r : runs) ++runCounts[r[0]];
        Huffman code(runCounts, 7);
        w.put(last, 1), w.put(2, 2), w.put(286 - 257, 5), w.put(30 - 1, 5), w.put(19 - 4, 4);
        for (int s : {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15}) w.put(code.lengths[s], 3);
        for (auto& r : runs) code.put(w, r[0]), w.put(uint32_t(r[1]), r[2]);
        for (auto t : tokens) {
            if (!t.length) {
                lit.put(w, t.value);
                continue;
            }
            int l = bucket(kLengthBase, t.length), d = bucket(kDistBase, t.value);
            lit.put(w, 257 + l), w.put(uint32_t(t.length - kLengthBase[l]), kLengthBits[l]);
            dist.put(w, d), w.put(uint32_t(t.value - kDistBase[d]), kDistBits[d]);
        }
        lit.put(w, 256);
    }
    w.flush();
    uint32_t a = 1, b = 0;
    for (uint8_t c : in) a = (a + c) % 65521, b = (b + a) % 65521;
    for (uint32_t v : {b, a}) out.push_back(uint8_t(v >> 8)), out.push_back(uint8_t(v));
    return out;
}

void put32(std::vector<uint8_t>& out, uint32_t v) {
    for (int s = 24; s >= 0; s -= 8) out.push_back(uint8_t(v >> s));
}

void chunk(std::vector<uint8_t>& out, const char* type, const std::vector<uint8_t>& data) {
    static const auto table = [] {
        std::array<uint32_t, 256> t{};
        for (uint32_t n = 0; n < 256; ++n) {
            uint32_t c = n;
            for (int k = 0; k < 8; ++k) c = c & 1 ? 0xEDB88320u ^ c >> 1 : c >> 1;
            t[n] = c;
        }
        return t;
    }();
    put32(out, uint32_t(data.size()));
    size_t from = out.size();
    out.insert(out.end(), type, type + 4);
    out.insert(out.end(), data.begin(), data.end());
    uint32_t c = ~0u;
    for (size_t i = from; i < out.size(); ++i) c = table[(c ^ out[i]) & 255] ^ c >> 8;
    put32(out, ~c);
}

const std::vector<uint8_t> kSignature{0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};

}  // namespace

std::vector<uint8_t> encodePalettePng(const Image& img) {
    if (img.channels < 3) return {};
    // Colours that let something through first: only their opacity is written.
    std::map<uint32_t, int> colours;
    size_t pixels = size_t(img.width) * size_t(img.height), n = size_t(img.channels);
    auto colour = [&](size_t i) {
        const uint8_t* p = &img.data[i * n];
        return uint32_t(n == 4 ? p[3] : 255) << 24 | uint32_t(p[0]) << 16 | uint32_t(p[1]) << 8 | p[2];
    };
    for (size_t i = 0; i < pixels; ++i)
        if (colours.emplace(colour(i), 0).second && colours.size() > 256) return {};
    std::vector<uint8_t> palette, opacity, raw;
    int next = 0;
    for (auto& [c, index] : colours) {
        index = next++;
        palette.insert(palette.end(), {uint8_t(c >> 16), uint8_t(c >> 8), uint8_t(c)});
        if (c >> 24 != 255) opacity.push_back(uint8_t(c >> 24));
    }
    int depth = next <= 2 ? 1 : next <= 4 ? 2 : next <= 16 ? 4 : 8;
    for (int y = 0; y < img.height; ++y) {
        raw.push_back(0);
        int held = 0, bits = 0;
        for (int x = 0; x < img.width; ++x) {
            held = held << depth | colours[colour(size_t(y) * size_t(img.width) + size_t(x))];
            if ((bits += depth) == 8) raw.push_back(uint8_t(held)), held = 0, bits = 0;
        }
        if (bits) raw.push_back(uint8_t(held << (8 - bits)));
    }
    std::vector<uint8_t> out = kSignature, header;
    put32(header, uint32_t(img.width)), put32(header, uint32_t(img.height));
    header.insert(header.end(), {uint8_t(depth), 3, 0, 0, 0});
    chunk(out, "IHDR", header);
    chunk(out, "PLTE", palette);
    if (!opacity.empty()) chunk(out, "tRNS", opacity);
    chunk(out, "IDAT", zlib(raw));
    chunk(out, "IEND", {});
    return out;
}

std::vector<uint8_t> encodePng(const Image& img) {
    int bpp = img.channels;
    size_t stride = size_t(img.width) * bpp;
    std::vector<uint8_t> raw;
    raw.reserve((stride + 1) * img.height);
    std::vector<uint8_t> zero(stride), candidate(stride), best;
    for (int y = 0; y < img.height; ++y) {
        const uint8_t* row = img.at(0, y);
        const uint8_t* up = y ? img.at(0, y - 1) : zero.data();
        uint64_t bestSum = ~0ull;
        int bestFilter = 0;
        for (int filter = 0; filter < 5; ++filter) {
            uint64_t sum = 0;
            for (size_t i = 0; i < stride; ++i) {
                int a = i >= size_t(bpp) ? row[i - bpp] : 0, b = up[i], c = i >= size_t(bpp) ? up[i - bpp] : 0, p = 0;
                switch (filter) {
                    case 1: p = a; break;
                    case 2: p = b; break;
                    case 3: p = (a + b) / 2; break;
                    case 4: {
                        int pa = std::abs(b - c), pb = std::abs(a - c), pc = std::abs(a + b - 2 * c);
                        p = pa <= pb && pa <= pc ? a : pb <= pc ? b : c;
                    }
                }
                candidate[i] = uint8_t(row[i] - p);
                sum += uint64_t(std::abs(int8_t(candidate[i])));
            }
            if (sum < bestSum) bestSum = sum, bestFilter = filter, best = candidate;
        }
        raw.push_back(uint8_t(bestFilter));
        raw.insert(raw.end(), best.begin(), best.end());
    }
    std::vector<uint8_t> out = kSignature;
    std::vector<uint8_t> header;
    put32(header, uint32_t(img.width)), put32(header, uint32_t(img.height));
    header.insert(header.end(), {8, uint8_t(img.channels == 1 ? 0 : img.channels == 3 ? 2 : 6), 0, 0, 0});
    chunk(out, "IHDR", header);
    chunk(out, "IDAT", zlib(raw));
    chunk(out, "IEND", {});
    return out;
}

}  // namespace rd4
