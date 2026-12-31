// Ray Dream's text objects (measured on renders of letters):
//
//  * A line stands on Z = 0 and runs towards -X, so it reads from +Y. "algn" 1 centres it on X = 0,
//    0 starts it there, 2 ends it there. "rled" is the line distance in font heights.
//  * The font's cell (ascent + descent) is size / 8 units high.
//  * The body reaches from Y = 0 (back) to Y = "ed" (front).
//  * A bevel widens the outline from its end inwards: by "fbh" over the depth "fbd" at the front,
//    "bbh"/"bbd" at the back. Type 1 is straight, 2 round, 3 hollow.
//  * The ends show the whole picture of a texture map over the text's box; the sides have it from
//    the back to the front and around each outline.
#include "Text.hpp"

#include <cstring>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace rd4 {
namespace {

std::string lower(std::string s) {
    for (char& c : s)
        if (c >= 'A' && c <= 'Z') c = char(c + 32);
    return s;
}

// ---- TrueType ------------------------------------------------------------------------------

class TrueType : public Font {
public:
    explicit TrueType(const std::string& path) {
        std::ifstream in(path, std::ios::binary);
        data_.assign(std::istreambuf_iterator<char>(in), {});
        size_t base = 0;
        if (tag(0) == "ttcf") base = u32(12);
        std::string kind = tag(base);
        if (kind != std::string("\0\1\0\0", 4) && kind != "true") throw std::runtime_error("no TrueType outlines");
        for (int i = 0, n = u16(base + 4); i < n; ++i) tables_[tag(base + 12 + 16 * i)] = u32(base + 20 + 16 * i);
        for (auto t : {"head", "hhea", "hmtx", "maxp", "loca", "glyf", "cmap"})
            if (!tables_.count(t)) throw std::runtime_error(std::string("font without table ") + t);
        em_ = std::max<int>(1, u16(tables_["head"] + 18));
        longLoca_ = u16(tables_["head"] + 50) != 0;
        metrics_ = u16(tables_["hhea"] + 34);
        glyphs_ = u16(tables_["maxp"] + 4);
        cellHeight = double(s16(tables_["hhea"] + 4) - s16(tables_["hhea"] + 6)) / em_;
        if (tables_.count("OS/2")) cellHeight = double(u16(tables_["OS/2"] + 74) + u16(tables_["OS/2"] + 76)) / em_;
        if (cellHeight <= 0) cellHeight = 1.15;
        size_t cmap = tables_["cmap"];
        for (int i = 0, n = u16(cmap + 2); i < n; ++i) {
            size_t at = cmap + u32(cmap + 8 + 8 * i);
            if (u16(at) == 4) cmap_ = at, symbol_ = u16(cmap + 4 + 8 * i) == 3 && u16(cmap + 6 + 8 * i) == 0;
        }
        if (!cmap_) throw std::runtime_error("font without a usable character map");
        if (tables_.count("name")) {
            size_t t = tables_["name"], strings = t + u16(t + 4);
            for (int i = 0, n = u16(t + 2); i < n; ++i) {
                size_t r = t + 6 + 12 * i;
                int id = u16(r + 6);
                if (id != 1 && id != 4 && id != 16) continue;
                std::string s;
                size_t from = strings + u16(r + 10);
                bool wide = u16(r) != 1;
                for (int k = wide ? 1 : 0; k < u16(r + 8); k += wide ? 2 : 1) s += char(u8(from + k));
                (id == 1 ? family : full) = s;
            }
        }
        name = full.empty() ? family : full;
        Outline o;
        double advance;
        if (glyph('H', o, advance)) {
            capHeight = 0;
            for (auto& l : o)
                for (V2 p : l) capHeight = std::max(capHeight, p.y);
        }
    }

    bool glyph(uint32_t c, Outline& out, double& advance) const override {
        int g = index(c);
        if (!g && symbol_) g = index(0xF000 + c);
        if (!g) return false;
        size_t hmtx = tables_.at("hmtx");
        advance = double(u16(hmtx + 4 * std::min(g, metrics_ - 1))) / em_;
        out.clear();
        outline(g, {1, 0, 0, 1}, {0, 0}, out, 0);
        return true;
    }

    std::string family, full;

private:
    uint8_t u8(size_t i) const { return i < data_.size() ? uint8_t(data_[i]) : 0; }
    int u16(size_t i) const { return u8(i) << 8 | u8(i + 1); }
    int s16(size_t i) const { return int16_t(u16(i)); }
    uint32_t u32(size_t i) const { return uint32_t(u16(i)) << 16 | uint32_t(u16(i + 2)); }
    std::string tag(size_t i) const { return i + 4 <= data_.size() ? std::string(&data_[i], 4) : std::string(); }

    int index(uint32_t c) const {
        if (c > 0xFFFF) return 0;
        int n = u16(cmap_ + 6) / 2;
        size_t ends = cmap_ + 14, starts = ends + 2 * n + 2, deltas = starts + 2 * n, offsets = deltas + 2 * n;
        for (int i = 0; i < n; ++i) {
            if (c > uint32_t(u16(ends + 2 * i))) continue;
            uint32_t start = u16(starts + 2 * i);
            if (c < start) return 0;
            int offset = u16(offsets + 2 * i);
            if (!offset) return (c + u16(deltas + 2 * i)) & 0xFFFF;
            int g = u16(offsets + 2 * i + offset + 2 * (c - start));
            return g ? (g + u16(deltas + 2 * i)) & 0xFFFF : 0;
        }
        return 0;
    }

    void outline(int g, std::array<double, 4> m, V2 shift, Outline& out, int depth) const {
        if (g >= glyphs_ || depth > 5) return;
        size_t loca = tables_.at("loca"), glyf = tables_.at("glyf");
        size_t from = longLoca_ ? u32(loca + 4 * g) : 2u * u16(loca + 2 * g);
        size_t to = longLoca_ ? u32(loca + 4 * g + 4) : 2u * u16(loca + 2 * g + 2);
        if (to <= from) return;
        size_t p = glyf + from;
        int contours = s16(p);
        p += 10;
        auto place = [&](V2 v) { return V2{m[0] * v.x + m[2] * v.y + shift.x, m[1] * v.x + m[3] * v.y + shift.y}; };
        if (contours < 0) {
            for (int flags = 0x20; flags & 0x20;) {
                flags = u16(p);
                int part = u16(p + 2);
                p += 4;
                V2 d;
                if (flags & 1) d = {double(s16(p)), double(s16(p + 2))}, p += 4;
                else d = {double(int8_t(u8(p))), double(int8_t(u8(p + 1)))}, p += 2;
                if (!(flags & 2)) d = {};
                std::array<double, 4> n{1, 0, 0, 1};
                auto f2 = [&] { p += 2; return s16(p - 2) / 16384.0; };
                if (flags & 8) n[0] = n[3] = f2();
                else if (flags & 0x40) n[0] = f2(), n[3] = f2();
                else if (flags & 0x80) n[0] = f2(), n[1] = f2(), n[2] = f2(), n[3] = f2();
                std::array<double, 4> q{m[0] * n[0] + m[2] * n[1], m[1] * n[0] + m[3] * n[1],
                                        m[0] * n[2] + m[2] * n[3], m[1] * n[2] + m[3] * n[3]};
                outline(part, q, place(d * (1.0 / em_)), out, depth + 1);
            }
            return;
        }
        std::vector<int> ends;
        for (int i = 0; i < contours; ++i, p += 2) ends.push_back(u16(p));
        int count = contours ? ends.back() + 1 : 0;
        p += 2 + u16(p);
        std::vector<uint8_t> flags;
        while (int(flags.size()) < count && p < data_.size()) {
            uint8_t f = u8(p++);
            int repeat = f & 8 ? u8(p++) : 0;
            flags.insert(flags.end(), repeat + 1, f);
        }
        flags.resize(count);
        std::vector<V2> pts(count);
        for (int axis = 0; axis < 2; ++axis) {
            int shortBit = axis ? 4 : 2, sameBit = axis ? 0x20 : 0x10, v = 0;
            for (int i = 0; i < count; ++i) {
                if (flags[i] & shortBit) v += flags[i] & sameBit ? u8(p) : -int(u8(p)), ++p;
                else if (!(flags[i] & sameBit)) v += s16(p), p += 2;
                (axis ? pts[i].y : pts[i].x) = double(v) / em_;
            }
        }
        int start = 0;
        for (int end : ends) {
            int n = end - start + 1;
            std::vector<V2> loop;
            auto at = [&](int i) { return pts[start + (i + n) % n]; };
            auto on = [&](int i) { return (flags[start + (i + n) % n] & 1) != 0; };
            for (int i = 0; i < n && n > 2; ++i) {
                if (on(i)) {
                    loop.push_back(place(at(i)));
                    continue;
                }
                V2 a = on(i - 1) ? at(i - 1) : (at(i - 1) + at(i)) * 0.5, b = on(i + 1) ? at(i + 1) : (at(i) + at(i + 1)) * 0.5;
                constexpr int steps = 6;
                for (int k = on(i - 1) ? 1 : 0; k < (on(i + 1) ? steps : steps); ++k) {
                    double t = double(k) / steps, s = 1 - t;
                    loop.push_back(place(a * (s * s) + at(i) * (2 * s * t) + b * (t * t)));
                }
            }
            if (loop.size() >= 3) out.push_back(std::move(loop));
            start = end + 1;
        }
    }

    std::vector<char> data_;
    std::map<std::string, size_t> tables_;
    int em_ = 2048, metrics_ = 1, glyphs_ = 0;
    size_t cmap_ = 0;
    bool longLoca_ = false, symbol_ = false;
};

// ---- the built-in letters --------------------------------------------------------------------

// Heavy block letters made of strokes on a grid: x 0..6, y 0..8 (the capitals' height). A digit
// pair is a point, "-" continues a stroke, "," starts another one, "o" closes one.
struct StrokeGlyph {
    char c;
    int width;
    const char* strokes;
};
constexpr StrokeGlyph kStrokes[] = {
    {'A', 6, "00-38-60,12-52"},
    {'B', 5, "00-08-38-57-55-34-04,34-53-51-30-00"},
    {'C', 6, "66-58-18-06-02-10-50-62"},
    {'D', 6, "00-08-38-66-62-30-00o"},
    {'E', 5, "50-00-08-58,04-44"},
    {'F', 5, "00-08-58,04-44"},
    {'G', 6, "66-58-18-06-02-10-50-62-64-34"},
    {'H', 6, "00-08,60-68,04-64"},
    {'I', 1, "00-08"},
    {'J', 5, "58-52-40-10-02"},
    {'K', 6, "00-08,68-04-60"},
    {'L', 5, "08-00-50"},
    {'M', 7, "00-08-33-68-60"},
    {'N', 6, "00-08-60-68"},
    {'O', 6, "10-02-06-18-58-66-62-50o"},
    {'P', 5, "00-08-48-57-54-43-03"},
    {'Q', 6, "10-02-06-18-58-66-62-50o,42-60"},
    {'R', 5, "00-08-48-57-54-43-03,33-50"},
    {'S', 5, "57-48-18-07-05-14-44-53-51-40-10-01"},
    {'T', 6, "08-68,38-30"},
    {'U', 6, "08-02-10-50-62-68"},
    {'V', 6, "08-30-68"},
    {'W', 7, "08-10-35-50-68"},
    {'X', 6, "00-68,08-60"},
    {'Y', 6, "08-34-68,34-30"},
    {'Z', 6, "08-68-00-60"},
    {'0', 5, "10-02-06-18-48-56-52-40o"},
    {'1', 3, "06-28-20"},
    {'2', 5, "06-18-48-56-55-00-50"},
    {'3', 5, "08-58-25-45-53-51-40-10-01"},
    {'4', 5, "40-48-03-53"},
    {'5', 5, "58-08-05-45-53-51-40-00"},
    {'6', 5, "48-05-01-10-40-51-53-44-04"},
    {'7', 5, "08-58-20"},
    {'8', 5, "14-05-07-18-48-57-55-44o,14-03-01-10-40-51-53-44o"},
    {'9', 5, "10-53-57-48-18-07-05-14-54"},
    {'-', 3, "04-34"},
    {'.', 1, "00-01"},
    {',', 1, "01-00"},
    {'!', 1, "08-03,00-01"},
    {':', 1, "01-02,05-06"},
    {'\'', 1, "08-06"},
    {'+', 4, "04-44,22-26"},
    {'/', 4, "00-48"},
    {'?', 5, "06-18-48-56-55-24-23,20-21"},
};

class StrokeFont : public Font {
public:
    StrokeFont() {
        name = "built-in";
        cellHeight = 1.41;
        capHeight = 0.7158;
    }
    bool glyph(uint32_t c, Outline& out, double& advance) const override {
        out.clear();
        if (c >= 'a' && c <= 'z') c -= 32;
        const double unit = 0.0716, half = 0.105;       // of the em
        advance = 0.33;
        if (c == ' ') return true;
        for (auto& g : kStrokes) {
            if (uint32_t(uint8_t(g.c)) != c) continue;
            double inset = half + 0.06;
            double scaleX = g.width > 1 ? (unit * 1.25 * g.width - 2 * half) / g.width : 0;
            double height = capHeight - 2 * half;
            advance = scaleX * (g.width > 1 ? g.width : 0) + 2 * inset;
            std::vector<V2> line;
            auto finish = [&](bool closed) {
                if (line.size() >= 2) stroke(line, closed, half, out);
                line.clear();
            };
            for (const char* s = g.strokes; *s; ++s) {
                if (*s == '-') continue;
                if (*s == ',') finish(false);
                else if (*s == 'o') finish(true);
                else {
                    line.push_back({inset + (s[0] - '0') * scaleX, half + (s[1] - '0') / 8.0 * height});
                    ++s;
                }
            }
            finish(false);
            return true;
        }
        return false;
    }

private:
    static void stroke(const std::vector<V2>& p, bool closed, double half, Outline& out) {
        size_t n = p.size();
        std::vector<V2> left, right;
        for (size_t i = 0; i < n; ++i) {
            bool first = i == 0 && !closed, last = i + 1 == n && !closed;
            V2 d0 = p[i] - p[(i + n - 1) % n], d1 = p[(i + 1) % n] - p[i];
            if (first) d0 = d1;
            if (last) d1 = d0;
            d0 = d0 * (1 / length(d0)), d1 = d1 * (1 / length(d1));
            V2 n0{-d0.y, d0.x}, n1{-d1.y, d1.x}, m = n0 + n1;
            double k = std::min(2 / std::max(dot(m, m), 1e-9), 2.0);
            V2 at = p[i];
            if (first) at = at - d1 * half;
            if (last) at = at + d0 * half;
            left.push_back(at + m * (half * k));
            right.push_back(at - m * (half * k));
        }
        if (closed) {
            out.push_back(left), out.push_back(right);
        } else {
            left.insert(left.end(), right.rbegin(), right.rend());
            out.push_back(left);
        }
    }
};

// ---- outlines ----------------------------------------------------------------------------------

// Moves a loop's edges sideways, outwards from the solid.
std::vector<V2> widened(const std::vector<V2>& loop, double distance, bool solidOnLeft) {
    std::vector<V2> out;
    size_t n = loop.size();
    for (size_t i = 0; i < n; ++i) {
        V2 a = loop[i] - loop[(i + n - 1) % n], b = loop[(i + 1) % n] - loop[i];
        a = a * (1 / std::max(length(a), 1e-12)), b = b * (1 / std::max(length(b), 1e-12));
        V2 m = V2{a.y, -a.x} + V2{b.y, -b.x};
        double k = std::min(2 / std::max(dot(m, m), 1e-9), 3.0);
        out.push_back(loop[i] + m * (k * distance * (solidOnLeft ? 1 : -1)));
    }
    return out;
}

uint32_t fromWindows1252(uint32_t c) {
    static constexpr uint16_t high[32] = {0x20AC, 0x81,   0x201A, 0x192,  0x201E, 0x2026, 0x2020, 0x2021,
                                          0x2C6,  0x2030, 0x160,  0x2039, 0x152,  0x8D,   0x17D,  0x8F,
                                          0x90,   0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014,
                                          0x2DC,  0x2122, 0x161,  0x203A, 0x153,  0x9D,   0x17E,  0x178};
    return c >= 0x80 && c < 0xA0 ? high[c - 0x80] : c;
}

}  // namespace

std::unique_ptr<Font> loadTrueType(const std::string& path) { return std::make_unique<TrueType>(path); }
std::unique_ptr<Font> builtInFont() { return std::make_unique<StrokeFont>(); }

FontLibrary::FontLibrary(std::map<std::string, std::string> files, std::vector<std::string> directories, bool systemFonts)
    : directories_(std::move(directories)) {
    for (auto& [name, file] : files) files_[lower(name)] = file;
    if (systemFonts) {
        for (auto d : {"/usr/share/fonts", "/usr/local/share/fonts", "/Library/Fonts", "/System/Library/Fonts",
                       "C:\\Windows\\Fonts"})
            directories_.push_back(d);
        if (const char* home = std::getenv("HOME"))
            for (auto d : {"/.fonts", "/.local/share/fonts", "/Library/Fonts"}) directories_.push_back(std::string(home) + d);
    }
}

void FontLibrary::scan() {
    if (scanned_) return;
    scanned_ = true;
    namespace fs = std::filesystem;
    std::vector<fs::path> found;
    for (auto& d : directories_) {
        std::error_code ec;
        for (auto it = fs::recursive_directory_iterator(d, fs::directory_options::skip_permission_denied, ec);
             !ec && it != fs::recursive_directory_iterator(); it.increment(ec)) {
            std::string ext = lower(it->path().extension().string());
            if (ext == ".ttf" || ext == ".ttc") found.push_back(it->path());
        }
    }
    // Only the names are needed here; the well-known files come first in case of doubt.
    for (auto& p : found) {
        std::string stem = lower(p.stem().string());
        files_.emplace(stem, p.string());
        if (stem == "ariblk") files_.emplace("arial black", p.string());
    }
    for (auto& p : found) {
        std::string stem = lower(p.stem().string());
        if (stem.find("arial") == std::string::npos && stem.find("inform") == std::string::npos && found.size() > 200) continue;
        try {
            TrueType f(p.string());
            files_.emplace(lower(f.full), p.string());
            files_.emplace(lower(f.family), p.string());
        } catch (const std::exception&) {
        }
    }
}

const Font& FontLibrary::find(const std::string& name, bool& exact) {
    if (auto it = loaded_.find(name); it != loaded_.end()) {
        exact = it->second.second;
        return *it->second.first;
    }
    auto load = [&](const std::string& key) -> std::shared_ptr<Font> {
        auto it = files_.find(key);
        if (it == files_.end()) return nullptr;
        try {
            return loadTrueType(it->second);
        } catch (const std::exception&) {
            return nullptr;
        }
    };
    std::string key = lower(name);
    std::shared_ptr<Font> font = load(key);
    if (!font) scan(), font = load(key);
    exact = font != nullptr;
    // The fonts of the scenes seen are heavy; so are the stand-ins.
    for (auto other : {"arial black", "ariblk", "notosans-black", "roboto-black", "dejavusans-bold", "liberationsans-bold", "arialbd"}) {
        if (font) break;
        font = load(other);
        if (font && key == "arial black") {     // keep the size of the letters
            font->cellHeight = font->capHeight * 1.4102 / 0.7158;
        }
    }
    if (!font) font = builtInFont();
    loaded_[name] = {font, exact};
    return *font;
}

Mesh textMesh(const Chunk& master, FontLibrary& fonts, const Detail&, std::vector<std::string>& warnings) {
    struct Glyph {
        Outline outline;
        double x, y;
    };
    std::vector<Glyph> glyphs;
    double baseline = 0;
    auto paragraph = [&](const Chunk& p) {
        int align = p.integer("algn", 1);
        std::vector<Glyph> line;
        double x = 0, height = 0;
        auto finish = [&] {
            double shift = align == 1 ? -x / 2 : align == 2 ? -x : 0;
            for (auto& g : line) g.x += shift, glyphs.push_back(std::move(g));
            line.clear();
            baseline -= height;
            x = 0;
        };
        for (const Chunk* run : p.chunks("frun")) {
            bool exact = false;
            std::string name = run->string("fnam");
            const Font& font = fonts.find(name, exact);
            if (!exact) {
                std::string w = "font \"" + name + "\" not found; \"" + font.name + "\" stands in";
                if (std::find(warnings.begin(), warnings.end(), w) == warnings.end()) warnings.push_back(w);
            }
            double cell = run->number("size", 72) / 8, em = cell / font.cellHeight;
            height = std::max(height, cell * run->number("rled", 1.2));
            for (const Chunk& it : run->items) {
                if (!it.leaf || it.tag != "char") continue;
                int code = std::atoi(it.value.c_str());
                if (code == 10 || code == 13) {
                    finish();
                    continue;
                }
                Outline o;
                double advance = 0;
                if (!font.glyph(fromWindows1252(uint32_t(code)), o, advance) && !font.glyph('?', o, advance)) continue;
                for (auto& l : o)
                    for (V2& q : l) q = q * em;
                line.push_back({std::move(o), x, baseline});
                x += (advance + run->number("csph", 0)) * em;
                if (code == ' ') x += run->number("wsph", 0) * em;
            }
        }
        finish();
    };
    auto walk = [&](auto& self, const Chunk& c) -> void {
        if (c.chunk("frun")) paragraph(c);
        else
            for (const Chunk* k : c.chunks()) self(self, *k);
    };
    if (const Chunk* pv = master.chunk("pv")) walk(walk, *pv);

    // The rings of the body from the back to the front: Y and how far the outline is widened.
    double depth = std::max(master.number("ed", 1), 1e-3);
    struct Bevel {
        int type;
        double depth, height;
    } front{master.integer("fbt", 0), master.number("fbd", 0), master.number("fbh", 0)},
        back{master.integer("bbt", 0), master.number("bbd", 0), master.number("bbh", 0)};
    double body = std::max(front.type ? front.height : 0, back.type ? back.height : 0);
    std::vector<V2> profile;
    auto bevel = [&](const Bevel& b, bool isFront) {
        std::vector<V2> ring;     // distance from the end, widening
        double d = std::min(b.depth, depth);
        int n = !b.type ? 0 : b.type == 1 ? 1 : 8;
        for (int i = 0; i <= n; ++i) {
            double f = n ? double(i) / n : 1, a = f * kPi / 2;
            V2 p = b.type == 2 ? V2{1 - std::cos(a), std::sin(a)} : b.type == 3 ? V2{std::sin(a), 1 - std::cos(a)} : V2{f, f};
            ring.push_back(n ? V2{p.x * d, body - b.height * (1 - p.y)} : V2{0, body});
        }
        for (V2& p : ring) p.x = isFront ? depth - p.x : p.x;
        if (isFront) std::reverse(ring.begin(), ring.end());
        profile.insert(profile.end(), ring.begin(), ring.end());
    };
    bevel(back, false), bevel(front, true);

    Mesh m;
    m.periodicU = true;
    m.extent = {1, depth};
    m.parts = {{true}, {false}};
    V2 lo{1e300, 1e300}, hi{-1e300, -1e300};
    for (auto& g : glyphs)
        for (auto& l : g.outline)
            for (V2 p : l) {
                lo = {std::min(lo.x, p.x + g.x - body), std::min(lo.y, p.y + g.y - body)};
                hi = {std::max(hi.x, p.x + g.x + body), std::max(hi.y, p.y + g.y + body)};
            }
    for (auto& g : glyphs) {
        std::vector<char> hole(g.outline.size());
        for (size_t i = 0; i < g.outline.size(); ++i)
            for (size_t j = 0; j < g.outline.size(); ++j)
                if (i != j && insidePolygon(g.outline[i][0], g.outline[j])) hole[i] ^= 1;
        auto loopAt = [&](size_t i, double w) {
            auto& l = g.outline[i];
            bool leftSolid = (signedArea(l) > 0) != bool(hole[i]);
            auto wide = widened(l, w, leftSolid);
            // A counter that would close up keeps a sliver open.
            while (hole[i] && w > 1e-4 && signedArea(wide) * signedArea(l) <= 0.02 * signedArea(l) * signedArea(l))
                wide = widened(l, w *= 0.8, leftSolid);
            for (V2& p : wide) p = p + V2{g.x, g.y};
            return wide;
        };
        auto put = [&](V2 p, double y, V2 image) { return m.add({{-p.x, y, p.y}, {}, image, {image.y, image.x * depth}}); };
        for (size_t i = 0; i < g.outline.size(); ++i) {
            size_t n = g.outline[i].size();
            uint32_t base = uint32_t(m.vertices.size());
            for (V2 r : profile) {
                auto l = loopAt(i, r.y);
                for (size_t k = 0; k <= n; ++k) put(l[k % n], r.x, {r.x / depth, double(k) / double(n)});
            }
            for (uint32_t r = 0; r + 1 < profile.size(); ++r)
                for (uint32_t k = 0; k < n; ++k) {
                    uint32_t a = base + r * uint32_t(n + 1) + k, b = a + 1, c = a + uint32_t(n + 1), d = c + 1;
                    m.addTriangle(a, b, d), m.addTriangle(a, d, c);
                }
        }
        for (V2 r : {profile.front(), profile.back()}) {
            std::vector<std::vector<V2>> loops;
            uint32_t base = uint32_t(m.vertices.size());
            for (size_t i = 0; i < g.outline.size(); ++i) {
                loops.push_back(loopAt(i, r.y));
                for (V2 p : loops.back())
                    put(p, r.x, {(p.x - lo.x) / std::max(hi.x - lo.x, 1e-9), (p.y - lo.y) / std::max(hi.y - lo.y, 1e-9)});
            }
            for (auto t : triangulate(loops)) m.addTriangle(base + t[0], base + t[1], base + t[2], 1);
        }
    }
    orientConsistently(m);
    computeNormals(m, 40);
    return m;
}

}  // namespace rd4
