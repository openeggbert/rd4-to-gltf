// MAX's parametric primitives with the segments that the scene gives them. They stand on the XY
// plane, except for spheres and tori, which are centred.
#include "MaxGeometry.hpp"

namespace rd4::max {
namespace {

enum : uint32_t { kBox = 0x10, kSphere = 0x11, kCylinder = 0x12, kTorus = 0x20, kTube = 0x7b21, kCone = 0xa86c23dd,
                  kCapsule = 0x6d3d77ac, kChamferBox = 0x1ad73f40, kChamferCylinder = 0x7b9a546e };

struct Ring {
    double radius, z;
    double v;                         // the texture coordinate
    uint32_t smoothing;               // of the band that starts here
};

void quad(Body& b, uint32_t p, uint32_t q, uint32_t r, uint32_t s, uint32_t smoothing, V3 mp, V3 mq, V3 mr, V3 ms) {
    if (p != q && q != r && p != r) b.faces.push_back({{p, q, r}, smoothing, 0, {mp, mq, mr}});
    if (p != r && r != s && p != s) b.faces.push_back({{p, r, s}, smoothing, 0, {mp, mr, ms}});
}

struct Slice {
    bool on = false;
    double from = 0, to = 2 * kPi;
};

// Turns a profile about the Z axis. A closed profile makes a ring.
void revolve(Body& b, const std::vector<Ring>& rings, int sides, bool smooth, const Slice& slice, bool closed) {
    int columns = slice.on ? sides + 1 : sides;
    double from = slice.on ? slice.from : 0, sweep = slice.on ? slice.to - slice.from : 2 * kPi;
    if (slice.on && sweep <= 0) sweep += 2 * kPi;
    std::vector<uint32_t> first;
    for (auto& r : rings) {
        first.push_back(uint32_t(b.points.size()));
        int n = r.radius > 0 ? columns : 1;
        for (int i = 0; i < n; ++i) {
            double a = from + sweep * i / sides;
            b.points.push_back({r.radius * std::cos(a), r.radius * std::sin(a), r.z});
        }
    }
    size_t bands = closed ? rings.size() : rings.size() - 1;
    for (size_t j = 0; j < bands; ++j) {
        size_t k = (j + 1) % rings.size();
        auto at = [&](size_t ring, int i) { return first[ring] + uint32_t(rings[ring].radius > 0 ? i % columns : 0); };
        double v0 = rings[j].v, v1 = j + 1 == rings.size() ? 1 : rings[k].v;
        for (int i = 0; i < sides; ++i) {
            double u0 = double(i) / sides, u1 = double(i + 1) / sides;
            uint32_t s = rings[j].smoothing;
            if (s == 1 && !smooth) s = 0;
            quad(b, at(j, i), at(j, i + 1), at(k, i + 1), at(k, i), s, {u0, v0, 0}, {u1, v0, 0}, {u1, v1, 0}, {u0, v1, 0});
        }
    }
    if (slice.on) {                   // the two cuts, as fans around the middle of the profile
        for (int side : {0, sides}) {
            double a = from + sweep * side / sides, r = 0, z = 0;
            for (auto& g : rings) r += g.radius / double(rings.size()), z += g.z / double(rings.size());
            uint32_t middle = uint32_t(b.points.size());
            b.points.push_back({r * std::cos(a), r * std::sin(a), z});
            for (size_t j = 0; j < rings.size(); ++j) {
                size_t k = (j + 1) % rings.size();
                uint32_t p = first[j] + uint32_t(rings[j].radius > 0 ? side : 0), q = first[k] + uint32_t(rings[k].radius > 0 ? side : 0);
                if (side) std::swap(p, q);
                if (p != q) b.faces.push_back({{middle, p, q}, 0, 0, {}});
            }
        }
    }
}

// Rings of a flat cap, from the middle outwards or back.
void cap(std::vector<Ring>& rings, double radius, double z, double v, int segments, bool outwards, uint32_t smoothing) {
    for (int i = 0; i < segments; ++i) {
        double f = outwards ? double(i) / segments : 1 - double(i + 1) / segments;
        if (!outwards && !rings.empty()) rings.back().smoothing = smoothing;
        rings.push_back({radius * f, z, v, smoothing});
    }
}

// A box whose faces are grids; with a fillet its edges are rounded.
void box(Body& b, V3 size, std::array<int, 3> segments, double fillet, int filletSegments, bool smooth) {
    fillet = std::clamp(fillet, 0.0, std::min({std::abs(size.x), std::abs(size.y), std::abs(size.z)}) / 2);
    // Positions along each axis: the rounding, the straight part and the rounding again.
    std::array<std::vector<std::pair<double, double>>, 3> lines;   // place within the core, angle outside
    for (int axis = 0; axis < 3; ++axis) {
        double half = std::abs(size[axis]) / 2 - fillet;
        auto& l = lines[size_t(axis)];
        if (fillet > 0)
            for (int i = 0; i < filletSegments; ++i) l.push_back({-half, -kPi / 4 * (1 - double(i) / filletSegments)});
        for (int i = 0; i <= segments[size_t(axis)]; ++i) l.push_back({half * (2.0 * i / segments[size_t(axis)] - 1), 0});
        if (fillet > 0)
            for (int i = 1; i <= filletSegments; ++i) l.push_back({half, kPi / 4 * i / filletSegments});
    }
    std::map<std::array<int64_t, 3>, uint32_t> welded;
    double grid = std::max({std::abs(size.x), std::abs(size.y), std::abs(size.z), 1e-9}) * 1e-6;
    for (int axis = 0; axis < 3; ++axis)
        for (int side : {-1, 1}) {
            int a = (axis + 1) % 3, c = (axis + 2) % 3;
            auto& la = lines[size_t(a)];
            auto& lc = lines[size_t(c)];
            auto at = [&](size_t i, size_t j) {
                V3 core, out;
                core[a] = la[i].first, core[c] = lc[j].first, core[axis] = side * (std::abs(size[axis]) / 2 - fillet);
                out[a] = std::tan(la[i].second), out[c] = std::tan(lc[j].second), out[axis] = side;
                V3 p = core + normalized(out) * fillet;
                p.z += std::abs(size.z) / 2;
                if (size.z < 0) p.z -= std::abs(size.z);
                std::array<int64_t, 3> key{std::llround(p.x / grid), std::llround(p.y / grid), std::llround(p.z / grid)};
                auto [it, fresh] = welded.emplace(key, uint32_t(b.points.size()));
                if (fresh) b.points.push_back(p);
                return it->second;
            };
            uint32_t group = fillet > 0 ? (smooth ? 1u : 0u) : 2u << (2 * axis + (side > 0));
            // As seen from outside with Z upwards; from above and below with Y upwards.
            auto map = [&](size_t i, size_t j) -> V3 {
                V3 p = b.points[at(i, j)];
                double x = p.x / std::max(std::abs(size.x), 1e-9) + 0.5, y = p.y / std::max(std::abs(size.y), 1e-9) + 0.5;
                double z = (p.z - (size.z < 0 ? size.z : 0)) / std::max(std::abs(size.z), 1e-9);
                if (axis == 2) return {side > 0 ? x : 1 - x, y, 0};
                if (axis == 1) return {side < 0 ? x : 1 - x, z, 0};
                return {side > 0 ? y : 1 - y, z, 0};
            };
            for (size_t i = 0; i + 1 < la.size(); ++i)
                for (size_t j = 0; j + 1 < lc.size(); ++j) {
                    uint32_t p = at(i, j), q = at(i + 1, j), r = at(i + 1, j + 1), s = at(i, j + 1);
                    if (side > 0) quad(b, p, q, r, s, group, map(i, j), map(i + 1, j), map(i + 1, j + 1), map(i, j + 1));
                    else quad(b, p, s, r, q, group, map(i, j), map(i, j + 1), map(i + 1, j + 1), map(i + 1, j));
                }
        }
}

}  // namespace

bool primitive(const Object& o, const Parameters& p, double t, Body& b) {
    auto number = [&](int id, double none = 0) { return p.number(id, t, none); };
    auto count = [&](int id, int none, int least) { return std::clamp(int(std::lround(p.number(id, t, none))), least, 512); };
    auto slice = [&](int id) {
        Slice s;
        s.on = number(id) != 0 && number(id + 1) != number(id + 2);
        // The slice starts and ends the other way around, and the angles are in degrees.
        s.from = number(id + 2) * kPi / 180, s.to = number(id + 1) * kPi / 180;
        return s;
    };
    int mapping;                      // the parameter that turns texture coordinates on
    std::vector<Ring> rings;
    switch (o.id.a) {
    case kBox:
        box(b, {number(1), number(0), number(2)}, {count(3, 1, 1), count(4, 1, 1), count(5, 1, 1)}, 0, 0, false);
        mapping = 6;
        break;
    case kChamferBox:
        box(b, {number(1), number(0), number(2)}, {count(5, 1, 1), count(4, 1, 1), count(6, 1, 1)}, number(3), count(7, 1, 1), number(8, 1) != 0);
        mapping = 9;
        break;
    case kSphere: {
        double r = number(0);
        int sides = count(1, 32, 4), rows = sides / 2;
        double lowest = std::clamp(number(3), 0.0, 1.0);          // a hemisphere leaves the lower part out
        for (int i = 0; i <= rows; ++i) {
            double a = kPi * i / rows - kPi / 2, z = std::sin(a);
            if (lowest > 0 && z < 2 * lowest - 1 + 1e-9) continue;
            if (lowest > 0 && rings.empty()) {
                double cut = 2 * lowest - 1;
                rings.push_back({0, r * cut, 0, 2}), rings.push_back({r * std::sqrt(1 - cut * cut), r * cut, 0, 1});
            }
            bool pole = i == 0 || i == rows;
            rings.push_back({pole ? 0 : r * std::cos(a), r * z, double(i) / rows, 1});
        }
        if (lowest > 0 && number(5) != 0)
            for (auto& g : rings) g.z -= r * (2 * lowest - 1);     // "base to pivot"
        revolve(b, rings, sides, number(2, 1) != 0, slice(7), false);
        mapping = 6;
        break;
    }
    case kCylinder:
    case kCone: {
        bool cone = o.id.a == kCone;
        double r1 = number(0), r2 = cone ? number(1) : r1, h = number(cone ? 2 : 1);
        int k = cone ? 3 : 2, height = count(k, 1, 1), caps = count(k + 1, 1, 1);
        if (r1 > 0) cap(rings, r1, 0, 0, caps, true, 2);
        for (int i = 0; i <= height; ++i) rings.push_back({r1 + (r2 - r1) * i / height, h * i / height, double(i) / height, 1});
        if (r2 > 0) cap(rings, r2, h, 1, caps, false, 4);
        revolve(b, rings, count(k + 2, 24, 3), number(k + 3, 1) != 0, slice(k + 4), false);
        mapping = k + 7;
        break;
    }
    case kTube: {
        double outer = std::max(number(0), number(1)), in = std::min(number(0), number(1)), h = number(2);
        int height = count(4, 1, 1);
        int sides = count(3, 24, 3), caps = count(5, 1, 1);
        for (int i = 0; i < caps; ++i) rings.push_back({in + (outer - in) * i / caps, 0, 0, 2});
        for (int i = 0; i < height; ++i) rings.push_back({outer, h * i / height, double(i) / height, 1});
        for (int i = 0; i < caps; ++i) rings.push_back({outer + (in - outer) * i / caps, h, 1, 4});
        for (int i = 0; i < height; ++i) rings.push_back({in, h * (1 - double(i) / height), 1 - double(i) / height, 8});
        revolve(b, rings, sides, number(6, 1) != 0, slice(7), true);
        mapping = 10;
        break;
    }
    case kTorus: {
        double r1 = number(0), r2 = number(1), turn = number(2) * kPi / 180;
        int sides = count(5, 12, 3);
        int smooth = count(6, 2, 0);  // 0 nowhere, 1 along the sides, 2 everywhere, 3 along the segments
        for (int i = 0; i < sides; ++i) {
            double a = 2 * kPi * i / sides + turn;
            rings.push_back({r1 + r2 * std::cos(a), r2 * std::sin(a), double(i) / sides, 1});
        }
        revolve(b, rings, count(4, 24, 3), smooth != 0, slice(7), true);
        mapping = 10;
        break;
    }
    case kCapsule: {
        double r = number(0), h = number(1), sign = h < 0 ? -1 : 1;
        h = std::abs(h);
        double straight = number(2) != 0 ? h : std::max(h - 2 * r, 0.0), whole = straight + 2 * r;
        int sides = count(3, 12, 3), height = count(4, 1, 1), arc = std::max(1, sides / 4);
        for (int i = 0; i < arc; ++i) {
            double a = kPi / 2 * i / arc;
            rings.push_back({i ? r * std::sin(a) : 0, r - r * std::cos(a), 0, 1});
        }
        for (int i = 0; i < height; ++i) rings.push_back({r, r + straight * i / height, 0, 1});
        for (int i = 0; i <= arc; ++i) {
            double a = kPi / 2 * i / arc;
            rings.push_back({i < arc ? r * std::cos(a) : 0, r + straight + r * std::sin(a), 0, 1});
        }
        for (auto& g : rings) g.v = g.z / whole, g.z *= sign;
        revolve(b, rings, sides, number(5, 1) != 0, slice(6), false);
        mapping = 9;
        break;
    }
    case kChamferCylinder: {
        double r = number(0), h = number(1), sign = h < 0 ? -1 : 1;
        h = std::abs(h);
        double f = std::clamp(number(2), 0.0, std::min(r, h / 2));
        int height = count(3, 1, 1), arc = count(4, 1, 1), sides = count(5, 12, 3), caps = count(6, 1, 1);
        if (r - f > 0) cap(rings, r - f, 0, 0, caps, true, 1);
        for (int i = 0; i < arc; ++i) {
            double a = kPi / 2 * i / arc;
            rings.push_back({r - f + f * std::sin(a), f - f * std::cos(a), 0, 1});
        }
        for (int i = 0; i < height; ++i) rings.push_back({r, f + (h - 2 * f) * i / height, 0, 1});
        for (int i = 0; i <= arc; ++i) {
            double a = kPi / 2 * i / arc;
            rings.push_back({r - f + f * std::cos(a), h - f + f * std::sin(a), 0, 1});
        }
        if (r - f > 0) cap(rings, r - f, h, 1, caps, false, 1);
        for (auto& g : rings) g.v = h > 0 ? g.z / h : 0, g.z *= sign;
        revolve(b, rings, sides, number(7, 1) != 0, slice(8), false);
        mapping = 11;
        break;
    }
    default:
        return false;
    }
    b.mapped = number(mapping) != 0;
    if (b.signedVolume() < 0) b.flip();
    return true;
}

}  // namespace rd4::max
