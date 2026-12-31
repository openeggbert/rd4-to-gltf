// The primitive masters and the explicit meshes.
//
// Surface parameters (U, V), read off gradient textures rendered by Ray Dream:
//   sphere    U from the -Z pole to the +Z pole (0..pi), V the angle about Z from +X to +Y
//   cylinder  U along the profile: bottom cap (1), side (5/3), top cap (1); V the angle
//   cone      U along the profile: base (1), side (5/3); V the angle
//   cube      a cross of six unit faces, U 0..4, V 0..3
// A texture map without flips has V to the right and U upwards.
#include <map>
#include <stdexcept>

#include "Chunk.hpp"
#include "Mesh.hpp"

namespace rd4 {
namespace {

struct ProfilePoint {
    double r, z, u;
    V2 normal;   // radial, axial
};

// Turns pieces of a profile about Z. Each piece is smooth and has its own vertices.
Mesh revolve(const std::vector<std::vector<ProfilePoint>>& pieces, double uMax, int segments) {
    Mesh m;
    m.extent = {uMax, 2 * kPi};
    m.periodicV = true;
    for (auto& piece : pieces) {
        uint32_t base = uint32_t(m.vertices.size());
        uint32_t columns = uint32_t(segments + 1);
        for (auto& p : piece)
            for (int k = 0; k <= segments; ++k) {
                // A pole's vertices sit in the middle of their triangles' columns.
                double f = (p.r == 0 ? std::min(k + 0.5, double(segments)) : k) / segments, a = 2 * kPi * f;
                m.add({{p.r * std::cos(a), p.r * std::sin(a), p.z},
                       normalized(V3{p.normal.x * std::cos(a), p.normal.x * std::sin(a), p.normal.y}),
                       {f, p.u / uMax},
                       {p.u, a}});
            }
        for (uint32_t i = 0; i + 1 < piece.size(); ++i)
            for (uint32_t k = 0; k < uint32_t(segments); ++k) {
                uint32_t a = base + i * columns + k, b = a + 1, c = a + columns, d = c + 1;
                if (piece[i].r == 0) m.addTriangle(a, d, c);
                else if (piece[i + 1].r == 0) m.addTriangle(a, b, c);
                else m.addTriangle(a, b, d), m.addTriangle(a, d, c);
            }
    }
    return m;
}

}  // namespace

Mesh sphere(const Detail& d) {
    std::vector<ProfilePoint> p;
    int n = d.roundSegments / 2;
    for (int i = 0; i <= n; ++i) {
        double u = kPi * i / n;
        double r = i == 0 || i == n ? 0 : std::sin(u);
        p.push_back({3 * r, -3 * std::cos(u), u, {r, -std::cos(u)}});
    }
    return revolve({p}, kPi, d.roundSegments);
}

Mesh cylinder(const Detail& d) {
    double side = 5.0 / 3;
    return revolve({{{0, -2.5, 0, {0, -1}}, {3, -2.5, 1, {0, -1}}},
                    {{3, -2.5, 1, {1, 0}}, {3, 2.5, 1 + side, {1, 0}}},
                    {{3, 2.5, 1 + side, {0, 1}}, {0, 2.5, 2 + side, {0, 1}}}},
                   2 + side, d.roundSegments);
}

Mesh cone(const Detail& d) {
    double side = 5.0 / 3;
    std::vector<ProfilePoint> flank;
    for (int i = 0; i <= 8; ++i) {
        double f = i / 8.0;
        flank.push_back({i == 8 ? 0 : 3 * (1 - f), -2.5 + 5 * f, 1 + side * f, {5, 3}});
    }
    return revolve({{{0, -2.5, 0, {0, -1}}, {3, -2.5, 1, {0, -1}}}, flank}, 1 + side, d.roundSegments);
}

Mesh cube() {
    Mesh m;
    m.extent = {4, 3};
    // Per face: the corner at the smallest U and V, the directions of growing U and V, and that U, V.
    struct Face {
        V3 origin, u, v;
        double u0, v0;
    };
    const Face faces[] = {
        {{-1, -1, -1}, {1, 0, 0}, {0, 1, 0}, 0, 1},    // -Z
        {{1, -1, -1}, {0, 0, 1}, {0, 1, 0}, 1, 1},     // +X
        {{1, -1, 1}, {-1, 0, 0}, {0, 1, 0}, 2, 1},     // +Z
        {{-1, -1, 1}, {0, 0, -1}, {0, 1, 0}, 3, 1},    // -X
        {{-1, -1, -1}, {0, 0, 1}, {1, 0, 0}, 1, 0},    // -Y
        {{1, 1, -1}, {0, 0, 1}, {-1, 0, 0}, 1, 2},     // +Y
    };
    for (auto& f : faces) {
        uint32_t base = uint32_t(m.vertices.size());
        V3 n = cross(f.v, f.u);
        if (dot(n, f.origin) < 0) n = -n;
        for (int k = 0; k < 4; ++k) {
            double du = k == 1 || k == 2, dv = k >= 2;
            V2 s{f.u0 + du, f.v0 + dv};
            m.add({(f.origin + f.u * (2 * du) + f.v * (2 * dv)) * 2.5, n, {s.y / 3, s.x / 4}, s});
        }
        bool turn = dot(cross(f.u, f.v), n) < 0;
        m.addTriangle(base, base + (turn ? 2 : 1), base + (turn ? 1 : 2));
        m.addTriangle(base, base + (turn ? 3 : 2), base + (turn ? 2 : 3));
    }
    return m;
}

// Studio 5's "3D Star" (COFA): spikes around a flat outline, thickest in the middle.
Mesh star(int branches) {
    Mesh m;
    int n = std::max(branches, 2) * 2;
    const double outer = 2.5, inner = 1.0, half = 0.5;
    for (int side = 0; side < 2; ++side)
        for (int k = 0; k < n; ++k) {
            auto corner = [&](int i) {
                double a = kPi / 2 + 2 * kPi * i / n, r = i % 2 ? inner : outer;
                return V3{r * std::cos(a), 0, r * std::sin(a)};
            };
            V3 top{0, side ? half : -half, 0}, a = corner(k), b = corner(k + 1);
            if (dot(cross(a - top, b - top), top) < 0) std::swap(a, b);
            auto put = [&](V3 p) {
                V2 s{(p.z + outer) / (2 * outer), (p.x + outer) / (2 * outer)};
                return m.add({p, {}, {s.y, s.x}, s});
            };
            uint32_t i = put(top), j = put(a), l = put(b);
            m.addTriangle(i, j, l);
        }
    computeNormals(m, 1);
    return m;
}

// "im": one "ff" line per triangle, three corners of a position, a normal when "nr" is 1 and a
// surface point (along, around) when "uv" is 1; "idls" gives each triangle's surface, "uvls" the
// surfaces' extents. Boolean operations leave some of the triangles wound the other way.
Mesh triangleList(const Chunk& master) {
    Mesh m;
    const Chunk* fl = master.chunk("fl");
    if (!fl) throw std::runtime_error("mesh without faces");
    bool hasNormal = master.integer("nr", 0) == 1, hasUv = master.integer("uv", 0) == 1;
    size_t stride = 3 + (hasNormal ? 3 : 0) + (hasUv ? 2 : 0);
    std::vector<int> ids;
    if (const Chunk* idls = master.chunk("idls"))
        for (auto* t : idls->texts("id")) ids.push_back(std::atoi(t->c_str()));
    std::map<int, V2> extents;
    if (const Chunk* uvls = master.chunk("uvls"))
        for (const Chunk* c : uvls->chunks("uvif"))
            if (auto e = c->numbers("max"); e && e->size() >= 2) extents[c->integer("id", 0)] = {(*e)[1], (*e)[0]};
    std::map<int, int> partOf;
    m.parts.clear();
    size_t index = 0;
    for (auto* line : fl->texts("ff")) {
        auto v = parseNumbers(*line);
        int id = index < ids.size() ? ids[index] : 0;
        ++index;
        if (v.size() < 3 * stride) continue;
        auto [it, fresh] = partOf.emplace(id, int(m.parts.size()));
        if (fresh) m.parts.push_back({id == 0});
        V2 extent = extents.count(id) ? extents[id] : V2{1, 1};
        uint32_t c[3];
        for (size_t k = 0; k < 3; ++k) {
            const double* p = &v[k * stride];
            MeshVertex vertex;
            vertex.position = {p[0], p[1], p[2]};
            if (hasUv) {
                V2 uv{p[stride - 1], p[stride - 2]};
                vertex.surface = uv;
                vertex.image = {uv.y / std::max(extent.y, 1e-9), uv.x / std::max(extent.x, 1e-9)};
            }
            c[k] = m.add(vertex);
        }
        m.addTriangle(c[0], c[1], c[2], it->second);
    }
    if (m.parts.empty()) m.parts.push_back({});
    if (extents.count(0)) m.extent = extents[0];
    orientConsistently(m);
    computeNormals(m, 40);
    return m;
}

// "vmda": a polygon mesh ("xprm/PmSt/Pmsh": vertices "VerD", polygons "Pgon").
Mesh meshForm(const Chunk& master) {
    const Chunk* pm = master.path({"xprm", "PmSt", "Pmsh"});
    if (!pm || !pm->chunk("Vrts") || !pm->chunk("Pgns")) throw std::runtime_error("mesh form without polygons");
    std::vector<MeshVertex> source;
    for (const Chunk* v : pm->chunk("Vrts")->chunks("VerD")) {
        MeshVertex x;
        if (auto p = v->numbers("Posn"); p && p->size() >= 3) x.position = {(*p)[0], (*p)[1], (*p)[2]};
        if (auto p = v->numbers("UV"); p && p->size() >= 2) x.surface = {(*p)[0], (*p)[1]}, x.image = {(*p)[1], (*p)[0]};
        source.push_back(x);
    }
    Mesh m;
    m.vertices = source;
    for (auto* line : pm->chunk("Pgns")->texts("Pgon")) {
        std::vector<uint32_t> idx;
        for (double d : parseNumbers(*line))
            if (d >= 0 && d < double(source.size())) idx.push_back(uint32_t(d));
        if (idx.size() < 3) continue;
        if (idx.size() == 3) {
            m.addTriangle(idx[0], idx[1], idx[2]);
            continue;
        }
        V3 centre, n;
        for (uint32_t i : idx) centre += source[i].position * (1.0 / double(idx.size()));
        for (size_t i = 0; i < idx.size(); ++i)
            n += cross(source[idx[i]].position - centre, source[idx[(i + 1) % idx.size()]].position - centre);
        if (length(n) < 1e-12) continue;
        n = normalized(n);
        V3 u = normalized(cross(n, std::abs(n.x) < 0.9 ? V3{1, 0, 0} : V3{0, 1, 0})), v = cross(n, u);
        std::vector<V2> flat;
        for (uint32_t i : idx) flat.push_back({dot(source[i].position, u), dot(source[i].position, v)});
        for (auto t : triangulate({flat})) m.addTriangle(idx[t[0]], idx[t[1]], idx[t[2]]);
    }
    orientConsistently(m);
    computeNormals(m, 40);
    return m;
}

}  // namespace rd4
