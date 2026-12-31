#include "Mesh.hpp"

#include <map>
#include <numeric>
#include <unordered_map>

namespace rd4 {
namespace {

struct Key3 {
    int64_t x, y, z;
    bool operator==(const Key3&) const = default;
};
struct Key3Hash {
    size_t operator()(const Key3& k) const {
        return size_t(k.x * 73856093) ^ size_t(k.y * 19349663) ^ size_t(k.z * 83492791);
    }
};

double meshSize(const Mesh& m) {
    V3 lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300};
    for (auto& v : m.vertices)
        for (int i = 0; i < 3; ++i) lo[i] = std::min(lo[i], v.position[i]), hi[i] = std::max(hi[i], v.position[i]);
    return m.vertices.empty() ? 0 : length(hi - lo);
}

// The index of the first vertex at the same place, for every vertex.
std::vector<uint32_t> weld(const Mesh& m) {
    double grid = std::max(meshSize(m) * 1e-6, 1e-12);
    std::unordered_map<Key3, uint32_t, Key3Hash> seen;
    std::vector<uint32_t> out(m.vertices.size());
    for (uint32_t i = 0; i < m.vertices.size(); ++i) {
        V3 p = m.vertices[i].position;
        Key3 k{std::llround(p.x / grid), std::llround(p.y / grid), std::llround(p.z / grid)};
        uint32_t found = i;
        bool hit = false;
        for (int64_t dx = -1; dx <= 1 && !hit; ++dx)
            for (int64_t dy = -1; dy <= 1 && !hit; ++dy)
                for (int64_t dz = -1; dz <= 1 && !hit; ++dz)
                    if (auto it = seen.find({k.x + dx, k.y + dy, k.z + dz}); it != seen.end())
                        found = it->second, hit = true;
        if (!hit) seen.emplace(k, i);
        out[i] = found;
    }
    return out;
}

}  // namespace

void Mesh::flip() {
    for (auto& t : triangles) std::swap(t[1], t[2]);
    for (auto& v : vertices) v.normal = -v.normal;
}

double Mesh::signedVolume() const {
    double v = 0;
    for (auto& t : triangles)
        v += dot(vertices[t[0]].position, cross(vertices[t[1]].position, vertices[t[2]].position));
    return v / 6;
}

void removeDegenerate(Mesh& m) {
    double tiny = std::pow(meshSize(m) * 1e-7, 2);
    size_t n = 0;
    for (size_t i = 0; i < m.triangles.size(); ++i) {
        auto t = m.triangles[i];
        V3 a = m.vertices[t[0]].position, b = m.vertices[t[1]].position, c = m.vertices[t[2]].position;
        if (t[0] == t[1] || t[1] == t[2] || t[0] == t[2] || length(cross(b - a, c - a)) <= tiny) continue;
        m.triangles[n] = t;
        m.triangleParts[n++] = m.triangleParts[i];
    }
    m.triangles.resize(n);
    m.triangleParts.resize(n);
}

void computeNormals(Mesh& m, double creaseDegrees) {
    removeDegenerate(m);
    auto welded = weld(m);
    double limit = std::cos(creaseDegrees * kPi / 180);
    std::vector<V3> face(m.triangles.size());
    std::vector<std::vector<std::pair<uint32_t, double>>> around(m.vertices.size());   // face, corner angle
    for (uint32_t f = 0; f < m.triangles.size(); ++f) {
        auto& t = m.triangles[f];
        V3 p[3] = {m.vertices[t[0]].position, m.vertices[t[1]].position, m.vertices[t[2]].position};
        face[f] = normalized(cross(p[1] - p[0], p[2] - p[0]));
        for (int k = 0; k < 3; ++k) {
            V3 a = normalized(p[(k + 1) % 3] - p[k]), b = normalized(p[(k + 2) % 3] - p[k]);
            around[welded[t[k]]].push_back({f, std::acos(std::clamp(dot(a, b), -1.0, 1.0))});
        }
    }
    std::vector<MeshVertex> out;
    m.source.clear();
    std::map<std::tuple<uint32_t, int, int, int>, uint32_t> made;
    for (uint32_t f = 0; f < m.triangles.size(); ++f)
        for (int k = 0; k < 3; ++k) {
            uint32_t v = m.triangles[f][k];
            V3 n;
            for (auto [g, angle] : around[welded[v]])
                if (dot(face[f], face[g]) >= limit) n += face[g] * angle;
            n = normalized(n, face[f]);
            auto key = std::tuple(v, int(std::lround(n.x * 2000)), int(std::lround(n.y * 2000)),
                                  int(std::lround(n.z * 2000)));
            auto [it, fresh] = made.emplace(key, uint32_t(out.size()));
            if (fresh) {
                out.push_back(m.vertices[v]);
                out.back().normal = n;
                m.source.push_back(v);
            }
            m.triangles[f][k] = it->second;
        }
    m.vertices = std::move(out);
}

std::vector<V3> movedNormals(const Mesh& m, const std::vector<V3>& positions, double creaseDegrees) {
    auto welded = weld(m);
    double limit = std::cos(creaseDegrees * kPi / 180);
    std::vector<V3> before(m.triangles.size()), after(m.triangles.size());
    std::vector<std::vector<uint32_t>> around(m.vertices.size());
    for (uint32_t f = 0; f < m.triangles.size(); ++f) {
        auto [a, b, c] = m.triangles[f];
        V3 p = m.vertices[a].position;
        before[f] = normalized(cross(m.vertices[b].position - p, m.vertices[c].position - p));
        after[f] = cross(positions[b] - positions[a], positions[c] - positions[a]);
        for (uint32_t v : m.triangles[f]) around[welded[v]].push_back(f);
    }
    std::vector<V3> out(m.vertices.size());
    for (uint32_t f = 0; f < m.triangles.size(); ++f)
        for (uint32_t v : m.triangles[f]) {
            if (length(out[v]) > 0) continue;
            V3 n;
            for (uint32_t g : around[welded[v]])
                if (dot(before[f], before[g]) >= limit) n += after[g];
            out[v] = normalized(n, m.vertices[v].normal);
        }
    return out;
}

void orientConsistently(Mesh& m) {
    removeDegenerate(m);
    auto welded = weld(m);
    std::map<std::pair<uint32_t, uint32_t>, std::vector<uint32_t>> edges;
    auto corner = [&](uint32_t f, int k) { return welded[m.triangles[f][k % 3]]; };
    for (uint32_t f = 0; f < m.triangles.size(); ++f)
        for (int k = 0; k < 3; ++k) edges[std::minmax(corner(f, k), corner(f, k + 1))].push_back(f);
    for (auto& [e, fs] : edges)
        if (fs.size() < 2) m.closed = false;
    std::vector<char> seen(m.triangles.size());
    for (uint32_t start = 0; start < m.triangles.size(); ++start) {
        if (seen[start]) continue;
        std::vector<uint32_t> piece{start};
        seen[start] = 1;
        for (size_t i = 0; i < piece.size(); ++i) {
            uint32_t f = piece[i];
            for (int k = 0; k < 3; ++k) {
                uint32_t a = corner(f, k), b = corner(f, k + 1);
                auto& shared = edges[std::minmax(a, b)];
                if (shared.size() != 2) continue;
                uint32_t g = shared[0] == f ? shared[1] : shared[0];
                if (seen[g]) continue;
                for (int j = 0; j < 3; ++j)
                    if (corner(g, j) == a && corner(g, j + 1) == b) {
                        std::swap(m.triangles[g][1], m.triangles[g][2]);
                        break;
                    }
                seen[g] = 1;
                piece.push_back(g);
            }
        }
        double volume = 0;
        for (uint32_t f : piece) {
            auto& t = m.triangles[f];
            volume += dot(m.vertices[t[0]].position, cross(m.vertices[t[1]].position, m.vertices[t[2]].position));
        }
        if (volume < 0)
            for (uint32_t f : piece) std::swap(m.triangles[f][1], m.triangles[f][2]);
    }
}

void subdivide(Mesh& m, double maxLength) {
    for (int pass = 0; pass < 8; ++pass) {
        std::map<std::pair<uint32_t, uint32_t>, uint32_t> middle;
        auto split = [&](uint32_t a, uint32_t b) -> int64_t {
            V3 pa = m.vertices[a].position, pb = m.vertices[b].position;
            if (length(pa - pb) <= maxLength) return -1;
            auto [it, fresh] = middle.emplace(std::minmax(a, b), uint32_t(m.vertices.size()));
            if (fresh) {
                MeshVertex u = m.vertices[a], v = m.vertices[b];
                m.vertices.push_back({(pa + pb) * 0.5, normalized(u.normal + v.normal), (u.image + v.image) * 0.5,
                                      (u.surface + v.surface) * 0.5});
            }
            return it->second;
        };
        auto old = std::move(m.triangles);
        auto oldParts = std::move(m.triangleParts);
        m.triangles.clear(), m.triangleParts.clear();
        for (size_t i = 0; i < old.size(); ++i) {
            auto [a, b, c] = old[i];
            int part = oldParts[i];
            int64_t ab = split(a, b), bc = split(b, c), ca = split(c, a);
            // Turn the triangle so that the split edges come first.
            for (int k = 0; k < 2 && (ab < 0 || (ca >= 0 && bc < 0)); ++k) {
                std::tie(a, b, c) = std::tuple(b, c, a);
                std::tie(ab, bc, ca) = std::tuple(bc, ca, ab);
            }
            auto tri = [&](int64_t x, int64_t y, int64_t z) {
                m.addTriangle(uint32_t(x), uint32_t(y), uint32_t(z), part);
            };
            if (ab < 0) tri(a, b, c);
            else if (bc < 0) tri(a, ab, c), tri(ab, b, c);
            else if (ca < 0) tri(a, ab, c), tri(ab, bc, c), tri(ab, b, bc);
            else tri(a, ab, ca), tri(ab, b, bc), tri(bc, c, ca), tri(ab, bc, ca);
        }
        if (middle.empty()) return;
    }
}

// ---- polygons ------------------------------------------------------------------------------

double signedArea(const std::vector<V2>& p) {
    double a = 0;
    for (size_t i = 0; i < p.size(); ++i) a += cross(p[i], p[(i + 1) % p.size()]);
    return a / 2;
}

bool insidePolygon(V2 p, const std::vector<V2>& poly) {
    bool in = false;
    for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        V2 a = poly[i], b = poly[j];
        if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y)) in = !in;
    }
    return in;
}

std::vector<std::array<int, 3>> triangulate(const std::vector<std::vector<V2>>& loops) {
    std::vector<V2> points;
    std::vector<int> start;
    for (auto& l : loops) {
        start.push_back(int(points.size()));
        points.insert(points.end(), l.begin(), l.end());
    }
    std::vector<int> depth(loops.size());
    for (size_t i = 0; i < loops.size(); ++i)
        for (size_t j = 0; j < loops.size(); ++j)
            if (i != j && loops[i].size() && insidePolygon(loops[i][0], loops[j])) ++depth[i];

    auto side = [&](int o, int a, int b) { return cross(points[a] - points[o], points[b] - points[o]); };
    std::vector<std::array<int, 3>> out;
    for (size_t i = 0; i < loops.size(); ++i) {
        if (depth[i] % 2 || loops[i].size() < 3) continue;
        auto indices = [&](size_t k, bool counterClockwise) {
            std::vector<int> v(loops[k].size());
            std::iota(v.begin(), v.end(), start[k]);
            if ((signedArea(loops[k]) > 0) != counterClockwise) std::reverse(v.begin(), v.end());
            return v;
        };
        std::vector<int> poly = indices(i, true);
        std::vector<std::vector<int>> holes;
        for (size_t j = 0; j < loops.size(); ++j)
            if (depth[j] == depth[i] + 1 && loops[j].size() >= 3 && insidePolygon(loops[j][0], loops[i]))
                holes.push_back(indices(j, false));
        // Bridge every hole into the outline, from its rightmost point, the rightmost hole first.
        auto rightmost = [&](const std::vector<int>& h) {
            return std::max_element(h.begin(), h.end(), [&](int a, int b) { return points[a].x < points[b].x; }) -
                   h.begin();
        };
        std::sort(holes.begin(), holes.end(), [&](auto& a, auto& b) {
            return points[a[rightmost(a)]].x > points[b[rightmost(b)]].x;
        });
        for (size_t h = 0; h < holes.size(); ++h) {
            auto& hole = holes[h];
            size_t hi = rightmost(hole);
            int from = hole[hi];
            std::vector<size_t> order(poly.size());
            std::iota(order.begin(), order.end(), 0);
            std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
                return length(points[poly[a]] - points[from]) < length(points[poly[b]] - points[from]);
            });
            auto blocked = [&](int a, int b, const std::vector<int>& ring) {
                for (size_t k = 0; k < ring.size(); ++k) {
                    int p = ring[k], q = ring[(k + 1) % ring.size()];
                    if (points[p] == points[a] || points[q] == points[a] || points[p] == points[b] ||
                        points[q] == points[b])
                        continue;
                    if (side(a, b, p) * side(a, b, q) < 0 && side(p, q, a) * side(p, q, b) < 0) return true;
                }
                return false;
            };
            size_t at = order[0];
            for (size_t k : order) {
                int v = poly[k];
                // The bridge must leave the corner on its inner side.
                int before = poly[(k + poly.size() - 1) % poly.size()], after = poly[(k + 1) % poly.size()];
                bool convex = side(before, v, after) >= 0;
                bool l = side(v, after, from) > 0, r = side(before, v, from) > 0;
                if (convex ? !(l && r) : !(l || r)) continue;
                if (blocked(from, v, poly)) continue;
                bool ok = true;
                for (size_t j = h; j < holes.size() && ok; ++j) ok = !blocked(from, v, holes[j]);
                if (ok) {
                    at = k;
                    break;
                }
            }
            std::vector<int> bridged(poly.begin(), poly.begin() + at + 1);
            for (size_t k = 0; k <= hole.size(); ++k) bridged.push_back(hole[(hi + k) % hole.size()]);
            bridged.insert(bridged.end(), poly.begin() + at, poly.end());
            poly = std::move(bridged);
        }
        // Ear clipping; the ear with the best smallest angle first keeps the triangles sound.
        while (poly.size() > 3) {
            double best = -1;
            size_t ear = poly.size();
            for (size_t k = 0; k < poly.size(); ++k) {
                int a = poly[(k + poly.size() - 1) % poly.size()], b = poly[k], c = poly[(k + 1) % poly.size()];
                double area = side(a, b, c);
                if (area <= 0) continue;
                bool empty = true;
                for (int q : poly)
                    if (points[q] != points[a] && points[q] != points[b] && points[q] != points[c] &&
                        side(a, b, q) >= 0 && side(b, c, q) >= 0 && side(c, a, q) >= 0) {
                        empty = false;
                        break;
                    }
                if (!empty) continue;
                double l = std::max({length(points[a] - points[b]), length(points[b] - points[c]),
                                     length(points[c] - points[a])});
                double quality = area / (l * l);
                if (quality > best) best = quality, ear = k;
            }
            if (ear == poly.size()) {   // degenerate: drop the flattest corner
                double flat = 1e300;
                for (size_t k = 0; k < poly.size(); ++k) {
                    double area = std::abs(side(poly[(k + poly.size() - 1) % poly.size()], poly[k],
                                                poly[(k + 1) % poly.size()]));
                    if (area < flat) flat = area, ear = k;
                }
                poly.erase(poly.begin() + ear);
                continue;
            }
            out.push_back({poly[(ear + poly.size() - 1) % poly.size()], poly[ear], poly[(ear + 1) % poly.size()]});
            poly.erase(poly.begin() + ear);
        }
        if (poly.size() == 3) out.push_back({poly[0], poly[1], poly[2]});
    }
    return out;
}

}  // namespace rd4
