// Union, intersection and difference of closed bodies, by cutting them along each other's planes
// (binary space partitioning).
#include <numeric>
#include <memory>

#include "MaxGeometry.hpp"

namespace rd4::max {
namespace {

struct Corner {
    V3 p, map, shade;                 // the point, its texture coordinates and its normal
};
struct Polygon {
    std::vector<Corner> corners;
    V3 normal;
    double w = 0;
    uint32_t smoothing = 0;
    uint16_t material = 0;

    void flip() {
        std::reverse(corners.begin(), corners.end());
        for (auto& c : corners) c.shade = -c.shade;
        normal = -normal, w = -w;
    }
};

struct Tree {
    double eps;
    struct Node {
        V3 normal;
        double w = 0;
        std::vector<Polygon> polygons;
        std::unique_ptr<Node> front, back;
    };
    std::unique_ptr<Node> root;

    explicit Tree(double epsilon) : eps(epsilon) {}

    void split(const Node& n, Polygon& p, std::vector<Polygon>& sameFront, std::vector<Polygon>& sameBack,
               std::vector<Polygon>& front, std::vector<Polygon>& back) const {
        int kinds = 0;
        std::vector<int> kind;
        for (auto& c : p.corners) {
            double d = dot(n.normal, c.p) - n.w;
            kind.push_back(d < -eps ? 2 : d > eps ? 1 : 0);
            kinds |= kind.back();
        }
        if (kinds == 0) (dot(n.normal, p.normal) > 0 ? sameFront : sameBack).push_back(std::move(p));
        else if (kinds == 1) front.push_back(std::move(p));
        else if (kinds == 2) back.push_back(std::move(p));
        else {
            Polygon f = p, b = p;
            f.corners.clear(), b.corners.clear();
            for (size_t i = 0; i < p.corners.size(); ++i) {
                size_t j = (i + 1) % p.corners.size();
                auto &ci = p.corners[i], &cj = p.corners[j];
                if (kind[i] != 2) f.corners.push_back(ci);
                if (kind[i] != 1) b.corners.push_back(ci);
                if ((kind[i] | kind[j]) == 3) {
                    double g = (n.w - dot(n.normal, ci.p)) / dot(n.normal, cj.p - ci.p);
                    Corner c{lerp(ci.p, cj.p, g), lerp(ci.map, cj.map, g), normalized(lerp(ci.shade, cj.shade, g))};
                    f.corners.push_back(c), b.corners.push_back(c);
                }
            }
            if (f.corners.size() >= 3) front.push_back(std::move(f));
            if (b.corners.size() >= 3) back.push_back(std::move(b));
        }
    }

    // Without recursion: a tree of a round body is as deep as it has faces.
    void add(std::vector<Polygon> polygons) {
        std::vector<std::pair<std::unique_ptr<Node>*, std::vector<Polygon>>> work;
        work.push_back({&root, std::move(polygons)});
        while (!work.empty()) {
            auto [place, list] = std::move(work.back());
            work.pop_back();
            if (list.empty()) continue;
            if (!*place) {
                *place = std::make_unique<Node>();
                auto& pick = list[list.size() / 2];
                (*place)->normal = pick.normal, (*place)->w = pick.w;
            }
            Node& n = **place;
            std::vector<Polygon> front, back;
            for (auto& p : list) split(n, p, n.polygons, n.polygons, front, back);
            work.push_back({&n.front, std::move(front)});
            work.push_back({&n.back, std::move(back)});
        }
    }
    void invert() {
        each([](Node& n) {
            for (auto& p : n.polygons) p.flip();
            n.normal = -n.normal, n.w = -n.w;
            std::swap(n.front, n.back);
        });
    }
    // The parts of the polygons that lie outside of this body.
    std::vector<Polygon> clip(std::vector<Polygon> polygons) const {
        std::vector<Polygon> out;
        std::vector<std::pair<const Node*, std::vector<Polygon>>> work;
        if (!root) return polygons;
        work.push_back({root.get(), std::move(polygons)});
        while (!work.empty()) {
            auto [n, list] = std::move(work.back());
            work.pop_back();
            std::vector<Polygon> front, back;
            for (auto& p : list) split(*n, p, front, back, front, back);
            if (n->front) work.push_back({n->front.get(), std::move(front)});
            else std::move(front.begin(), front.end(), std::back_inserter(out));
            if (n->back) work.push_back({n->back.get(), std::move(back)});
        }
        return out;
    }
    void clipTo(const Tree& other) {
        each([&](Node& n) { n.polygons = other.clip(std::move(n.polygons)); });
    }
    std::vector<Polygon> all() {
        std::vector<Polygon> out;
        each([&](Node& n) { out.insert(out.end(), n.polygons.begin(), n.polygons.end()); });
        return out;
    }
    void each(const std::function<void(Node&)>& f) {
        std::vector<Node*> work{root.get()};
        while (!work.empty()) {
            Node* n = work.back();
            work.pop_back();
            if (!n) continue;
            f(*n);
            work.push_back(n->front.get()), work.push_back(n->back.get());
        }
    }
    ~Tree() {                         // the same for taking it down
        std::vector<std::unique_ptr<Node>> work;
        work.push_back(std::move(root));
        while (!work.empty()) {
            auto n = std::move(work.back());
            work.pop_back();
            if (!n) continue;
            work.push_back(std::move(n->front)), work.push_back(std::move(n->back));
        }
    }
};

std::vector<Polygon> polygons(const Body& b) {
    std::vector<Polygon> out;
    Normals shades = smoothNormals(b);
    for (size_t at = 0; at < b.faces.size(); ++at) {
        auto& f = b.faces[at];
        Polygon p;
        for (size_t i = 0; i < 3; ++i) p.corners.push_back({b.points[f.v[i]], f.map[i], shades.normals[shades.of[at][i]]});
        V3 n = cross(p.corners[1].p - p.corners[0].p, p.corners[2].p - p.corners[0].p);
        if (length(n) < 1e-14) continue;
        p.normal = normalized(n), p.w = dot(p.normal, p.corners[0].p);
        p.smoothing = f.smoothing, p.material = f.material;
        out.push_back(std::move(p));
    }
    return out;
}

}  // namespace

Body combine(const Body& a, const Body& b, Operation operation) {
    Body out;
    out.mapped = a.mapped || b.mapped;
    double size = 0;
    for (auto* body : {&a, &b})
        for (auto& p : body->points) size = std::max({size, std::abs(p.x), std::abs(p.y), std::abs(p.z)});
    Tree x(size * 1e-6), y(size * 1e-6);
    x.add(polygons(a)), y.add(polygons(b));
    if (operation != Operation::Union) x.invert();
    if (operation == Operation::Intersection) {
        y.clipTo(x), y.invert(), x.clipTo(y), y.clipTo(x);
    } else {
        x.clipTo(y), y.clipTo(x), y.invert(), y.clipTo(x), y.invert();
    }
    x.add(y.all());
    if (operation != Operation::Union) x.invert();

    std::map<std::array<int64_t, 3>, uint32_t> welded;
    double grid = std::max(size * 1e-6, 1e-12);
    struct Loop {
        const Polygon* from;
        struct At {
            uint32_t first;           // the point
            V3 second, shade;         // texture coordinates and normal
        };
        std::vector<At> corners;
    };
    std::vector<Loop> loops;
    std::vector<Polygon> all = x.all();
    for (auto& p : all) {
        Loop l{&p, {}};
        for (auto& c : p.corners) {
            std::array<int64_t, 3> key{std::llround(c.p.x / grid), std::llround(c.p.y / grid), std::llround(c.p.z / grid)};
            auto [it, fresh] = welded.emplace(key, uint32_t(out.points.size()));
            if (fresh) out.points.push_back(c.p);
            if (l.corners.empty() || l.corners.back().first != it->second) l.corners.push_back({it->second, c.map, c.shade});
        }
        while (l.corners.size() > 1 && l.corners.front().first == l.corners.back().first) l.corners.pop_back();
        if (l.corners.size() > 2) loops.push_back(std::move(l));
    }
    // A cut leaves points in the middle of its neighbours' edges. Put into those edges they close
    // the cracks, and the faces on both sides are smoothed over them.
    std::vector<uint32_t> sorted(out.points.size());
    std::iota(sorted.begin(), sorted.end(), 0u);
    std::sort(sorted.begin(), sorted.end(), [&](uint32_t i, uint32_t j) { return out.points[i].x < out.points[j].x; });
    double near = 4 * grid;
    for (auto& l : loops) {
        std::vector<Loop::At> full;
        for (size_t i = 0; i < l.corners.size(); ++i) {
            auto &from = l.corners[i], &to = l.corners[(i + 1) % l.corners.size()];
            full.push_back(from);
            V3 p = out.points[from.first], way = out.points[to.first] - p;
            double whole = dot(way, way);
            std::vector<std::pair<double, uint32_t>> between;
            auto first = std::lower_bound(sorted.begin(), sorted.end(), std::min(p.x, p.x + way.x) - near, [&](uint32_t k, double v) { return out.points[k].x < v; });
            for (auto it = first; it != sorted.end() && out.points[*it].x <= std::max(p.x, p.x + way.x) + near; ++it) {
                if (*it == from.first || *it == to.first) continue;
                V3 q = out.points[*it] - p;
                double f = dot(q, way) / whole;
                if (f > 0 && f < 1 && length(q - way * f) < near) between.push_back({f, *it});
            }
            std::sort(between.begin(), between.end());
            for (auto& [f, k] : between) full.push_back({k, lerp(from.second, to.second, f), normalized(lerp(from.shade, to.shade, f))});
        }
        // The polygon is convex, but has points on straight edges: take the best corner off each
        // time, never one that leaves only a line.
        auto area = [&](size_t i, size_t j, size_t k) {
            return length(cross(out.points[full[j].first] - out.points[full[i].first], out.points[full[k].first] - out.points[full[i].first]));
        };
        double left = 0;
        for (size_t i = 1; i + 1 < full.size(); ++i) left += area(0, i, i + 1);
        double least = 1e-9 * left;
        while (full.size() > 2) {
            size_t n = full.size(), best = n;
            double quality = 0;
            for (size_t i = 0; i < n; ++i) {
                size_t h = (i + n - 1) % n, k = (i + 1) % n;
                double own = area(h, i, k);
                if (own <= least || (n > 3 && left - own <= least)) continue;
                V3 a1 = out.points[full[h].first], b1 = out.points[full[i].first], c1 = out.points[full[k].first];
                double longest = std::max({dot(b1 - a1, b1 - a1), dot(c1 - b1, c1 - b1), dot(a1 - c1, a1 - c1)});
                if (own / longest > quality) quality = own / longest, best = i;
            }
            if (best == n) break;
            size_t h = (best + n - 1) % n, k = (best + 1) % n;
            left -= area(h, best, k);
            out.faces.push_back({{full[h].first, full[best].first, full[k].first}, l.from->smoothing, l.from->material, {full[h].second, full[best].second, full[k].second}, {full[h].shade, full[best].shade, full[k].shade}});
            full.erase(full.begin() + long(best));
        }
    }
    return out;
}

}  // namespace rd4::max
