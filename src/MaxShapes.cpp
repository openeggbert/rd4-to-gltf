// Outlines - lines, circles, texts - and the bodies made of them.
#include "Mesh.hpp"
#include "MaxGeometry.hpp"

namespace rd4::max {
namespace {

enum : uint32_t { kLine = 0x1040, kSplineShape = 0xa, kText = 0x1993, kCircle = 0x1999 };

Spline readSpline(const Chunk& c) {
    Spline s;
    auto point = [](const Bytes& b, size_t at) { return V3{b.get<float>(at), b.get<float>(at + 4), b.get<float>(at + 8)}; };
    if (auto* k = c.child(0x290a)) {                       // type, line, length, then point, in, out and a number
        for (size_t at = 0; at + 52 <= k->bytes.size; at += 52)
            s.knots.push_back({point(k->bytes, at + 24), point(k->bytes, at + 12), point(k->bytes, at + 36), k->bytes.get<uint32_t>(at) == 1});
    } else if (auto* old = c.child(0x290c)) {              // in, point, out
        for (size_t at = 0; at + 36 <= old->bytes.size; at += 36)
            s.knots.push_back({point(old->bytes, at), point(old->bytes, at + 12), point(old->bytes, at + 24)});
        if (auto* kinds = c.child(0x2908); kinds && kinds->bytes.size >= 12 * s.knots.size())
            for (size_t i = 0; i < s.knots.size(); ++i) s.knots[i].corner = kinds->bytes.get<uint32_t>(12 * i) == 1;
    }
    if (auto* closed = c.child(0x290d)) s.closed = closed->bytes.get<uint32_t>(0) & 1;
    return s;
}

std::vector<Spline> readSplines(const Chunk& shape) {
    std::vector<Spline> out;
    for (auto& c : shape.children) {
        if (c.type != 0x1010) continue;
        Spline s = readSpline(c);
        if (s.knots.size() > 1) out.push_back(std::move(s));
    }
    return out;
}

// The container that holds the splines, wherever the object keeps it.
const Chunk* splineHolder(const Chunk& c, int depth = 0) {
    for (auto& k : c.children)
        if (k.type == 0x1010 && (k.child(0x290a) || k.child(0x290c))) return &c;
    if (depth < 4)
        for (auto& k : c.children)
            if (auto* found = splineHolder(k, depth + 1)) return found;
    return nullptr;
}

struct Line {
    std::vector<V2> points;
    std::vector<char> corner;         // a corner of the outline, not a step of a curve
    bool closed = false;
};

std::vector<Line> flatten(const Shape& shape) {
    std::vector<Line> out;
    for (auto& s : shape.splines) {
        Line l;
        l.closed = s.closed;
        size_t n = s.knots.size();
        for (size_t i = 0; i < n; ++i) {
            auto& a = s.knots[i];
            V3 before = normalized(a.point - (length(a.in - a.point) > 1e-9 ? a.in : s.knots[(i + n - 1) % n].point));
            V3 after = normalized((length(a.out - a.point) > 1e-9 ? a.out : s.knots[(i + 1) % n].point) - a.point);
            l.points.push_back({a.point.x, a.point.y});
            l.corner.push_back(dot(before, after) < std::cos(kPi / 9));
            if (i + 1 == n && !s.closed) break;
            auto& b = s.knots[(i + 1) % n];
            V3 along = b.point - a.point;
            double off = length(cross(along, a.out - a.point)) + length(cross(along, b.in - a.point));
            if (shape.optimize && off < 1e-6 * dot(along, along)) continue;
            for (int k = 1; k <= shape.steps; ++k) {
                V3 p = bezier(a.point, a.out, b.in, b.point, double(k) / (shape.steps + 1));
                l.points.push_back({p.x, p.y}), l.corner.push_back(0);
            }
        }
        // No doubled points.
        Line clean;
        clean.closed = l.closed;
        for (size_t i = 0; i < l.points.size(); ++i) {
            if (!clean.points.empty() && length(l.points[i] - clean.points.back()) < 1e-7) continue;
            clean.points.push_back(l.points[i]), clean.corner.push_back(l.corner[i]);
        }
        if (clean.closed && clean.points.size() > 1 && length(clean.points[0] - clean.points.back()) < 1e-7)
            clean.points.pop_back(), clean.corner.pop_back();
        if (clean.points.size() >= (clean.closed ? 3u : 2u)) out.push_back(std::move(clean));
    }
    return out;
}

// Every outline with its solid side on the left: outer ones counterclockwise, holes clockwise.
void orient(std::vector<Line>& lines) {
    for (size_t i = 0; i < lines.size(); ++i) {
        if (!lines[i].closed) continue;
        int around = 0;
        for (size_t j = 0; j < lines.size(); ++j)
            if (j != i && lines[j].closed && insidePolygon(lines[i].points[0], lines[j].points)) ++around;
        if ((signedArea(lines[i].points) > 0) == (around % 2 == 0)) continue;
        std::reverse(lines[i].points.begin(), lines[i].points.end());
        std::reverse(lines[i].corner.begin(), lines[i].corner.end());
    }
}

// The outline moved outwards.
std::vector<V2> outlined(const Line& l, double by) {
    if (by == 0) return l.points;
    std::vector<V2> out;
    size_t n = l.points.size();
    for (size_t i = 0; i < n; ++i) {
        auto normal = [&](size_t a, size_t b) {
            V2 d = l.points[b] - l.points[a];
            double s = 1 / std::max(length(d), 1e-12);
            return V2{d.y * s, -d.x * s};
        };
        bool first = !l.closed && i == 0, last = !l.closed && i + 1 == n;
        V2 a = first ? normal(0, 1) : normal((i + n - 1) % n, i), b = last ? a : normal(i, (i + 1) % n);
        V2 m = a + b;
        double k = dot(m, m) > 1e-3 ? 2 / dot(m, m) : 1;
        out.push_back(l.points[i] + m * (by * std::min(k, 4.0)));
    }
    return out;
}

struct Level {
    double z, outline;
    uint32_t smoothing;               // bits for the band that starts here are shifted by this
};

// Walls between the levels, and the two caps.
Body stack(const Shape& shape, const std::vector<Level>& levels, bool startCap, bool endCap, bool smooth) {
    Body b;
    auto lines = flatten(shape);
    orient(lines);
    std::vector<std::vector<uint32_t>> starts;   // a level, a line
    for (auto& level : levels) {
        starts.emplace_back();
        for (auto& l : lines) {
            starts.back().push_back(uint32_t(b.points.size()));
            for (V2 p : outlined(l, level.outline)) b.points.push_back({p.x, p.y, level.z});
        }
    }
    double top = levels.back().z - levels.front().z;
    for (size_t j = 0; j < lines.size(); ++j) {
        auto& l = lines[j];
        size_t n = l.points.size(), sides = l.closed ? n : n - 1;
        // Runs between corners are smooth in themselves: neighbours get different bits.
        std::vector<uint32_t> run(sides);
        uint32_t r = 0, corners = 0;
        for (size_t i = 0; i < sides; ++i) {
            if (i && l.corner[i]) ++r;
            corners += l.corner[i];
            run[i] = r;
        }
        double total = 0, at = 0;
        for (size_t i = 0; i < sides; ++i) total += length(l.points[(i + 1) % n] - l.points[i]);
        for (size_t i = 0; i < sides; ++i) {
            uint32_t bit = run[i] == r && r > 0 && l.closed ? (l.corner[0] ? 4u : 1u) : run[i] % 2 ? 2u : 1u;
            if (!corners) bit = 1;
            double next = at + length(l.points[(i + 1) % n] - l.points[i]);
            for (size_t k = 0; k + 1 < levels.size(); ++k) {
                uint32_t p = starts[k][j] + uint32_t(i), q = starts[k][j] + uint32_t((i + 1) % n);
                uint32_t s = starts[k + 1][j] + uint32_t(i), u = starts[k + 1][j] + uint32_t((i + 1) % n);
                double v0 = top != 0 ? (levels[k].z - levels[0].z) / top : 0, v1 = top != 0 ? (levels[k + 1].z - levels[0].z) / top : 1;
                uint32_t group = smooth ? bit << levels[k].smoothing : 0;
                V3 a{at / total, v0, 0}, c{next / total, v0, 0}, d{next / total, v1, 0}, e{at / total, v1, 0};
                b.faces.push_back({{p, q, u}, group, 0, {a, c, d}});
                b.faces.push_back({{p, u, s}, group, 0, {a, d, e}});
            }
            at = next;
        }
    }
    for (int side : {0, 1}) {
        if (!(side ? endCap : startCap)) continue;
        size_t level = side ? levels.size() - 1 : 0;
        std::vector<std::vector<V2>> loops;
        std::vector<uint32_t> index;
        for (size_t j = 0; j < lines.size(); ++j) {
            if (!lines[j].closed) continue;
            loops.push_back(outlined(lines[j], levels[level].outline));
            for (size_t i = 0; i < loops.back().size(); ++i) index.push_back(starts[level][j] + uint32_t(i));
        }
        if (loops.empty()) continue;
        for (auto t : triangulate(loops)) {
            std::array<uint32_t, 3> v{index[size_t(t[0])], index[size_t(t[1])], index[size_t(t[2])]};
            V3 p = b.points[v[0]], q = b.points[v[1]], r = b.points[v[2]];
            if ((cross(q - p, r - p).z > 0) != (side == 1)) std::swap(v[1], v[2]);
            b.faces.push_back({v, 1u << 30 >> side, 0, {b.points[v[0]], b.points[v[1]], b.points[v[2]]}});
        }
    }
    if (top < 0) b.flip();
    return b;
}

}  // namespace

// The modifier keeps a list of everything that was done. An insertion has the whole spline before
// and after it, a move the way of every point.
bool editSpline(Shape& shape, const Chunk& data) {
    const Chunk* list = data.child(0x1000);
    if (!list) return data.children.empty();
    enum : uint16_t { kMove = 0x20a0, kInsert = 0x2110 };
    auto whole = [](const Chunk& c) { return c.type == kInsert && c.child(0x1000) && c.child(0x1090); };
    std::vector<size_t> start(shape.splines.size(), 0);          // the last time each spline is whole
    for (size_t i = 0; i < list->children.size(); ++i) {
        auto& c = list->children[i];
        if (!whole(c)) continue;
        uint32_t which = c.child(0x1000)->bytes.get<uint32_t>(0);
        if (which >= shape.splines.size()) return false;
        Spline s = readSpline(*c.child(0x1090));
        if (s.knots.size() < 2) return false;
        shape.splines[which] = std::move(s), start[which] = i;
    }
    if (start.empty()) return false;
    for (size_t i = *std::min_element(start.begin(), start.end()); i < list->children.size(); ++i) {
        auto& c = list->children[i];
        bool selection = c.type < 0x20a0 || c.type == 0x1000;
        if (selection || whole(c)) continue;
        const Chunk* way = c.type == kMove ? c.child(0x1000) : nullptr;
        while (way && !way->children.empty()) way = &way->children[0];
        // Of more than one spline it is not known how they follow each other.
        if (!way || shape.splines.size() != 1 || way->bytes.get<uint32_t>(8) != 3 * shape.splines[0].knots.size() ||
            way->bytes.size < 12 + 36 * shape.splines[0].knots.size())
            return false;
        size_t at = 12;
        for (auto& k : shape.splines[0].knots)
            for (V3* p : {&k.in, &k.point, &k.out}) {
                *p += V3{way->bytes.get<float>(at), way->bytes.get<float>(at + 4), way->bytes.get<float>(at + 8)};
                at += 12;
            }
        auto& knots = shape.splines[0].knots;
        size_t n = knots.size();
        for (size_t k = 0; k < n; ++k) {
            Knot& q = knots[k];
            if (!q.corner) continue;
            bool closed = shape.splines[0].closed;
            q.in = k || closed ? lerp(q.point, knots[(k + n - 1) % n].point, 1.0 / 3) : q.point;
            q.out = k + 1 < n || closed ? lerp(q.point, knots[(k + 1) % n].point, 1.0 / 3) : q.point;
        }
    }
    return true;
}

std::optional<Shape> readShape(const Object& o, const Parameters& first, const Parameters& second, double t) {
    Shape s;
    if (o.id.a == kLine || o.id.a == kSplineShape) {
        const Chunk* holder = splineHolder(*o.chunk);
        if (!holder) return std::nullopt;
        s.splines = readSplines(*holder);
        // The settings of the interpolation stand beside the splines, or one level up.
        for (const Chunk* c : {holder, o.chunk}) {
            if (auto* k = c->child(0x1050)) s.steps = std::clamp(k->bytes.get<int32_t>(0), 0, 100);
            if (auto* k = c->child(0x1060); k && c == holder) s.optimize = k->bytes.get<uint32_t>(0);
        }
        return s;
    }
    if (o.id.a == kCircle) {
        double r = first.number(0, t), k = r * 4 / 3 * std::tan(kPi / 8);
        Spline c;
        c.closed = true;
        for (int i = 0; i < 4; ++i) {
            V3 at{r * std::cos(kPi / 2 * i), r * std::sin(kPi / 2 * i), 0}, along = V3{-at.y, at.x, 0} * (k / std::max(r, 1e-12));
            c.knots.push_back({at - along, at, at + along});
        }
        s.splines.push_back(std::move(c));
        s.steps = std::clamp(second.integer(0, 6), 0, 100), s.optimize = second.integer(1, 1);
        return s;
    }
    if (o.id.a == kText) {
        // The letters are kept as outlines, so no font is needed: 1000 units are the size.
        double size = first.number(0, t, 100), kerning = first.number(1, t), leading = first.number(2, t);
        const Chunk* text = o.child(0x1010);
        std::string letters = text && text->bytes.size > 4 ? std::string(reinterpret_cast<const char*>(text->bytes.data + 4), text->bytes.size - 4) : "";
        letters = letters.c_str();
        std::map<int, const Chunk*> glyphs;
        for (auto& c : o.chunk->children)
            if (auto* code = c.type == 0x1030 ? c.child(0x1000) : nullptr) glyphs[code->bytes.get<int32_t>(0)] = &c;
        const Chunk* align = o.child(0x2010);
        int where = align ? align->bytes.get<int32_t>(0) : 0;
        double scale = size / 1000, y = 0;
        std::vector<std::vector<Spline>> lines(1);
        std::vector<double> widths(1);
        auto next = [&] {
            y -= size + leading;
            lines.emplace_back(), widths.push_back(0);
        };
        for (unsigned char c : letters) {
            if (c == '\n') next();
            auto it = glyphs.find(c);
            if (it == glyphs.end()) continue;
            if (const Chunk* holder = splineHolder(*it->second))
                for (Spline g : readSplines(*holder)) {
                    for (auto& k : g.knots)
                        for (V3* p : {&k.in, &k.point, &k.out}) *p = V3{p->x * scale + widths.back(), p->y * scale + y, 0};
                    lines.back().push_back(std::move(g));
                }
            const Chunk* width = it->second->child(0x1010);
            widths.back() += (width ? width->bytes.get<float>(0) : 0) * scale + kerning;
        }
        double widest = *std::max_element(widths.begin(), widths.end());
        for (size_t i = 0; i < lines.size(); ++i) {
            // The whole text is centred on its origin.
            double shift = (where == 1 ? (widest - widths[i]) / 2 : where == 2 ? widest - widths[i] : 0) - widest / 2;
            for (auto& g : lines[i]) {
                for (auto& k : g.knots) k.in.x += shift, k.point.x += shift, k.out.x += shift;
                s.splines.push_back(std::move(g));
            }
        }
        s.steps = std::clamp(second.integer(0, 6), 0, 100), s.optimize = second.integer(1, 1);
        return s;
    }
    return std::nullopt;
}

Body extrude(const Shape& shape, const Parameters& p, double t) {
    double height = p.number(0, t);
    int segments = std::clamp(p.integer(1, 1), 1, 200);
    std::vector<Level> levels;
    for (int i = 0; i <= segments; ++i) levels.push_back({height * i / segments, 0, 0});
    Body b = stack(shape, levels, p.integer(2, 1) != 0, p.integer(3, 1) != 0, p.integer(9, 1) != 0);
    b.mapped = p.integer(5) != 0;
    return b;
}

Body bevel(const Shape& shape, const Parameters& p, double t) {
    std::vector<Level> levels{{0, p.number(9, t), 0}};
    int segments = std::clamp(p.integer(4, 1), 1, 50);
    bool across = p.integer(6) != 0;            // smooth from one level to the next
    for (int i = 0; i < 3; ++i) {
        if (i && !p.integer(9 + 3 * i)) continue;
        Level from = levels.back();
        double height = p.number(10 + 3 * i, t), outline = p.number(11 + 3 * i, t);
        for (int k = 1; k <= segments; ++k) {
            double f = double(k) / segments;
            levels.back().smoothing = across ? 0 : uint32_t(4 * i);
            levels.push_back({from.z + height * f, from.outline + outline * f, 0});
        }
    }
    return stack(shape, levels, p.integer(0, 1) != 0, p.integer(1, 1) != 0, true);
}

Body lathe(const Shape& shape, const Parameters& p, const Affine& axis, double t) {
    Body b;
    double degrees = p.number(0, t, 360);
    int segments = std::clamp(p.integer(1, 16), 3, 512);
    bool full = std::abs(std::abs(degrees) - 360) < 1e-6;
    Affine back = inverse(axis);
    for (auto& l : flatten(shape)) {
        size_t n = l.points.size(), sides = l.closed ? n : n - 1;
        int columns = full ? segments : segments + 1;
        uint32_t first = uint32_t(b.points.size());
        double reach = 0;
        for (V2 q : l.points) reach = std::max(reach, std::hypot((axis * V3{q.x, q.y, 0}).x, (axis * V3{q.x, q.y, 0}).y));
        for (V2 q : l.points) {
            V3 v = axis * V3{q.x, q.y, 0};
            if (std::hypot(v.x, v.y) < 1e-4 * reach) v.x = v.y = 0;
            for (int i = 0; i < columns; ++i) b.points.push_back(back * (M3::axisRotation(2, degrees * kPi / 180 * i / segments) * v));
        }
        uint32_t group = 1;
        for (size_t j = 0; j < sides; ++j) {
            if (j && l.corner[j]) group = group == 1 ? 2 : 1;
            for (int i = 0; i < segments; ++i) {
                auto at = [&](size_t row, int column) { return first + uint32_t(row % n) * uint32_t(columns) + uint32_t(column % columns); };
                uint32_t v[4] = {at(j, i), at(j, i + 1), at(j + 1, i + 1), at(j + 1, i)};
                double u0 = double(i) / segments, u1 = double(i + 1) / segments, v0 = double(j) / double(sides), v1 = double(j + 1) / double(sides);
                b.faces.push_back({{v[0], v[1], v[2]}, group, 0, {V3{u0, v0, 0}, V3{u1, v0, 0}, V3{u1, v1, 0}}});
                b.faces.push_back({{v[0], v[2], v[3]}, group, 0, {V3{u0, v0, 0}, V3{u1, v1, 0}, V3{u0, v1, 0}}});
            }
        }
    }
    if (b.signedVolume() < 0) b.flip();
    return b;
}

}  // namespace rd4::max
