// NURBS surfaces. A NURBS object refers to a model, the model to its curves and surfaces; each
// surface keeps the knots, control points and weights it was made to.
#include <utility>

#include "MaxGeometry.hpp"

namespace rd4::max {
namespace {

struct Surface {
    int countU = 0, countV = 0, degreeU = 3, degreeV = 3;
    std::vector<double> knotsU, knotsV, weights;
    std::vector<V3> points;
};

const Chunk* find(const Chunk& c, uint16_t type, int depth = 0) {
    for (auto& k : c.children)
        if (k.type == type && k.children.empty() && k.bytes.size > 48) return &k;
    if (depth < 4)
        for (auto& k : c.children)
            if (auto* found = find(k, type, depth + 1)) return found;
    return nullptr;
}

std::optional<Surface> read(const Object& o) {
    const Chunk* c = find(*o.chunk, 0x3e9);
    if (!c) return std::nullopt;
    auto& b = c->bytes;
    auto number = [&](size_t i) { return b.get<int32_t>(4 * i); };
    Surface s;
    s.countU = number(6), s.countV = number(7), s.degreeU = number(8), s.degreeV = number(9);
    int64_t knotsU = number(10), knotsV = number(11);
    if (s.countU < 2 || s.countV < 2 || s.countU > 4096 || s.countV > 4096 || s.degreeU < 1 || s.degreeV < 1 ||
        knotsU != s.countU + s.degreeU + 1 || knotsV != s.countV + s.degreeV + 1)
        return std::nullopt;
    size_t count = size_t(s.countU) * size_t(s.countV), at = 48;
    if (b.size < at + 8 * (size_t(knotsU + knotsV) + 4 * count)) return std::nullopt;
    auto next = [&] { return b.get<double>(std::exchange(at, at + 8)); };
    for (int64_t i = 0; i < knotsU; ++i) s.knotsU.push_back(next());
    for (int64_t i = 0; i < knotsV; ++i) s.knotsV.push_back(next());
    for (size_t i = 0; i < count; ++i) {
        V3 p;
        p.x = next(), p.y = next(), p.z = next();
        s.points.push_back(p);
    }
    for (size_t i = 0; i < count; ++i) s.weights.push_back(next());
    return s;
}

// The span of the knots that holds a parameter, and the functions that are not zero there.
std::pair<int, std::vector<double>> basis(const std::vector<double>& knots, int count, int degree, double t) {
    int span = degree;
    while (span + 1 < count && t >= knots[size_t(span + 1)]) ++span;
    std::vector<double> n(size_t(degree) + 1, 0), left(n), right(n);
    n[0] = 1;
    for (int j = 1; j <= degree; ++j) {
        left[size_t(j)] = t - knots[size_t(span + 1 - j)], right[size_t(j)] = knots[size_t(span + j)] - t;
        double saved = 0;
        for (int r = 0; r < j; ++r) {
            double sum = right[size_t(r + 1)] + left[size_t(j - r)], part = sum != 0 ? n[size_t(r)] / sum : 0;
            n[size_t(r)] = saved + right[size_t(r + 1)] * part;
            saved = left[size_t(j - r)] * part;
        }
        n[size_t(j)] = saved;
    }
    return {span, n};
}

V3 evaluate(const Surface& s, double u, double v) {
    auto [i, a] = basis(s.knotsU, s.countU, s.degreeU, u);
    auto [j, b] = basis(s.knotsV, s.countV, s.degreeV, v);
    V3 sum;
    double weight = 0;
    for (int k = 0; k <= s.degreeU; ++k)
        for (int l = 0; l <= s.degreeV; ++l) {
            size_t at = size_t(i - s.degreeU + k) * size_t(s.countV) + size_t(j - s.degreeV + l);
            double w = a[size_t(k)] * b[size_t(l)] * s.weights[at];
            sum += s.points[at] * w, weight += w;
        }
    return weight != 0 ? sum * (1 / weight) : sum;
}

std::vector<double> steps(const std::vector<double>& knots, int count, int degree) {
    std::vector<double> out;
    for (int i = degree; i < count; ++i) {
        double a = knots[size_t(i)], b = knots[size_t(i + 1)];
        for (int k = 0; b > a && k < 4; ++k) out.push_back(a + (b - a) * k / 4);
    }
    out.push_back(knots[size_t(count)]);
    return out;
}

}  // namespace

Body nurbs(const File& file, const Object& object) {
    Body b;
    std::set<int> seen;
    std::function<void(const Object&, int)> walk = [&](const Object& o, int depth) {
        if (o.id.super == kGeometry && o.id.a == 0x91919191)
            if (auto s = read(o)) {
                auto us = steps(s->knotsU, s->countU, s->degreeU), vs = steps(s->knotsV, s->countV, s->degreeV);
                double size = 0;
                for (auto& p : s->points) size = std::max(size, length(p - s->points[0]));
                std::vector<uint32_t> index;
                size_t first = b.points.size();
                for (double u : us)
                    for (double v : vs) {
                        V3 p = evaluate(*s, u, v);
                        size_t same = first;                  // poles and seams come together
                        while (same < b.points.size() && length(b.points[same] - p) > 1e-5 * size) ++same;
                        if (same == b.points.size()) b.points.push_back(p);
                        index.push_back(uint32_t(same));
                    }
                Body::Face f;
                f.smoothing = 1;
                size_t begin = b.faces.size();
                for (size_t i = 0; i + 1 < us.size(); ++i)
                    for (size_t j = 0; j + 1 < vs.size(); ++j) {
                        auto at = [&](size_t x, size_t y) { return index[x * vs.size() + y]; };
                        auto map = [&](size_t x, size_t y) { return V3{double(x) / double(us.size() - 1), double(y) / double(vs.size() - 1), 0}; };
                        for (auto t : {std::array<std::pair<size_t, size_t>, 3>{{{i, j}, {i + 1, j}, {i + 1, j + 1}}}, {{{i, j}, {i + 1, j + 1}, {i, j + 1}}}}) {
                            for (size_t k = 0; k < 3; ++k) f.v[k] = at(t[k].first, t[k].second), f.map[k] = map(t[k].first, t[k].second);
                            if (f.v[0] != f.v[1] && f.v[1] != f.v[2] && f.v[0] != f.v[2]) b.faces.push_back(f);
                        }
                    }
                Body one;
                one.points = b.points, one.faces.assign(b.faces.begin() + long(begin), b.faces.end());
                if (one.signedVolume() < 0) {
                    one.flip();
                    std::copy(one.faces.begin(), one.faces.end(), b.faces.begin() + long(begin));
                }
            }
        if (depth > 3) return;
        for (auto& [slot, r] : o.references)
            if (auto* next = file.object(r); next && next->id.super == kGeometry && seen.insert(r).second) walk(*next, depth + 1);
    };
    walk(object, 0);
    return b;
}

}  // namespace rd4::max
