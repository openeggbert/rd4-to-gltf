// How Ray Dream builds a free form (found from its DXF export and from gradient textures):
//
//  * The path runs through the points' "cv"; a segment is the cubic Bezier cv, cnc, cpc', cv'.
//  * The envelopes "l"/"r" scale the section's x on its negative/positive side, "t"/"b" its y on
//    the positive/negative side. Between two points an envelope is a cubic Bezier in (distance
//    along the path, scale); "nc" and "pc" hold its handles as (scale, distance from the point).
//  * The section's x maps to -X and its y to +Z for a path along +Y; in general x lies along X
//    made perpendicular to the path.
//  * Rings lie at equal steps of the envelope's parameter; "fl 1" closes the ends.
//  * The surface parameter V is that parameter, each segment as long as its path; U runs around
//    the section from its top, above the middle of its box, towards the section's +x. Every
//    segment takes the length of its control polygon, evenly in the segment's parameter.
//  * The flat ends show the whole picture of a texture map, laid over the section's box.
#include "FreeForm.hpp"

#include <stdexcept>

namespace rd4 {
namespace {

struct Sampled {
    std::vector<V2> points;
    std::vector<double> u;     // 0..1 from the top; points.size() entries
    double perimeter = 0;
};
using SampledSection = std::vector<Sampled>;

V2 evaluate(V2 from, const Sweep::Segment& s, double t) {
    return s.line ? from * (1 - t) + s.end * t : bezier(from, s.c1, s.c2, s.end, t);
}

double controlLength(V2 a, V2 b, V2 c, V2 d) { return length(b - a) + length(c - b) + length(d - c); }

// The control polygon's length of the part [t0, t1] of a segment.
double partLength(V2 from, const Sweep::Segment& s, double t0, double t1) {
    if (s.line) return length(s.end - from) * (t1 - t0);
    // Blossoming gives the control points of a sub-range.
    auto blossom = [&](double a, double b, double c) {
        auto mix = [](V2 p, V2 q, double t) { return p * (1 - t) + q * t; };
        V2 p0 = mix(from, s.c1, a), p1 = mix(s.c1, s.c2, a), p2 = mix(s.c2, s.end, a);
        return mix(mix(p0, p1, b), mix(p1, p2, b), c);
    };
    return controlLength(blossom(t0, t0, t0), blossom(t0, t0, t1), blossom(t0, t1, t1), blossom(t1, t1, t1));
}

Sampled sampleLoop(const Sweep::Loop& loop, int steps) {
    struct Piece {
        V2 from;
        const Sweep::Segment* s;
    };
    std::vector<Piece> pieces;
    V2 cur = loop.start;
    double lo = 1e300, hi = -1e300;
    for (auto& s : loop.segments) {
        if (!(s.line && length(s.end - cur) < 1e-9)) pieces.push_back({cur, &s});
        for (int k = 0; k <= 32; ++k) {
            double x = evaluate(cur, s, k / 32.0).x;
            lo = std::min(lo, x), hi = std::max(hi, x);
        }
        cur = s.end;
    }
    Sweep::Segment closing;
    if (length(cur - loop.start) > 1e-6) {
        closing.line = true;
        closing.end = loop.start;
        pieces.push_back({cur, &closing});
    }
    Sampled out;
    if (pieces.size() < 2 && (pieces.empty() || pieces[0].s->line)) return out;

    // The seam: the highest crossing of the vertical line through the middle of the box.
    double middle = (lo + hi) / 2, top = -1e300, seamT = 0;
    size_t seamPiece = 0;
    for (size_t i = 0; i < pieces.size(); ++i) {
        constexpr int n = 64;
        V2 a = evaluate(pieces[i].from, *pieces[i].s, 0);
        for (int k = 1; k <= n; ++k) {
            V2 b = evaluate(pieces[i].from, *pieces[i].s, double(k) / n);
            if ((a.x - middle) * (b.x - middle) <= 0 && std::max(a.y, b.y) > top - 1e-9) {
                double t0 = double(k - 1) / n, t1 = double(k) / n;
                bool rising = b.x > a.x;
                for (int j = 0; j < 40; ++j) {
                    double t = (t0 + t1) / 2;
                    ((evaluate(pieces[i].from, *pieces[i].s, t).x > middle) == rising ? t1 : t0) = t;
                }
                V2 p = evaluate(pieces[i].from, *pieces[i].s, (t0 + t1) / 2);
                if (p.y > top + 1e-9) top = p.y, seamPiece = i, seamT = (t0 + t1) / 2;
            }
            a = b;
        }
    }
    if (seamT < 1e-6) seamT = 0;
    if (seamT > 1 - 1e-6) seamT = 0, seamPiece = (seamPiece + 1) % pieces.size();

    std::vector<double> at;
    double position = 0;
    auto run = [&](size_t i, double t0, double t1) {
        const Piece& p = pieces[i];
        double len = partLength(p.from, *p.s, t0, t1);
        int n = p.s->line ? 1 : steps;
        for (int k = 0; k < n; ++k) {
            double t = double(k) / n;
            if (k == 0) t = t0;
            else if (t <= t0 + 1e-4 || t >= t1 - 1e-4) continue;
            out.points.push_back(evaluate(p.from, *p.s, t));
            at.push_back(position + len * (t - t0) / (t1 - t0));
        }
        position += len;
    };
    run(seamPiece, seamT, 1);
    for (size_t k = 1; k < pieces.size(); ++k) run((seamPiece + k) % pieces.size(), 0, 1);
    if (seamT > 0) run(seamPiece, 0, seamT);
    out.perimeter = position;
    for (double& a : at) out.u.push_back(a / position);

    // U grows towards the section's +x, that is clockwise.
    if (signedArea(out.points) > 0) {
        std::reverse(out.points.begin() + 1, out.points.end());
        std::reverse(out.u.begin() + 1, out.u.end());
        for (size_t i = 1; i < out.u.size(); ++i) out.u[i] = 1 - out.u[i];
    }
    return out;
}

SampledSection sampleSection(const Sweep::Section& section, int steps) {
    SampledSection out;
    for (auto& loop : section)
        if (Sampled s = sampleLoop(loop, steps); s.points.size() >= 3) out.push_back(std::move(s));
    return out;
}

Sampled resample(const Sampled& s, size_t n) {
    if (s.points.size() == n) return s;
    std::vector<double> d{0};
    for (size_t i = 0; i < s.points.size(); ++i)
        d.push_back(d.back() + length(s.points[(i + 1) % s.points.size()] - s.points[i]));
    Sampled out;
    out.perimeter = s.perimeter;
    size_t k = 0;
    for (size_t i = 0; i < n; ++i) {
        double at = d.back() * double(i) / double(n);
        while (k + 2 < d.size() && d[k + 1] <= at) ++k;
        double f = d[k + 1] > d[k] ? (at - d[k]) / (d[k + 1] - d[k]) : 0;
        size_t next = (k + 1) % s.points.size();
        out.points.push_back(s.points[k] * (1 - f) + s.points[next] * f);
        out.u.push_back(s.u[k] * (1 - f) + (next ? s.u[next] : 1.0) * f);
    }
    return out;
}

// Gives every section the same loops with equal numbers of points, so that they can be blended.
// A loop that a section lacks shrinks to its centre there.
void unify(std::vector<SampledSection>& sections) {
    size_t loops = 0;
    for (auto& s : sections) loops = std::max(loops, s.size());
    std::vector<SampledSection> out(sections.size());
    for (size_t j = 0; j < loops; ++j) {
        size_t n = 0;
        for (auto& s : sections)
            if (j < s.size()) n = std::max(n, s[j].points.size());
        for (size_t i = 0; i < sections.size(); ++i) {
            if (j < sections[i].size()) {
                out[i].push_back(resample(sections[i][j], n));
                continue;
            }
            size_t near = 0, distance = size_t(-1);
            for (size_t k = 0; k < sections.size(); ++k)
                if (size_t d = k > i ? k - i : i - k; j < sections[k].size() && d < distance) near = k, distance = d;
            Sampled s = resample(sections[near][j], n);
            V2 c;
            for (V2 p : s.points) c = c + p * (1.0 / double(n));
            std::fill(s.points.begin(), s.points.end(), c);
            out[i].push_back(std::move(s));
        }
    }
    sections = std::move(out);
}

struct Ring {
    double position = 0, v = 0;      // along the path; the surface parameter
    std::vector<V3> points;          // of all loops
    std::vector<double> u;
};

V3 handle(V3 h, V3 at) { return length(h) > 0 ? h : at; }

void readSection(const Chunk& c, Sweep::Section& out) {
    for (const Chunk* k : c.chunks()) {
        if (k->tag != "p2") {
            readSection(*k, out);
            continue;
        }
        Sweep::Loop loop;
        if (auto st = k->numbers("st"); st && st->size() >= 2) loop.start = {(*st)[0], (*st)[1]};
        if (const Chunk* ss = k->chunk("ss"))
            for (const Chunk& it : ss->items) {
                auto v = parseNumbers(it.value);
                if (it.tag == "s3" && v.size() >= 6)
                    loop.segments.push_back({{v[0], v[1]}, {v[2], v[3]}, {v[4], v[5]}, false});
                else if (it.tag == "s1" && v.size() >= 2)
                    loop.segments.push_back({{}, {}, {v[0], v[1]}, true});
            }
        out.push_back(std::move(loop));
    }
}

// The keys around a time and the fraction between them.
struct Keys {
    std::vector<double> times;
    std::vector<const Chunk*> values;
    std::pair<size_t, double> at(double t) const {
        if (t <= times.front() || times.size() == 1) return {0, 0};
        for (size_t i = 0; i + 1 < times.size(); ++i)
            if (t < times[i + 1]) return {i, (t - times[i]) / (times[i + 1] - times[i])};
        return {times.size() - 2, 1};
    }
};

Keys readKeys(const Chunk* c) {
    Keys k;
    if (!c) return k;
    double time = 0;
    for (const Chunk& it : c->items) {
        if (it.tag == "time") time = std::strtod(it.value.c_str(), nullptr);
        else if (it.tag != "void" && it.tag != "twee") k.times.push_back(time), k.values.push_back(&it);
    }
    return k;
}

void blend(Sweep::Section& a, const Sweep::Section& b, double f) {
    auto mix = [&](V2& p, V2 q) { p = p * (1 - f) + q * f; };
    if (a.size() != b.size()) return;
    for (size_t i = 0; i < a.size(); ++i) {
        if (a[i].segments.size() != b[i].segments.size()) return;
        mix(a[i].start, b[i].start);
        for (size_t k = 0; k < a[i].segments.size(); ++k) {
            auto &s = a[i].segments[k];
            auto &r = b[i].segments[k];
            if (s.line != r.line) return;
            mix(s.c1, r.c1), mix(s.c2, r.c2), mix(s.end, r.end);
        }
    }
}

}  // namespace

Sweep readSweep(const Chunk& master) {
    const Chunk* ph = master.chunk("ph");
    if (!ph) throw std::runtime_error("free form without a path");
    Sweep sweep;
    auto vec = [](const Chunk& c, const char* tag) {
        auto v = c.numbers(tag);
        return v && v->size() >= 3 ? V3{(*v)[0], (*v)[1], (*v)[2]} : V3{};
    };
    for (const Chunk* s : ph->chunks("sap")) {
        Sweep::Point p;
        p.at = vec(*s, "cv"), p.next = vec(*s, "cnc"), p.previous = vec(*s, "cpc");
        Sweep::Envelope* envelopes[] = {&p.top, &p.bottom, &p.left, &p.right};
        for (int i = 0; i < 4; ++i) {
            std::string side(1, "tblr"[i]);
            auto pair = [&](const char* suffix, V2 fallback) {
                auto v = s->numbers(side + suffix);
                return v && !v->empty() ? V2{(*v)[0], v->size() > 1 ? (*v)[1] : 0} : fallback;
            };
            envelopes[i]->value = pair("v", {1, 0}).x;
            envelopes[i]->next = pair("nc", {envelopes[i]->value, 0});
            envelopes[i]->previous = pair("pc", {envelopes[i]->value, 0});
        }
        if (const Chunk* cs = s->chunk("cs")) {
            p.filled = cs->integer("fl", 0) == 1;
            if (const Chunk* pv = cs->chunk("pv")) readSection(*pv, p.section);
        }
        sweep.points.push_back(std::move(p));
    }
    return sweep;
}

std::vector<double> sweepTimes(const Chunk& master) {
    std::vector<double> out;
    const Chunk* ph = master.chunk("ph");
    if (!ph) return out;
    for (const Chunk* s : ph->chunks("sap"))
        for (const Chunk* c : {s->path({"Asap", "CENT"}), s->path({"Asap", "ENVE"}), s->path({"cs", "Acro", "SHAP"})})
            for (double t : readKeys(c).times) out.push_back(t);
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

Sweep readSweep(const Chunk& master, double time) {
    Sweep sweep = readSweep(master);
    size_t index = 0;
    for (const Chunk* s : master.chunk("ph")->chunks("sap")) {
        Sweep::Point& p = sweep.points[index++];
        auto numbers = [&](const Chunk* c, size_t count) {
            Keys k = readKeys(c);
            std::vector<double> v;
            if (k.times.empty()) return v;
            auto [i, f] = k.at(time);
            v = parseNumbers(k.values[i]->value);
            if (f > 0) {
                auto w = parseNumbers(k.values[i + 1]->value);
                for (size_t n = 0; n < std::min(v.size(), w.size()); ++n) v[n] = v[n] * (1 - f) + w[n] * f;
            }
            if (v.size() < count) v.clear();
            return v;
        };
        if (auto v = numbers(s->path({"Asap", "CENT"}), 9); !v.empty())
            p.previous = {v[0], v[1], v[2]}, p.at = {v[3], v[4], v[5]}, p.next = {v[6], v[7], v[8]};
        if (auto v = numbers(s->path({"Asap", "ENVE"}), 24); !v.empty()) {
            Sweep::Envelope* envelopes[] = {&p.top, &p.bottom, &p.left, &p.right};
            for (int e = 0; e < 4; ++e) {
                const double* q = &v[e * 6];
                envelopes[e]->previous = {q[0], q[1]}, envelopes[e]->value = q[2], envelopes[e]->next = {q[4], q[5]};
            }
        }
        if (Keys k = readKeys(s->path({"cs", "Acro", "SHAP"})); !k.times.empty()) {
            auto [i, f] = k.at(time);
            Sweep::Section a, b;
            readSection(*k.values[i], a);
            if (f > 0) readSection(*k.values[i + 1], b), blend(a, b, f);
            if (!a.empty()) p.section = std::move(a);
        }
    }
    return sweep;
}

Mesh tessellate(const Sweep& sweep, const Detail& detail) {
    const auto& pts = sweep.points;
    if (pts.size() < 2) throw std::runtime_error("free form with a single point");
    std::vector<SampledSection> sections;
    bool several = false;
    for (auto& p : pts) {
        SampledSection s = sampleSection(p.section, detail.sectionSteps);
        if (s.empty()) {
            sections.push_back(sections.empty() ? SampledSection{} : sections.back());
        } else {
            several = several || !sections.empty();
            if (!sections.empty() && sections.back().empty())
                std::fill(sections.begin(), sections.end(), s);   // points before the first section
            sections.push_back(std::move(s));
        }
    }
    if (sections.empty() || sections[0].empty()) throw std::runtime_error("free form without a cross-section");
    if (several) unify(sections);

    // The path, with its length measured finely.
    constexpr int kFine = 256;
    std::vector<V3> path;
    std::vector<double> distance;
    std::vector<double> bounds{0};
    double total = 0;
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        V3 h1 = handle(pts[i].next, pts[i].at), h2 = handle(pts[i + 1].previous, pts[i + 1].at);
        bool line = length(h1 - pts[i].at) < 1e-6 && length(h2 - pts[i + 1].at) < 1e-6;
        for (int k = path.empty() ? 0 : 1; k <= kFine; ++k) {
            double t = double(k) / kFine;
            V3 p = line ? lerp(pts[i].at, pts[i + 1].at, t) : bezier(pts[i].at, h1, h2, pts[i + 1].at, t);
            if (!path.empty()) total += length(p - path.back());
            path.push_back(p);
            distance.push_back(total);
        }
        bounds.push_back(total);
    }
    if (total <= 0) throw std::runtime_error("free form without a length");
    bool closedPath = pts.size() > 2 && length(pts.front().at - pts.back().at) < 1e-3;
    auto onPath = [&](double p) {
        size_t j = std::upper_bound(distance.begin(), distance.end(), p) - distance.begin();
        j = std::clamp<size_t>(j, 1, path.size() - 1);
        double span = distance[j] - distance[j - 1];
        double f = span > 0 ? std::clamp((p - distance[j - 1]) / span, 0.0, 1.0) : 0;
        size_t a = j - 1, b = j;
        while (length(path[b] - path[a]) < 1e-12 && (a > 0 || b + 1 < path.size())) {
            if (a > 0) --a;
            if (b + 1 < path.size()) ++b;
        }
        return std::pair(lerp(path[j - 1], path[j], f), normalized(path[b] - path[a]));
    };

    std::vector<Ring> rings;
    V3 previousTangent;
    std::vector<size_t> sizes;
    for (auto& l : sections[0]) sizes.push_back(l.points.size());
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        double p0 = bounds[i], p1 = bounds[i + 1];
        struct Curve {
            V2 a, b, c, d;
            bool line;
            V2 at(double t) const { return line ? a * (1 - t) + d * t : bezier(a, b, c, d, t); }
        };
        auto curve = [&](Sweep::Envelope Sweep::Point::*e) {
            const auto &a = pts[i].*e, &b = pts[i + 1].*e;
            Curve c{{p0, a.value}, {p0 + a.next.y, a.next.x}, {p1 - b.previous.y, b.previous.x}, {p1, b.value}, false};
            c.line = length(c.b - c.a) < 1e-3 && length(c.c - c.d) < 1e-3;
            return c;
        };
        Curve t = curve(&Sweep::Point::top), b = curve(&Sweep::Point::bottom), l = curve(&Sweep::Point::left),
              r = curve(&Sweep::Point::right);
        auto scaleAt = [&](const Curve& c, double p) {
            if (c.line) return p1 > p0 ? c.a.y + (c.d.y - c.a.y) * (p - p0) / (p1 - p0) : c.a.y;
            double lo = 0, hi = 1;
            for (int k = 0; k < 40; ++k) {
                double m = (lo + hi) / 2;
                (c.at(m).x < p ? lo : hi) = m;
            }
            return c.at((lo + hi) / 2).y;
        };
        const Curve* lead = &t;     // the envelope whose parameter places the rings
        for (const Curve* c : {&b, &l, &r})
            if (lead->line && !c->line) lead = c;
        for (int k = rings.empty() ? 0 : 1; k <= detail.pathSteps; ++k) {
            double f = double(k) / detail.pathSteps;
            Ring ring;
            ring.position = std::clamp(lead->at(f).x, p0, p1);
            ring.v = p0 + f * (p1 - p0);
            auto [centre, tangent] = onPath(ring.position);
            // A path that steps back on itself keeps its frame.
            if (!rings.empty() && dot(tangent, previousTangent) < 0) tangent = -tangent;
            previousTangent = tangent;
            V3 ax = V3{1, 0, 0} - tangent * tangent.x;
            ax = length(ax) > 1e-6 ? normalized(ax) : V3{0, 0, 1};
            V3 ay = cross(ax, tangent);
            double st = scaleAt(t, ring.position), sb = scaleAt(b, ring.position), sl = scaleAt(l, ring.position),
                   sr = scaleAt(r, ring.position);
            double blend = p1 > p0 ? (ring.position - p0) / (p1 - p0) : 0;
            const auto &s0 = sections[i], &s1 = sections[i + 1];
            for (size_t j = 0; j < s0.size(); ++j)
                for (size_t n = 0; n < s0[j].points.size(); ++n) {
                    V2 q = s0[j].points[n] * (1 - blend) + s1[j].points[n] * blend;
                    double x = -q.x * (q.x < 0 ? sl : sr), y = q.y * (q.y > 0 ? st : sb);
                    ring.points.push_back(centre + ax * x + ay * y);
                    ring.u.push_back(s0[j].u[n] * (1 - blend) + s1[j].u[n] * blend);
                }
            rings.push_back(std::move(ring));
        }
    }
    if (closedPath) rings.back().points = rings.front().points;

    // Leave out rings and points that their neighbours reproduce.
    V3 lo{1e300, 1e300, 1e300}, hi = -lo;
    for (auto& r : rings)
        for (V3 p : r.points)
            for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], p[k]), hi[k] = std::max(hi[k], p[k]);
    double tolerance = detail.tolerance * length(hi - lo), uTolerance = 1e-3;
    auto keep = [](size_t count, auto fits) {
        std::vector<size_t> kept{0};
        for (size_t a = 0; a + 1 < count;) {
            size_t b = a + 1;
            while (b + 1 < count && fits(a, b + 1)) ++b;
            kept.push_back(a = b);
        }
        return kept;
    };
    auto keptRings = keep(rings.size(), [&](size_t a, size_t b) {
        double span = rings[b].v - rings[a].v;
        for (size_t m = a + 1; m < b; ++m) {
            double f = span > 0 ? (rings[m].v - rings[a].v) / span : 0;
            for (size_t n = 0; n < rings[a].points.size(); ++n)
                if (length(lerp(rings[a].points[n], rings[b].points[n], f) - rings[m].points[n]) > tolerance)
                    return false;
        }
        return true;
    });

    Mesh mesh;
    mesh.extent = {sections[0][0].perimeter, total};
    mesh.periodicU = true;
    mesh.periodicV = closedPath;
    size_t first = 0;
    for (size_t j = 0; j < sizes.size(); ++j) {
        size_t n = sizes[j];
        auto point = [&](size_t r, size_t k) { return rings[r].points[first + k % n]; };
        auto u = [&](size_t r, size_t k) { return k == n ? 1.0 : rings[r].u[first + k]; };
        auto kept = keep(n + 1, [&](size_t a, size_t b) {
            for (size_t r : keptRings)
                for (size_t m = a + 1; m < b; ++m) {
                    V3 d = point(r, b) - point(r, a);
                    double l2 = dot(d, d), f = l2 > 0 ? dot(point(r, m) - point(r, a), d) / l2 : 0;
                    if (length(point(r, a) + d * f - point(r, m)) > tolerance ||
                        std::abs(u(r, a) + (u(r, b) - u(r, a)) * f - u(r, m)) > uTolerance)
                        return false;
                }
            return true;
        });
        if (j > 0 && mesh.parts.size() <= j) mesh.parts.push_back({false});
        uint32_t base = uint32_t(mesh.vertices.size()), width = uint32_t(kept.size());
        for (size_t r : keptRings)
            for (size_t k : kept)
                mesh.add({point(r, k), {}, {rings[r].v / total, u(r, k)}, {u(r, k) * mesh.extent.x, rings[r].v}});
        for (uint32_t r = 0; r + 1 < keptRings.size(); ++r)
            for (uint32_t k = 0; k + 1 < width; ++k) {
                uint32_t a = base + r * width + k, b = a + 1, c = a + width, d = c + 1;
                mesh.addTriangle(a, b, c, int(j)), mesh.addTriangle(b, d, c, int(j));
            }
        first += n;
    }

    bool filled = pts.front().filled || pts.back().filled;
    if (filled && !closedPath) {
        for (int end = 0; end < 2; ++end) {
            const Ring& ring = end ? rings.back() : rings.front();
            const auto& section = end ? sections.back() : sections.front();
            std::vector<std::vector<V2>> loops;
            V2 a{1e300, 1e300}, b{-1e300, -1e300};
            for (auto& l : section) {
                loops.push_back(l.points);
                for (V2 p : l.points) a = {std::min(a.x, p.x), std::min(a.y, p.y)}, b = {std::max(b.x, p.x), std::max(b.y, p.y)};
            }
            int part = int(mesh.parts.size());
            mesh.parts.push_back({false});
            uint32_t base = uint32_t(mesh.vertices.size());
            size_t k = 0;
            for (auto& l : loops)
                for (V2 p : l) {
                    V2 image{(p.x - a.x) / std::max(b.x - a.x, 1e-9), (p.y - a.y) / std::max(b.y - a.y, 1e-9)};
                    mesh.add({ring.points[k++], {}, image, {image.y, image.x}});
                }
            for (auto t : triangulate(loops)) mesh.addTriangle(base + t[0], base + t[1], base + t[2], part);
        }
    }
    orientConsistently(mesh);
    mesh.closed = filled || closedPath;
    computeNormals(mesh, 45);
    return mesh;
}

Mesh freeForm(const Chunk& master, const Detail& detail) { return tessellate(readSweep(master), detail); }

}  // namespace rd4
