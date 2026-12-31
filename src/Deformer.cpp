#include "Deformer.hpp"

#include <functional>
#include <map>

namespace rd4 {
namespace {

struct Box {
    V3 low, high;
};

Box box(const Chunk& c, const Mesh& m) {
    auto lo = c.numbers("'min"), hi = c.numbers("'max");
    if (lo && hi && lo->size() >= 3 && hi->size() >= 3) return {{(*lo)[0], (*lo)[1], (*lo)[2]}, {(*hi)[0], (*hi)[1], (*hi)[2]}};
    Box b{{1e300, 1e300, 1e300}, {-1e300, -1e300, -1e300}};
    for (auto& v : m.vertices)
        for (int i = 0; i < 3; ++i)
            b.low[i] = std::min(b.low[i], v.position[i]), b.high[i] = std::max(b.high[i], v.position[i]);
    return b;
}

int axisOf(int code) { return code == 0x58415849 ? 0 : code == 0x59415849 ? 1 : 2; }

double random(int seed) {
    double v = std::sin(seed * 12.9898 + 4.1414) * 43758.5453;
    return v - std::floor(v);
}

}  // namespace

bool deform(Mesh& m, const Chunk* defo) {
    if (!defo) return false;
    bool changed = false;
    if (const Chunk* t = defo->chunk("twis"); t && t->number("twis", 0) != 0) {
        Box b = box(*t, m);
        int axis = axisOf(t->integer("axis", 0x5A415849));
        double range = std::max(b.high[axis] - b.low[axis], 1e-9);
        double total = t->number("twis", 0) * kPi / 180, start = t->number("star", 0);
        double size = std::max(t->number("size", 1), 1e-6);
        V3 centre = (b.low + b.high) * 0.5;
        subdivide(m, range / std::max(16.0, std::abs(total) * 8));
        for (auto& v : m.vertices) {
            double f = std::clamp(((v.position[axis] - b.low[axis]) / range - start) / size, 0.0, 1.0);
            v.position = M3::axisRotation(axis, total * f) * (v.position - centre) + centre;
        }
        changed = true;
    }
    if (const Chunk* w = defo->chunk("wave"); w && w->number("ampl", 0) != 0) {
        // The cross-section swells and shrinks along an axis.
        Box b = box(*w, m);
        int axis = std::clamp(w->integer("orie", 3), 1, 3) - 1;
        double range = std::max(b.high[axis] - b.low[axis], 1e-9);
        double amplitude = w->number("ampl", 0), frequency = w->number("freq", 1), phase = w->number("phas", 0);
        V3 centre = (b.low + b.high) * 0.5;
        subdivide(m, range / std::max(16.0, frequency * 16));
        for (auto& v : m.vertices) {
            double f = (v.position[axis] - b.low[axis]) / range;
            double s = 1 + amplitude * std::sin(2 * kPi * (f * frequency + phase));
            for (int i = 0; i < 3; ++i)
                if (i != axis) v.position[i] = centre[i] + (v.position[i] - centre[i]) * s;
        }
        changed = true;
    }
    if (changed) computeNormals(m, 40);
    return changed;
}

bool isExplosion(const Chunk* defo) { return defo && defo->chunk("nexp"); }

V3 Explosion::position(const Piece& p, double progress) const {
    double t = flown(p, progress), way = damping > 1e-6 ? (1 - std::exp(-damping * t)) / damping : t;
    return p.centre + p.velocity * way + V3{0, 0, -fall * t * t};
}

Explosion explode(const Mesh& m, const Chunk& defo) {
    const Chunk& e = *defo.chunk("nexp");
    Box b = box(e, m);
    V3 size = b.high - b.low, centre = (b.low + b.high) * 0.5;
    double diagonal = length(size);
    auto pair = [&](const char* tag, V2 fallback) {
        auto v = e.numbers(tag);
        return v && v->size() >= 2 ? V2{(*v)[0], (*v)[1]} : fallback;
    };
    V2 cell = pair("size", {0.25, 0.25}), momentum = pair("mome", {0.3, 0.6}), spin = pair("angm", {0, 0.4});
    double edge = std::max(cell.x, 0.05) * std::max({size.x, size.y, size.z});
    Mesh fine = m;
    subdivide(fine, edge / 2);
    std::map<std::array<int, 3>, std::vector<uint32_t>> cells;
    for (uint32_t t = 0; t < fine.triangles.size(); ++t) {
        V3 c;
        for (uint32_t v : fine.triangles[t]) c += fine.vertices[v].position * (1.0 / 3);
        std::array<int, 3> key{};
        for (int i = 0; i < 3; ++i) key[i] = int(std::floor((c[i] - centre[i]) / edge + 0.5));
        cells[key].push_back(t);
    }
    Explosion out;
    // How strongly the settings act was fitted to the one explosion among the original scenes.
    out.fall = e.number("grav", 0) * diagonal * 4.5;
    out.damping = e.number("damp", 0) * 35;
    double stagger = e.number("stmr", 0);
    bool down = e.integer("topd", 0) == 1;
    int seed = 1;
    for (auto& [key, triangles] : cells) {
        Piece p;
        p.mesh.parts = fine.parts;
        p.mesh.extent = fine.extent, p.mesh.periodicU = fine.periodicU, p.mesh.periodicV = fine.periodicV;
        p.mesh.closed = false;
        std::map<uint32_t, uint32_t> index;
        for (uint32_t t : triangles) {
            uint32_t v[3];
            for (int k = 0; k < 3; ++k) {
                uint32_t from = fine.triangles[t][k];
                auto [it, fresh] = index.emplace(from, uint32_t(p.mesh.vertices.size()));
                if (fresh) p.mesh.vertices.push_back(fine.vertices[from]), p.centre += fine.vertices[from].position;
                v[k] = it->second;
            }
            p.mesh.addTriangle(v[0], v[1], v[2], fine.triangleParts[t]);
        }
        p.centre = p.centre * (1.0 / double(p.mesh.vertices.size()));
        for (auto& v : p.mesh.vertices) v.position = v.position - p.centre;
        auto between = [&](V2 range) { return range.x + (range.y - range.x) * random(seed++); };
        p.velocity = normalized(p.centre - centre, {0, 0, 1}) * (between(momentum) * diagonal * 3);
        p.axis = normalized(V3{random(seed++) - 0.5, random(seed++) - 0.5, random(seed++) - 0.5});
        p.turn = between(spin) * 2 * kPi;
        double depth = (b.high.z - p.centre.z) / std::max(size.z, 1e-9);
        p.start = stagger * (down ? 0.11 + 0.33 * depth : 0.44 * random(seed++));
        out.pieces.push_back(std::move(p));
    }
    return out;
}

}  // namespace rd4
