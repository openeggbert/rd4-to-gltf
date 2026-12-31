#include "MaxGeometry.hpp"

#include <stdexcept>

namespace rd4::max {
namespace {

enum : uint32_t { kTriMesh = 0x9, kEditableMesh = 0xe44f10b3, kBoolean = 0x387bb2bb, kBoolean2 = 0x51db4f2f,
                  kTargetObject = 0x1020, kNurbs = 0x76a11646 };
enum : uint32_t { kUvwMap = 0xf72b1, kBend = 0x10, kTessellate = 0xa3b26ff2, kExtrude = 0xa0, kLathe = 0xb0,
                  kBevel = 0x1017, kEditSpline = 0x60, kEditMesh = 0x50, kMeshSmooth = 0x32, kNoise = 0xf997b124 };

Body readMesh(const Chunk& mesh) {
    Body b;
    auto list = [&](uint16_t type, size_t each) {
        const Chunk* c = mesh.child(type);
        if (!c) return std::pair<Bytes, size_t>{};
        size_t n = std::min<size_t>(c->bytes.get<uint32_t>(0), c->bytes.size > 4 ? (c->bytes.size - 4) / each : 0);
        return std::pair<Bytes, size_t>{{c->bytes.data + 4, c->bytes.size - 4}, n};
    };
    auto point = [](const Bytes& v, size_t i) { return V3{v.get<float>(12 * i), v.get<float>(12 * i + 4), v.get<float>(12 * i + 8)}; };
    auto [points, pointCount] = list(0x914, 12);
    for (size_t i = 0; i < pointCount; ++i) b.points.push_back(point(points, i));
    auto [faces, faceCount] = list(0x912, 20);
    auto [places, placeCount] = list(0x916, 12);
    auto [corners, cornerCount] = list(0x918, 12);
    b.mapped = placeCount && cornerCount == faceCount;
    for (size_t i = 0; i < faceCount; ++i) {
        Body::Face f;
        bool good = true;
        for (size_t k = 0; k < 3; ++k) f.v[k] = faces.get<uint32_t>(20 * i + 4 * k), good = good && f.v[k] < pointCount;
        f.smoothing = faces.get<uint32_t>(20 * i + 12);
        f.material = uint16_t(faces.get<uint32_t>(20 * i + 16) >> 16);
        if (b.mapped)
            for (size_t k = 0; k < 3; ++k)
                if (uint32_t at = corners.get<uint32_t>(12 * i + 4 * k); at < placeCount) f.map[k] = point(places, at);
        if (good) b.faces.push_back(f);
    }
    return b;
}

void bend(Body& b, const Affine& to, double angle, double direction, int axis, double from, double upTo, bool region, V3 low, V3 high) {
    // The bend is about a horizontal axis with Z upwards; turn the wanted axis there.
    M3 turn = axis == 0 ? M3::axisRotation(1, -kPi / 2) : axis == 1 ? M3::axisRotation(0, kPi / 2) : M3{};
    Affine tm = Affine{M3::axisRotation(2, direction) * turn, {}} * to, back = inverse(tm);
    double length = region ? upTo - from : high[axis] - low[axis];
    if (std::abs(angle) < 1e-4 || std::abs(length) < 1e-4) return;
    double r = length / angle;
    auto curve = [&](V3 p) {
        double c = std::cos(kPi - p.z / r), s = std::sin(kPi - p.z / r);
        return V3{r * c + r - p.x * c, p.y, r * s - p.x * s};
    };
    // Beyond the region the shape goes on straight.
    auto beyond = [&](V3 p, double z) {
        V3 x = curve({1, 0, z}) - curve({0, 0, z}), up{-x.z, 0, x.x};
        return curve({0, 0, z}) + x * p.x + V3{0, 1, 0} * p.y + up * (p.z - z);
    };
    for (V3& point : b.points) {
        V3 p = tm * point;
        if (region && p.z < from) p = from == 0 ? p : beyond(p, from);
        else if (region && p.z > upTo) p = beyond(p, upTo);
        else p = curve(p);
        point = back * p;
    }
}

enum class Mapping { Planar, Cylindrical, Spherical, ShrinkWrap, Box, Face };

void mapCoordinates(Body& b, const Affine& to, Mapping kind, V3 tiles, const std::array<bool, 3>& flips, bool caps) {
    b.mapped = true;
    std::vector<V3> p;
    for (auto& v : b.points) p.push_back(to * v);
    M3 normals = inverse(to).linear.transposed();
    // Round mappings begin at -X; the front, -Y, is a quarter further.
    auto around = [](V3 q) { return 0.5 + std::atan2(q.y, q.x) / (2 * kPi); };
    for (auto& f : b.faces) {
        V3 n = normalized(normals * cross(b.points[f.v[1]] - b.points[f.v[0]], b.points[f.v[2]] - b.points[f.v[0]]));
        bool turned = false;
        std::array<bool, 3> axis{};
        for (size_t k = 0; k < 3; ++k) {
            V3 q = p[f.v[k]], m;
            switch (kind) {
            case Mapping::Planar:
                m = {q.x + 0.5, q.y + 0.5, q.z};
                break;
            case Mapping::Cylindrical:
                m = {around(q), q.z + 0.5, std::hypot(q.x, q.y)};
                turned = true;
                if (caps && std::abs(n.z) > std::sqrt(0.5)) m = {n.z > 0 ? q.x + 0.5 : 0.5 - q.x, q.y + 0.5, q.z}, turned = false;
                break;
            case Mapping::Spherical:
                m = {around(q), 0.5 + std::atan2(q.z, std::hypot(q.x, q.y)) / kPi, length(q)};
                turned = true;
                axis[k] = std::hypot(q.x, q.y) < 1e-5 * length(q);
                break;
            case Mapping::ShrinkWrap: {
                double a = std::atan2(q.y, q.x), d = 0.5 - std::atan2(q.z, std::hypot(q.x, q.y)) / kPi;
                m = {0.5 + d / 2 * std::cos(a), 0.5 + d / 2 * std::sin(a), length(q)};
                break;
            }
            case Mapping::Box: {
                double x = std::abs(n.x), y = std::abs(n.y), z = std::abs(n.z);
                if (z >= x && z >= y) m = {n.z > 0 ? q.x + 0.5 : 0.5 - q.x, q.y + 0.5, q.z};
                else if (y >= x) m = {n.y < 0 ? q.x + 0.5 : 0.5 - q.x, q.z + 0.5, q.y};
                else m = {n.x > 0 ? q.y + 0.5 : 0.5 - q.y, q.z + 0.5, q.x};
                break;
            }
            case Mapping::Face:
                m = {k == 1 || k == 2 ? 1.0 : 0.0, k == 2 ? 1.0 : 0.0, 0};
                break;
            }
            f.map[k] = m;
        }
        if (turned) {                  // faces over the seam, and the ones at the poles
            double lowest = 2, highest = -1;
            for (size_t k = 0; k < 3; ++k)
                if (!axis[k]) lowest = std::min(lowest, f.map[k].x), highest = std::max(highest, f.map[k].x);
            if (highest - lowest > 0.5)
                for (size_t k = 0; k < 3; ++k)
                    if (!axis[k] && f.map[k].x < 0.5) f.map[k].x += 1;
            for (size_t k = 0; k < 3; ++k)
                if (axis[k]) {
                    double sum = 0;
                    int others = 0;
                    for (size_t i = 0; i < 3; ++i)
                        if (!axis[i]) sum += f.map[i].x, ++others;
                    f.map[k].x = others ? sum / others : 0.5;
                }
        }
        for (V3& m : f.map)
            for (int i = 0; i < 3; ++i) m[i] = (flips[size_t(i)] ? 1 - m[i] : m[i]) * tiles[i];
    }
}

// Loop's subdivision, in place of MAX's own scheme. "Strength" is how far the points move from
// the flat faces to it.
void smoothen(Body& b, double strength) {
    using Edge = std::pair<uint32_t, uint32_t>;
    auto edge = [](uint32_t p, uint32_t q) { return p < q ? Edge{p, q} : Edge{q, p}; };
    std::map<Edge, std::vector<uint32_t>> opposite;
    for (auto& f : b.faces)
        for (size_t k = 0; k < 3; ++k) opposite[edge(f.v[k], f.v[(k + 1) % 3])].push_back(f.v[(k + 2) % 3]);
    std::vector<V3> sums(b.points.size()), borders(b.points.size());
    std::vector<int> count(b.points.size()), border(b.points.size());
    std::map<Edge, uint32_t> middle;
    std::vector<V3> points = b.points;
    for (auto& [e, across] : opposite) {
        V3 p = b.points[e.first], q = b.points[e.second];
        sums[e.first] += q, sums[e.second] += p, ++count[e.first], ++count[e.second];
        if (across.size() == 1) borders[e.first] += q, borders[e.second] += p, ++border[e.first], ++border[e.second];
        V3 m = (p + q) * 0.5;
        if (across.size() == 2) m = (p + q) * 0.375 + (b.points[across[0]] + b.points[across[1]]) * 0.125;
        middle[e] = uint32_t(points.size());
        points.push_back(lerp((p + q) * 0.5, m, strength));
    }
    for (size_t i = 0; i < b.points.size(); ++i) {
        if (border[i] == 2) points[i] = b.points[i] * 0.75 + borders[i] * 0.125;
        else if (border[i] == 0 && count[i] >= 3) {
            double n = count[i], beta = n == 3 ? 3.0 / 16 : 3 / (8 * n);
            points[i] = b.points[i] * (1 - n * beta) + sums[i] * beta;
        }
    }
    for (size_t i = 0; i < b.points.size(); ++i) points[i] = lerp(b.points[i], points[i], strength);
    std::vector<Body::Face> faces;
    for (auto& f : b.faces) {
        uint32_t m[3];
        V3 w[3];
        for (size_t k = 0; k < 3; ++k) m[k] = middle[edge(f.v[k], f.v[(k + 1) % 3])], w[k] = lerp(f.map[k], f.map[(k + 1) % 3], 0.5);
        for (size_t k = 0; k < 3; ++k) {
            Body::Face g = f;
            g.v = {f.v[k], m[k], m[(k + 2) % 3]}, g.map = {f.map[k], w[k], w[(k + 2) % 3]};
            faces.push_back(g);
        }
        Body::Face g = f;
        g.v = {m[0], m[1], m[2]}, g.map = {w[0], w[1], w[2]};
        faces.push_back(g);
    }
    for (auto& f : faces) f.smoothing = 1;       // the result is smooth all over
    b.points = std::move(points), b.faces = std::move(faces);
}

}  // namespace

namespace {

uint32_t hashed(uint32_t v) {
    v = (v ^ v >> 16) * 0x45d9f3b, v = (v ^ v >> 16) * 0x45d9f3b;
    return v ^ v >> 16;
}
}  // namespace

// Perlin's noise. MAX's own table of gradients is not known, so its bumps lie elsewhere.
double noise(V3 p) {
    auto fade = [](double t) { return t * t * (3 - 2 * t); };
    int x = int(std::floor(p.x)), y = int(std::floor(p.y)), z = int(std::floor(p.z));
    double fx = p.x - x, fy = p.y - y, fz = p.z - z, sum = 0;
    for (int i = 0; i < 8; ++i) {
        int dx = i & 1, dy = i >> 1 & 1, dz = i >> 2;
        uint32_t h = hashed(uint32_t(x + dx) * 73856093u ^ uint32_t(y + dy) * 19349663u ^ uint32_t(z + dz) * 83492791u);
        V3 g = normalized(V3{double(h & 1023) - 511.5, double(h >> 10 & 1023) - 511.5, double(h >> 20 & 1023) - 511.5});
        double weight = (dx ? fade(fx) : 1 - fade(fx)) * (dy ? fade(fy) : 1 - fade(fy)) * (dz ? fade(fz) : 1 - fade(fz));
        sum += weight * dot(g, V3{fx - dx, fy - dy, fz - dz});
    }
    return 1.5 * sum;
}

Affine inverse(const Affine& a) {
    double d = a.linear.det();
    if (std::abs(d) < 1e-60) return {};
    V3 p = a.linear.column(0), q = a.linear.column(1), r = a.linear.column(2);
    M3 m = M3::columns(cross(q, r) * (1 / d), cross(r, p) * (1 / d), cross(p, q) * (1 / d)).transposed();
    return {m, m * -a.translation};
}

double Body::signedVolume() const {
    double v = 0;
    for (auto& f : faces) v += dot(points[f.v[0]], cross(points[f.v[1]], points[f.v[2]]));
    return v / 6;
}

void Body::flip() {
    for (auto& f : faces) {
        std::swap(f.v[1], f.v[2]), std::swap(f.map[1], f.map[2]), std::swap(f.normal[1], f.normal[2]);
        for (V3& n : f.normal) n = -n;
    }
}

void Body::append(const Body& other, const Affine& place) {
    uint32_t first = uint32_t(points.size());
    bool mirrored = place.linear.det() < 0;
    Affine back = rd4::max::inverse(place);
    for (auto& p : other.points) points.push_back(place * p);
    for (auto f : other.faces) {
        for (auto& v : f.v) v += first;
        if (f.cut())
            for (V3& n : f.normal) {
                V3 turned;
                for (int i = 0; i < 3; ++i) {
                    V3 axis;
                    axis[i] = 1;
                    turned[i] = dot(back.linear * axis, n);
                }
                n = normalized(turned);
            }
        if (mirrored) std::swap(f.v[1], f.v[2]), std::swap(f.map[1], f.map[2]), std::swap(f.normal[1], f.normal[2]);
        faces.push_back(f);
    }
    mapped = mapped || other.mapped;
}

Normals smoothNormals(const Body& b) {
    Normals s;
    // At each point the faces that are linked by common smoothing bits share a normal.
    std::vector<std::vector<uint32_t>> around(b.points.size());
    for (uint32_t f = 0; f < b.faces.size(); ++f)
        for (uint32_t k = 0; k < 3; ++k) around[b.faces[f].v[k]].push_back(f * 3 + k);
    s.of.resize(b.faces.size());
    for (auto& corners : around) {
        size_t begin = s.normals.size();
        std::vector<std::pair<uint32_t, uint32_t>> groups;   // bits, normal
        std::vector<uint32_t> cut;                            // normals from before a cut
        for (uint32_t c : corners) {
            auto& face = b.faces[c / 3];
            uint32_t id = uint32_t(s.normals.size());
            if (face.cut()) {
                V3 own = face.normal[c % 3];
                auto it = std::find_if(cut.begin(), cut.end(), [&](uint32_t i) { return dot(s.normals[i], own) > 1 - 1e-6; });
                if (it != cut.end()) id = *it;
                else s.normals.push_back(own), cut.push_back(id);
                s.of[c / 3][c % 3] = id;
                continue;
            }
            uint32_t bits = face.smoothing;
            bool found = false;
            for (auto& g : groups)
                if (g.first & bits) {
                    if (!found) id = g.second, found = true, g.first |= bits;
                    else {                                    // the corner links two groups
                        for (uint32_t d : corners)
                            if (s.of[d / 3][d % 3] == g.second && d < c) s.of[d / 3][d % 3] = id;
                        for (auto& e : groups)
                            if (e.second == id) e.first |= g.first;
                        g.first = 0;
                    }
                }
            if (!found) groups.push_back({bits, id}), s.normals.push_back({});
            s.of[c / 3][c % 3] = id;
        }
        for (uint32_t c : corners) {
            auto& face = b.faces[c / 3];
            if (!face.cut())
                s.normals[s.of[c / 3][c % 3]] += cross(b.points[face.v[1]] - b.points[face.v[0]], b.points[face.v[2]] - b.points[face.v[0]]);
        }
        for (size_t i = begin; i < s.normals.size(); ++i) s.normals[i] = normalized(s.normals[i]);
    }
    return s;
}

Affine Geometry::transform(const Object* control, double t) const {
    if (!control || control->id.super != kMatrixControl) return {};
    auto& c = scene_.controls;
    Frame f{c.point(c.file().reference(*control, 0), t), c.rotation(c.file().reference(*control, 1), t),
            c.stretch(c.file().reference(*control, 2), t)};
    return f.affine();
}

// From the object to the space that a modifier works in.
Affine Geometry::gizmo(const Object& m, const Context& context, double t, bool centre) const {
    Affine g = transform(scene_.file.reference(m, 0), t);
    if (centre) g = g * Affine{{}, scene_.controls.point(scene_.file.reference(m, 1), t)};
    return inverse(g) * context.frame;
}

bool Geometry::renders(const File& file, const Object& object) {
    const Object* o = &object;
    for (int depth = 0; o && depth < 100; ++depth) {
        if (!o->derived) return (o->id.super == kGeometry && o->id.a != kTargetObject) || false;
        bool solid = false;
        for (auto& [slot, r] : o->references)
            if (auto* m = file.object(r); m && m->id.super == kModifier && (m->id.a == kExtrude || m->id.a == kLathe || m->id.a == kBevel)) solid = true;
        if (solid) return true;
        o = o->references.empty() ? nullptr : file.object(o->references.rbegin()->second);
    }
    return false;
}

void Geometry::keyTimes(const Object& o, std::vector<double>& out) const {
    std::function<void(const Object&, int)> walk = [&](const Object& at, int depth) {
        if (depth > 60 || at.id.super == kNode) return;
        if (at.id.super >= 0x9000 && at.id.super < 0x9100) return scene_.controls.keyTimes(&at, out);
        for (auto& [slot, r] : at.references)
            if (auto* next = scene_.file.object(r)) walk(*next, depth + 1);
    };
    walk(o, 0);
}

Body Geometry::evaluate(const Object& object, double t) const { return build(object, t).body; }

Body Geometry::boolean(const Object& o, double t) const {
    const File& file = scene_.file;
    const Object *a = file.reference(o, 0), *b = file.reference(o, 1);
    Body x, y;
    if (a) x.append(build(*a, t).body, transform(file.reference(o, 2), t));
    if (!b) return x;
    y.append(build(*b, t).body, transform(file.reference(o, 3), t));
    const Chunk* f = o.child(0x100);
    uint32_t flags = f ? f->bytes.get<uint32_t>(0) : 0;
    if (flags & 0x080) return combine(x, y, Operation::Intersection);
    if (flags & 0x100) return combine(x, y, Operation::Difference);
    if (flags & 0x200) return combine(y, x, Operation::Difference);
    x.append(y, {});                  // a union looks the same with the hidden parts, and keeps its faces whole
    return x;
}

Geometry::Shaped Geometry::build(const Object& o, double t) const {
    const File& file = scene_.file;
    Shaped s;
    if (o.derived) {
        if (o.references.empty()) return s;
        auto base = o.references.rbegin();
        const Object* inside = file.object(base->second);
        if (!inside || inside == &o) return s;
        s = build(*inside, t);
        std::vector<const Chunk*> contexts;
        for (auto& c : o.chunk->children)
            if (c.type == 0x2500) contexts.push_back(&c);
        for (int slot = base->first - 1; slot >= 0; --slot) {
            const Object* m = file.reference(o, slot);
            if (!m) continue;
            Context context;
            if (size_t(slot) < contexts.size()) {
                if (auto* f = contexts[size_t(slot)]->child(0x2510)) {
                    V3 rows[4];
                    for (int r = 0; r < 4; ++r)
                        for (int k = 0; k < 3; ++k) rows[r][k] = f->bytes.get<float>(size_t(4 * (3 * r + k)));
                    context.frame = {M3::columns(rows[0], rows[1], rows[2]), rows[3]};
                }
                context.data = contexts[size_t(slot)]->child(0x2512);
                if (auto* box = contexts[size_t(slot)]->child(0x2511))
                    for (int k = 0; k < 3; ++k)
                        context.low[k] = box->bytes.get<float>(size_t(4 * k)), context.high[k] = box->bytes.get<float>(size_t(12 + 4 * k));
            }
            modify(s, *m, context, t);
        }
        return s;
    }
    Parameters p(scene_.controls, file.reference(o, 0));
    if (o.id.super == kShape) {
        // The last two blocks are the shape's own and the one of the interpolation; R3 puts another before.
        std::vector<const Object*> blocks;
        for (auto& [slot, r] : o.references)
            if (auto* b = file.object(r); b && b->id.super == kParamBlock) blocks.push_back(b);
        size_t n = blocks.size();
        s.shape = readShape(o, Parameters(scene_.controls, n > 1 ? blocks[n - 2] : nullptr), Parameters(scene_.controls, n ? blocks[n - 1] : nullptr), t);
        if (!s.shape) warn_("the shape \"" + o.className + "\" is not supported");
        return s;
    }
    if (o.id.a == kTargetObject || o.id.super != kGeometry) return s;
    if (const Chunk* mesh = o.child(0x8fe)) s.body = readMesh(*mesh);
    else if (o.id.a == kBoolean || o.id.a == kBoolean2) s.body = boolean(o, t);
    else if (o.id.a == kNurbs) {
        s.body = nurbs(file, o);
        if (s.body.faces.empty()) warn_("the object type \"" + o.className + "\" is not supported");
    } else if (!primitive(o, p, t, s.body)) warn_("the object type \"" + o.className + "\" is not supported");
    return s;
}

void Geometry::modify(Shaped& s, const Object& m, const Context& context, double t) const {
    Parameters p(scene_.controls, nullptr);
    for (auto& [slot, r] : m.references)
        if (auto* o = scene_.file.object(r); o && (o->id.super == kParamBlock || o->id.super == kParamBlock2)) p = Parameters(scene_.controls, o);
    if (s.shape) {
        if (m.id.a == kEditSpline) {
            if (context.data && !editSpline(*s.shape, *context.data)) warn_("not all the edits of the modifier \"" + m.className + "\" are read");
            return;
        }
        if (m.id.a == kExtrude) s.body = extrude(*s.shape, p, t);
        else if (m.id.a == kBevel) s.body = bevel(*s.shape, p, t);
        else if (m.id.a == kLathe) s.body = lathe(*s.shape, p, gizmo(m, context, t, false), t);
        else return warn_("the modifier \"" + m.className + "\" of a shape is not supported");
        s.shape.reset();
        return;
    }
    Body& b = s.body;
    if (b.points.empty()) return;
    if (m.id.a != kUvwMap)
        for (auto& f : b.faces) f.normal = {};     // the shape changes
    switch (m.id.a) {
    case kBend:
        bend(b, gizmo(m, context, t, true), p.number(0, t) * kPi / 180, p.number(1, t) * kPi / 180, p.integer(2, 2), p.number(4, t),
             p.number(5, t), p.integer(3) != 0, context.low, context.high);
        break;
    case kUvwMap: {
        Affine to = gizmo(m, context, t, false);
        // Since the second release the box has its length, width and height; before, it is 2 wide and
        // only its scale differs.
        auto size = [&](int k) { double v = p.size() > 11 ? std::abs(p.number(k, t, 2)) : 2; return v > 1e-9 ? 1 / v : 1; };
        to = Affine{M3::columns({size(10), 0, 0}, {0, size(9), 0}, {0, 0, size(11)}), {}} * to;
        mapCoordinates(b, to, Mapping(std::clamp(p.integer(0), 0, 5)), {p.number(1, t, 1), p.number(2, t, 1), p.number(3, t, 1)},
                       {p.integer(4) != 0, p.integer(5) != 0, p.integer(6) != 0}, p.integer(7) != 0);
        break;
    }
    case kNoise: {
        double scale = p.number(1, t, 100) != 0 ? 1 / p.number(1, t, 100) : 0, phase = p.number(7, t) / kTicksPerSecond;
        warn_("the bumps of the modifier \"" + m.className + "\" are not at MAX's places");
        V3 strength = p.colour(8, t);
        phase += 17.3 * p.number(0, t);           // the seed
        Affine to = gizmo(m, context, t, true), back = inverse(to);
        for (V3& v : b.points) {
            V3 q = to * v, at = q * scale + V3{0.5, 0.5, 0.5};
            q += V3{noise({at.y, at.z, phase}), noise({at.x, at.z, phase + 31}), noise({at.x, at.y, phase + 57})} * strength;
            v = back * q;
        }
        break;
    }
    case kMeshSmooth:
        warn_("the modifier \"" + m.className + "\" is approximated");
        // The classic kinds round the corners by a strength; NURMS go all the way.
        if (b.faces.size() < 20000) smoothen(b, p.integer(9) == 2 ? 1 : std::clamp(2 * p.number(0, t, 0.5), 0.0, 1.0));
        break;
    case kEditMesh:
        if (context.data) warn_("the edits of the modifier \"" + m.className + "\" are not read");
        break;
    case kTessellate:                 // only more faces
        break;
    default:
        warn_("the modifier \"" + m.className + "\" is not supported");
    }
}

}  // namespace rd4::max
