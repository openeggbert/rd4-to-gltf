#include "MaxScene.hpp"

#include <functional>
#include <stdexcept>

namespace rd4::max {
namespace {

enum : uint32_t { kBezierFloat = 0x2007, kBezierPosition = 0x2008, kBezierScale = 0x2010, kBezierPoint3 = 0x2011,
                  kTcbRotation = 0x442313, kPrs = 0x2005, kLookAt = 0x2006 };

// The keys of a controller: records of a fixed size, by time.
struct Keys {
    Bytes bytes;
    size_t size = 0;
    size_t count() const { return size ? bytes.size / size : 0; }
    double time(size_t i) const { return bytes.get<int32_t>(i * size); }
    uint32_t flags(size_t i) const { return bytes.get<uint32_t>(i * size + 4); }
    float value(size_t i, size_t n) const { return bytes.get<float>(i * size + 8 + 4 * n); }
};

Keys keysOf(const Object& c) {
    auto get = [&](uint16_t type, size_t size) -> Keys {
        const Chunk* k = c.child(type);
        return k && k->bytes.size >= size ? Keys{k->bytes, size} : Keys{};
    };
    for (auto [type, size] : {std::pair<uint16_t, size_t>{0x2516, 20}, {0x2522, 92}, {0x2524, 56}, {0x2525, 28}})
        if (Keys k = get(type, size); k.count()) return k;
    return {};
}

// The keys around a time and how far it is between them.
struct Place {
    size_t a = 0, b = 0;
    double f = 0, span = 0;
};
Place locate(const Keys& k, double t) {
    size_t n = k.count(), i = 0;
    if (t <= k.time(0)) return {};
    if (t >= k.time(n - 1)) return {n - 1, n - 1, 0, 0};
    while (i + 2 < n && t >= k.time(i + 1)) ++i;
    double span = k.time(i + 1) - k.time(i);
    return {i, i + 1, span > 0 ? (t - k.time(i)) / span : 0, span};
}

// One number of a Bezier controller. The tangents are slopes a tick, the incoming one reversed.
double bezierValue(const Keys& k, double t, size_t component, size_t components) {
    Place p = locate(k, t);
    double from = k.value(p.a, component);
    if (p.a == p.b) return from;
    double to = k.value(p.b, component);
    if ((k.flags(p.a) >> 10 & 7) == 2 || (k.flags(p.b) >> 7 & 7) == 2) return from;      // steps
    double out = k.value(p.a, 2 * components + component), in = k.value(p.b, components + component);
    return bezier(from, from + out * p.span / 3, to + in * p.span / 3, to, p.f);
}

Quat turned(double x, double y, double z, double w) { return normalized(Quat{w, -x, -y, -z}); }   // MAX turns the other way

double ease(double t, double from, double to) {
    double sum = from + to;
    if (sum <= 0) return t;
    if (sum > 1) from /= sum, to /= sum;
    double k = 1 / (2 - from - to);
    if (t < from) return k / from * t * t;
    if (t < 1 - to) return k * (2 * t - from);
    return 1 - k / to * (1 - t) * (1 - t);
}

Quat multiply(Quat a, Quat b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

// Slerp without taking the shorter way.
Quat slide(Quat a, Quat b, double f) {
    double d = std::clamp(dot(a, b), -1.0, 1.0), th = std::acos(d);
    if (std::sin(th) < 1e-6) return f < 0.5 ? a : b;
    double p = std::sin((1 - f) * th) / std::sin(th), q = std::sin(f * th) / std::sin(th);
    return {p * a.w + q * b.w, p * a.x + q * b.x, p * a.y + q * b.y, p * a.z + q * b.z};
}

}  // namespace

const Object* Controls::inner(const Object* c) const {
    for (int i = 0; c && c->id.a >> 8 == 0x4b4b10 && i < 8; ++i) c = file_.reference(*c, 0);
    return c;
}

double Controls::number(const Object* c, double t, double none) const {
    c = inner(c);
    if (!c) return none;
    if (Keys k = keysOf(*c); k.count() && (k.size == 20 || k.size == 28)) return bezierValue(k, t, 0, 1);
    const Chunk* fixed = c->child(0x2501);
    return fixed ? fixed->bytes.get<float>(0) : none;
}

V3 Controls::point(const Object* c, double t, V3 none) const {
    c = inner(c);
    if (!c) return none;
    if (Keys k = keysOf(*c); k.size == 56) return {bezierValue(k, t, 0, 3), bezierValue(k, t, 1, 3), bezierValue(k, t, 2, 3)};
    for (uint16_t type : {0x2503, 0x2501})
        if (const Chunk* f = c->child(type); f && f->bytes.size >= 12)
            return {f->bytes.get<float>(0), f->bytes.get<float>(4), f->bytes.get<float>(8)};
    return none;
}

Quat Controls::rotation(const Object* c, double t) const {
    c = inner(c);
    if (!c) return {};
    if (Keys k = keysOf(*c); k.size == 92) {
        auto quat = [&](size_t i, size_t at) { return turned(k.value(i, at), k.value(i, at + 1), k.value(i, at + 2), k.value(i, at + 3)); };
        Place p = locate(k, t);
        Quat a = quat(p.a, 0);
        if (p.a == p.b) return a;
        Quat b = quat(p.b, 0);
        double f = ease(p.f, k.value(p.a, 8), k.value(p.b, 7));
        // More than half a turn: along the axis that the key was turned about.
        if (double angle = k.value(p.b, 12); std::abs(angle) > kPi + 1e-3) {
            auto part = [&](double g) {
                double s = std::sin(-angle * g / 2);
                return Quat{std::cos(angle * g / 2), s * k.value(p.b, 9), s * k.value(p.b, 10), s * k.value(p.b, 11)};
            };
            bool before = std::abs(dot(multiply(part(1), a), b)) > std::abs(dot(multiply(a, part(1)), b));
            return normalized(before ? multiply(part(f), a) : multiply(a, part(f)));
        }
        Quat out = quat(p.a, 17), in = quat(p.b, 13);
        if (dot(a, b) < 0) b = -b;
        if (dot(a, out) < 0) out = -out;
        if (dot(b, in) < 0) in = -in;
        return normalized(slide(slide(a, b, f), slide(out, in, f), 2 * f * (1 - f)));
    }
    const Chunk* f = c->child(0x2504);
    return f ? turned(f->bytes.get<float>(0), f->bytes.get<float>(4), f->bytes.get<float>(8), f->bytes.get<float>(12)) : Quat{};
}

Stretch Controls::stretch(const Object* c, double) const {
    c = inner(c);
    const Chunk* f = c ? c->child(0x2505) : nullptr;
    if (!f || f->bytes.size < 28) return {};
    auto v = [&](size_t i) { return double(f->bytes.get<float>(4 * i)); };
    Stretch s{{v(0), v(1), v(2)}, turned(v(3), v(4), v(5), v(6))};
    if (std::abs(s.scale.x - s.scale.y) < 1e-6 * std::abs(s.scale.x) && std::abs(s.scale.x - s.scale.z) < 1e-6 * std::abs(s.scale.x))
        s.scale = {s.scale.x, s.scale.x, s.scale.x}, s.axes = {};
    return s;
}

void Controls::keyTimes(const Object* c, std::vector<double>& out) const {
    if (!c || c->id.super < 0x9000 || c->id.super > 0x90ff) return;
    if (c->id.a == kLookAt) {                         // its first reference is a node
        for (int slot : {1, 2, 3}) keyTimes(file_.reference(*c, slot), out);
        return;
    }
    Keys k = keysOf(*c);
    for (size_t i = 0; i < k.count(); ++i) out.push_back(k.time(i));
    for (auto& [slot, r] : c->references) keyTimes(file_.object(r), out);
}

// ---- parameters ----------------------------------------------------------------------------------

Parameters::Parameters(const Controls& controls, const Object* block) : controls_(&controls) {
    if (!block) return;
    int slot = 0;
    if (block->id.super == kParamBlock) {
        for (auto& p : block->chunk->children) {
            const Chunk* id = p.type == 2 ? p.child(3) : nullptr;
            if (!id) continue;
            Value v;
            for (auto& c : p.children) {
                if (c.type == 0x100) v.fixed.x = c.bytes.get<float>(0);
                else if (c.type == 0x101 || c.type == 0x104) v.fixed.x = c.bytes.get<int32_t>(0);
                else if (c.type == 0x102 || c.type == 0x103) v.fixed = {c.bytes.get<float>(0), c.bytes.get<float>(4), c.bytes.get<float>(8)};
                else if (c.type >> 8 == 2) v.control = controls.file().reference(*block, slot++);   // in order of their numbers
            }
            values_[id->bytes.get<int32_t>(0)] = v;
        }
    } else if (block->id.super == kParamBlock2) {
        for (auto& p : block->chunk->children) {
            if (p.type != 0xa || p.bytes.size < 15) continue;
            int type = p.bytes.get<uint16_t>(2);
            Value v;
            if (type & 0x800) continue;              // a table
            if (type == 1 || type == 4) v.fixed.x = p.bytes.get<int32_t>(11);
            else if (type == 2 || type == 3) v.fixed = {p.bytes.get<float>(11), p.bytes.get<float>(15), p.bytes.get<float>(19)};
            else if (type == 0 || (type >= 5 && type <= 7)) v.fixed.x = p.bytes.get<float>(11);
            else continue;
            values_[p.bytes.get<uint16_t>(0)] = v;
        }
    }
}

double Parameters::number(int id, double t, double none) const {
    auto it = values_.find(id);
    if (it == values_.end()) return none;
    return it->second.control ? controls_->number(it->second.control, t, none) : it->second.fixed.x;
}

V3 Parameters::colour(int id, double t, V3 none) const {
    auto it = values_.find(id);
    if (it == values_.end()) return none;
    return it->second.control ? controls_->point(it->second.control, t, none) : it->second.fixed;
}

void Parameters::keyTimes(std::vector<double>& out) const {
    for (auto& [id, v] : values_) controls_->keyTimes(v.control, out);
}

// ---- the scene -----------------------------------------------------------------------------------

Scene::Scene(std::vector<uint8_t> data) : file(std::move(data)), controls(file) {
    for (auto& c : file.config()) {
        if (c.type == 0x20b0) {
            auto number = [&](uint16_t type, double none) {
                const Chunk* k = c.child(type);
                return k ? double(k->bytes.get<int32_t>(0)) : none;
            };
            framesPerSecond = std::max(number(0x10, 30), 1.0);
            begin = number(0x50, 0), end = number(0x60, 0), now = number(0x70, 0);
        } else if (c.type == 0x20d0) {
            const Chunk *w = c.child(0x10), *h = c.child(0x20), *a = c.child(0x30);
            if (w && h && w->bytes.get<uint16_t>(0) && h->bytes.get<uint16_t>(0))
                width = w->bytes.get<uint16_t>(0), height = h->bytes.get<uint16_t>(0);
            if (a && a->bytes.get<float>(0) > 0.01f) pixelAspect = a->bytes.get<float>(0);
        }
    }
    for (auto& o : file.objects()) {
        if (o.id == ClassId{0xee448b23, 0, 0x1010}) {          // the render environment
            V3* next = &ambient;                               // two colours in this order, wherever their slots are
            for (auto& [slot, r] : o.references)
                if (auto* c = file.object(r); c && c->id.super == kPoint3Control && next) {
                    *next = controls.point(c, begin);
                    next = next == &ambient ? &background : nullptr;
                }
        }
        if (o.id != ClassId{1, 0, kNode}) continue;
        Node n;
        n.object = &o;
        if (auto* name = o.child(0x962)) n.name = name->text();
        n.control = file.reference(o, 0), n.geometry = file.reference(o, 1), n.material = file.reference(o, 3);
        if (auto* p = o.child(0x960)) n.flags = p->bytes.get<uint32_t>(4);
        auto floats = [&](uint16_t type, size_t count) {
            std::vector<double> v;
            if (auto* k = o.child(type); k && k->bytes.size >= 4 * count)
                for (size_t i = 0; i < count; ++i) v.push_back(k->bytes.get<float>(4 * i));
            return v;
        };
        auto p = floats(0x96a, 3), r = floats(0x96b, 4), s = floats(0x96c, 7);
        M3 turn, stretch;
        if (r.size()) turn = toMatrix(turned(r[0], r[1], r[2], r[3]));
        if (s.size()) stretch = Stretch{{s[0], s[1], s[2]}, turned(s[3], s[4], s[5], s[6])}.matrix();
        n.offset = {turn * stretch, p.size() ? V3{p[0], p[1], p[2]} : V3{}};
        index_[&o] = int(nodes.size());
        nodes.push_back(std::move(n));
    }
    for (int i = 0; i < int(nodes.size()); ++i) {
        const Chunk* p = nodes[size_t(i)].object->child(0x960);
        auto it = p ? index_.find(file.object(p->bytes.get<int32_t>(0))) : index_.end();
        if (it == index_.end() || it->second == i) continue;
        // A damaged file could run in circles.
        bool circle = false;
        for (int up = it->second; up >= 0 && !circle; up = nodes[size_t(up)].parent) circle = up == i;
        if (circle) continue;
        nodes[size_t(i)].parent = it->second;
        nodes[size_t(it->second)].children.push_back(i);
    }
}

Frame Scene::frame(const Node& n, double t) const {
    Frame f;
    if (!n.control) return f;
    const Object& c = *n.control;
    if (c.id.a == kPrs) {
        f.position = controls.point(file.reference(c, 0), t);
        f.rotation = controls.rotation(file.reference(c, 1), t);
        f.stretch = controls.stretch(file.reference(c, 2), t);
    } else if (c.id.a == kLookAt) {
        f.position = controls.point(file.reference(c, 1), t);
        f.stretch = controls.stretch(file.reference(c, 3), t);
        auto it = index_.find(file.reference(c, 0));
        if (it == index_.end()) return f;
        V3 target = world(nodes[size_t(it->second)], t).translation;
        if (n.parent >= 0) {                          // into the parent's frame
            Affine up = world(nodes[size_t(n.parent)], t);
            V3 a = up.linear.column(0), b = up.linear.column(1), d = up.linear.column(2), r = target - up.translation;
            double det = up.linear.det();
            if (std::abs(det) > 1e-30) target = V3{dot(r, cross(b, d)), dot(r, cross(d, a)), dot(r, cross(a, b))} * (1 / det);
        }
        V3 z = normalized(f.position - target);
        V3 x = cross(V3{0, 0, 1}, z);
        x = length(x) > 1e-6 ? normalized(x) : V3{1, 0, 0};
        double roll = controls.number(file.reference(c, 2), t);
        f.rotation = toQuat(M3::columns(x, cross(z, x), z) * M3::axisRotation(2, -roll));
    }
    return f;
}

Affine Scene::world(const Node& n, double t) const {
    Affine a = frame(n, t).affine();
    for (int up = n.parent; up >= 0; up = nodes[size_t(up)].parent) a = frame(nodes[size_t(up)], t).affine() * a;
    return a;
}

void Scene::keyTimes(const Node& n, std::vector<double>& out) const {
    controls.keyTimes(n.control, out);
    if (!n.control || n.control->id.a != kLookAt) return;
    auto it = index_.find(file.reference(*n.control, 0));
    if (it == index_.end()) return;
    for (int up = it->second; up >= 0; up = nodes[size_t(up)].parent) controls.keyTimes(nodes[size_t(up)].control, out);
    for (int up = n.parent; up >= 0; up = nodes[size_t(up)].parent) controls.keyTimes(nodes[size_t(up)].control, out);
}

// ---- materials -----------------------------------------------------------------------------------

Material readMaterial(const Scene& scene, const Object& m, double t) {
    const File& file = scene.file;
    Material r;
    if (auto* base = m.child(0x4000))
        if (auto* name = base->child(0x4001)) r.name = name->text();
    const Object* maps = file.reference(m, 1);
    const Object* first = file.reference(m, 0);
    if (first && first->id.super == kParamBlock) {                    // R1 and R2
        Parameters p(scene.controls, first);
        r.ambient = p.colour(0, t), r.diffuse = p.colour(1, t, r.diffuse), r.specular = p.colour(2, t, r.specular);
        r.glossiness = p.number(3, t, r.glossiness), r.strength = p.number(4, t, r.strength);
        r.glow = p.number(5, t), r.opacity = p.number(6, t, 1), r.soften = p.number(7, t);
        if (auto* f = m.child(0x5000)) r.twoSided = f->bytes.get<uint32_t>(0) & 0x2;
        if (auto* s = m.child(0x5004)) r.metal = s->bytes.get<uint32_t>(0) == 2, r.faceted = s->bytes.get<uint32_t>(0) == 0;
    } else {                                                           // R3: a shader and blocks
        const Object* shader = file.reference(m, 2);
        Parameters s(scene.controls, shader ? file.reference(*shader, 0) : nullptr);
        r.metal = shader && shader->id.a == 0x39;
        r.ambient = s.colour(0, t), r.diffuse = s.colour(1, t, r.diffuse), r.specular = s.colour(2, t, r.specular);
        if (s.integer(6)) r.glowColour = s.colour(8, t);
        else r.glow = s.number(7, t);
        r.strength = s.number(9, t, r.strength), r.glossiness = s.number(10, t, r.glossiness), r.soften = s.number(11, t, r.soften);
        Parameters look(scene.controls, file.reference(m, 3)), extended(scene.controls, file.reference(m, 4));
        r.twoSided = look.integer(2), r.faceted = look.integer(4);
        r.opacity = extended.number(1, t, 1);
    }
    if (maps) {
        // Two slots a map: a controller of its amount and the map itself.
        const Chunk* on = maps->child(0x5003);
        uint32_t enabled = on ? on->bytes.get<uint32_t>(0) : ~0u;
        for (int i = 0; i < Material::Slots; ++i) {
            const Object* texture = file.reference(*maps, 2 * i + 1);
            if (!texture || texture->id.super != kTexture || !(enabled >> i & 1)) continue;
            const Chunk* amount = maps->child(uint16_t(0x5100 + i));
            r.maps[i].texture = texture;
            r.maps[i].amount = scene.controls.number(file.reference(*maps, 2 * i), t, amount ? amount->bytes.get<float>(0) : 1);
        }
    }
    return r;
}

}  // namespace rd4::max
