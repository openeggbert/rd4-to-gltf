#include "Scene.hpp"

#include <algorithm>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <string>

namespace rd4 {
namespace {

constexpr int kXAXI = 0x58415849, kYAXI = 0x59415849, kZAXI = 0x5A415849;

int axisFromCode(int code, int fallback) {
    return code == kXAXI ? 0 : code == kYAXI ? 1 : code == kZAXI ? 2 : fallback;
}

// Ray Dream's linear tweener with easing: the speed rises over [0, a], is constant over [a, b]
// and falls over [b, 1].
double eased(double f, double a, double b) {
    double v = 2 / (1 + b - a);
    if (f <= a) return a > 0 ? v * f * f / (2 * a) : 0;
    if (f <= b) return v * (a / 2 + (f - a));
    if (b >= 1) return 1;
    double g = f - b;
    return v * (a / 2 + (b - a) + g - g * g / (2 * (1 - b)));
}

V3 vec(const Chunk* c, std::string_view tag, V3 fallback) {
    auto v = c ? c->numbers(tag) : std::nullopt;
    return v && v->size() >= 3 ? V3{(*v)[0], (*v)[1], (*v)[2]} : fallback;
}

std::optional<M3> matrix(const Chunk* c, std::string_view tag) {
    auto v = c ? c->numbers(tag) : std::nullopt;
    if (!v || v->size() < 9) return std::nullopt;
    M3 m;
    for (int i = 0; i < 9; ++i) m.m[i / 3][i % 3] = (*v)[i];
    return m;
}

M3 rotationFromKey(Quat q) { return toMatrix(q).transposed(); }

Joint readJoint(const Chunk* link) {
    Joint j;
    const Chunk* k = link ? link->firstChunk() : nullptr;
    if (!k) return j;
    const Chunk* ac = k->chunk("ACom");
    auto track = [&](std::string_view tag) { return ac ? readTrack(ac->chunk(tag)) : Track{}; };
    if (k->tag == "axis") {
        j.kind = Joint::Kind::Axis;
        j.axis = axisFromCode(k->integer("axis", kXAXI), 0);
        j.angles.x = k->number("AAVa", 0);
        j.angleTracks[0] = track("AAVa");
        j.slides.x = k->number("SAVa", 0);
        j.slideTracks[0] = track("SAVa");
    } else if (k->tag == "ball") {
        j.kind = Joint::Kind::Ball;
        j.ball = matrix(k, "matR").value_or(M3{});
        j.ballTrack = track("matR");
    } else if (k->tag == "gene") {
        j.kind = Joint::Kind::General;
        for (int i = 0; i < 3; ++i) {
            std::string a = std::string("A") + "XYZ"[i] + "Va", s = std::string("S") + "XYZ"[i] + "Va";
            j.angles[i] = k->number(a, 0), j.angleTracks[i] = track(a);
            j.slides[i] = k->number(s, 0), j.slideTracks[i] = track(s);
        }
    }
    return j;
}

Object readObject(const Chunk& c) {
    Object o;
    o.kind = c.tag;
    o.chunk = &c;
    o.name = c.string("nm");
    o.master = c.string("ob");
    o.hidden = c.integer("Cloa", 1) == 0;
    const Chunk* tran = c.chunk("tran");
    o.position = vec(tran, "po", {});
    o.hotPoint = vec(tran, "hp", {});
    o.matrix = orthonormalized(matrix(tran, "mat").value_or(M3{}));
    if (tran) {
        o.scale = tran->number("Scal", 1);
        if (const Chunk* a = tran->chunk("APos"))
            for (int i = 0; i < 3; ++i) o.positionTracks[i] = readTrack(a->chunk(std::string(1, "XYZ"[i]) + "COO"));
        if (const Chunk* a = tran->chunk("ATra")) {
            o.orientationTrack = readTrack(a->chunk("ORIE"));
            o.hotPointTrack = readTrack(a->chunk("HOTP"));
            o.scaleTrack = readTrack(a->chunk("SCAL"));
        }
    }
    o.xyzScale = vec(&c, "xyzS", vec(&c, "XYZs", {1, 1, 1}));
    for (auto name : {"xyzT", "XYZt"})
        if (!o.xyzTrack) {
            o.xyzTrack = readTrack(c.chunk(name));
            for (auto& k : o.xyzTrack.keys)
                if (k.value.size() < 3) o.xyzTrack = {};
        }
    if (const Chunk* a = c.path({"defo", "affi"})) {
        // Where both are present "xyzS" is a copy of this scale.
        o.xyzScale = {1, 1, 1};
        o.xyzTrack = {};
        const Chunk* ac = a->chunk("ACom");
        for (int i = 0; i < 3; ++i) {
            std::string s = std::string("Sca") + "XYZ"[i];
            o.affiScale[i] = a->number(s, 1);
            if (ac) o.affiTracks[i] = readTrack(ac->chunk(s));
            o.affiTranslation[i] = a->number("Tra" + std::to_string(i + 1), 0);
            for (int j = 0; j < 3; ++j)
                o.affiRotation.m[i][j] =
                    a->number("R" + std::to_string(i + 1) + "," + std::to_string(j + 1), i == j ? 1 : 0);
        }
    }
    o.joint = readJoint(c.chunk("link"));
    if (const Chunk* treb = c.chunk("treb"))
        for (const Chunk* s : treb->chunks("spin"))
            o.spins.push_back({axisFromCode(s->integer("axis", kZAXI), 2), s->number("cps", 0), s->number("star", 0),
                               s->number("end", 0)});
    if (const Chunk* a = c.chunk("Atre")) o.existsTrack = readTrack(a->chunk("EXIS"));

    if (o.orientationTrack && o.matrix.det() < 0) {
        // "mat" was stored at one of the keys: the one where mat * R^T is a (symmetric) reflection.
        double best = 1e9;
        for (auto& k : o.orientationTrack.keys) {
            M3 l = o.matrix * rotationFromKey(o.orientationTrack.rotation(k.time)).transposed();
            double asymmetry =
                std::abs(l.m[0][1] - l.m[1][0]) + std::abs(l.m[0][2] - l.m[2][0]) + std::abs(l.m[1][2] - l.m[2][1]);
            if (asymmetry < best) best = asymmetry, o.mirror = l;
        }
    }
    if (const Chunk* so = c.chunk("so"))
        for (const Chunk* k : so->chunks())
            if (k->chunk("tran") || k->has("nm") || k->has("ob")) o.children.push_back(readObject(*k));
    return o;
}

Chunk leaf(std::string tag, std::initializer_list<double> numbers) {
    Chunk c;
    c.tag = std::move(tag), c.leaf = true;
    for (double n : numbers) {
        char text[40];
        std::snprintf(text, sizeof text, "%s%.10g", c.value.empty() ? "" : ",", n);
        c.value += text;
    }
    return c;
}

// The first version (vs "1.0", .rd3) keeps an object's frame in "ma": three rows of the rotation
// and the position, then the scales along the axes and the uniform one. Rewrites it as the later
// versions have it. What differs besides the form:
//
//  * The scales along the axes are relative to those of the shape above, but act on the shape only.
//  * The uniform scale of any parent, not only of a group, also scales the places of its children.
//  * The hot point "hp" is in the shape's own units, before all scales.
struct OldParent {
    V3 scale{1, 1, 1}, hotPoint, scaledHotPoint;
    double uniform = 1;
};

void modernize(Chunk& c, const OldParent& parent) {
    if (c.tag == "li" && !c.has("nm"))
        if (auto lamp = std::find_if(c.items.begin(), c.items.end(), [](auto& k) { return !k.leaf; }); lamp != c.items.end()) {
            // Lights had their names and frames inside.
            Chunk lite;
            lite.tag = "lite";
            for (auto it = lamp->items.begin(); it != lamp->items.end();)
                if (it->leaf && (it->tag == "nm" || it->tag == "ma" || it->tag == "hp")) c.items.push_back(*it), it = lamp->items.erase(it);
                else ++it;
            lite.items.splice(lite.items.end(), c.items, lamp);
            c.items.push_front(std::move(lite));
        }
    OldParent own;
    if (auto m = c.numbers("ma"); m && m->size() >= 16 && !c.chunk("tran")) {
        const auto& v = *m;
        V3 hot = vec(&c, "hp", {}), relative{v[12], v[13], v[14]};
        own.scale = {parent.scale.x * relative.x, parent.scale.y * relative.y, parent.scale.z * relative.z};
        own.hotPoint = hot, own.scaledHotPoint = {hot.x * relative.x, hot.y * relative.y, hot.z * relative.z};
        double uniform = parent.uniform * v[15];
        V3 at = parent.scaledHotPoint + (V3{v[3], v[7], v[11]} - parent.hotPoint) * parent.uniform;
        Chunk tran;
        tran.tag = "tran";
        tran.items.push_back(leaf("po", {at.x, at.y, at.z}));
        tran.items.push_back(leaf("hp", {own.scaledHotPoint.x, own.scaledHotPoint.y, own.scaledHotPoint.z}));
        tran.items.push_back(leaf("Scal", {uniform}));
        tran.items.push_back(leaf("mat", {v[0], v[1], v[2], v[4], v[5], v[6], v[8], v[9], v[10]}));
        c.items.push_back(std::move(tran));
        bool group = c.tag == "gr";                            // its frame scales what is inside
        own.uniform = group ? 1 : uniform;
        if (group) own.scale = parent.scale;                   // written, but without an effect
        if (!group) {
            Chunk affi, defo;
            affi.tag = "affi", defo.tag = "defo";
            for (int i = 0; i < 3; ++i) affi.items.push_back(leaf(std::string("Sca") + "XYZ"[i], {own.scale[i]}));
            defo.items.push_back(std::move(affi)), c.items.push_back(std::move(defo));
        }
    }
    for (Chunk& so : c.items)
        if (so.tag == "so")
            for (Chunk& k : so.items) modernize(k, own);
}

void modernize(Chunk& root) {
    for (Chunk& top : root.items) {
        if (top.tag != "3DC") continue;
        if (top.has("ambR") && !top.chunk("reff") && !root.chunk("reff")) {
            Chunk cobr, ambi, reff;
            cobr.tag = "cobr", ambi.tag = "ambi", reff.tag = "reff";
            cobr.items.push_back(leaf("colo", {top.number("ambR", 0), top.number("ambG", 0), top.number("ambB", 0)}));
            cobr.items.push_back(leaf("brig", {top.number("ambb", 1)}));
            ambi.items.push_back(std::move(cobr)), reff.items.push_back(std::move(ambi));
            root.items.push_back(std::move(reff));
            break;
        }
    }
    for (Chunk& sc : root.items)
        if (sc.tag == "sc")
            for (Chunk& tr : sc.items)
                if (tr.tag == "tr")
                    for (Chunk& universe : tr.items)
                        if (!universe.leaf) modernize(universe, {});
}

double timeValue(const Chunk* c, std::string_view tag, double fallback) {
    auto v = c ? c->numbers(tag) : std::nullopt;
    if (!v || v->empty()) return fallback;
    return v->size() > 1 && (*v)[1] != 0 ? (*v)[0] / (*v)[1] * kTicksPerSecond : (*v)[0];
}

}  // namespace

bool Track::varies() const {
    for (auto& k : keys)
        for (size_t i = 0; i < k.value.size() && i < keys[0].value.size(); ++i)
            if (std::abs(k.value[i] - keys[0].value[i]) > 1e-6) return true;
    return false;
}

std::pair<size_t, double> Track::segment(double time) const {
    if (keys.size() < 2 || time <= keys.front().time) return {0, 0};
    for (size_t i = 0; i + 1 < keys.size(); ++i) {
        double a = keys[i].time, b = keys[i + 1].time;
        if (time >= b) continue;
        double f = b > a ? (time - a) / (b - a) : 0;
        if (keys[i].discrete) f = 0;
        else if (keys[i].ease) f = eased(f, keys[i].ease->x, keys[i].ease->y);
        return {i, f};
    }
    return {keys.size() - 2, 1};
}

std::vector<double> Track::sample(double time) const {
    if (keys.size() == 1) return keys[0].value;
    auto [i, f] = segment(time);
    std::vector<double> v = keys[i].value;
    const auto& w = keys[i + 1].value;
    for (size_t k = 0; k < v.size() && k < w.size(); ++k) v[k] = v[k] * (1 - f) + w[k] * f;
    return v;
}

Quat Track::rotation(double time) const {
    auto quat = [&](size_t i) {
        const auto& v = keys[i].value;
        return v.size() >= 4 ? normalized(Quat{v[0], v[1], v[2], v[3]}) : Quat{};
    };
    if (keys.size() == 1) return quat(0);
    auto [i, f] = segment(time);
    return slerp(quat(i), quat(i + 1), f);
}

Track readTrack(const Chunk* chunk) {
    Track t;
    if (!chunk) return t;
    for (const Chunk& it : chunk->items) {
        if (it.leaf && it.tag == "time") {
            t.keys.push_back({std::strtod(it.value.c_str(), nullptr), {}, {}, false});
        } else if (t.keys.empty()) {
            continue;
        } else if (it.tag == "twee") {
            if (const Chunk* line = it.chunk("line"))
                t.keys.back().ease = V2{line->number("EASE", 0), line->number("EASO", 1)};
            else if (const Chunk* k = it.firstChunk(); k && (k->tag == "disc" || k->tag == "DISC"))
                t.keys.back().discrete = true;
        } else if (it.leaf && it.tag != "void" && t.keys.back().value.empty()) {
            t.keys.back().value = parseNumbers(it.value);
            if (t.keys.back().value.empty() && !it.value.empty())   // a character, as in EXIS
                t.keys.back().value = {double(static_cast<unsigned char>(it.value.back()))};
        }
    }
    std::erase_if(t.keys, [](const Track::Key& k) { return k.value.empty(); });
    std::stable_sort(t.keys.begin(), t.keys.end(), [](auto& a, auto& b) { return a.time < b.time; });
    return t;
}

V3 Object::positionAt(double t) const {
    V3 p = position;
    for (int i = 0; i < 3; ++i)
        if (positionTracks[i]) p[i] = positionTracks[i].scalar(t);
    return p;
}

V3 Object::hotPointAt(double t) const {
    if (!hotPointTrack) return hotPoint;
    auto v = hotPointTrack.sample(t);
    return v.size() >= 3 ? V3{v[0], v[1], v[2]} : hotPoint;
}

double Object::scaleAt(double t) const { return scaleTrack ? scaleTrack.scalar(t) : scale; }

V3 Object::xyzScaleAt(double t) const {
    if (!xyzTrack) return xyzScale;
    auto v = xyzTrack.sample(t);
    return {v[0], v[1], v[2]};
}

V3 Object::affiScaleAt(double t) const {
    V3 s = affiScale;
    for (int i = 0; i < 3; ++i)
        if (affiTracks[i]) s[i] = affiTracks[i].scalar(t);
    return s;
}

M3 Object::rotationAt(double t) const {
    M3 r = matrix;
    if (orientationTrack) {
        r = rotationFromKey(orientationTrack.rotation(t));
        if (mirror) r = *mirror * r;
    }
    auto angle = [&](int i) { return joint.angleTracks[i] ? joint.angleTracks[i].scalar(t) : joint.angles[i]; };
    switch (joint.kind) {
        case Joint::Kind::Axis: r = r * M3::axisRotation(joint.axis, angle(0)); break;
        case Joint::Kind::Ball:
            r = r * (joint.ballTrack ? rotationFromKey(joint.ballTrack.rotation(t)) : orthonormalized(joint.ball));
            break;
        case Joint::Kind::General:   // ORDE 6, the only order seen
            r = r * M3::axisRotation(2, angle(2)) * M3::axisRotation(1, angle(1)) * M3::axisRotation(0, angle(0));
            break;
        case Joint::Kind::None: break;
    }
    for (const Spin& s : spins) {
        double at = std::max(t, s.start);
        if (s.end > s.start) at = std::min(at, s.end);
        r = r * M3::axisRotation(s.axis, -2 * kPi * s.turnsPerSecond * (at - s.start) / kTicksPerSecond);
    }
    return r;
}

V3 Object::slideAt(double t) const {
    if (joint.kind != Joint::Kind::General && joint.kind != Joint::Kind::Axis) return {};
    V3 s;
    for (int i = 0; i < 3; ++i) s[i] = joint.slideTracks[i] ? joint.slideTracks[i].scalar(t) : joint.slides[i];
    if (joint.kind == Joint::Kind::Axis) {
        V3 a;
        a[joint.axis] = s.x;
        s = a;
    }
    if (s == V3{}) return s;
    M3 base = orientationTrack ? rotationFromKey(orientationTrack.rotation(t)) : matrix;
    return (mirror && orientationTrack ? *mirror * base : base) * s;
}

bool Object::existsAt(double t) const {
    if (!existsTrack) return true;
    bool on = existsTrack.keys.front().value[0] != 0;
    for (auto& k : existsTrack.keys)
        if (k.time <= t) on = k.value[0] != 0;
    return on;
}

Affine Object::childFrame(double t) const {
    M3 lin = rotationAt(t);
    if (isGroup()) lin = lin * M3::diagonal(V3{1, 1, 1} * scaleAt(t));
    return {lin, positionAt(t) + slideAt(t) - lin * hotPointAt(t)};
}

Affine Object::geometryFrame(double t) const {
    V3 x = xyzScaleAt(t) * scaleAt(t);
    M3 lin = rotationAt(t) * M3::diagonal(x);
    return {lin * affiRotation * M3::diagonal(affiScaleAt(t)),
            positionAt(t) + slideAt(t) + lin * (affiTranslation - hotPointAt(t))};
}

void Object::keyTimes(std::vector<double>& out) const {
    auto add = [&](const Track& t) {
        for (auto& k : t.keys) out.push_back(k.time);
    };
    for (int i = 0; i < 3; ++i)
        add(positionTracks[i]), add(affiTracks[i]), add(joint.angleTracks[i]), add(joint.slideTracks[i]);
    add(orientationTrack), add(hotPointTrack), add(scaleTrack), add(xyzTrack), add(existsTrack), add(joint.ballTrack);
}

const Chunk* Scene::master(const std::string& name) const {
    auto it = masters.find(name);
    return it == masters.end() ? nullptr : it->second;
}

std::unique_ptr<Scene> readScene(Chunk root) {
    auto s = std::make_unique<Scene>();
    s->root = std::move(root);
    modernize(s->root);
    const Chunk* sc = s->root.chunk("sc");
    const Chunk* tree = sc ? sc->path({"tr"}) : nullptr;
    if (!tree || !tree->firstChunk()) throw std::runtime_error("no object tree (sc/tr)");
    if (const Chunk* ob = sc->chunk("ob"))
        for (const Chunk* m : ob->chunks()) s->masters.emplace(m->string("nm"), m);
    if (const Chunk* tabl = sc->chunk("TABL"))
        for (const Chunk* sub : tabl->chunks("SUBT"))
            if (const Chunk* imap = sub->chunk("IMAP"))
                for (const Chunk* r : imap->chunks("ROBJ"))
                    if (const Chunk *id = r->chunk("IDEN"), *data = r->chunk("DATA"); id && data)
                        if (auto* refn = id->text("REFN")) s->images.emplace(*refn, data);
    s->universe = readObject(*tree->firstChunk());
    if (const Chunk* rset = s->root.path({"3DC", "RSet"})) {
        const Chunk* anim = rset->chunk("anim");
        s->begin = timeValue(anim, "begT", 0);
        s->end = timeValue(anim, "endT", s->begin);
        s->framesPerSecond = anim ? anim->number("FSec", 0) : 0;
        std::function<void(const Chunk&)> look = [&](const Chunk& c) {
            if (auto* t = c.text("came"); t && s->activeCamera.empty()) s->activeCamera = c.string("came");
            if (!s->width) s->width = c.integer("widt", 0), s->height = c.integer("heig", 0);
            for (const Chunk* k : c.chunks()) look(*k);
        };
        look(*rset);
    }
    // Without a choice (or with a stale one) the picture is taken by the first camera.
    std::string first;
    bool exists = false;
    std::function<void(const Object&)> cameras = [&](const Object& o) {
        if (o.kind == "ca" && first.empty()) first = o.name;
        exists = exists || (o.kind == "ca" && o.name == s->activeCamera);
        for (auto& c : o.children) cameras(c);
    };
    cameras(s->universe);
    if (!exists) s->activeCamera = first;
    return s;
}

}  // namespace rd4
