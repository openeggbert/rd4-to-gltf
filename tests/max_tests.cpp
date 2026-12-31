// Tests of the 3D Studio MAX side, on small files that are put together here.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <set>

#include "Gltf.hpp"
#include "MaxConverter.hpp"
#include "MaxGeometry.hpp"

using namespace rd4;
using namespace rd4::max;

namespace {

int failures = 0, checks = 0;
#define CHECK(x) (++checks, (x) ? void() : (++failures, void(std::printf("%s:%d: %s\n", __FILE__, __LINE__, #x))))

bool close(double a, double b, double e = 1e-4) { return std::abs(a - b) <= e; }

// ---- writing a file ------------------------------------------------------------------------------

using Data = std::vector<uint8_t>;

template <class... T>
Data pack(T... values) {
    Data d;
    (d.insert(d.end(), reinterpret_cast<const uint8_t*>(&values), reinterpret_cast<const uint8_t*>(&values) + sizeof values), ...);
    return d;
}
Data operator+(Data a, const Data& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}
Data chunk(uint16_t type, const Data& inside) { return pack(type, uint32_t(inside.size() + 6)) + inside; }
Data group(uint16_t type, const Data& inside) { return pack(type, uint32_t(inside.size() + 6) | 0x80000000u) + inside; }
Data text(const std::string& s) {
    Data d;
    for (char c : s) d = d + pack(uint16_t(c));
    return d;
}

struct Writer {
    std::vector<ClassId> classes;
    std::vector<Data> objects;

    int add(ClassId id, const Data& inside, bool derived = false) {
        size_t k = 0;
        while (k < classes.size() && classes[k] != id) ++k;
        if (k == classes.size()) classes.push_back(id);
        objects.push_back(group(derived ? uint16_t(0x2032) : uint16_t(k), inside));
        return int(objects.size()) - 1;
    }
    static Data references(std::initializer_list<int> r) {
        Data d;
        for (int i : r) d = d + pack(int32_t(i));
        return chunk(0x2034, d);
    }
    // Numbers and whole numbers are told apart by their type.
    struct Value {
        uint16_t type;
        Data data;
        Value(double v) : type(0x100), data(pack(float(v))) {}
        Value(int v) : type(0x101), data(pack(int32_t(v))) {}
        Value(V3 v) : type(0x102), data(pack(float(v.x), float(v.y), float(v.z))) {}
    };
    int block(std::initializer_list<Value> values, int controlled = -1, int control = -1) {
        Data d = control >= 0 ? references({control}) : Data{};
        int id = 0;
        for (auto& v : values) {
            d = d + group(2, chunk(3, pack(int32_t(id))) + (id == controlled ? chunk(0x200, {}) : chunk(v.type, v.data)));
            ++id;
        }
        return add({8, 0, kParamBlock}, d);
    }
    int node(const std::string& name, int object, V3 at = {}, int material = -1, int parent = -1) {
        int position = add({0x2008, 0, kPositionControl}, chunk(0x2503, pack(float(at.x), float(at.y), float(at.z))));
        int control = add({0x2005, 0, kMatrixControl}, references({position, -1, -1}));
        return add({1, 0, kNode}, references({control, object, -1, material}) + chunk(0x960, pack(int32_t(parent), uint32_t(0))) + chunk(0x962, text(name)));
    }
    int box(double length, double width, double height) { return add({0x10, 0, kGeometry}, references({block({length, width, height, 1, 1, 1, 0})})); }
    // A boolean object; both operands stay where they are but for a shift of the second.
    int difference(int a, int b, V3 at) {
        int position = add({0x2008, 0, kPositionControl}, chunk(0x2503, pack(float(at.x), float(at.y), float(at.z))));
        int control = add({0x2005, 0, kMatrixControl}, references({position, -1, -1}));
        return add({0x51db4f2f, 0x1c596b1a, kGeometry}, references({a, b, -1, control}) + chunk(0x100, pack(uint32_t(0x50c))));
    }

    // An OLE compound document in which no stream is small.
    Data file(int end = 0) const {
        Data directory, scene;
        for (auto& c : classes) directory = directory + group(0x2040, chunk(0x2060, pack(uint32_t(0), c.a, c.b, c.super)) + chunk(0x2042, text("Class")));
        for (auto& o : objects) scene = scene + o;
        const std::pair<const char*, Data> streams[] = {
            {"ClassDirectory3", directory}, {"Scene", group(0x2004, scene)}, {"Config", group(0x20b0, chunk(0x10, pack(int32_t(30))) + chunk(0x60, pack(int32_t(end))))}};
        // Sectors: the allocation tables first, then the list of streams, then the streams.
        std::vector<uint32_t> next;
        Data body, entries;
        auto entry = [&](const std::string& name, uint8_t type, uint32_t start, uint32_t size) {
            Data e(128);
            Data n = text(name);
            std::copy(n.begin(), n.end(), e.begin());
            e[64] = uint8_t(n.size() + 2), e[66] = type;
            std::memcpy(&e[116], &start, 4), std::memcpy(&e[120], &size, 4);
            entries = entries + e;
        };
        constexpr uint32_t kTables = 8, kEnd = 0xfffffffe;
        for (uint32_t i = 0; i < kTables; ++i) next.push_back(0xfffffffd);
        next.push_back(kEnd);                                     // the list of streams takes one sector
        entry("Root Entry", 5, kEnd, 0);
        for (auto& [name, data] : streams) {
            uint32_t start = uint32_t(next.size()), sectors = uint32_t((data.size() + 511) / 512);
            entry(name, 2, start, uint32_t(data.size()));
            for (uint32_t i = 0; i < sectors; ++i) next.push_back(i + 1 < sectors ? start + i + 1 : kEnd);
            body = body + data;
            body.resize((body.size() + 511) / 512 * 512);
        }
        next.resize(kTables * 128, 0xffffffff);
        Data header(512);
        const uint8_t signature[8] = {0xd0, 0xcf, 0x11, 0xe0, 0xa1, 0xb1, 0x1a, 0xe1};
        std::copy(signature, signature + 8, header.begin());
        auto put = [&](size_t at, uint32_t v) { std::memcpy(&header[at], &v, 4); };
        header[30] = 9, header[32] = 6;
        put(44, kTables), put(48, kTables), put(56, 0), put(60, kEnd), put(68, kEnd);
        for (size_t i = 0; i < 109; ++i) put(76 + 4 * i, i < kTables ? uint32_t(i) : 0xffffffffu);
        Data tables;
        for (uint32_t n : next) tables = tables + pack(n);
        return header + tables + entries + body;
    }
};

struct Result {
    GltfDocument document;
    ConvertReport report;
    bool says(const std::string& part) const {
        std::string s;
        document.root.write(s);
        return s.find(part) != std::string::npos;
    }
};
Result run(const Writer& w, int end = 0) {
    Result r;
    max::Scene scene(w.file(end));
    r.report = convertMax(scene, ".", {}, r.document);
    return r;
}
Body evaluate(const Writer& w, int object, double t = 0) {
    static std::vector<std::unique_ptr<max::Scene>> scenes;
    scenes.push_back(std::make_unique<max::Scene>(w.file()));
    return Geometry(*scenes.back(), [](const std::string&) {}).evaluate(*scenes.back()->file.object(object), t);
}

// Each edge has exactly one neighbour that runs the other way.
bool closed(const Body& b) {
    std::multiset<std::pair<uint32_t, uint32_t>> edges;
    for (auto& f : b.faces)
        for (size_t k = 0; k < 3; ++k) edges.insert({f.v[k], f.v[(k + 1) % 3]});
    for (auto& [from, to] : edges)
        if (edges.count({from, to}) != 1 || edges.count({to, from}) != 1) return false;
    return !edges.empty();
}
std::pair<V3, V3> bounds(const Body& b) {
    V3 low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
    for (auto& p : b.points)
        for (int i = 0; i < 3; ++i) low[i] = std::min(low[i], p[i]), high[i] = std::max(high[i], p[i]);
    return {low, high};
}

// ---- the tests -----------------------------------------------------------------------------------

void files() {
    Writer w;
    w.node("A box", w.box(2, 4, 6), {1, 2, 3});
    max::Scene s(w.file());
    CHECK(s.nodes.size() == 1 && s.nodes[0].name == "A box");
    CHECK(close(s.world(s.nodes[0], 0).translation.z, 3));
    Result r = run(w);
    CHECK(r.report.meshes == 1 && r.report.triangles == 12 && r.report.warnings.empty());
    CHECK(r.says("\"A box\""));
    // Damaged files are refused, never read beyond their end.
    Data whole = w.file();
    for (size_t size = 0; size < whole.size(); size += 97) {
        bool refused = false;
        try {
            max::Scene cut(Data(whole.begin(), whole.begin() + long(size)));
        } catch (const std::exception&) {
            refused = true;
        }
        CHECK(refused || size + 512 > whole.size());
    }
}

void primitives() {
    Writer w;
    Body box = evaluate(w, w.box(2, 4, 6));
    CHECK(closed(box) && close(box.signedVolume(), 48));
    CHECK(close(bounds(box).second.x, 2) && close(bounds(box).second.y, 1) && close(bounds(box).first.z, 0));   // stands on the ground

    int sphere = w.add({0x11, 0, kGeometry}, Writer::references({w.block({10.0, 32, 1, 0.0, 0, 0, 0})}));
    Body ball = evaluate(w, sphere);
    CHECK(closed(ball) && close(ball.signedVolume(), 4 / 3.0 * kPi * 1000, 100));

    // A slice of a quarter, whose angles are in radians.
    int cylinder = w.add({0x12, 0, kGeometry}, Writer::references({w.block({10.0, 5.0, 1, 1, 64, 1, 1, kPi / 2, 0.0, 0})}));
    Body slice = evaluate(w, cylinder);
    CHECK(closed(slice) && close(slice.signedVolume(), kPi * 100 * 5 / 4, 2));
    CHECK(bounds(slice).first.x > -1e-6 && bounds(slice).first.y > -1e-6);
}

void booleans() {
    Writer w;
    int cut = w.difference(w.box(4, 4, 4), w.box(2, 2, 10), {0, 0, -3});         // a hole right through
    Body b = evaluate(w, cut);
    CHECK(closed(b));
    CHECK(close(b.signedVolume(), 64 - 16));
    // What a cylinder had for normals is kept where it was cut.
    int round = w.add({0x12, 0, kGeometry}, Writer::references({w.block({10.0, 5.0, 1, 1, 24, 1, 0, 0.0, 0.0, 0})}));
    Body c = evaluate(w, w.difference(round, w.box(3, 30, 2), {0, 0, 2}));
    Normals n = smoothNormals(c);
    bool smooth = true;
    for (size_t f = 0; f < c.faces.size(); ++f)
        for (size_t k = 0; k < 3; ++k) {
            V3 p = c.points[c.faces[f].v[k]], normal = n.normals[n.of[f][k]];
            if (std::abs(normal.z) < 0.1 && std::hypot(p.x, p.y) > 9.9 && std::abs(normal.x) > 0.3 && std::abs(normal.y) > 0.3)
                smooth = smooth && (normal.x * p.x + normal.y * p.y) / std::hypot(p.x, p.y) > 0.999;
        }
    CHECK(smooth);
}

Data knots(std::initializer_list<V3> points, bool closed) {
    std::vector<V3> p(points);
    Data kinds, places;
    size_t n = p.size();
    for (size_t i = 0; i < n; ++i) {
        kinds = kinds + pack(uint32_t(1), uint32_t(0), 0.f);
        for (V3 v : {lerp(p[i], p[(i + n - 1) % n], 1 / 3.0), p[i], lerp(p[i], p[(i + 1) % n], 1 / 3.0)})
            places = places + pack(float(v.x), float(v.y), float(v.z));
    }
    return chunk(0x2900, pack(uint32_t(n))) + chunk(0x2908, kinds) + chunk(0x290c, places) + chunk(0x290d, pack(uint32_t(closed)));
}
Data context(const Data& own) {
    return group(0x2500, chunk(0x2510, pack(1.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 0u)) +
                             chunk(0x2511, pack(-5.f, 0.f, 0.f, 5.f, 10.f, 0.f)) + (own.empty() ? Data{} : group(0x2512, own)));
}

void shapes() {
    Writer w;
    int line = w.add({0x1040, 0, kShape}, group(0x1010, knots({{0, 0, 0}, {2, 0, 0}, {2, 3, 0}, {0, 3, 0}}, true)) + Writer::references({w.block({6, 1, 0})}));
    // The last point is moved from (0, 3) to (0, 5).
    Data ways = pack(uint32_t(1), uint32_t(1), uint32_t(12));
    for (int i = 0; i < 12; ++i) ways = ways + pack(0.f, i == 10 ? 2.f : 0.f, 0.f);
    int edit = w.add({0x60, 0, kModifier}, {});
    int extrude = w.add({0xa0, 0, kModifier}, Writer::references({w.block({4.0, 1, 1, 1, 0, 0})}));
    int solid = w.add({}, Writer::references({extrude, edit, line}) + context({}) + context(group(0x1000, group(0x20a0, group(0x1000, group(0x1000, chunk(0x1000, ways)))))), true);
    Body b = evaluate(w, solid);
    CHECK(closed(b));
    CHECK(close(b.signedVolume(), 4 * (6 + 2)));
}

void surfaces() {
    // A flat patch of degree 1 by 1, with its control points inside the surface.
    Data s = pack(int32_t(1), int32_t(1), int32_t(0), int32_t(2), int32_t(2), int32_t(0), int32_t(2), int32_t(2), int32_t(1), int32_t(1), int32_t(4), int32_t(4));
    for (int i = 0; i < 2; ++i) s = s + pack(0.0, 0.0, 1.0, 1.0);
    for (V3 p : {V3{0, 0, 0}, V3{0, 2, 0}, V3{3, 0, 0}, V3{3, 2, 0}}) s = s + pack(p.x, p.y, p.z);
    s = s + pack(1.0, 1.0, 1.0, 1.0);
    Writer w;
    int surface = w.add({0x91919191, 0x1deb0755, kGeometry}, group(0x3e8, chunk(0x3e9, s)));
    int model = w.add({0x26f80b86, 0x1deb05c7, kGeometry}, Writer::references({surface}));
    Body b = evaluate(w, w.add({0x76a11646, 0x12a822fb, kGeometry}, Writer::references({model})));
    double area = 0;
    for (auto& f : b.faces) area += length(cross(b.points[f.v[1]] - b.points[f.v[0]], b.points[f.v[2]] - b.points[f.v[0]])) / 2;
    CHECK(close(area, 6));
}

void movement() {
    // A tower of 10 that is bent to a quarter circle within a second.
    Writer w;
    auto key = [](int t, float v) { return pack(int32_t(t), uint32_t(1 << 10 | 1 << 7), v, 0.f, 0.f); };
    int angle = w.add({0x2007, 0, kFloatControl}, chunk(0x2516, key(0, 0) + key(4800, 90)));
    int bend = w.add({0x10, 0, kModifier}, Writer::references({-1, -1, w.block({0.0, 0.0, 2, 0, 0.0, 0.0}, 0, angle)}));
    int tower = w.add({0x10, 0, kGeometry}, Writer::references({w.block({1.0, 1.0, 10.0, 1, 1, 12, 0})}));
    Data place = chunk(0x2510, pack(1.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 0u)) + chunk(0x2511, pack(-.5f, -.5f, 0.f, .5f, .5f, 10.f));
    int bent = w.add({}, Writer::references({bend, tower}) + group(0x2500, place), true);
    CHECK(close(bounds(evaluate(w, bent, 0)).second.z, 10));
    double r = 10 / (kPi / 2);
    CHECK(close(bounds(evaluate(w, bent, 4800)).second.z, r + 0.5, 0.1));
    w.node("Tower", bent);
    Result moving = run(w, 4800);
    CHECK(moving.report.channels == 1 && close(moving.report.seconds, 1, 1e-3));
    CHECK(moving.says("\"path\":\"weights\"") && moving.says("\"targets\""));
}

void materials() {
    Writer w;
    // Ambient, diffuse, specular, glossiness, strength, self-illumination, opacity.
    int look = w.block({V3{0.5, 0, 0}, V3{1, 0, 0}, V3{1, 1, 1}, 0.4, 0.5, 0.0, 0.25});
    int red = w.add({2, 0, kMaterial}, Writer::references({look}) + chunk(0x5004, pack(uint32_t(3))) + group(0x4000, chunk(0x4001, text("Red glass"))));
    w.node("Box", w.box(1, 1, 1), {}, red);
    Result r = run(w);
    CHECK(r.report.materials == 1);
    CHECK(r.says("\"Red glass\"") && r.says("\"BLEND\"") && r.says("\"highlight\":0.5") && r.says("\"shininess\":0.25"));
}

}  // namespace

int main() {
    const std::pair<const char*, void (*)()> tests[] = {{"files", files}, {"primitives", primitives}, {"booleans", booleans}, {"shapes", shapes},
                                                        {"surfaces", surfaces}, {"movement", movement}, {"materials", materials}};
    for (auto& [name, test] : tests) {
        try {
            test();
        } catch (const std::exception& e) {
            ++failures;
            std::printf("%s: %s\n", name, e.what());
        }
    }
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
