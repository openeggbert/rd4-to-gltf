// Small hand-written scenes, converted and looked into.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <random>
#include <utility>

#include "Converter.hpp"
#include "FreeForm.hpp"
#include "Image.hpp"
#include "Model.hpp"
#include "Picture.hpp"

using namespace rd4;

namespace {

int failures = 0, checks = 0;
#define CHECK(x) (++checks, (x) ? void() : (++failures, void(std::printf("%s:%d: %s\n", __FILE__, __LINE__, #x))))

bool close(double a, double b, double e = 1e-4) { return std::abs(a - b) <= e; }

std::string number(double v) {
    char s[32];
    std::snprintf(s, sizeof s, "%g", v);
    return s;
}
std::string value(double v) { return "sval {\nprkd 1\nVal " + number(v) + "\n}\n"; }
std::string colour(const std::string& c) { return "sclr {\nprkd 1\ncolr " + c + "\n}\n"; }
std::string shader(const std::string& paint, double highlight = 0, double shininess = 0, double reflection = 0) {
    return "sh {\nmapk 0\nelms {\nsprm {\nuvsp 0\naexp 1\nbbox 0,0,2,2\nmbox 0,0,2,2\nshdr {\nscmp {\nprkd 1\nssub {\n" + paint +
           value(highlight) + value(shininess) + value(0) + value(reflection) + value(0) + value(0) + colour("0,0,0") +
           "}\n}\n}\nopac 1\n}\n}\n}\n";
}
std::string master(const std::string& tag, const std::string& name, const std::string& inside) {
    return tag + " {\nnm \"" + name + "\"\nfidl 1\n" + shader(colour("1,1,1")) + inside + "}\n";
}
std::string primitive(const std::string& tag, const std::string& name) {
    return master(tag, name, "prim {\n" + tag + " {\n}\n}\n");
}
std::string instance(const std::string& of, const std::string& name, const std::string& tran = "po 0,0,0\n",
                     const std::string& paint = "", int visible = 1) {
    return "inpr {\nnm \"" + name + "\"\nAnTr 1\nCloa " + std::to_string(visible) + "\ntran {\n" + tran + "}\n" + paint + "ob \"" + of + "\"\n}\n";
}
std::string scene(const std::string& masters, const std::string& objects, const std::string& table = "", int end = 0) {
    return "3DC {\nasci 1\nRSet {\nanim {\nbegT 0\nendT " + std::to_string(end) + "\nFSec 15\n}\n}\n}\nsc {\nob {\n" + masters +
           "}\ntr {\ngr {\nnm \"Univers\"\nAnTr 1\nCloa 1\ntran {\npo 0,0,0\n}\nso {\n" + objects + "}\n}\n}\nTABL {\n" + table + "}\n}\n";
}

struct Result {
    std::unique_ptr<Scene> scene;
    GltfDocument document;
    ConvertReport report;
    Json& root() { return document.root; }
    std::string text() const {
        std::string s;
        document.root.write(s);
        return s;
    }
    bool says(const std::string& part) const { return text().find(part) != std::string::npos; }
};
Result run(const std::string& text, ConvertOptions options = {}) {
    Result r;
    options.systemFonts = false;
    r.scene = readScene(parseText(text));
    r.report = convert(*r.scene, options, r.document);
    return r;
}
std::vector<double> list(const Json* j) {
    std::vector<double> out;
    if (!j) return out;
    std::string s;
    j->write(s);
    for (char& c : s)
        if (c == '[' || c == ']') c = ' ';
    return parseNumbers(s);
}
std::vector<double> bounds(Result& r, size_t mesh, const char* which) {
    size_t a = size_t(list(&r.root()["meshes"][mesh]["primitives"][0]["attributes"]["POSITION"]).at(0));
    return list(r.root()["accessors"][a].find(which));
}

void chunks() {
    Chunk c = parseText("a {\r\n b 1,2.5 -3\r\n c \"caf\xe9\"\r\n d {\r\n  e {\r\n   }\r\n  }\r\n b 7\r\n }\r\nz 4\r\n");
    const Chunk* a = c.chunk("a");
    CHECK(a);
    CHECK(a->numbers("b") == (std::vector<double>{1, 2.5, -3}));
    CHECK(a->string("c") == "caf\xc3\xa9");
    CHECK(a->texts("b").size() == 2);
    CHECK(a->path({"d", "e"}));
    CHECK(!a->path({"d", "x"}));
    CHECK(c.integer("z", 0) == 4);
    CHECK(c.number("none", 5) == 5);
    Chunk edited = parseText("a {\r\n\xa0 b 3\r\n\xa0\xa0 d {\r\n\xa0\xa0\xa0 }\r\n\xa0 }\r\n");      // no-break spaces
    CHECK(edited.path({"a", "d"}) && edited.chunk("a")->number("b", 0) == 3);
    bool refused = false;
    try {
        readScene(parseText("junk"));
    } catch (const std::exception&) {
        refused = true;
    }
    CHECK(refused);
}

void primitives() {
    std::string all, objects;
    for (auto [tag, name] : {std::pair{"cube", "Q"}, {"sp", "S"}, {"cyli", "C"}, {"co", "K"}})
        all += primitive(tag, name), objects += instance(name, name);
    auto r = run(scene(all, objects));
    CHECK(r.report.meshes == 4);
    CHECK(r.report.warnings.empty());
    for (size_t m = 0; m < 4; ++m) {
        auto low = bounds(r, m, "min"), high = bounds(r, m, "max");
        CHECK(low.size() == 3 && high.size() == 3);
        // A cube is 5 units wide; round forms have the radius 3, cylinder and cone the height 5.
        for (int k = 0; k < 3; ++k) {
            double half = m == 0 || (m >= 2 && k == 2) ? 2.5 : 3;
            CHECK(close(low[k], -half, 0.01) && close(high[k], half, 0.01));
        }
    }
    CHECK(run(scene(primitive("cube", "Q"), instance("Q", "Q"))).report.triangles == 12);
}

void materials() {
    auto r = run(scene(primitive("cube", "Q"), instance("Q", "red", "po 0,0,0\n", shader(colour("1,0.5,0"), 0.5, 0.25, 0.2)) +
                                                   instance("Q", "same", "po 9,0,0\n", shader(colour("1,0.5,0"), 0.5, 0.25, 0.2))));
    CHECK(r.report.materials == 1);
    CHECK(r.report.meshes == 1);           // shared by both
    CHECK(r.report.textures == 0);
    Json& m = r.root()["materials"][0];
    auto f = list(m["pbrMetallicRoughness"].find("baseColorFactor"));
    CHECK(f.size() == 4 && close(f[0], 1) && close(f[1], 0.21404) && close(f[2], 0) && close(f[3], 1));   // sRGB to linear
    CHECK(close(list(m["pbrMetallicRoughness"].find("roughnessFactor")).at(0), std::pow(2 / 66.0, 0.25), 1e-3));
    CHECK(r.says("\"reflection\":0.2"));
}

// Two by two pixels: red, green / blue, white; uncompressed tiles do not occur, so runs of PackBits.
const std::string kPicture = "SUBT {\nIMAP {\nROBJ {\nIDEN {\nREFN 5\nTIME \"1\"\n}\nDATA {\nstor 0\nw 2\nh 2\ndpth 32\ntils 2,2\nTDTA {\n"
                             "TILE $FFFFFFFF\r03FF0000FF0300FF00FF030000FFFF$\n}\n}\n}\n}\n}\n";
const std::string kMap = "smap {\nMInf {\ntile 0\nseam 0\ncnth 1\ncntv 1\nflph 0\nflpv 0\nrotc 0\nintp 1\ninvC 0\n}\nprkd 0\nCMAp {\nIMAP 0\n"
                         "MDTA {\nREFN 5\nTIME \"1\"\n}\n}\nwhit 0\n}\n";

void ambientGlow() {
    std::string sun = "li {\nlite {\ndist {\ncolo 1,1,1\nbrit 0.5\nshad 1\nshdw 1\n}\n}\nnm \"Sun\"\ntran {\npo 0,0,9\n}\n}\n";
    auto with = [&](const std::string& ambient, const std::string& back, const std::string& paint, int end = 0) {
        return "reff {\nambi {\ncobr {\n" + ambient + "}\n}\nback {\ncolo {\ncolo " + back + "\n}\n}\n}\n" +
               scene(primitive("cube", "Q"), instance("Q", "Q", "po 0,0,0\n", paint) + sun, kPicture, end);
    };
    ConvertOptions options;
    options.ambientGlow = true;
    auto linear = [](double c) { return std::pow((c + 0.055) / 1.055, 2.4); };
    const double share = 0.75 + 0.5 / 3;
    std::string still = "colo 0.5,0.5,0.5\nbrig 0.8\n";

    auto plain = run(with(still, "0,0,0", shader(colour("1,0.5,0"))));
    CHECK(!plain.says("emissive") && !plain.says("ambientInMaterials") && plain.says("\"ambient\":[0.4,0.4,0.4]"));
    auto r = run(with(still, "0,0,0", shader(colour("1,0.5,0"))), options);
    auto glow = list(r.root()["materials"][0].find("emissiveFactor"));
    CHECK(glow.size() == 3 && close(glow[0], linear(0.4 * share), 1e-4) && close(glow[1], linear(0.2 * share), 1e-4) && close(glow[2], 0));
    CHECK(r.says("ambientInMaterials"));
    double under = linear(0.4 * share), lamp = list(r.root()["extensions"]["KHR_lights_punctual"]["lights"][0].find("intensity")).at(0) / 3.14159265;
    CHECK(close(under + 0.65 * lamp, linear(0.4 * share + 0.65 * 0.5), 1e-3));
    // A reflecting surface shows its surroundings instead of a part of its colour.
    auto mirror = run(with(still, "1,1,0", shader(colour("1,0.5,0"), 0, 0, 0.25)), options);
    glow = list(mirror.root()["materials"][0].find("emissiveFactor"));
    CHECK(glow.size() == 3 && close(glow[0], linear(0.4 * share * 0.75 + 0.25), 1e-4) && close(glow[2], 0));

    // Under a picture the same picture glows; with something added it takes one of its own.
    auto p = run(with(still, "0,0,0", shader(kMap)), options);
    Json& m = p.root()["materials"][0];
    CHECK(m.find("emissiveTexture") && list(m["emissiveTexture"].find("index")) == list(m["pbrMetallicRoughness"]["baseColorTexture"].find("index")));
    CHECK(close(list(m.find("emissiveFactor")).at(0), linear(0.4 * share), 1e-4) && p.report.textures == 1);
    CHECK(run(with(still, "1,1,1", shader(kMap, 0, 0, 0.25)), options).report.textures == 2);

    // Ambient light that changes makes the materials and the lamps change.
    std::string moving = "colo 0.5,0.5,0.5\nbrig 1\nACom {\nbrig {\ntime 0\nBRIG 1\nvoid 0\ntime 1800\nBRIG 0\nvoid 0\n}\n}\n";
    auto a = run(with(moving, "0,0,0", shader(kMap), 1800), options);
    CHECK(a.says("/materials/0/emissiveFactor") && a.says("/extensions/KHR_lights_punctual/lights/0/intensity"));
}

void pictures() {
    auto r = run(scene(primitive("cube", "Q"), instance("Q", "Q", "po 0,0,0\n", shader(kMap)), kPicture));
    CHECK(r.report.textures >= 1);
    CHECK(r.says("baseColorTexture"));
    CHECK(r.says("TEXCOORD_0"));

    Image checks_(3, 2, 3, 200);
    auto png = encodePng(checks_);
    CHECK(png.size() > 40 && !std::memcmp(png.data(), "\x89PNG\r\n\x1a\n", 8));
    CHECK(png[19] == 3 && png[23] == 2);
}

void movement() {
    std::string turn = "po 0,0,0\nATra {\nORIE {\ntime 0\nROTA 1,0,0,0,0\nvoid 0\ntime 1800\nROTA 0,0,0,1,0\nvoid 0\n}\n}\n";
    auto r = run(scene(primitive("cube", "Q"), instance("Q", "Q", turn), "", 1800));
    CHECK(r.report.channels == 1);
    CHECK(close(r.report.seconds, 1, 1e-3));
    CHECK(r.says("\"path\":\"rotation\""));
    ConvertOptions still;
    still.animations = false;
    auto s = run(scene(primitive("cube", "Q"), instance("Q", "Q", turn), "", 1800), still);
    CHECK(s.report.channels == 0);
    CHECK(!s.says("\"animations\""));
}

void hidden() {
    std::string text = scene(primitive("cube", "Q"), instance("Q", "seen") + instance("Q", "unseen", "po 0,0,0\n", "", 0));
    CHECK(!run(text).says("\"unseen\""));
    ConvertOptions options;
    options.hidden = true;
    CHECK(run(text, options).says("\"unseen\""));
}

void bareInstance() {
    // Amapi's scenes: an instance is nothing but a reference.
    auto r = run(scene(primitive("cube", "Q"), "inpr {\nob \"Q\"\n}\n"));
    CHECK(r.report.triangles == 12);
    CHECK(r.report.warnings.empty());
    CHECK(run(scene(primitive("cube", "Q"), "")).report.warnings.size() == 1);     // nothing to see
}

void camerasAndLights() {
    std::string camera = "ca {\nnm \"Cam\"\nAnTr 1\nCloa 1\ntran {\npo 30,0,0\nmat 0,0,1,1,0,0,0,1,0\n}\nproj {\niso {\nzoom 4\n}\n}\ncc 1\nsize 80,60\nofst 0,0\n}\n";
    std::string spot = "li {\nlite {\nspot {\ncolo 1,1,1\nangl 60\nfall 0.5\nbrit 1\nshad 1\ndfal 0\ndist 262144000\nshdw 1\n}\n}\nnm \"Spot\"\nAnTr 1\nCloa 1\n"
                       "tran {\npo 10,0,0\nmat 0,0,1,1,0,0,0,1,0\n}\n}\n";
    auto r = run(scene(primitive("cube", "Q"), instance("Q", "Q") + camera + spot));
    CHECK(r.scene->activeCamera == "Cam");       // the first, as the scene chooses none
    CHECK(r.says("\"orthographic\""));
    CHECK(r.says("KHR_lights_punctual"));
    Json& light = r.root()["extensions"]["KHR_lights_punctual"]["lights"][0];
    CHECK(close(list(light["spot"].find("outerConeAngle")).at(0), 60 * 3.14159265 / 180));
    CHECK(close(list(light["spot"].find("innerConeAngle")).at(0), 30 * 3.14159265 / 180));
    ConvertOptions options;
    options.cameras = options.lights = false;
    CHECK(!run(scene(primitive("cube", "Q"), instance("Q", "Q") + camera + spot), options).says("KHR_lights_punctual"));
}

std::string rib(double y, const std::string& outline, bool last) {
    std::string at = " 0," + number(y) + ",0\n", s = "sap {\ncpc" + at + "cv" + at + "cnc" + at;
    for (char c : {'t', 'b', 'l', 'r'}) s += std::string() + c + "pc 1,0\n" + c + "v 1,0\n" + c + "nc 1,0\n";
    return s + "cs {\n" + (outline.empty() ? "" : "pv {\nbb2D 0,0,0,0\npg {\np2 {\n" + outline + "}\n}\n}\n") + "fl " + (last ? "0" : "1") +
           "\nsk 1\nsksh 1\ntwst 0\noo " + (outline.empty() ? "1" : "0") + "\n}\n}\n";
}
std::string freeForm(const std::string& outline) {
    return master("ex", "F", "pi 0\ncl 0\nev 0\nevs 0\nevvs 0\nevhs 0\nph {\n" + rib(-1.5, outline, false) + rib(1.5, "", true) + "}\n");
}
void freeForms() {
    auto r = run(scene(freeForm("st -1,-1\nss {\ns1 1,-1\ns1 1,1\ns1 -1,1\ns1 -1,-1\n}\n"), instance("F", "F")));
    CHECK(r.report.triangles >= 12);
    auto low = bounds(r, 0, "min"), high = bounds(r, 0, "max");
    CHECK(close(low.at(1), -1.5, 1e-3) && close(high.at(1), 1.5, 1e-3));
    CHECK(close(high.at(0) - low.at(0), 2, 1e-3) && close(high.at(2) - low.at(2), 2, 1e-3));

    // A section that is a mere point must not give coordinates that are no numbers.
    auto p = run(scene(freeForm("st 0,0\nss {\ns3 0,0,0,0,0,0\ns3 0,0,0,0,0,0\n}\n"), instance("F", "F")));
    CHECK(!p.says("nan"));
}

// Frames of Ray Dream's first version: "ma" and "hp", scales that are handed down, lights that keep
// their names inside, the ambient light in the head.
void firstVersion() {
    auto frame = [](const std::string& at, const std::string& scales, const std::string& hot) {
        return "ma 1,0,0," + at.substr(0, 1) + ",0,1,0," + at.substr(1, 1) + ",0,0,1," + at.substr(2, 1) + "," + scales + "\nhp " + hot + "\n";
    };
    std::string sphere = "sp {\nnm \"S\"\n" + shader(colour("1,1,1")) + "}\n";
    std::string child = "in {\nnm \"Child\"\n" + frame("400", "0.5,2,1,1", "1,0,0") + "ob \"S\"\n}\n";
    std::string parent = "in {\nnm \"Parent\"\n" + frame("123", "2,3,4,0.5", "1,1,0") + "so {\n" + child + "}\nob \"S\"\n}\n";
    std::string light = "li {\nspot {\ncolo 1,1,1\nangl 45\nfall 0\nbrit 1\nshad 1\ndfal 0\ndist 1000\nshdw 1\nnm \"Lamp\"\n" + frame("009", "1,1,1,1", "0,0,0") + "}\n}\n";
    std::string text = "3DC {\nasci 1\nvs \"1.0\"\nambR 0.5\nambG 0.25\nambB 1\nambb 0.5\n}\nsc {\nob {\n" + sphere + "}\ntr {\ngr {\nnm \"Universe\"\n" +
                       frame("000", "1,1,1,1", "0,0,0") + "so {\n" + parent + light + "}\n}\n}\n}\n";
    auto r = run(text);
    auto find = [&](const std::string& name) -> const Object* {
        std::function<const Object*(const Object&)> look = [&](const Object& o) -> const Object* {
            if (o.name == name) return &o;
            for (auto& c : o.children)
                if (auto* f = look(c)) return f;
            return nullptr;
        };
        return look(r.scene->universe);
    };
    const Object *p = find("Parent"), *c = find("Child"), *l = find("Lamp");
    CHECK(p && c && l);
    if (!p || !c || !l) return;
    CHECK(close(p->position.x, 1) && close(p->position.z, 3) && close(p->hotPoint.x, 2) && close(p->hotPoint.y, 3) && close(p->scale, 0.5));
    CHECK(close(p->affiScale.x, 2) && close(p->affiScale.z, 4));
    // The child's place: 4 - 1 from the parent's hot point, halved by the parent's uniform scale.
    CHECK(close(c->position.x - p->hotPoint.x, 1.5) && close(c->position.y - p->hotPoint.y, -0.5));
    CHECK(close(c->affiScale.x, 1) && close(c->affiScale.y, 6) && close(c->affiScale.z, 4) && close(c->scale, 0.5) && close(c->hotPoint.x, 0.5));
    CHECK(close(l->position.z, 9) && r.says("KHR_lights_punctual"));
    CHECK(r.says("\"ambient\":[0.25,0.125,0.5]"));

    // The old path is the same free form as the new one.
    std::string outline = "st -1,-1\nss {\ns1 1,-1\ns1 1,1\ns1 -1,1\ns1 -1,-1\n}\n";
    auto side = [](double y, double half) {
        std::string s = number(y);
        return "evt 0," + s + "," + number(half) + "\nevb 0," + s + "," + number(-half) + "\nevl " + number(half) + "," + s + ",0\nevr " + number(-half) + "," + s + ",0\n";
    };
    auto old = [&](double y, double envelope, const std::string& section, double half) {
        return "v3 {\np3 0," + number(y) + ",0\n" + section + side(envelope, half) + "}\n";
    };
    std::string ends = "sct 1\nscb 1\nscl 1\nscr 1\n}\n";
    std::string path = old(-1.5, -1.5, "cs {\npv {\nbb2D 0,0,0,0\npg {\np2 {\n" + outline + "}\n}\n}\nfl 1\n" + ends, 1) + old(-1.5, -0.5, "", 2) +
                       old(1.5, 0.5, "", 2) + old(1.5, 1.5, "cs {\nfl 1\n" + ends, 1);
    auto f = run(scene(master("ex", "F", "pi 0\nph {\n" + path + "}\n"), instance("F", "F")));
    std::string rib = "\ntpc 2,1\ntv 1,0\ntnc 2,1\nbpc 2,1\nbv 1,0\nbnc 2,1\nlpc 2,1\nlv 1,0\nlnc 2,1\nrpc 2,1\nrv 1,0\nrnc 2,1\n";
    auto sap = [&](double y, const std::string& section) {
        std::string at = " 0," + number(y) + ",0\n";
        return "sap {\ncpc" + at + "cv" + at + "cnc" + at + rib.substr(1) + "cs {\n" + section + "fl 1\n}\n}\n";
    };
    auto g = run(scene(master("ex", "F", "pi 0\nph {\n" + sap(-1.5, "pv {\nbb2D 0,0,0,0\npg {\np2 {\n" + outline + "}\n}\n}\n") + sap(1.5, "") + "}\n"), instance("F", "F")));
    CHECK(f.report.triangles == g.report.triangles);
    auto a = bounds(f, 0, "max"), b = bounds(g, 0, "max");
    CHECK(close(a.at(0), b.at(0)) && close(a.at(1), b.at(1)) && close(a.at(2), b.at(2)) && a.at(0) > 1.5);
}

// Two pyramids' worth of a model: a box of six quads, written as Amapi and as 3D Studio do.
void models() {
    std::string bytes;
    auto put = [&](uint32_t v, int size, bool big) {
        for (int i = 0; i < size; ++i) bytes += char(v >> 8 * (big ? size - 1 - i : i));
    };
    auto real = [&](float f, bool big) {
        uint32_t v;
        std::memcpy(&v, &f, 4), put(v, 4, big);
    };
    const int faces[6][4] = {{0, 1, 3, 2}, {4, 6, 7, 5}, {0, 4, 5, 1}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 5, 7, 3}};
    auto block = [&](const std::string& tag, const std::string& inside) {
        std::string before = std::exchange(bytes, "");
        bytes = before + tag, put(uint32_t(inside.size()), 4, true), bytes += inside;
    };
    auto geometry = [&](bool curve) {
        std::string before = std::exchange(bytes, "");
        put(0, 3, true);
        for (uint32_t n : {8u, curve ? 2u : 0u, curve ? 0u : 6u, curve ? 0u : 30u}) put(n, 4, true);
        bytes += std::string(20, '\0');
        for (int i = 0; i < 8; ++i) real(float(i & 1) * 8, true), real(float(i >> 1 & 1) * 16, true), real(float(i >> 2) * 24, true), put(0, 4, true);
        if (curve) put(0, 4, true), put(1, 4, true), put(1, 4, true), put(3, 4, true);
        else
            for (auto& f : faces) {
                put(4, 4, true);
                for (int k : f) put(uint32_t(k), 4, true);
            }
        return std::exchange(bytes, before);
    };
    std::string box = geometry(false), curve = geometry(true);
    auto shape = [&](const std::string& name, const std::string& inside) {
        std::string before = std::exchange(bytes, "");
        block("blokgeom", inside), block("blokname", name + std::string(20 - name.size(), '\0')), bytes += "eof ";
        return std::exchange(bytes, before);
    };
    bytes = "AMAP", put(1, 4, true);
    std::string one = shape("Box", box), two = shape("Line", curve);
    block("BLOKSHAP", one), block("BLOKSHAP", two);
    std::string group(4, '\0');
    group[3] = 1, group += one;
    std::string inner = std::exchange(bytes, "");
    block("blokgrup", group), bytes += "eof ";
    std::string nested = std::exchange(bytes, inner);
    block("BLOKSHAP", nested), bytes += "EOF ";
    std::vector<uint8_t> file(bytes.begin(), bytes.end());
    CHECK(isA3d(file) && !is3ds(file));
    Model m = readA3d(file);
    CHECK(m.parts.size() == 3 && m.parts[0].name == "Box" && m.parts[1].faces.empty() && m.parts[2].faces.size() == 6);
    CHECK(close(m.parts[0].points[7].x, 3) && close(m.parts[0].points[7].y, 2) && close(m.parts[0].points[7].z, 1));
    Result r;
    r.report = convertModel(m, {}, r.document);
    CHECK(r.report.triangles == 24 && r.report.nodes == 2 && r.report.warnings.size() == 1);
    // Sharp edges: each face has its own normals.
    CHECK(list(r.root()["accessors"][0].find("count")).at(0) == 24 && !r.says("doubleSided"));
    ConvertOptions all;
    all.hidden = true;
    Result h;
    h.report = convertModel(m, all, h.document);
    CHECK(h.report.nodes == 3 && h.says("\"mode\":1"));
    for (size_t cut : {size_t(20), file.size() / 2, file.size() - 30}) {
        bool thrown = false;
        try {
            readA3d({file.begin(), file.begin() + long(cut)});
        } catch (const std::runtime_error&) {
            thrown = true;
        }
        CHECK(thrown);
    }

    auto chunk = [&](uint32_t type, const std::string& inside) {
        std::string before = std::exchange(bytes, "");
        put(type, 2, false), put(uint32_t(inside.size()) + 6, 4, false), bytes += inside;
        return std::exchange(bytes, before);
    };
    auto made = [&](auto&& write) {
        std::string before = std::exchange(bytes, "");
        write();
        return std::exchange(bytes, before);
    };
    std::string points = made([&] {
        put(8, 2, false);
        for (int i = 0; i < 8; ++i) real(float(i & 1), false), real(float(i >> 1 & 1) * 2, false), real(float(i >> 2) * 3, false);
    });
    std::string use = chunk(0x4130, made([&] { bytes += "Red", put(0, 1, false), put(2, 2, false), put(0, 2, false), put(1, 2, false); }));
    std::string triangles = made([&] {
        put(12, 2, false);
        for (auto& f : faces)
            for (int k : {1, 2}) put(uint32_t(f[0]), 2, false), put(uint32_t(f[k + 1]), 2, false), put(uint32_t(f[k]), 2, false), put(7, 2, false);
    }) + use;
    std::string red = chunk(0xafff, chunk(0xa000, std::string("Red\0", 4)) + chunk(0xa020, chunk(0x11, "\xff" + std::string(2, '\0'))));
    std::string object = chunk(0x4000, std::string("Box\0", 4) + chunk(0x4100, chunk(0x4110, points) + chunk(0x4120, triangles)));
    std::string whole = chunk(0x4d4d, chunk(0x3d3d, red + object));
    std::vector<uint8_t> studio(whole.begin(), whole.end());
    CHECK(is3ds(studio) && !isA3d(studio));
    Model s = read3ds(studio);
    CHECK(s.parts.size() == 1 && s.parts[0].faces.size() == 12 && s.materials.size() == 1 && s.parts[0].materials[1] == 0 && s.parts[0].materials[2] == -1);
    CHECK(close(s.parts[0].points[7].y, 3) && close(s.parts[0].points[7].z, -2));
    Result t;
    t.report = convertModel(s, {}, t.document);
    CHECK(t.report.triangles == 12 && t.report.materials == 2 && t.says("\"baseColorFactor\":[1,0,0,1]"));
}

void files() {
    namespace fs = std::filesystem;
    fs::path dir = fs::temp_directory_path() / ("rd4-to-gltf-test-" + std::to_string(std::hash<std::string>{}(fs::current_path().string())));
    fs::create_directories(dir);
    auto r = run(scene(primitive("sp", "S"), instance("S", "S")));
    r.document.save((dir / "a.glb").string());
    std::ifstream in(dir / "a.glb", std::ios::binary);
    std::string data((std::istreambuf_iterator<char>(in)), {});
    uint32_t head[5];
    CHECK(data.size() > sizeof head);
    std::memcpy(head, data.data(), sizeof head);
    CHECK(head[0] == 0x46546C67 && head[1] == 2 && head[2] == data.size() && head[4] == 0x4E4F534A);
    CHECK(data.size() % 4 == 0);
    auto g = run(scene(primitive("sp", "S"), instance("S", "S")));
    g.document.save((dir / "b.gltf").string());
    CHECK(fs::exists(dir / "b.gltf") && fs::exists(dir / "b.bin"));
    in.close();
    fs::remove_all(dir);
}

void compact() {
    // Smooth colours come through a JPEG almost as they were; odd sizes fill up their last blocks.
    for (int channels : {1, 3})
        for (bool half : {false, true}) {
            Image in(37, 21, channels);
            for (int y = 0; y < in.height; ++y)
                for (int x = 0; x < in.width; ++x)
                    for (int c = 0; c < channels; ++c) in.at(x, y)[c] = uint8_t(c == 0 ? 40 + 5 * x : c == 1 ? 200 - 6 * y : 90 + 2 * x + y);
            Image out = readPicture(encodeJpeg(in, 92, half));
            CHECK(out.width == 37 && out.height == 21);
            int worst = 0;
            for (int y = 0; y < in.height; ++y)
                for (int x = 0; x < in.width; ++x)
                    for (int c = 0; c < channels; ++c) worst = std::max(worst, std::abs(in.at(x, y)[c] - out.at(x, y)[c]));
            CHECK(worst <= (half ? 16 : 10));
        }
    // Noise needs all of the codes, one colour nearly none.
    Image noise(64, 64, 3), flat(64, 64, 3, 77);
    uint32_t seed = 1;
    for (auto& b : noise.data) b = uint8_t((seed = seed * 1664525 + 1013904223) >> 24);
    CHECK(readPicture(encodeJpeg(noise, 100, false)).width == 64 && readPicture(encodeJpeg(noise, 5, true)).width == 64);
    CHECK(std::abs(readPicture(encodeJpeg(flat, 90, true)).at(63, 63)[1] - 77) <= 2);

    CHECK(encodePalettePng(noise).empty());
    auto palette = encodePalettePng(flat);
    CHECK(palette.size() > 40 && palette[24] == 1 && palette[25] == 3 && palette.size() < encodePng(flat).size());

    auto files = [](const std::filesystem::path& p) {
        std::ifstream in(p, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in), {});
    };
    namespace fs = std::filesystem;
    fs::path dir = fs::temp_directory_path() / ("rd4-compact-" + std::to_string(std::random_device{}()));
    fs::create_directories(dir / "a b");
    std::string text = scene(primitive("sp", "Q"), instance("Q", "Q", "po 3,0,0\n", shader(kMap)) + instance("Q", "R", "po 0,5,0\n", shader(kMap)), kPicture);
    run(text).document.save((dir / "plain.glb").string());
    for (const char* name : {"one.glb", "a b/two.glb"}) {
        auto r = run(text);
        r.document.compact();
        CHECK(r.says("\"extensionsRequired\":[\"KHR_mesh_quantization\"]"));
        CHECK(r.says("\"componentType\":5122") && r.says("\"componentType\":5120") && r.says("\"normalized\":true") && r.says("\"byteStride\":8"));
        r.document.save((dir / name).string(), (dir / "textures").string());
    }
    CHECK(fs::file_size(dir / "one.glb") * 4 < fs::file_size(dir / "plain.glb") * 3);
    CHECK(files(dir / "one.glb").find("\"uri\":\"textures/") != std::string::npos);
    CHECK(files(dir / "a b/two.glb").find("\"uri\":\"../textures/") != std::string::npos);
    size_t shared = 0;
    for (auto& e : fs::directory_iterator(dir / "textures")) shared += e.path().extension() == ".png" || e.path().extension() == ".jpg";
    CHECK(shared == size_t(std::distance(fs::directory_iterator(dir / "textures"), {})) && shared == 1);

    // A node that stands still takes the measure itself; one that moves gets a node below for it.
    std::string turn = "po 0,0,0\nATra {\nORIE {\ntime 0\nROTA 1,0,0,0,0\nvoid 0\ntime 1800\nROTA 0,0,0,1,0\nvoid 0\n}\n}\n";
    for (bool moves : {false, true}) {
        auto r = run(scene(primitive("cube", "Q"), instance("Q", "Q", moves ? turn : "po 3,0,0\n"), "", 1800));
        size_t nodes = r.document.root["nodes"].size();
        r.document.compact();
        CHECK(r.document.root["nodes"].size() == nodes + (moves ? 1 : 0));
        CHECK(r.says("\"min\":[-32767,-32767,-32767]") && r.says("\"max\":[32767,32767,32767]"));
    }
    fs::remove_all(dir);
}

}  // namespace

int main() {
    const std::pair<const char*, void (*)()> tests[] = {
        {"chunks", chunks}, {"primitives", primitives}, {"materials", materials}, {"ambient glow", ambientGlow}, {"pictures", pictures}, {"movement", movement},
        {"hidden", hidden}, {"bare instance", bareInstance}, {"cameras and lights", camerasAndLights}, {"free forms", freeForms}, {"first version", firstVersion},
        {"models", models}, {"compact", compact}, {"files", files}};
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
