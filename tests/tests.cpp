// Small hand-written scenes, converted and looked into.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>

#include "Converter.hpp"
#include "FreeForm.hpp"
#include "Image.hpp"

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

void pictures() {
    // Two by two pixels: red, green / blue, white; uncompressed tiles do not occur, so runs of PackBits.
    std::string image = "SUBT {\nIMAP {\nROBJ {\nIDEN {\nREFN 5\nTIME \"1\"\n}\nDATA {\nstor 0\nw 2\nh 2\ndpth 32\ntils 2,2\nTDTA {\n"
                        "TILE $FFFFFFFF\r03FF0000FF0300FF00FF030000FFFF$\n}\n}\n}\n}\n}\n";
    std::string map = "smap {\nMInf {\ntile 0\nseam 0\ncnth 1\ncntv 1\nflph 0\nflpv 0\nrotc 0\nintp 1\ninvC 0\n}\nprkd 0\nCMAp {\nIMAP 0\n"
                      "MDTA {\nREFN 5\nTIME \"1\"\n}\n}\nwhit 0\n}\n";
    auto r = run(scene(primitive("cube", "Q"), instance("Q", "Q", "po 0,0,0\n", shader(map)), image));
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

}  // namespace

int main() {
    const std::pair<const char*, void (*)()> tests[] = {
        {"chunks", chunks}, {"primitives", primitives}, {"materials", materials}, {"pictures", pictures}, {"movement", movement},
        {"hidden", hidden}, {"bare instance", bareInstance}, {"cameras and lights", camerasAndLights}, {"free forms", freeForms}, {"files", files}};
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
