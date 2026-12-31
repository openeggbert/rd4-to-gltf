#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "Converter.hpp"
#include "Model.hpp"
#include "MaxConverter.hpp"

namespace fs = std::filesystem;

namespace {

constexpr const char* kUsage = R"(rd4-to-gltf: converts Ray Dream scenes (.rd3, .rd4, .rds),
3D Studio MAX scenes of R1 to R3 (.max), and models of Amapi (.a3d) and
3D Studio (.3ds) to glTF 2.0

Usage: rd4-to-gltf [options] INPUT [OUTPUT]
       rd4-to-gltf [options] --out-dir DIR INPUT...

OUTPUT may end in .glb (the default) or .gltf. With --out-dir, INPUT may be files and
directories; directories are searched and their layout is kept.

  --format glb|gltf      the files written with --out-dir (glb)
  --no-animations        only the pose at the start, or at --time
  --time SECONDS         the pose that stands without animation
  --fps N                samples a second where movements are not linear (30)
  --no-cameras           leave the cameras out
  --no-lights            leave the lights out
  --hidden               include the objects that Ray Dream does not render
  --z-up                 keep Ray Dream's axes (glTF's viewers expect Y up)
  --scale S              scale the whole scene
  --ambient-glow         write the ambient light into the materials, as a glow, for viewers
                         that have no surroundings; the lights are adjusted to it
  --compact              smaller files, a little less exact: JPEG pictures, 16-bit positions and
                         8-bit normals (KHR_mesh_quantization), equal data only once
  --share-textures       pictures as files that all scenes share, in "textures" in the output's
                         directory, instead of a copy in each scene
  --texture-size N       the longer side of baked textures (1024)
  --segments N           the segments around spheres, cylinders and cones (64)
  --path-steps N         rings a path segment of a free form (16)
  --section-steps N      points a curve of a cross-section (8)
  --tolerance T          the error allowed when merging flat stretches (0.0002 of the size)
  --font NAME=FILE       a TrueType file for a font of the scene's texts (repeatable)
  --font-dir DIR         search a directory for fonts (repeatable)
  --no-system-fonts      do not search the system's fonts
  --texture NAME=FILE    the file for a picture that a MAX scene refers to (repeatable)
  --texture-dir DIR      search a directory for such pictures (repeatable)
  --quiet                only errors
)";

struct Usage {
    std::string message;
};

std::string utf8(const fs::path& p) {
    auto s = p.u8string();
    return {s.begin(), s.end()};
}

std::string extension(const fs::path& p) {
    std::string e = p.extension().string();
    for (char& c : e) c = char(std::tolower(static_cast<unsigned char>(c)));
    return e;
}

bool isScene(const fs::path& p) {
    std::string e = extension(p);
    return e == ".rd3" || e == ".rd4" || e == ".rds" || e == ".max" || e == ".a3d" || e == ".3ds";
}

rd4::ConvertReport convertFile(const fs::path& in, const rd4::ConvertOptions& options, rd4::GltfDocument& document) {
    std::ifstream file(in, std::ios::binary);
    std::vector<uint8_t> head(512);
    file.read(reinterpret_cast<char*>(head.data()), std::streamsize(head.size()));
    head.resize(size_t(file.gcount()));
    auto whole = [&] {
        file.clear(), file.seekg(0);
        return std::vector<uint8_t>{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
    };
    if (rd4::isA3d(head)) return rd4::convertModel(rd4::readA3d(whole()), options, document);
    if (rd4::is3ds(head)) return rd4::convertModel(rd4::read3ds(whole()), options, document);
    if (rd4::max::File::recognizes(head)) {
        std::vector<uint8_t> all = whole();
        rd4::max::Scene scene(std::move(all));
        return rd4::convertMax(scene, in.parent_path().string(), options, document);
    }
    return rd4::convert(*rd4::readScene(rd4::parseFile(in.string())), options, document);
}

}  // namespace

int main(int argc, char** argv) {
    rd4::ConvertOptions options;
    std::vector<fs::path> inputs;
    std::string outDir, format = "glb";
    bool quiet = false, compact = false, share = false;
    try {
        for (int i = 1; i < argc; ++i) {
            std::string a = argv[i];
            auto value = [&]() -> std::string {
                if (i + 1 >= argc) throw Usage{a + " needs a value"};
                return argv[++i];
            };
            auto number = [&](double low, double high) {
                std::string v = value();
                char* end = nullptr;
                double d = std::strtod(v.c_str(), &end);
                if (v.empty() || *end || !(d >= low && d <= high)) throw Usage{a + ": bad value \"" + v + "\""};
                return d;
            };
            if (a == "-h" || a == "--help") return std::fputs(kUsage, stdout), 0;
            else if (a == "--out-dir") outDir = value();
            else if (a == "--format") {
                format = value();
                if (format != "glb" && format != "gltf") throw Usage{"--format is glb or gltf"};
            } else if (a == "--no-animations") options.animations = false;
            else if (a == "--time") options.time = number(0, 1e6);
            else if (a == "--fps") options.samplesPerSecond = number(0.1, 1000);
            else if (a == "--no-cameras") options.cameras = false;
            else if (a == "--no-lights") options.lights = false;
            else if (a == "--hidden") options.hidden = true;
            else if (a == "--z-up") options.zUp = true;
            else if (a == "--scale") options.scale = number(1e-9, 1e9);
            else if (a == "--ambient-glow") options.ambientGlow = true;
            else if (a == "--compact") compact = true;
            else if (a == "--share-textures") share = true;
            else if (a == "--texture-size") options.textureSize = int(number(16, 8192));
            else if (a == "--segments") options.detail.roundSegments = int(number(4, 1024)) / 2 * 2;
            else if (a == "--path-steps") options.detail.pathSteps = int(number(1, 256));
            else if (a == "--section-steps") options.detail.sectionSteps = int(number(1, 256));
            else if (a == "--tolerance") options.detail.tolerance = number(0, 1);
            else if (a == "--font") {
                std::string v = value();
                size_t eq = v.find('=');
                if (eq == std::string::npos) throw Usage{"--font needs NAME=FILE"};
                options.fontFiles[v.substr(0, eq)] = v.substr(eq + 1);
            } else if (a == "--font-dir") options.fontDirectories.push_back(value());
            else if (a == "--no-system-fonts") options.systemFonts = false;
            else if (a == "--texture") {
                std::string v = value();
                size_t eq = v.find('=');
                if (eq == std::string::npos) throw Usage{"--texture needs NAME=FILE"};
                options.textureFiles[v.substr(0, eq)] = v.substr(eq + 1);
            } else if (a == "--texture-dir") options.textureDirectories.push_back(value());
            else if (a == "--quiet") quiet = true;
            else if (a.size() > 1 && a[0] == '-') throw Usage{"unknown option " + a};
            else inputs.emplace_back(a);
        }
        if (inputs.empty()) throw Usage{"no input"};
        if (outDir.empty() && inputs.size() > 2) throw Usage{"several inputs need --out-dir"};
    } catch (const Usage& u) {
        std::fprintf(stderr, "rd4-to-gltf: %s (see --help)\n", u.message.c_str());
        return 2;
    }

    std::vector<std::pair<fs::path, fs::path>> jobs;
    if (outDir.empty()) {
        fs::path out = inputs.size() == 2 ? inputs[1] : fs::path(inputs[0]).replace_extension(".glb");
        jobs.push_back({inputs[0], out});
    } else {
        std::vector<std::pair<fs::path, fs::path>> found;    // the file and its place in the output
        for (auto& in : inputs) {
            std::error_code ec;
            if (!fs::is_directory(in, ec)) {
                found.push_back({in, in.filename()});
                continue;
            }
            for (auto& e : fs::recursive_directory_iterator(in, ec))
                if (e.is_regular_file() && isScene(e.path())) found.push_back({e.path(), e.path().lexically_relative(in)});
        }
        std::sort(found.begin(), found.end());
        // A scene may exist both as .rd4 and .rds.
        std::map<fs::path, int> stems;
        std::set<fs::path> taken;
        for (auto& [in, to] : found) ++stems[fs::path(to).replace_extension()];
        for (auto& [in, to] : found) {
            fs::path out = fs::path(to).replace_extension();
            if (stems[out] > 1) out += "_" + extension(to).substr(1);
            // Files of the same name from different places.
            fs::path plain = out;
            for (int n = 2; !taken.insert(out).second; ++n) out = plain, out += "_" + std::to_string(n);
            out += "." + format;
            jobs.push_back({in, fs::path(outDir) / out});
        }
    }

    int failed = 0;
    for (auto& [in, out] : jobs) {
        try {
            options.name = utf8(in.stem());
            rd4::GltfDocument document;
            auto r = convertFile(in, options, document);
            if (out.has_parent_path()) fs::create_directories(out.parent_path());
            if (compact) document.compact();
            fs::path textures = (outDir.empty() ? fs::absolute(out).parent_path() : fs::path(outDir)) / "textures";
            document.save(out.string(), share ? textures.string() : "");
            if (quiet) continue;
            std::printf("%s: %zu nodes, %zu meshes, %zu triangles, %zu materials, %zu textures", utf8(out).c_str(), r.nodes,
                        r.meshes, r.triangles, r.materials, r.textures);
            if (r.channels) std::printf(", %zu animated channels over %.2f s", r.channels, r.seconds);
            std::printf("\n");
            for (auto& w : r.warnings) std::printf("  warning: %s\n", w.c_str());
        } catch (const std::exception& e) {
            std::fprintf(stderr, "%s: %s\n", utf8(in).c_str(), e.what());
            ++failed;
        }
    }
    return failed ? 1 : 0;
}
