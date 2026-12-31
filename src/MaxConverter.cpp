// One node a MAX node, with the same transformations. What only moves the object and not the
// node's children (the "object offset") is put into the mesh. Shapes that change with the time
// - bent bodies, mostly - become morph targets.
#include "MaxConverter.hpp"

#include <array>
#include <filesystem>
#include <fstream>
#include <functional>
#include <numeric>
#include <set>

#include "Animation.hpp"
#include "MaxGeometry.hpp"
#include "Picture.hpp"

namespace rd4 {
namespace {

namespace fs = std::filesystem;
using max::Body;
using max::Material;
using max::Node;
using max::Object;

std::string lower(std::string s) {
    for (char& c : s) c = char(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

// The names of the picture files that a map refers to, without their directories.
void pictureNames(const max::File& file, const Object& o, std::vector<std::string>& out, int depth = 0) {
    std::function<void(const max::Chunk&)> look = [&](const max::Chunk& c) {
        if (c.type == 0x1230 && c.children.empty()) {
            std::string path = c.text();
            out.push_back(path.substr(path.find_last_of("\\/") == std::string::npos ? 0 : path.find_last_of("\\/") + 1));
        }
        for (auto& k : c.children) look(k);
    };
    look(*o.chunk);
    if (depth < 1)
        for (auto& [slot, r] : o.references)
            if (auto* next = file.object(r); next && next->id.super == max::kParamBlock2) pictureNames(file, *next, out, depth + 1);
}

class MaxConverter : AnimationWriter {
public:
    MaxConverter(const max::Scene& scene, const std::string& directory, const ConvertOptions& options, GltfDocument& doc)
        : AnimationWriter(doc, max::kTicksPerSecond), scene_(scene), opt_(options), directory_(directory),
          geometry_(scene, [this](const std::string& w) { warn(w); }) {}

    ConvertReport run() {
        rest_ = opt_.time >= 0 ? opt_.time * ticks_ : scene_.begin;
        from_ = scene_.begin, to_ = opt_.animations ? std::max(scene_.end, from_) : from_;
        Json& asset = doc_.root["asset"];
        asset["version"] = "2.0";
        asset["generator"] = "rd4-to-gltf";
        std::string name = opt_.name.empty() ? "scene" : opt_.name;
        Json root = Json::object();
        root["name"] = name;
        double h = std::sqrt(0.5);
        if (!opt_.zUp) root["rotation"] = Quat{h, -h, 0, 0};
        if (opt_.scale != 1) root["scale"] = V3{opt_.scale, opt_.scale, opt_.scale};
        size_t index = doc_.root["nodes"].push(std::move(root));
        Json s = Json::object();
        s["name"] = name;
        s["nodes"] = Json::array({index});
        environment(s);
        doc_.root["scene"] = 0;
        doc_.root["scenes"] = Json::array({s});
        Json children = Json::array();
        for (auto& n : scene_.nodes)
            if (n.parent < 0)
                if (auto c = node(n)) children.push(*c);
        if (children.size()) doc_.root["nodes"][index]["children"] = std::move(children);
        if (animation_.find("channels")) {
            animation_["name"] = name;
            doc_.root["animations"] = Json::array({animation_});
            report_.channels = animation_.find("channels")->size();
            report_.seconds = (to_ - from_) / ticks_;
        }
        auto count = [&](const char* k) { return doc_.root.find(k) ? doc_.root.find(k)->size() : 0; };
        report_.nodes = count("nodes"), report_.meshes = count("meshes"), report_.materials = count("materials");
        report_.textures = count("images");
        if (!report_.meshes) warn("the scene shows no geometry");
        return std::move(report_);
    }

private:
    void warn(const std::string& text) {
        if (warned_.insert(text).second) report_.warnings.push_back(text);
    }
    double step() const { return ticks_ / std::max(opt_.samplesPerSecond, 0.1); }

    void environment(Json& s) {
        Json& e = s["extras"]["studioMax"];
        e["ambient"] = scene_.ambient;
        e["backdrop"] = scene_.background;
        e["environment"] = V3{};
        if (opt_.ambientGlow) e["ambientInMaterials"] = 1.0;
    }

    // ---- nodes --------------------------------------------------------------------------------

    std::optional<size_t> node(const Node& n) {
        Json children = Json::array();
        for (int c : n.children)
            if (auto i = node(scene_.nodes[size_t(c)])) children.push(*i);
        std::vector<double> keys;
        scene_.keyTimes(n, keys);
        auto rest = scene_.frame(n, rest_);
        // A stretch along turned axes needs a second node that turns back.
        bool turned = std::abs(std::abs(rest.stretch.axes.w) - 1) > 1e-6 && !(rest.stretch.scale.x == rest.stretch.scale.y && rest.stretch.scale.x == rest.stretch.scale.z);
        auto pose = [&](double t) {
            auto f = scene_.frame(n, t);
            return Pose{f.position, turned ? toQuat(toMatrix(f.rotation) * toMatrix(f.stretch.axes)) : f.rotation, f.stretch.scale};
        };
        Json j = Json::object();
        j["name"] = n.name.empty() ? std::string("node") : n.name;
        Json inside = Json::object();
        bool shows = false;
        if (n.geometry && max::Geometry::renders(scene_.file, *n.geometry)) {
            std::vector<double> morphs;
            if (auto m = mesh(n, morphs)) {
                inside["mesh"] = *m, shows = true;
                morphs_ = std::move(morphs);
            }
        }
        auto weights = std::exchange(morphs_, {});
        const Object* o = n.geometry;
        for (int i = 0; o && o->derived && i < 50; ++i) o = o->references.empty() ? nullptr : scene_.file.object(o->references.rbegin()->second);
        bool looks = false;
        if (o && o->id.super == max::kCamera && opt_.cameras) camera(n, *o, inside), looks = true;
        if (o && o->id.super == max::kLight && opt_.lights) looks = light(n, *o, inside) || looks;
        if (!shows && !looks && !children.size()) return std::nullopt;

        Pose p = pose(rest_);
        if (looks) p.scale = {1, 1, 1};
        place(j, p);
        size_t index;
        size_t holder;
        if (turned && !looks) {
            Quat u = rest.stretch.axes;
            inside["name"] = n.name + " stretch";
            inside["rotation"] = Quat{u.w, -u.x, -u.y, -u.z};
            if (children.size()) inside["children"] = std::move(children);
            holder = doc_.root["nodes"].push(std::move(inside));
            j["children"] = Json::array({holder});
            index = doc_.root["nodes"].push(std::move(j));
        } else {
            for (const char* key : {"mesh", "camera", "extensions"})
                if (auto* v = inside.find(key)) j[key] = *v;
            if (children.size()) j["children"] = std::move(children);
            index = holder = doc_.root["nodes"].push(std::move(j));
        }
        if (!keys.empty()) poseAnimation(index, sampleTimes(keys, step()), [&](double t) {
            Pose q = pose(t);
            if (looks) q.scale = {1, 1, 1};
            return q;
        });
        if (!weights.empty()) morphAnimation(holder, weights);
        return index;
    }

    void camera(const Node& n, const Object& o, Json& out) {
        max::Parameters p(scene_.controls, scene_.file.reference(o, 0));
        double aspect = scene_.width * scene_.pixelAspect / scene_.height;
        // MAX's angle is the one across the picture.
        auto angle = [&](double t) { return 2 * std::atan(std::tan(std::clamp(p.number(0, t, kPi / 4), 0.001, 3.1) / 2) / aspect); };
        Json c = Json::object();
        c["name"] = n.name;
        c["type"] = "perspective";
        Json& v = c["perspective"];
        v["aspectRatio"] = aspect, v["yfov"] = angle(rest_), v["znear"] = 1.0, v["zfar"] = 100000.0;
        size_t index = doc_.root["cameras"].push(std::move(c));
        out["camera"] = index;
        std::vector<double> keys;
        p.keyTimes(keys);
        if (!keys.empty())
            pointerAnimation("/cameras/" + std::to_string(index) + "/perspective/yfov", sampleTimes(keys, step()),
                             [&](double t) { return Numbers{angle(t)}; }, 1e-4);
    }

    bool light(const Node& n, const Object& o, Json& out) {
        enum : uint32_t { kOmni = 0x1011, kTargetSpot = 0x1012, kDirectional = 0x1013, kFreeSpot = 0x1014, kTargetDirectional = 0x1015 };
        max::Parameters p(scene_.controls, scene_.file.reference(o, 0));
        const max::Chunk* on = o.child(0x2580);
        if (on && !on->bytes.get<uint16_t>(0)) return false;
        auto colour = [&](double t) { return p.colour(0, t, {1, 1, 1}) * p.number(1, t, 1); };
        auto brightest = [](V3 c) { return std::max({c.x, c.y, c.z}); };
        V3 c = linear(colour(rest_), opt_.ambientGlow ? scene_.ambient : V3{});
        double strongest = brightest(c), perStrength = kPi;
        if (strongest <= 0) return false;         // MAX's lights can take light away; glTF's cannot
        Json j = Json::object();
        j["name"] = n.name;
        j["color"] = c * (1 / strongest);
        double distance = std::max(length(scene_.world(n, rest_).translation - centre()), 1e-3);
        Json& original = j["extras"]["studioMax"];
        const max::Chunk* shadow = o.child(0x2570);
        original["shadow"] = !shadow || shadow->bytes.get<uint16_t>(0) ? 1.0 : 0.0;
        if (o.id.a == kDirectional || o.id.a == kTargetDirectional) {
            j["type"] = "directional";
        } else {
            // MAX's lights do not fade with the distance: the strength is the one at the scene.
            original["distance"] = distance, perStrength *= distance * distance;
            j["type"] = o.id.a == kOmni ? "point" : "spot";
            if (o.id.a != kOmni) {
                // The angles of the hot spot and of the edge; R1 has fewer numbers before them.
                int first = p.size() > 11 ? 4 : 2;
                double outer = std::clamp(p.number(first + 1, rest_, 45) / 2 * kPi / 180, 0.01, kPi / 2 - 0.001);
                j["spot"]["innerConeAngle"] = std::clamp(p.number(first, rest_, 43) / 2 * kPi / 180, 0.0, outer - 0.001);
                j["spot"]["outerConeAngle"] = outer;
            }
        }
        j["intensity"] = strongest * perStrength;
        doc_.useExtension("KHR_lights_punctual");
        out["extensions"]["KHR_lights_punctual"]["light"] = doc_.root["extensions"]["KHR_lights_punctual"]["lights"].push(std::move(j));
        return true;
    }

    V3 centre() {
        if (centre_) return *centre_;
        V3 sum;
        int count = 0;
        for (auto& n : scene_.nodes)
            if (n.geometry && max::Geometry::renders(scene_.file, *n.geometry)) sum += scene_.world(n, rest_).translation, ++count;
        centre_ = count ? sum * (1.0 / count) : V3{};
        return *centre_;
    }

    // ---- meshes -------------------------------------------------------------------------------

    // The vertices of a body: its corners, put together where point, smoothing, coordinates and
    // material are the same.
    struct Surface {
        struct Vertex {
            uint32_t point, normal;
            V3 map;
        };
        std::vector<Vertex> vertices;
        std::map<uint16_t, std::vector<uint32_t>> indices;       // by material
        max::Normals normals;
    };

    static Surface surface(const Body& b) {
        Surface s;
        s.normals = max::smoothNormals(b);
        std::map<std::tuple<uint32_t, uint32_t, uint16_t, int64_t, int64_t>, uint32_t> made;
        for (uint32_t f = 0; f < b.faces.size(); ++f)
            for (uint32_t k = 0; k < 3; ++k) {
                auto& face = b.faces[f];
                V3 m = b.mapped ? face.map[k] : V3{};
                uint32_t normal = s.normals.of[f][k];
                auto key = std::tuple(face.v[k], normal, face.material, std::llround(m.x * 1e6), std::llround(m.y * 1e6));
                auto [it, fresh] = made.emplace(key, uint32_t(s.vertices.size()));
                if (fresh) s.vertices.push_back({face.v[k], normal, m});
                s.indices[face.material].push_back(it->second);
            }
        return s;
    }

    // The normals of the same body in another pose.
    static std::vector<V3> normals(const Body& b, const Surface& s) {
        std::vector<V3> n(s.normals.normals.size());
        for (size_t f = 0; f < b.faces.size(); ++f) {
            auto& face = b.faces[f];
            V3 across = cross(b.points[face.v[1]] - b.points[face.v[0]], b.points[face.v[2]] - b.points[face.v[0]]);
            for (size_t k = 0; k < 3; ++k) n[s.normals.of[f][k]] += face.cut() ? face.normal[k] : across;
        }
        for (V3& v : n) v = normalized(v);
        return n;
    }

    // The node's object at a time, with its offset from the node.
    Body body(const Node& n, double t) const {
        Body b;
        b.append(geometry_.evaluate(*n.geometry, t), n.offset);
        std::erase_if(b.faces, [&](const Body::Face& f) { return f.v[0] == f.v[1] || f.v[1] == f.v[2] || f.v[0] == f.v[2]; });
        return b;
    }

    std::optional<size_t> mesh(const Node& n, std::vector<double>& morphs) {
        std::vector<double> keys;
        geometry_.keyTimes(*n.geometry, keys);
        bool moves = !keys.empty() && to_ > from_;
        std::string id = std::to_string(n.geometry - scene_.file.objects().data()) + '/' + (n.material ? std::to_string(n.material - scene_.file.objects().data()) : "");
        for (int i = 0; i < 4; ++i)
            for (int k = 0; k < 3; ++k) id += ',' + std::to_string(i < 3 ? n.offset.linear.m[i][k] : n.offset.translation[k]);
        // What an object reflects depends on where it stands.
        if (reflects(n.material)) id += "|at " + std::to_string(&n - scene_.nodes.data());
        if (auto it = meshes_.find(id); it != meshes_.end()) {
            morphs = morphTimes_[id];
            return it->second;
        }
        Body b = body(n, moves ? from_ : rest_);
        const Object* solid = solidMap(n.material);
        std::optional<Image> painting;
        if (solid && !b.faces.empty()) painting = solidPicture(*solid, b);
        if (b.faces.empty()) {
            warn("\"" + n.name + "\" has no surface");
            return std::nullopt;
        }
        Surface s = surface(b);
        std::vector<std::pair<std::vector<V3>, std::vector<V3>>> targets;
        if (moves) targets = morphTargets(n, b, s, keys, morphs);

        const std::vector<V3>& normal = s.normals.normals;
        // The body is closed when each edge has a neighbour in the other direction.
        std::set<std::pair<uint32_t, uint32_t>> edges;
        for (auto& f : b.faces)
            for (size_t k = 0; k < 3; ++k) edges.insert({f.v[k], f.v[(k + 1) % 3]});
        bool closed = std::all_of(edges.begin(), edges.end(), [&](auto& e) { return edges.count({e.second, e.first}) > 0; });

        Json primitives = Json::array();
        for (auto& [part, indices] : s.indices) {
            Covering cover = covering(n.material, part, b.mapped, closed, painting ? &*painting : nullptr, n.name);
            if (cover.mirror && targets.empty()) {
                primitives.push(mirroring(n, b, s, indices, cover));
                continue;
            }
            std::vector<int64_t> index(s.vertices.size(), -1);
            std::vector<uint32_t> order, own;
            for (uint32_t v : indices) {
                if (index[v] < 0) index[v] = int64_t(order.size()), order.push_back(v);
                own.push_back(uint32_t(index[v]));
            }
            auto put = [&](const std::function<V3(const Surface::Vertex&)>& value, bool bounds) {
                std::vector<float> f;
                for (uint32_t v : order) {
                    V3 x = value(s.vertices[v]);
                    f.insert(f.end(), {float(x.x), float(x.y), float(x.z)});
                }
                return doc_.addFloats(std::move(f), 3, true, bounds);
            };
            Json primitive = Json::object();
            Json& attributes = primitive["attributes"];
            attributes["POSITION"] = put([&](auto& v) { return b.points[v.point]; }, true);
            attributes["NORMAL"] = put([&](auto& v) { return normal[v.normal]; }, false);
            for (size_t set = 0; set < cover.coordinates.size(); ++set) {
                std::vector<float> uv;
                for (uint32_t v : order) {
                    V2 q = cover.coordinates[set].apply(s.vertices[v].map);
                    uv.push_back(float(q.x)), uv.push_back(float(1 - q.y));
                }
                attributes["TEXCOORD_" + std::to_string(set)] = doc_.addFloats(std::move(uv), 2, true, false);
            }
            if (cover.mirror) {
                auto place = mirrorPlaces(n);
                std::vector<float> uv;
                for (uint32_t v : order) {
                    V2 q = place(b.points[s.vertices[v].point], normal[s.vertices[v].normal]);
                    uv.push_back(float(q.x)), uv.push_back(float(1 - q.y));
                }
                attributes["TEXCOORD_" + std::to_string(cover.coordinates.size())] = doc_.addFloats(std::move(uv), 2, true, false);
            }
            primitive["indices"] = doc_.addIndices(own, order.size());
            primitive["material"] = cover.material;
            for (auto& [points, turned] : targets) {
                Json t = Json::object();
                t["POSITION"] = put([&](auto& v) { return points[v.point] - b.points[v.point]; }, true);
                t["NORMAL"] = put([&](auto& v) { return turned[v.normal] - normal[v.normal]; }, false);
                primitive["targets"].push(std::move(t));
            }
            report_.triangles += own.size() / 3;
            primitives.push(std::move(primitive));
        }
        Json m = Json::object();
        m["name"] = n.name;
        m["primitives"] = std::move(primitives);
        if (!targets.empty()) {
            Json w = Json::array();
            for (size_t i = 0; i < targets.size(); ++i) w.push(0.0);
            m["weights"] = std::move(w);
        }
        morphTimes_[id] = morphs;
        return meshes_[id] = doc_.root["meshes"].push(std::move(m));
    }

    // The shapes between which straight lines come close enough to the real movement.
    std::vector<std::pair<std::vector<V3>, std::vector<V3>>> morphTargets(const Node& n, const Body& base, const Surface& s,
                                                                         const std::vector<double>& keys, std::vector<double>& morphs) {
        auto times = sampleTimes(keys, step());
        std::vector<Body> bodies;
        for (double t : times) {
            bodies.push_back(body(n, t));
            if (bodies.back().points.size() != base.points.size() || bodies.back().faces.size() != base.faces.size()) {
                warn("the shape of \"" + n.name + "\" changes its points, so it stands still");
                return {};
            }
        }
        V3 low = base.points[0], high = low;
        for (auto& p : base.points)
            for (int i = 0; i < 3; ++i) low[i] = std::min(low[i], p[i]), high[i] = std::max(high[i], p[i]);
        double tolerance = 0.004 * length(high - low);
        auto apart = [&](size_t a, size_t b, size_t m, double f) {
            double worst = 0;
            for (size_t i = 0; i < base.points.size(); ++i)
                worst = std::max(worst, length(lerp(bodies[a].points[i], bodies[b].points[i], f) - bodies[m].points[i]));
            return worst;
        };
        std::vector<size_t> kept{0};
        for (size_t a = 0; a + 1 < times.size();) {
            size_t b = a + 1;
            auto fits = [&](size_t end) {
                for (size_t m = a + 1; m < end; ++m)
                    if (apart(a, end, m, (times[m] - times[a]) / (times[end] - times[a])) > tolerance) return false;
                return true;
            };
            while (b + 1 < times.size() && fits(b + 1)) ++b;
            kept.push_back(a = b);
        }
        if (std::all_of(kept.begin(), kept.end(), [&](size_t k) { return apart(0, 0, k, 0) < 0.02 * tolerance; })) return {};
        std::vector<std::pair<std::vector<V3>, std::vector<V3>>> out;
        for (size_t k : kept) {
            morphs.push_back(times[k]);
            if (k) out.push_back({bodies[k].points, normals(bodies[k], s)});
        }
        return out;
    }

    void morphAnimation(size_t node, const std::vector<double>& keys) {
        // One weight a key after the first; two of them share each moment.
        std::vector<float> in, out;
        for (size_t i = 0; i < keys.size(); ++i) {
            in.push_back(float((keys[i] - from_) / ticks_));
            for (size_t k = 1; k < keys.size(); ++k) out.push_back(k == i ? 1.f : 0.f);
        }
        Json s = Json::object();
        s["input"] = doc_.addFloats(in, 1, false, true);
        s["output"] = doc_.addFloats(out, 1, false, false);
        Json c = Json::object();
        c["sampler"] = animation_["samplers"].push(std::move(s));
        c["target"]["node"] = node;
        c["target"]["path"] = "weights";
        animation_["channels"].push(std::move(c));
    }

    // ---- materials ----------------------------------------------------------------------------

    // Where a picture lies: MAX moves, scales and turns the coordinates about the middle.
    struct Tiling {
        V2 offset, scale{1, 1};
        double turn = 0;
        bool wrapU = true, wrapV = true, mirrorU = false, mirrorV = false;
        V2 apply(V3 m) const {
            double u = (m.x - offset.x - 0.5) * scale.x, v = (m.y - offset.y - 0.5) * scale.y;
            return {u * std::cos(turn) - v * std::sin(turn) + 0.5, u * std::sin(turn) + v * std::cos(turn) + 0.5};
        }
        bool same(const Tiling& o) const { return offset == o.offset && scale == o.scale && turn == o.turn; }
    };
    struct Covering {
        size_t material = 0;
        std::vector<Tiling> coordinates;
        bool mirror = false;              // one more: of the picture that it reflects
    };

    Tiling tiling(const Object& map) const {
        Tiling t;
        const Object* uv = scene_.file.reference(map, 0);
        if (!uv || uv->id.super != 0xc20) return t;
        max::Parameters p(scene_.controls, scene_.file.reference(*uv, 0));
        t.offset = {p.number(0, rest_), p.number(1, rest_)};
        t.scale = {p.number(2, rest_, 1), p.number(3, rest_, 1)};
        t.turn = p.number(p.size() > 11 ? 6 : 4, rest_);       // R1 has one angle, later versions three
        if (auto* f = uv->child(0x9002)) {
            uint32_t flags = f->bytes.get<uint32_t>(0);
            t.wrapU = flags & 1, t.wrapV = flags & 2, t.mirrorU = flags & 4, t.mirrorV = flags & 8;
        }
        return t;
    }

    // The file of a picture, by its name: as the scene spells it, or converted to another format.
    std::string findPicture(const std::string& name) {
        if (auto it = opt_.textureFiles.find(name); it != opt_.textureFiles.end()) return it->second;
        if (pictures_.empty()) {
            pictures_[""] = "";
            std::vector<fs::path> places;
            for (auto& d : opt_.textureDirectories) places.push_back(d);
            std::error_code ec;
            fs::path here = fs::absolute(directory_.empty() ? "." : directory_, ec);
            places.push_back(here), places.push_back(here.parent_path());
            std::vector<fs::path> found;
            for (size_t i = 0; i < places.size(); ++i) {
                bool own = i >= opt_.textureDirectories.size();
                if (own) {
                    std::vector<fs::path> beside;        // the neighbours too, but not all below them
                    for (auto& e : fs::directory_iterator(places[i], ec)) {
                        if (e.is_regular_file(ec)) found.push_back(e.path());
                        else if (e.is_directory(ec)) beside.push_back(e.path());
                    }
                    std::sort(beside.begin(), beside.end());
                    for (auto& d : beside)
                        for (auto& e : fs::directory_iterator(d, ec))
                            if (e.is_regular_file(ec)) found.push_back(e.path());
                } else {
                    for (auto& e : fs::recursive_directory_iterator(places[i], fs::directory_options::skip_permission_denied, ec))
                        if (e.is_regular_file(ec)) found.push_back(e.path());
                }
            }
            for (auto& f : found) pictures_.emplace(lower(f.filename().string()), f.string());
        }
        if (auto it = pictures_.find(lower(name)); it != pictures_.end()) return it->second;
        // Another format, or a name that only goes on.
        std::string stem = lower(fs::path(name).stem().string());
        for (const char* other : {".tif", ".png", ".jpg", ".bmp", ".tga", ".jpeg", ".gif"})
            if (auto it = pictures_.find(stem + other); it != pictures_.end()) {
                warn("the picture \"" + name + "\" is missing, \"" + fs::path(it->second).filename().string() + "\" takes its place");
                return it->second;
            }
        for (auto it = pictures_.lower_bound(stem); stem.size() > 3 && it != pictures_.end() && it->first.starts_with(stem); ++it)
            if (it->first.ends_with(".tif") || it->first.ends_with(".bmp") || it->first.ends_with(".tga")) {
                warn("the picture \"" + name + "\" is missing, \"" + fs::path(it->second).filename().string() + "\" takes its place");
                return it->second;
            }
        return "";
    }

    static std::vector<uint8_t> load(const std::string& path) {
        std::ifstream in(path, std::ios::binary);
        return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    }

    template <class Picture>                  // an Image, or a file as it is
    size_t texture(const Picture& picture, const std::string& name, const Tiling& t) {
        size_t image = doc_.addImage(picture, name);
        auto wrap = [](bool on, bool mirror) { return mirror ? 33648 : on ? 10497 : 33071; };
        auto key = std::tuple(image, wrap(t.wrapU, t.mirrorU), wrap(t.wrapV, t.mirrorV));
        auto [it, fresh] = textures_.emplace(key, 0);
        if (fresh) {
            Json s = Json::object();
            s["magFilter"] = 9729, s["minFilter"] = 9987;
            s["wrapS"] = std::get<1>(key), s["wrapT"] = std::get<2>(key);
            Json j = Json::object();
            j["sampler"] = doc_.root["samplers"].push(std::move(s));
            j["source"] = image;
            it->second = doc_.root["textures"].push(std::move(j));
        }
        return it->second;
    }

    // ---- reflected pictures ---------------------------------------------------------------------

    // glTF has no pictures that are reflected. They are painted on, as the scene's camera sees them.
    std::optional<V3> eye() {
        if (!eyeKnown_) {
            eyeKnown_ = true;
            const Node* chosen = nullptr;
            for (auto& n : scene_.nodes) {
                const Object* o = n.geometry;
                for (int i = 0; o && o->derived && i < 50; ++i) o = o->references.empty() ? nullptr : scene_.file.object(o->references.rbegin()->second);
                if (!o || o->id.super != max::kCamera) continue;
                // Among several the one that is named for it: "render", "rendu".
                if (!chosen || (lower(n.name).find("rend") != std::string::npos && lower(chosen->name).find("rend") == std::string::npos)) chosen = &n;
            }
            if (chosen) eye_ = scene_.world(*chosen, rest_).translation;
        }
        return eye_;
    }

    // Where a reflecting point of a node meets the picture that MAX wraps around the scene as a
    // sphere: its middle lies towards -y, its top is up.
    std::function<V2(V3, V3)> mirrorPlaces(const Node& n) {
        Affine w = scene_.world(n, rest_);
        const M3& m = w.linear;
        V3 a{m.m[0][0], m.m[1][0], m.m[2][0]}, b{m.m[0][1], m.m[1][1], m.m[2][1]}, c{m.m[0][2], m.m[1][2], m.m[2][2]};
        M3 turn = M3::columns(cross(b, c), cross(c, a), cross(a, b));
        auto from = eye();
        return [w, turn, from](V3 point, V3 normal) {
            V3 view = normalized(from ? w * point - *from : V3{0, 1, -0.3}), across = normalized(turn * normal);
            V3 r = view - across * (2 * dot(view, across));
            return V2{std::atan2(r.x, -r.y) / (2 * kPi) + 0.5, std::asin(std::clamp(r.z, -1.0, 1.0)) / kPi + 0.5};
        };
    }

    // The part of a body that reflects a picture. Its triangles are divided until the picture lies
    // on them as it should.
    Json mirroring(const Node& n, const Body& b, const Surface& s, const std::vector<uint32_t>& indices, const Covering& cover) {
        struct Vertex {
            V3 point, normal, map;
            V2 at;
        };
        auto place = mirrorPlaces(n);
        std::vector<Vertex> vertices;
        std::vector<uint32_t> index;
        std::map<uint32_t, uint32_t> known;
        for (uint32_t v : indices) {
            auto [it, fresh] = known.emplace(v, uint32_t(vertices.size()));
            if (fresh) {
                V3 p = b.points[s.vertices[v].point], across = s.normals.normals[s.vertices[v].normal];
                vertices.push_back({p, across, s.vertices[v].map, place(p, across)});
            }
            index.push_back(it->second);
        }
        auto near = [](double u, double other) { return u - std::round(u - other); };         // around the seam
        for (int pass = 0; pass < 5; ++pass) {
            std::map<std::pair<uint32_t, uint32_t>, int64_t> halves;
            auto half = [&](uint32_t i, uint32_t j) -> int64_t {
                auto [it, fresh] = halves.emplace(std::minmax(i, j), -1);
                if (!fresh) return it->second;
                Vertex p = vertices[i], q = vertices[j], m{(p.point + q.point) * 0.5, normalized(p.normal + q.normal, p.normal), (p.map + q.map) * 0.5, {}};
                m.at = place(m.point, m.normal);
                // Towards the poles of the picture a turn means less.
                double across = (near(m.at.x, p.at.x) - p.at.x - (near(q.at.x, p.at.x) - p.at.x) / 2) * std::cos((m.at.y - 0.5) * kPi);
                double up = m.at.y - (p.at.y + q.at.y) / 2;
                if (std::hypot(across, up) > 0.006) it->second = int64_t(vertices.size()), vertices.push_back(m);
                return it->second;
            };
            std::vector<uint32_t> next;
            for (size_t t = 0; t < index.size(); t += 3) {
                uint32_t v[3] = {index[t], index[t + 1], index[t + 2]};
                int64_t h[3] = {half(v[0], v[1]), half(v[1], v[2]), half(v[2], v[0])};
                int cuts = (h[0] >= 0) + (h[1] >= 0) + (h[2] >= 0);
                auto add = [&](int64_t i, int64_t j, int64_t k) { next.insert(next.end(), {uint32_t(i), uint32_t(j), uint32_t(k)}); };
                if (cuts == 3) add(v[0], h[0], h[2]), add(h[0], v[1], h[1]), add(h[2], h[1], v[2]), add(h[0], h[1], h[2]);
                else if (cuts == 0) add(v[0], v[1], v[2]);
                else {
                    int k = 0;                              // begin with the cut side, after the whole one if there is one
                    while (!(h[k] >= 0 && (cuts == 1 || h[(k + 2) % 3] < 0))) ++k;
                    uint32_t a = v[k], c = v[(k + 1) % 3], d = v[(k + 2) % 3];
                    add(a, h[k], d);
                    if (cuts == 1) add(h[k], c, d);
                    else add(h[k], h[(k + 1) % 3], d), add(h[k], c, h[(k + 1) % 3]);
                }
            }
            bool done = next.size() == index.size();
            index = std::move(next);
            if (done) break;
        }
        // Triangles across the seam of the picture go on beyond its edge.
        std::map<std::pair<uint32_t, long>, uint32_t> made;
        std::vector<std::pair<uint32_t, long>> order;
        std::vector<uint32_t> own;
        for (size_t t = 0; t < index.size(); t += 3)
            for (size_t k = 0; k < 3; ++k) {
                long turn = -std::lround(vertices[index[t + k]].at.x - vertices[index[t]].at.x);
                auto [it, fresh] = made.emplace(std::pair(index[t + k], turn), uint32_t(order.size()));
                if (fresh) order.push_back({index[t + k], turn});
                own.push_back(it->second);
            }
        std::vector<float> points, normals, at;
        for (auto& [v, turn] : order) {
            const Vertex& x = vertices[v];
            points.insert(points.end(), {float(x.point.x), float(x.point.y), float(x.point.z)});
            normals.insert(normals.end(), {float(x.normal.x), float(x.normal.y), float(x.normal.z)});
            at.push_back(float(x.at.x + double(turn))), at.push_back(float(1 - x.at.y));
        }
        Json primitive = Json::object();
        Json& attributes = primitive["attributes"];
        attributes["POSITION"] = doc_.addFloats(std::move(points), 3, true, true);
        attributes["NORMAL"] = doc_.addFloats(std::move(normals), 3, true, false);
        for (size_t set = 0; set < cover.coordinates.size(); ++set) {
            std::vector<float> uv;
            for (auto& [v, turn] : order) {
                V2 q = cover.coordinates[set].apply(vertices[v].map);
                uv.push_back(float(q.x)), uv.push_back(float(1 - q.y));
            }
            attributes["TEXCOORD_" + std::to_string(set)] = doc_.addFloats(std::move(uv), 2, true, false);
        }
        attributes["TEXCOORD_" + std::to_string(cover.coordinates.size())] = doc_.addFloats(std::move(at), 2, true, false);
        primitive["indices"] = doc_.addIndices(own, order.size());
        primitive["material"] = cover.material;
        report_.triangles += own.size() / 3;
        return primitive;
    }

    // The file that a material reflects; empty when there is none or it cannot be read.
    std::string mirrorFile(const Material& m) {
        auto* map = m.maps[Material::Reflection].texture;
        if (!map || map->id.a != kBitmap) return "";
        std::vector<std::string> names;
        pictureNames(scene_.file, *map, names);
        std::string path = names.empty() ? "" : findPicture(names[0]);
        return path.empty() || isPng(load(path)) ? "" : path;
    }
    bool reflects(const Object* material) {
        if (!material) return false;
        if (material->id.a == 0x200 && material->id.super == max::kMaterial) {
            for (auto& [slot, r] : material->references)
                if (auto* o = scene_.file.object(r); o && o->id.super == max::kMaterial && reflects(o)) return true;
            return false;
        }
        return material->id.super == max::kMaterial && !mirrorFile(max::readMaterial(scene_, *material, rest_)).empty();
    }

    // The reflected picture, blurred as MAX does. Where the surface shines besides, both together, and
    // the amount becomes 1.
    std::optional<size_t> mirrorTexture(const Material& m, double& amount, V3 besides) {
        std::string path = mirrorFile(m);
        const Object& map = *m.maps[Material::Reflection].texture;
        const Object* uv = scene_.file.reference(map, 0);
        max::Parameters p(scene_.controls, uv ? scene_.file.reference(*uv, 0) : nullptr);
        double blur = std::clamp(p.number(12, rest_), 0.0, 0.5);
        Tiling t;
        t.wrapV = false;
        std::string name = fs::path(path).stem().string() + " reflected";
        try {
            auto file = load(path);
            bool whole = length(besides) < 0.002;
            if (whole && blur < 0.002 && isJpeg(file)) return texture(file, name, t);
            double strength = whole ? 1 : std::exchange(amount, 1);
            Image in = readPicture(file);
            int w = in.width, h = in.height, step = std::max(1, int(blur * std::min(w, h) / 2.5));
            Image out(std::max(4, w / step), std::max(4, h / step), 3);
            // A bell over the picture, which goes on at its sides.
            std::vector<double> half(size_t(out.width) * size_t(h) * 3);
            auto weights = [](double sigma) {
                std::vector<double> v;
                for (int i = 0; i <= int(3 * sigma); ++i) v.push_back(sigma > 0 ? std::exp(-i * i / (2 * sigma * sigma)) : 1);
                return v;
            };
            auto across = weights(blur * w), down = weights(blur * h);
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < out.width; ++x) {
                    int middle = int((x + 0.5) * w / out.width);
                    double sum[3] = {}, all = 0;
                    for (int i = 1 - int(across.size()); i < int(across.size()); ++i) {
                        const uint8_t* q = in.at(((middle + i) % w + w) % w, y);
                        double k = across[size_t(std::abs(i))];
                        for (int c = 0; c < 3; ++c) sum[c] += k * q[c];
                        all += k;
                    }
                    for (int c = 0; c < 3; ++c) half[(size_t(y) * size_t(out.width) + size_t(x)) * 3 + size_t(c)] = sum[c] / all;
                }
            for (int y = 0; y < out.height; ++y)
                for (int x = 0; x < out.width; ++x) {
                    int middle = int((y + 0.5) * h / out.height);
                    double sum[3] = {}, all = 0;
                    for (int i = 1 - int(down.size()); i < int(down.size()); ++i) {
                        double k = down[size_t(std::abs(i))];
                        const double* q = &half[(size_t(std::clamp(middle + i, 0, h - 1)) * size_t(out.width) + size_t(x)) * 3];
                        for (int c = 0; c < 3; ++c) sum[c] += k * q[c];
                        all += k;
                    }
                    for (int c = 0; c < 3; ++c) out.at(x, y)[c] = uint8_t(std::lround(std::clamp(sum[c] / all * strength + besides[c] * 255, 0.0, 255.0)));
                }
            return texture(out, name, t);
        } catch (const std::exception& e) {
            warn("the picture \"" + fs::path(path).filename().string() + "\" was left out: " + e.what());
            return std::nullopt;
        }
    }

    // ---- patterns -----------------------------------------------------------------------------

    enum : uint32_t { kBitmap = 0x240, kNoiseMap = 0x234, kGradient = 0x270, kChecker = 0x200 };

    // The solid pattern that colours an object, if there is one.
    const Object* solidMap(const Object* material) const {
        if (!material || material->id != max::ClassId{2, 0, max::kMaterial}) return nullptr;
        auto* map = max::readMaterial(scene_, *material, rest_).maps[Material::Diffuse].texture;
        return map && map->id.a == kNoiseMap ? map : nullptr;
    }

    V3 noiseColour(const Object& map, V3 at) const {
        max::Parameters p(scene_.controls, scene_.file.reference(map, 1));
        const max::Chunk* kind = map.child(0x1010);
        double size = std::max(p.number(0, rest_, 25), 1e-6), levels = p.number(4, rest_, 3);
        double low = p.number(5, rest_), high = p.number(6, rest_, 1), sum = 0;
        V3 q = at * (1 / size);
        switch (kind ? kind->bytes.get<uint32_t>(0) : 0) {
        case 0: sum = (max::noise(q) + 1) / 2; break;
        case 1:
            for (double f = 1; f <= levels; f *= 2) sum += max::noise(q * f) / f;
            sum = (sum + 1) / 2;
            break;
        default:
            for (double f = 1; f <= levels; f *= 2) sum += std::abs(max::noise(q * f)) / f;
        }
        double f = std::clamp((sum - low) / std::max(high - low, 1e-6), 0.0, 1.0);
        return lerp(p.colour(1, rest_), p.colour(2, rest_, {1, 1, 1}), f);
    }

    // Paints a solid pattern on the body. The faces are laid out by the side they look to, one
    // strip a side, and get their coordinates there.
    Image solidPicture(const Object& map, Body& b) {
        warn("the pattern \"" + map.className + "\" is painted, and does not have MAX's spots");
        struct Strip {
            V3 low{1e300, 1e300, 1e300}, high{-1e300, -1e300, -1e300};
            int across = 0, up = 1;
            double y = 0;
            bool used = false;
        } strips[6];
        auto side = [&](const Body::Face& f) {
            V3 n = cross(b.points[f.v[1]] - b.points[f.v[0]], b.points[f.v[2]] - b.points[f.v[0]]);
            int axis = std::abs(n.x) > std::abs(n.y) && std::abs(n.x) > std::abs(n.z) ? 0 : std::abs(n.y) > std::abs(n.z) ? 1 : 2;
            return 2 * axis + (n[axis] > 0);
        };
        for (auto& f : b.faces) {
            Strip& s = strips[side(f)];
            s.used = true;
            for (uint32_t v : f.v)
                for (int i = 0; i < 3; ++i) s.low[i] = std::min(s.low[i], b.points[v][i]), s.high[i] = std::max(s.high[i], b.points[v][i]);
        }
        double width = 0, height = 0;
        for (int i = 0; i < 6; ++i) {
            Strip& s = strips[i];
            if (!s.used) continue;
            s.across = (i / 2 + 1) % 3, s.up = (i / 2 + 2) % 3;
            if (s.high[s.across] - s.low[s.across] < s.high[s.up] - s.low[s.up]) std::swap(s.across, s.up);
            s.y = height;
            width = std::max(width, s.high[s.across] - s.low[s.across]), height += s.high[s.up] - s.low[s.up];
        }
        double scale = (opt_.textureSize - 16) / std::max({width, height, 1e-9});
        int used = 0;
        for (auto& s : strips) s.y = s.y * scale + 2 * used + 1, used += s.used;      // a gap between the strips
        Image out(std::clamp(int(width * scale) + 3, 4, 8192), std::clamp(int(height * scale) + 14, 4, 8192), 3);
        // The whole strip first, as a plane at the side of the body, then each face at its place.
        auto put = [&](int x, int y, V3 at) {
            if (x < 0 || y < 0 || x >= out.width || y >= out.height) return;
            V3 c = noiseColour(map, at);
            for (int i = 0; i < 3; ++i) out.at(x, y)[i] = uint8_t(std::lround(std::clamp(c[i], 0.0, 1.0) * 255));
        };
        for (int i = 0; i < 6; ++i) {
            Strip& s = strips[i];
            if (!s.used) continue;
            for (int y = -1; y <= int((s.high[s.up] - s.low[s.up]) * scale) + 1; ++y)
                for (int x = 0; x < out.width; ++x) {
                    V3 at;
                    at[s.across] = s.low[s.across] + (x - 0.5) / scale, at[s.up] = s.low[s.up] + (y + 0.5) / scale;
                    at[i / 2] = i % 2 ? s.high[i / 2] : s.low[i / 2];
                    put(x, int(s.y) + y, at);
                }
        }
        for (auto& f : b.faces) {
            int i = side(f);
            Strip& s = strips[i];
            V2 q[3];
            for (size_t k = 0; k < 3; ++k) {
                V3 p = b.points[f.v[k]];
                q[k] = {(p[s.across] - s.low[s.across]) * scale + 1, (p[s.up] - s.low[s.up]) * scale + int(s.y)};
                f.map[k] = {q[k].x / out.width, 1 - q[k].y / out.height, 0};
            }
            double area = cross(q[1] - q[0], q[2] - q[0]);
            if (std::abs(area) < 1e-9) continue;
            V3 p[3] = {b.points[f.v[0]], b.points[f.v[1]], b.points[f.v[2]]};
            if (p[0][i / 2] == p[1][i / 2] && p[1][i / 2] == p[2][i / 2] && p[0][i / 2] == (i % 2 ? s.high[i / 2] : s.low[i / 2])) continue;
            for (int y = int(std::min({q[0].y, q[1].y, q[2].y})); y <= int(std::max({q[0].y, q[1].y, q[2].y})) + 1; ++y)
                for (int x = int(std::min({q[0].x, q[1].x, q[2].x})); x <= int(std::max({q[0].x, q[1].x, q[2].x})) + 1; ++x) {
                    V2 c{x + 0.5, y + 0.5};
                    double g = cross(c - q[0], q[2] - q[0]) / area, h = cross(q[1] - q[0], c - q[0]) / area;
                    if (g < -0.001 || h < -0.001 || g + h > 1.001) continue;
                    put(x, y, p[0] * (1 - g - h) + p[1] * g + p[2] * h);
                }
        }
        b.mapped = true;
        return out;
    }

    // A pattern on the texture coordinates, as a picture.
    std::optional<Image> pattern(const Object& map) const {
        const Object* block = scene_.file.reference(map, 1);
        max::Parameters p(scene_.controls, block);
        Image out(256, 256, 3);
        bool gradient = map.id.a == kGradient;
        if (!gradient && map.id.a != kChecker) return std::nullopt;
        for (int y = 0; y < out.height; ++y)
            for (int x = 0; x < out.width; ++x) {
                double u = (x + 0.5) / out.width, v = 1 - (y + 0.5) / out.height;
                V3 c;
                if (gradient) {               // the first colour on top, the second in the middle
                    double at = p.integer(10) ? std::min(1.0, 2 * std::hypot(u - 0.5, v - 0.5)) : v, middle = std::clamp(p.number(9, rest_, 0.5), 0.001, 0.999);
                    c = at < middle ? lerp(p.colour(2, rest_), p.colour(1, rest_), at / middle) : lerp(p.colour(1, rest_), p.colour(0, rest_), (at - middle) / (1 - middle));
                } else {
                    c = (u < 0.5) == (v < 0.5) ? p.colour(1, rest_) : p.colour(2, rest_, {1, 1, 1});
                }
                for (int i = 0; i < 3; ++i) out.at(x, y)[i] = uint8_t(std::lround(std::clamp(c[i], 0.0, 1.0) * 255));
            }
        return out;
    }

    // The slopes of a grey picture as a normal map.
    std::optional<size_t> bumps(const Object& map, double amount, Tiling& t) {
        std::vector<std::string> names;
        if (map.id.a == kBitmap) pictureNames(scene_.file, map, names);
        std::string path = names.empty() ? "" : findPicture(names[0]);
        if (path.empty()) return std::nullopt;
        t = tiling(map);
        try {
            Image p = readPicture(load(path)), out(p.width, p.height, 3);
            auto height = [&](int x, int y) {
                const uint8_t* q = p.at((x + p.width) % p.width, (y + p.height) % p.height);
                return (q[0] + q[1] + q[2]) / 765.0;
            };
            // MAX's amount is a height in the scene's units, about; the slopes that look alike.
            double steep = 1.2 * amount;
            for (int y = 0; y < p.height; ++y)
                for (int x = 0; x < p.width; ++x) {
                    V3 n = normalized(V3{(height(x - 1, y) - height(x + 1, y)) * steep, (height(x, y + 1) - height(x, y - 1)) * steep, 1});
                    for (int i = 0; i < 3; ++i) out.at(x, y)[i] = uint8_t(std::lround((n[i] * 0.5 + 0.5) * 255));
                }
            return texture(out, fs::path(path).stem().string() + " bumps", t);
        } catch (const std::exception&) {
            return std::nullopt;
        }
    }

    // The picture of a map over a plain colour; nothing when it cannot be shown.
    std::optional<size_t> painted(const Object& map, V3 colour, double amount, Tiling& t) {
        if (auto drawn = pattern(map)) {
            t = tiling(map);
            for (size_t i = 0; i < drawn->data.size(); ++i)
                drawn->data[i] = uint8_t(std::lround(drawn->data[i] * amount + std::clamp(colour[int(i % 3)], 0.0, 1.0) * 255 * (1 - amount)));
            return texture(*drawn, "pattern", t);
        }
        if (map.id.a != kBitmap) {
            warn("the map type \"" + map.className + "\" is not supported");
            return std::nullopt;
        }
        std::vector<std::string> names;
        pictureNames(scene_.file, map, names);
        if (names.empty()) return std::nullopt;
        std::string path = findPicture(names[0]);
        if (path.empty()) {
            warn("the picture \"" + names[0] + "\" is missing");
            return std::nullopt;
        }
        t = tiling(map);
        try {
            auto file = load(path);
            std::string name = fs::path(path).stem().string();
            if (isJpeg(file) || isPng(file)) {            // as it is
                if (amount < 0.999) warn("the picture \"" + names[0] + "\" covers its material fully");
                return texture(file, name, t);
            }
            Image picture = readPicture(file), out(picture.width, picture.height, 3);
            // A picture in a format without transparency in place of one that may have had it: what
            // has the colour of the corner is its background.
            std::string wanted = lower(fs::path(names[0]).extension().string());
            bool keyed = picture.channels == 3 && lower(fs::path(path).extension().string()) == ".bmp" && (wanted == ".tif" || wanted == ".tga");
            std::array<uint8_t, 3> key{picture.data[0], picture.data[1], picture.data[2]};
            for (int y = 0; y < out.height; ++y)
                for (int x = 0; x < out.width; ++x) {
                    const uint8_t* p = picture.at(x, y);
                    double cover = amount * (picture.channels == 4 ? p[3] / 255.0 : 1);
                    if (keyed && std::equal(key.begin(), key.end(), p)) cover = 0;
                    // Beyond a picture that is not repeated the plain colour shows.
                    if ((!t.wrapU && (x == 0 || x + 1 == out.width)) || (!t.wrapV && (y == 0 || y + 1 == out.height))) cover = 0;
                    for (int c = 0; c < 3; ++c) {
                        double under = std::clamp(colour[c], 0.0, 1.0) * 255;
                        // Colours with transparency are stored multiplied by it.
                        double over = picture.channels == 4 ? amount * p[c] + under * (1 - cover) : p[c] * cover + under * (1 - cover);
                        if (cover == 0) over = under;
                        out.at(x, y)[c] = uint8_t(std::lround(std::clamp(over, 0.0, 255.0)));
                    }
                }
            return texture(out, name, t);
        } catch (const std::exception& e) {
            warn("the picture \"" + names[0] + "\" was left out: " + e.what());
            return std::nullopt;
        }
    }

    // "Painting" is the picture of a solid pattern, made for one body.
    Covering covering(const Object* object, uint16_t part, bool mapped, bool closed, const Image* painting, const std::string& body) {
        // A multi/sub-object material: a material for each number.
        if (object && object->id.a == 0x200 && object->id.super == max::kMaterial) {
            std::vector<const Object*> inside;
            for (auto& [slot, r] : object->references)
                if (auto* o = scene_.file.object(r); o && o->id.super == max::kMaterial) inside.push_back(o);
            object = inside.empty() ? nullptr : inside[part % inside.size()];
        }
        std::string id = (object ? std::to_string(object - scene_.file.objects().data()) : "none") + (mapped ? "|mapped" : "") + (closed ? "" : "|open") + (painting ? "|" + body : "");
        if (auto it = coverings_.find(id); it != coverings_.end()) return it->second;
        Covering out;
        Material m;
        if (object && object->id.super == max::kMaterial) m = max::readMaterial(scene_, *object, rest_);
        Json j = Json::object();
        j["name"] = m.name.empty() ? std::string("material") : m.name;
        Json& pbr = j["pbrMetallicRoughness"];
        std::optional<size_t> picture;
        Tiling t;
        auto& diffuse = m.maps[Material::Diffuse];
        if (painting) picture = texture(*painting, m.name, t = Tiling{{}, {1, 1}, 0, false, false});
        else if (diffuse.texture && mapped) picture = painted(*diffuse.texture, m.diffuse, diffuse.amount, t);
        else if (diffuse.texture) warn("the picture on \"" + m.name + "\" has no coordinates");
        double lit = 1 - std::clamp(m.glow, 0.0, 1.0);
        auto& mirror = m.maps[Material::Reflection];
        out.mirror = !mirrorFile(m).empty();
        // MAX's metals scatter only the light that they do not reflect.
        if (out.mirror && m.metal) lit *= 1 - std::clamp(m.strength, 0.0, 1.0);
        V3 factor = picture ? V3{linear(lit), linear(lit), linear(lit)} : linear(m.diffuse * lit);
        if (picture) {
            pbr["baseColorTexture"]["index"] = *picture;
            out.coordinates.push_back(t);
        }
        double alpha = std::clamp(m.opacity, 0.0, 1.0);
        pbr["baseColorFactor"] = Json::array({factor.x, factor.y, factor.z, alpha});
        if (alpha < 0.999) j["alphaMode"] = "BLEND";
        if (m.twoSided || !closed || alpha < 0.999) j["doubleSided"] = true;
        V3 glow = m.glowColour ? *m.glowColour : picture ? V3{m.glow, m.glow, m.glow} : m.diffuse * m.glow;
        if (opt_.ambientGlow) {
            // The material has a colour of its own for the ambient light. Where it has a picture,
            // that is darker as much as the colour is than the diffuse one.
            double all = m.diffuse.x + m.diffuse.y + m.diffuse.z, whole = all > 0 ? (m.ambient.x + m.ambient.y + m.ambient.z) / all : 0;
            if (picture && m.glowColour && length(*m.glowColour) > 0.002) warn("the ambient light on \"" + m.name + "\" is left out");
            else
                for (int k = 0; k < 3; ++k)
                    glow[k] += lit * scene_.ambient[k] * (!picture ? m.ambient[k] : m.diffuse[k] > 0.01 ? m.ambient[k] / m.diffuse[k] : whole);
        }
        V3 shine = glow;
        glow = linear(glow);
        if (length(glow) > 1e-6) {
            j["emissiveFactor"] = V3{std::min(glow.x, 1.0), std::min(glow.y, 1.0), std::min(glow.z, 1.0)};
            if (picture && (!m.glowColour || length(*m.glowColour) <= 0.002)) j["emissiveTexture"]["index"] = *picture;
        }
        // The highlight is a power of the cosine between the normal and the half vector.
        double n = 4 * std::pow(2, 10 * std::clamp(m.glossiness, 0.0, 1.0));
        if (m.metal) n = std::max(n / 25, 1.0);       // measured on the pictures: metals shine much wider
        double highlight = m.strength * std::max({m.specular.x, m.specular.y, m.specular.z});
        if (out.mirror) {
            double amount = std::clamp(mirror.amount, 0.0, 1.0);
            V3 besides = picture && !m.glowColour ? V3{} : shine;
            if (auto shown = mirrorTexture(m, amount, besides)) {
                j["emissiveTexture"] = Json::object();
                j["emissiveTexture"]["index"] = *shown;
                j["emissiveFactor"] = V3{linear(amount), linear(amount), linear(amount)};
            } else {
                out.mirror = false;
            }
        } else if (mirror.texture) {
            // glTF's metals reflect their surroundings instead.
            warn("\"" + m.name + "\" does not reflect the picture that it has in MAX");
        }
        pbr["metallicFactor"] = m.metal && mirror.texture && !out.mirror ? std::clamp(mirror.amount, 0.0, 1.0) : 0.0;
        if (highlight > 0.004) {
            double facing = std::clamp(2 * highlight * 8 / (n + 2), 0.005, 0.18), root = std::sqrt(facing);
            pbr["roughnessFactor"] = std::pow(2 / (n + 2), 0.25);
            j["extensions"]["KHR_materials_ior"]["ior"] = (1 + root) / (1 - root);
            doc_.useExtension("KHR_materials_ior");
        } else {
            pbr["roughnessFactor"] = 1.0;
            j["extensions"]["KHR_materials_specular"]["specularFactor"] = 0.0;
            doc_.useExtension("KHR_materials_specular");
        }
        if (auto& bump = m.maps[Material::Bump]; bump.texture) {
            Tiling own;
            if (auto map = mapped && !painting ? bumps(*bump.texture, bump.amount, own) : std::nullopt) {
                size_t set = 0;
                while (set < out.coordinates.size() && !out.coordinates[set].same(own)) ++set;
                if (set == out.coordinates.size()) out.coordinates.push_back(own);
                j["normalTexture"]["index"] = *map;
                if (set) j["normalTexture"]["texCoord"] = set;
            } else {
                warn("the bumps on \"" + m.name + "\" are left out");
            }
        }
        if (out.mirror && !out.coordinates.empty()) j["emissiveTexture"]["texCoord"] = out.coordinates.size();
        Json& original = j["extras"]["studioMax"];
        original["highlight"] = highlight;
        original["shininess"] = n / 256;
        original["ambient"] = m.ambient, original["diffuse"] = m.diffuse;
        original["reflection"] = 0.0;
        out.material = doc_.root["materials"].push(std::move(j));
        return coverings_[id] = out;
    }

    const max::Scene& scene_;
    const ConvertOptions& opt_;
    std::string directory_;
    max::Geometry geometry_;
    ConvertReport report_;
    double rest_ = 0;
    std::optional<V3> centre_, eye_;
    bool eyeKnown_ = false;
    std::set<std::string> warned_;
    std::map<std::string, size_t> meshes_;
    std::map<std::string, std::vector<double>> morphTimes_;
    std::vector<double> morphs_;
    std::map<std::string, Covering> coverings_;
    std::map<std::string, std::string> pictures_;
    std::map<std::tuple<size_t, int, int>, size_t> textures_;
};

}  // namespace

ConvertReport convertMax(const max::Scene& scene, const std::string& directory, const ConvertOptions& options, GltfDocument& document) {
    return MaxConverter(scene, directory, options, document).run();
}

}  // namespace rd4
