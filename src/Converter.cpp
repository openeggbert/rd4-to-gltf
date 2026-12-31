// The document mirrors Ray Dream's object tree: one node an object, with its origin at the hot
// point, so that glTF's translation, rotation and scale are Ray Dream's own. What scales an
// object's geometry but not its children goes on a node of its own where there are children.
#include "Converter.hpp"

#include <functional>
#include <memory>
#include <set>

#include "Animation.hpp"
#include "Bake.hpp"
#include "Deformer.hpp"
#include "Fog.hpp"
#include "FreeForm.hpp"
#include "Shader.hpp"
#include "Text.hpp"

namespace rd4 {
namespace {

class Converter : AnimationWriter {
public:
    Converter(const Scene& scene, const ConvertOptions& options, GltfDocument& doc)
        : AnimationWriter(doc, kTicksPerSecond), scene_(scene), opt_(options), shaders_(scene),
          fonts_(options.fontFiles, options.fontDirectories, options.systemFonts) {}

    ConvertReport run() {
        chooseTimes();
        readAmbient();
        Json& asset = doc_.root["asset"];
        asset["version"] = "2.0";
        asset["generator"] = "rd4-to-gltf";
        Json root = Json::object();
        root["name"] = opt_.name.empty() ? std::string("scene") : opt_.name;
        double h = std::sqrt(0.5);
        if (!opt_.zUp) root["rotation"] = Quat{h, -h, 0, 0};
        if (opt_.scale != 1) root["scale"] = V3{opt_.scale, opt_.scale, opt_.scale};
        size_t index = doc_.root["nodes"].push(std::move(root));
        Json s = Json::object();
        s["name"] = opt_.name.empty() ? std::string("scene") : opt_.name;
        s["nodes"] = Json::array({index});
        effects(s);
        doc_.root["scene"] = 0;
        doc_.root["scenes"] = Json::array({s});

        if (auto n = object(scene_.universe, nullptr)) doc_.root["nodes"][index]["children"] = Json::array({*n});
        if (animation_.find("channels")) {
            animation_["name"] = opt_.name.empty() ? std::string("animation") : opt_.name;
            doc_.root["animations"] = Json::array({animation_});
            report_.channels = animation_.find("channels")->size();
            report_.seconds = (to_ - from_) / kTicksPerSecond;
        }
        for (auto& w : shaders_.warnings) warn(w);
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

    // ---- light from everywhere ----------------------------------------------------------------

    // Ray Dream's ambient light is weaker where a surface turns away from the camera: by 0.75 + 0.25 n.v.
    // Emission cannot do that; this is the mean over a sphere.
    static constexpr double kFacing = 0.75 + 0.25 * 2 / 3;

    struct Ambient {
        const Chunk* chunk = nullptr;
        Track colours, strengths;
        bool varies = false;

        V3 at(double t) const {
            if (!chunk) return {};
            Numbers v = colours ? colours.sample(t) : *chunk->numbers("colo");
            if (v.size() < 3) v.assign(3, 0);
            double b = strengths ? strengths.scalar(t) : chunk->number("brig", 1);
            return V3{v[0] * b, v[1] * b, v[2] * b};
        }
        std::vector<double> keys() const {
            std::vector<double> out;
            for (auto* track : {&colours, &strengths})
                for (auto& k : track->keys) out.push_back(k.time);
            return out;
        }
    };

    void readAmbient() {
        const Chunk* reff = scene_.root.chunk("reff");
        if (!reff) return;
        const Chunk* own = reff->path({"ambi", "cobr"});
        if (auto v = own ? own->numbers("colo") : std::nullopt; v && v->size() >= 3) {
            const Chunk* ac = own->chunk("ACom");
            ambient_.chunk = own;
            ambient_.colours = readTrack(ac ? ac->chunk("colo") : nullptr), ambient_.strengths = readTrack(ac ? ac->chunk("brig") : nullptr);
            ambient_.varies = ambient_.colours.varies() || ambient_.strengths.varies();
        }
        // What reflecting surfaces show where they do not meet another object.
        const Chunk* back = reff->path({"back", "colo"});
        auto v = back ? back->numbers("colo") : std::nullopt;
        environment_ = v && v->size() >= 3 ? V3{(*v)[0], (*v)[1], (*v)[2]} : V3{1, 1, 1};
    }
    // The part of it that goes into the materials.
    V3 share(double t) const { return opt_.ambientGlow ? ambient_.at(t) * kFacing : V3{}; }

    // ---- time --------------------------------------------------------------------------------

    void chooseTimes() {
        rest_ = opt_.time >= 0 ? opt_.time * kTicksPerSecond : scene_.begin;
        from_ = scene_.begin, to_ = scene_.end;
        if (to_ <= from_) {
            // A still picture was asked for, but the objects may move all the same.
            std::vector<double> keys;
            std::function<void(const Object&)> collect = [&](const Object& o) {
                if (o.hidden && !opt_.hidden) return;
                o.keyTimes(keys);
                for (auto& c : o.children) collect(c);
            };
            collect(scene_.universe);
            for (double k : keys) from_ = std::min(from_, k), to_ = std::max(to_, k);
        }
        if (!opt_.animations) to_ = from_;
    }

    std::vector<double> keyedTimes(const Track& track) const {
        std::vector<double> keys;
        for (auto& k : track.keys) keys.push_back(k.time);
        return sampleTimes(keys, kTicksPerSecond / std::max(opt_.samplesPerSecond, 0.1));
    }

    // What glTF has no property for goes next to the original value, as "keys".
    void extraKeys(Json& extras, const std::vector<double>& times, std::initializer_list<const char*> names,
                   const std::function<std::vector<Numbers>(double)>& value) {
        if (to_ <= from_) return;
        std::vector<std::vector<Numbers>> values;
        for (double t : times) values.push_back(value(t));
        size_t column = 0;
        for (const char* name : names) {
            double change = 0;
            for (auto& v : values) change = std::max(change, difference(v[column], values[0][column]));
            if (change > 1e-6) {
                Json list = Json::array(), at = Json::array();
                for (size_t i = 0; i < times.size(); ++i) {
                    auto& v = values[i][column];
                    at.push((times[i] - from_) / kTicksPerSecond);
                    list.push(v.size() == 3 ? Json(V3{v[0], v[1], v[2]}) : Json(v[0]));
                }
                extras["keys"]["times"] = std::move(at);
                extras["keys"][name] = std::move(list);
            }
            ++column;
        }
    }

    // ---- the object tree --------------------------------------------------------------------

    std::optional<size_t> object(const Object& o, const Object* parent) {
        // A hidden camera still takes pictures.
        if (o.hidden && !opt_.hidden && o.kind != "ca") return std::nullopt;
        std::vector<size_t> children;
        for (auto& c : o.children)
            if (auto n = object(c, &o)) children.push_back(*n);

        Json node = Json::object();
        node["name"] = !o.name.empty() ? o.name : !o.master.empty() ? o.master : o.kind;
        std::vector<double> keys;
        o.keyTimes(keys);
        if (parent) parent->keyTimes(keys);
        double step = kTicksPerSecond / std::max(opt_.samplesPerSecond, 0.1);
        for (auto& s : o.spins) {
            if (s.turnsPerSecond != 0) step = std::min(step, kTicksPerSecond / (8 * std::abs(s.turnsPerSecond)));
            keys.push_back(s.start);
            if (s.end > s.start) keys.push_back(s.end);
        }
        auto times = sampleTimes(keys, step);

        auto frame = [&o, parent](double t) {
            M3 r = o.rotationAt(t);
            Pose p;
            p.translation = o.positionAt(t) + o.slideAt(t) - (parent ? parent->hotPointAt(t) : V3{});
            if (r.det() < 0) r = r * M3::diagonal({-1, 1, 1}), p.scale.x = -1;
            p.rotation = toQuat(r);
            if (o.isGroup()) p.scale = p.scale * o.scaleAt(t);
            return p;
        };

        // The own geometry, relative to the hot point.
        std::optional<size_t> mesh;
        std::vector<size_t> pieces;
        auto geometry = [&o](double t) {
            V3 s = o.xyzScaleAt(t) * o.scaleAt(t);
            Pose p;
            p.translation = s * (o.affiTranslation - o.hotPointAt(t));
            p.scale = s * o.affiScaleAt(t);
            return p;
        };
        const Chunk* defo = o.chunk->chunk("defo");
        std::vector<double> morphTimes;
        if (!o.master.empty()) {
            const Chunk* master = scene_.master(o.master);
            if (!master) warn("master \"" + o.master + "\" is missing");
            else if (isExplosion(defo)) pieces = explosion(o, *master, *defo);
            else mesh = meshIndex(o, *master, defo, morphTimes);
        }
        std::function<Pose(double)> pose = frame;
        std::optional<size_t> own;
        if (mesh || !pieces.empty()) {
            bool still = !o.hotPointTrack || !o.hotPointTrack.varies();
            for (int i = 0; i < 3; ++i) still = still && !(o.affiTracks[i] && o.affiTracks[i].varies());
            still = still && !(o.scaleTrack && o.scaleTrack.varies()) && !(o.xyzTrack && o.xyzTrack.varies());
            bool centred = still && length(geometry(rest_).translation) < 1e-7;
            bool turns = o.orientationTrack.varies() || !o.spins.empty() || o.joint.kind != Joint::Kind::None;
            bool together = children.empty() && pieces.empty() && (centred || (still && !turns));
            if (together) {
                pose = [frame, geometry](double t) {
                    Pose p = frame(t), g = geometry(t);
                    p.translation += toMatrix(p.rotation) * (p.scale * g.translation);
                    p.scale = p.scale * g.scale;
                    return p;
                };
                if (mesh) node["mesh"] = *mesh;
            } else {
                Json g = Json::object();
                g["name"] = o.name.empty() ? o.master + " mesh" : o.name + " mesh";
                if (mesh) g["mesh"] = *mesh;
                if (!pieces.empty()) {
                    Json list = Json::array();
                    for (size_t p : pieces) list.push(p);
                    g["children"] = std::move(list);
                }
                place(g, geometry(rest_));
                own = doc_.root["nodes"].push(std::move(g));
                poseAnimation(*own, times, geometry);
                children.insert(children.begin(), *own);
            }
        }
        if (o.kind == "ca" && opt_.cameras)
            if (auto c = camera(o)) children.push_back(*c);
        if (o.kind == "li" && opt_.lights) light(o, node);
        if ((o.kind == "ca" || o.kind == "li") && children.empty() && !node.find("extensions") && !node.find("children"))
            return std::nullopt;
        if (o.isGroup() && children.empty()) return std::nullopt;

        place(node, pose(rest_));
        if (!children.empty()) {
            Json list = Json::array();
            for (size_t c : children) list.push(c);
            node["children"] = std::move(list);
        }
        size_t index = doc_.root["nodes"].push(std::move(node));
        poseAnimation(index, times, pose);
        if (!morphTimes.empty() && to_ > from_) morphAnimation(own ? *own : index, morphTimes);

        if (o.existsTrack && to_ > from_) {
            // Appearing and vanishing: a node around the object that shrinks to nothing.
            std::vector<double> on;
            bool ever = false;
            for (double t : times) on.push_back(o.existsAt(t) ? 1 : 0), ever = ever || on.back() == 0;
            if (ever) {
                Json wrapper = Json::object();
                wrapper["name"] = "exists";
                if (!o.existsAt(rest_)) wrapper["scale"] = V3{};
                wrapper["children"] = Json::array({index});
                index = doc_.root["nodes"].push(std::move(wrapper));
                channel<double>(index, "scale", times, on, 0.5, [](double a, double b) { return std::abs(a - b); },
                                [](double a, double, double) { return a; },
                                [](std::vector<float>& out, const double& v) { out.insert(out.end(), 3, float(v)); }, 3, true);
            }
        }
        return index;
    }

    std::optional<size_t> camera(const Object& o) {
        const Chunk* proj = o.chunk->chunk("proj");
        if (!proj) return std::nullopt;
        auto size = o.chunk->numbers("size"), shift = o.chunk->numbers("ofst");
        double width = 102.04706, height = 68.03136;
        if (size && size->size() >= 2 && (*size)[0] > 0 && (*size)[1] > 0) width = (*size)[0], height = (*size)[1];
        double aspect = scene_.width > 0 && scene_.height > 0 ? double(scene_.width) / scene_.height : 1;
        // The picture lies within the camera's frame, touching it on two sides.
        double frame = std::min(height, width / aspect);
        const Chunk* iso = proj->chunk("iso");
        const Chunk* cone = proj->chunk("coni");
        if (!iso && !cone) return std::nullopt;
        const Chunk* ac = (iso ? iso : cone)->chunk("ACom");
        Track zooms = readTrack(ac ? ac->chunk("zoom") : nullptr);
        double fixed = (iso ? iso : cone)->number("zoom", iso ? 1 : 50);
        auto zoom = [&](double t) { return std::max(zooms ? zooms.scalar(t) : fixed, 1e-6); };
        constexpr double kPerZoom = 24.38 / 68.03136;
        bool shifted = shift && shift->size() >= 2 && ((*shift)[0] != 0 || (*shift)[1] != 0);
        auto view = [&](double t) {
            Pose p;
            if (!shifted) return p;
            V3 move = V3{(*shift)[0], (*shift)[1], 0} * (1 / zoom(t));
            if (iso) {
                p.translation = move;
            } else {
                // glTF has no shifted frames: turn the camera towards the middle of the picture.
                V3 back = normalized(V3{0, 0, 1} - move * kPerZoom), right = normalized(cross(V3{0, 1, 0}, back));
                p.rotation = toQuat(M3::columns(right, cross(back, right), back));
            }
            return p;
        };
        auto angle = [&](double t) { return 2 * std::atan(frame / 2 * kPerZoom / zoom(t)); };
        Json c = Json::object();
        c["name"] = o.name;
        if (iso) {
            double half = frame / zoom(rest_) / 2;
            c["type"] = "orthographic";
            Json& p = c["orthographic"];
            p["xmag"] = half * aspect, p["ymag"] = half, p["znear"] = 0.0, p["zfar"] = 1000.0;
        } else {
            c["type"] = "perspective";
            Json& p = c["perspective"];
            p["aspectRatio"] = aspect, p["yfov"] = angle(rest_), p["znear"] = 0.1, p["zfar"] = 10000.0;
        }
        if (o.name == scene_.activeCamera) c["extras"]["active"] = true;
        size_t camera = doc_.root["cameras"].push(std::move(c));
        Json node = Json::object();
        node["name"] = o.name + " view";
        place(node, view(rest_));
        node["camera"] = camera;
        size_t index = doc_.root["nodes"].push(std::move(node));
        if (zooms.varies()) {
            auto times = keyedTimes(zooms);
            std::string pointer = "/cameras/" + std::to_string(camera);
            if (iso) {
                pointerAnimation(pointer + "/orthographic/xmag", times, [&](double t) { return Numbers{frame / zoom(t) / 2 * aspect}; }, 1e-4);
                pointerAnimation(pointer + "/orthographic/ymag", times, [&](double t) { return Numbers{frame / zoom(t) / 2}; }, 1e-4);
            } else {
                pointerAnimation(pointer + "/perspective/yfov", times, [&](double t) { return Numbers{angle(t)}; }, 1e-4);
            }
            if (shifted) poseAnimation(index, times, view);
        }
        return index;
    }

    void light(const Object& o, Json& node) {
        const Chunk* l = o.chunk->chunk("lite");
        const Chunk* k = l ? l->firstChunk() : nullptr;
        if (!k) return;
        const Chunk* ac = k->chunk("ACom");
        Track colours = readTrack(ac ? ac->chunk("colo") : nullptr), strengths = readTrack(ac ? ac->chunk("brit") : nullptr);
        auto light = [&](double t) {
            auto v = k->numbers("colo");
            if (colours) v = colours.sample(t);
            V3 c = v && v->size() >= 3 ? V3{(*v)[0], (*v)[1], (*v)[2]} : V3{1, 1, 1};
            return linear(c * (strengths ? strengths.scalar(t) : k->number("brit", 1)), share(t));
        };
        auto brightest = [](V3 c) { return std::max({c.x, c.y, c.z}); };
        V3 c = light(rest_);
        double strongest = brightest(c), perStrength = kPi;
        Json j = Json::object();
        j["name"] = o.name;
        j["color"] = strongest > 0 ? c * (1 / strongest) : V3{1, 1, 1};
        // Ray Dream's light does not fade with the distance: the strength is the one at the scene.
        double distance = std::max(length(world(o).translation - centre()), 1e-3);
        Json& original = j["extras"]["rayDream"];
        original["shadow"] = k->integer("shdw", 1) ? std::clamp(k->number("shad", 1), 0.0, 1.0) : 0.0;
        if (k->tag != "dist") original["distance"] = distance, perStrength *= distance * distance;
        if (k->tag == "dist") {
            j["type"] = "directional";
        } else if (k->tag == "spot") {
            j["type"] = "spot";
            double outer = std::clamp(k->number("angl", 45) * kPi / 180, 0.01, kPi / 2 - 0.001);
            j["spot"]["innerConeAngle"] = outer * (1 - std::clamp(k->number("fall", 0), 0.001, 1.0));
            j["spot"]["outerConeAngle"] = outer;
        } else if (k->tag == "bulb") {
            j["type"] = "point";
        } else {
            warn("light \"" + k->tag + "\" left out");
            return;
        }
        j["intensity"] = strongest * perStrength;
        doc_.useExtension("KHR_lights_punctual");
        size_t index = doc_.root["extensions"]["KHR_lights_punctual"]["lights"].push(std::move(j));
        if (colours.varies() || strengths.varies() || (opt_.ambientGlow && ambient_.varies)) {
            std::vector<double> times = keyedTimes(colours), more = keyedTimes(strengths);
            if (more.size() > times.size()) times = more;
            if (opt_.ambientGlow && ambient_.varies) times = sampleTimes(ambient_.keys(), kTicksPerSecond / std::max(opt_.samplesPerSecond, 0.1));
            std::string pointer = "/extensions/KHR_lights_punctual/lights/" + std::to_string(index);
            pointerAnimation(pointer + "/color", times, [&](double t) {
                V3 v = light(t);
                double b = brightest(v);
                return b > 0 ? Numbers{v.x / b, v.y / b, v.z / b} : Numbers{1, 1, 1};
            }, 2e-3);
            pointerAnimation(pointer + "/intensity", times, [&](double t) { return Numbers{brightest(light(t)) * perStrength}; }, 1e-3 * perStrength);
        }
        if (auto towards = k->numbers("dire"); k->tag == "dist" && towards && towards->size() >= 3) {
            // A distant light shines from "dire", whichever way the object itself points.
            V3 z = normalized({(*towards)[0], (*towards)[1], (*towards)[2]}, {0, 0, 1});
            V3 x = normalized(cross(std::abs(z.z) < 0.9 ? V3{0, 0, 1} : V3{1, 0, 0}, z));
            Json beam = Json::object();
            beam["name"] = o.name + " beam";
            beam["rotation"] = toQuat(o.rotationAt(rest_).transposed() * M3::columns(x, cross(z, x), z));
            beam["extensions"]["KHR_lights_punctual"]["light"] = index;
            node["children"] = Json::array({doc_.root["nodes"].push(std::move(beam))});
            return;
        }
        node["extensions"]["KHR_lights_punctual"]["light"] = index;
    }

    // An object's frame in the world at rest.
    Affine world(const Object& wanted) const {
        Affine found;
        std::function<bool(const Object&, const Affine&)> look = [&](const Object& o, const Affine& parent) {
            if (&o == &wanted) {
                found = parent * Affine{o.rotationAt(rest_), o.positionAt(rest_)};
                return true;
            }
            Affine f = parent * o.childFrame(rest_);
            for (auto& c : o.children)
                if (look(c, f)) return true;
            return false;
        };
        look(scene_.universe, {});
        return found;
    }

    V3 centre() {
        if (centre_) return *centre_;
        V3 sum;
        int n = 0;
        std::function<void(const Object&, const Affine&)> look = [&](const Object& o, const Affine& parent) {
            if (o.hidden) return;
            if (o.kind == "inpr") sum += parent * o.positionAt(rest_), ++n;
            Affine f = parent * o.childFrame(rest_);
            for (auto& c : o.children) look(c, f);
        };
        look(scene_.universe, {});
        centre_ = n ? sum * (1.0 / n) : V3{};
        return *centre_;
    }

    void effects(Json& s) {
        const Chunk* reff = scene_.root.chunk("reff");
        if (!reff) {
            if (opt_.ambientGlow) s["extras"]["rayDream"]["environment"] = environment_, s["extras"]["rayDream"]["ambientInMaterials"] = kFacing;
            return;
        }
        auto colour = [&](std::initializer_list<std::string_view> path, const char* strength) -> std::optional<V3> {
            const Chunk* c = reff->path(path);
            auto v = c ? c->numbers("colo") : std::nullopt;
            if (!v || v->size() < 3) return std::nullopt;
            return V3{(*v)[0], (*v)[1], (*v)[2]} * (strength ? c->number(strength, 1) : 1);
        };
        Json e = Json::object();
        if (ambient_.chunk) {
            e["ambient"] = ambient_.at(rest_);
            if (ambient_.varies)
                extraKeys(e, sampleTimes({}, kTicksPerSecond / 10), {"ambient"}, [&](double t) {
                    V3 a = ambient_.at(t);
                    return std::vector<Numbers>{Numbers{a.x, a.y, a.z}};
                });
        }
        if (auto c = colour({"drop", "colo"}, nullptr)) e["backdrop"] = *c;
        e["environment"] = environment_;
        if (opt_.ambientGlow) e["ambientInMaterials"] = kFacing;
        if (e.size()) s["extras"]["rayDream"] = std::move(e);
    }

    // ---- geometry -----------------------------------------------------------------------------

    std::shared_ptr<const Mesh> buildMesh(const Chunk& master) {
        const Chunk* prim = master.chunk("prim");
        const Chunk* kind = prim ? prim->firstChunk() : nullptr;
        const std::string& tag = kind && master.tag != "ex" && master.tag != "tx" ? kind->tag : master.tag;
        if (tag == "sp") return std::make_shared<Mesh>(sphere(opt_.detail));
        if (tag == "cyli") return std::make_shared<Mesh>(cylinder(opt_.detail));
        if (tag == "cube") return std::make_shared<Mesh>(cube());
        if (tag == "co") return std::make_shared<Mesh>(cone(opt_.detail));
        if (tag == "ex") return std::make_shared<Mesh>(freeForm(master, opt_.detail));
        if (tag == "im") return std::make_shared<Mesh>(triangleList(master));
        if (tag == "vmda") return std::make_shared<Mesh>(meshForm(master));
        if (tag == "tx") return std::make_shared<Mesh>(textMesh(master, fonts_, opt_.detail, shaders_.warnings));
        if (tag == "COFA") return std::make_shared<Mesh>(star(kind ? kind->integer("NBBR", 5) : 5));
        throw std::runtime_error("no geometry for \"" + tag + "\"");
    }

    // The mesh of a master, null when there is none (which is reported).
    std::shared_ptr<const Mesh> masterMesh(const Chunk& master) {
        auto [it, fresh] = meshes_.emplace(&master, nullptr);
        if (fresh) try {
                it->second = buildMesh(master);
                if (it->second->triangles.empty()) it->second = nullptr, warn("\"" + master.string("nm") + "\" is empty");
            } catch (const std::exception& e) {
                warn("\"" + master.string("nm") + "\" left out: " + e.what());
            }
        return it->second;
    }

    static std::string placementKey(const Placement& p) {
        std::string s;
        for (int v : {int(p.tile), int(p.flipH), int(p.flipV), p.turns, p.countH, p.countV}) s += ',' + std::to_string(v);
        return s;
    }

    struct Skin {                 // how a part of a mesh is covered
        size_t material = 0;
        // The texture coordinates: the mesh's own, or placed on a repeating picture.
        std::vector<std::optional<Placement>> coordinates;
        std::string key() const {
            std::string k = std::to_string(material);
            for (auto& c : coordinates) k += '|' + (c ? placementKey(*c) : "");
            return k;
        }
        bool operator<(const Skin& o) const { return key() < o.key(); }
    };

    size_t fogMesh(const Chunk& master) {
        auto [it, fresh] = fogs_.emplace(&master, 0);
        if (!fresh) return it->second;
        const Chunk* settings = master.path({"prim", "fogg"});
        Fog f = fog(settings ? *settings : master);
        warn("the fog \"" + master.string("nm") + "\" became translucent slices");
        std::vector<int> parts{0};
        Geometry g = geometry(f.mesh, parts, "", {});
        std::vector<float> uv;
        for (uint32_t v : g.vertices) uv.push_back(float(f.mesh.vertices[v].image.x)), uv.push_back(float(1 - f.mesh.vertices[v].image.y));
        Json m = Json::object();
        m["name"] = master.string("nm");
        Json& pbr = m["pbrMetallicRoughness"];
        pbr["baseColorTexture"]["index"] = texture(f.picture, "fog", false, false);
        pbr["metallicFactor"] = 0.0, pbr["roughnessFactor"] = 1.0;
        // It shines by itself, so that the slices look alike and their order does not matter.
        m["emissiveFactor"] = linear(f.colour);
        m["alphaMode"] = "BLEND", m["doubleSided"] = true;
        m["extensions"]["KHR_materials_specular"]["specularFactor"] = 0.0;
        doc_.useExtension("KHR_materials_specular");
        Json primitive = Json::object();
        primitive["attributes"]["POSITION"] = g.position;
        primitive["attributes"]["NORMAL"] = g.normal;
        primitive["attributes"]["TEXCOORD_0"] = doc_.addFloats(uv, 2, true, false);
        primitive["indices"] = g.indices;
        primitive["material"] = doc_.root["materials"].push(std::move(m));
        Json mesh = Json::object();
        mesh["name"] = master.string("nm");
        mesh["primitives"] = Json::array({primitive});
        return it->second = doc_.root["meshes"].push(std::move(mesh));
    }

    std::optional<size_t> meshIndex(const Object& o, const Chunk& master, const Chunk* defo, std::vector<double>& morphTimes) {
        if (master.tag == "fogg") return fogMesh(master);
        auto mesh = masterMesh(master);
        if (!mesh) return std::nullopt;
        if (defo)
            for (const Chunk* d : defo->chunks())
                if (d->tag != "affi" && d->tag != "twis" && d->tag != "wave" && d->tag != "nexp")
                    warn("unknown deformer \"" + d->tag + "\" ignored");
        if (defo && (defo->chunk("twis") || defo->chunk("wave"))) {
            auto [it, fresh] = deformed_.emplace(o.chunk, nullptr);
            if (fresh) {
                auto copy = std::make_shared<Mesh>(*mesh);
                deform(*copy, defo);
                it->second = copy;
            }
            mesh = it->second;
        }
        std::vector<double> times;
        if (master.tag == "ex" && to_ > from_) times = sweepTimes(master);
        if (times.size() > 1) return morphMesh(o, master, times, morphTimes);
        return emit(o, *mesh, master, {});
    }

    std::vector<size_t> explosion(const Object& o, const Chunk& master, const Chunk& defo) {
        auto mesh = masterMesh(master);
        std::vector<size_t> out;
        if (!mesh) return out;
        auto e = std::make_shared<Explosion>(explode(*mesh, defo));
        const Chunk* ac = defo.path({"nexp", "ACom"});
        Track track = readTrack(ac ? ac->chunk("time") : nullptr);
        double fixed = defo.chunk("nexp")->number("time", 0);
        auto progress = [track, fixed](double t) { return track ? track.scalar(t) : fixed; };
        std::vector<double> keys;
        for (auto& k : track.keys) keys.push_back(k.time);
        auto times = sampleTimes(keys, kTicksPerSecond / 10);
        for (size_t i = 0; i < e->pieces.size(); ++i) {
            const Piece& p = e->pieces[i];
            auto pose = [e, i, progress](double t) {
                const Piece& q = e->pieces[i];
                double half = q.turn * e->flown(q, progress(t)) / 2;
                Pose r;
                r.translation = e->position(q, progress(t));
                r.rotation = {std::cos(half), q.axis.x * std::sin(half), q.axis.y * std::sin(half), q.axis.z * std::sin(half)};
                return r;
            };
            Json node = Json::object();
            node["name"] = "piece " + std::to_string(i + 1);
            node["mesh"] = emit(o, p.mesh, master, {});
            place(node, pose(rest_));
            size_t index = doc_.root["nodes"].push(std::move(node));
            poseAnimation(index, times, pose);
            out.push_back(index);
        }
        return out;
    }

    // An animated free form: the shapes at its keys as morph targets.
    std::optional<size_t> morphMesh(const Object& o, const Chunk& master, const std::vector<double>& times,
                                    std::vector<double>& morphTimes) {
        Detail fixed = opt_.detail;
        fixed.tolerance = -1;               // every shape with the same points
        Mesh base;
        std::vector<std::pair<std::vector<V3>, std::vector<V3>>> targets;
        for (double t : times) {
            Mesh m = tessellate(readSweep(master, t), fixed);
            if (base.vertices.empty()) {
                base = std::move(m);
                continue;
            }
            // Vertices split in another way at another time: go through the unsplit ones.
            size_t count = 1 + std::max(*std::max_element(base.source.begin(), base.source.end()),
                                        *std::max_element(m.source.begin(), m.source.end()));
            std::vector<V3> unsplit(count);
            std::vector<char> known(count);
            for (size_t i = 0; i < m.vertices.size(); ++i) unsplit[m.source[i]] = m.vertices[i].position, known[m.source[i]] = 1;
            std::vector<V3> moved;
            for (size_t i = 0; i < base.vertices.size(); ++i)
                moved.push_back(known[base.source[i]] ? unsplit[base.source[i]] : base.vertices[i].position);
            auto normals = movedNormals(base, moved, 45);
            targets.push_back({std::move(moved), std::move(normals)});
        }
        morphTimes = times;
        return emit(o, base, master, targets);
    }

    void morphAnimation(size_t node, const std::vector<double>& keys) {
        auto times = sampleTimes(keys, to_ - from_);
        std::vector<Numbers> weights;
        for (double t : times) {
            Numbers w(keys.size() - 1);
            size_t i = 0;
            while (i + 2 < keys.size() && t >= keys[i + 1]) ++i;
            double f = std::clamp((t - keys[i]) / (keys[i + 1] - keys[i]), 0.0, 1.0);
            if (i > 0) w[i - 1] = 1 - f;
            w[i] += f;
            weights.push_back(w);
        }
        channel<Numbers>(node, "weights", times, weights, 1e-4, difference, between,
                         [](std::vector<float>& out, const Numbers& w) { out.insert(out.end(), w.begin(), w.end()); }, 1);
    }

    using Targets = std::vector<std::pair<std::vector<V3>, std::vector<V3>>>;

    size_t emit(const Object& o, const Mesh& mesh, const Chunk& master, const Targets& targets) {
        auto surfaceKey = std::pair(o.chunk->chunk("sh"), &master);
        auto [found, fresh] = surfaces_.emplace(surfaceKey, Surface{});
        if (fresh) found->second = shaders_.read(surfaceKey.first, master.chunk("sh"), rest_);
        const Surface& surface = found->second;
        V3 stretch = o.xyzScaleAt(rest_) * o.affiScaleAt(rest_);

        std::map<Skin, std::vector<int>> groups;
        std::vector<char> used(mesh.parts.size());
        for (auto p : mesh.triangleParts) used[p] = 1;
        for (int p = 0; p < int(mesh.parts.size()); ++p)
            if (used[p]) groups[skin(mesh, p, surface, stretch, surfaceKey.first, master.chunk("sh"))].push_back(p);

        std::string key = std::to_string(reinterpret_cast<uintptr_t>(&mesh));
        if (!targets.empty()) key.clear();
        Json primitives = Json::array();
        for (auto& [skin, parts] : groups) {
            std::string group = key;
            for (int p : parts) group += '/' + std::to_string(p);
            Geometry g = geometry(mesh, parts, key.empty() ? "" : group, targets);
            Json primitive = Json::object();
            primitive["attributes"]["POSITION"] = g.position;
            primitive["attributes"]["NORMAL"] = g.normal;
            for (size_t set = 0; set < skin.coordinates.size(); ++set) {
                auto& placement = skin.coordinates[set];
                std::vector<float> uv;
                for (uint32_t v : g.vertices) {
                    V2 q = mesh.vertices[v].image;
                    if (placement) q = placement->apply(q);
                    uv.push_back(float(q.x)), uv.push_back(float(1 - q.y));
                }
                std::string id = group + "|uv" + (placement ? placementKey(*placement) : "");
                auto [it, isNew] = coordinates_.emplace(id, 0);
                if (isNew || key.empty()) it->second = doc_.addFloats(uv, 2, true, false);
                primitive["attributes"]["TEXCOORD_" + std::to_string(set)] = it->second;
            }
            primitive["indices"] = g.indices;
            primitive["material"] = skin.material;
            if (!g.targets.null()) primitive["targets"] = g.targets;
            primitives.push(std::move(primitive));
        }
        std::string text;
        primitives.write(text);
        auto [it, isNew] = emitted_.emplace(text, 0);
        if (isNew) {
            Json m = Json::object();
            m["name"] = master.string("nm");
            m["primitives"] = std::move(primitives);
            if (!targets.empty()) {
                Json w = Json::array();
                for (size_t i = 0; i < targets.size(); ++i) w.push(0.0);
                m["weights"] = std::move(w);
            }
            it->second = doc_.root["meshes"].push(std::move(m));
        }
        return it->second;
    }

    struct Geometry {
        size_t position = 0, normal = 0, indices = 0;
        std::vector<uint32_t> vertices;    // of the mesh
        Json targets;
    };

    Geometry geometry(const Mesh& mesh, const std::vector<int>& parts, const std::string& key, const Targets& targets) {
        if (!key.empty())
            if (auto it = geometries_.find(key); it != geometries_.end()) return it->second;
        Geometry g;
        std::vector<int64_t> index(mesh.vertices.size(), -1);
        std::vector<uint32_t> indices;
        for (size_t t = 0; t < mesh.triangles.size(); ++t) {
            if (std::find(parts.begin(), parts.end(), mesh.triangleParts[t]) == parts.end()) continue;
            for (uint32_t v : mesh.triangles[t]) {
                if (index[v] < 0) index[v] = int64_t(g.vertices.size()), g.vertices.push_back(v);
                indices.push_back(uint32_t(index[v]));
            }
        }
        report_.triangles += indices.size() / 3;
        auto pack = [&](auto value) {
            std::vector<float> out;
            for (uint32_t v : g.vertices) {
                V3 p = value(v);
                out.insert(out.end(), {float(p.x), float(p.y), float(p.z)});
            }
            return out;
        };
        g.position = doc_.addFloats(pack([&](uint32_t v) { return mesh.vertices[v].position; }), 3, true, true);
        g.normal = doc_.addFloats(pack([&](uint32_t v) { return mesh.vertices[v].normal; }), 3, true, false);
        g.indices = doc_.addIndices(indices, g.vertices.size());
        for (auto& [positions, normals] : targets) {
            Json t = Json::object();
            t["POSITION"] = doc_.addFloats(pack([&](uint32_t v) { return positions[v] - mesh.vertices[v].position; }), 3, true, true);
            t["NORMAL"] = doc_.addFloats(pack([&](uint32_t v) { return normals[v] - mesh.vertices[v].normal; }), 3, true, false);
            g.targets.push(std::move(t));
        }
        if (!key.empty()) geometries_.emplace(key, g);
        return g;
    }

    // ---- materials ------------------------------------------------------------------------------

    size_t texture(const Image& image, const std::string& name, bool repeat, bool mirror) {
        return texture(doc_.addImage(encodePng(image), name), repeat, mirror);
    }
    size_t texture(size_t image, bool repeat, bool mirror) {
        int wrap = !repeat ? 33071 : mirror ? 33648 : 10497;
        auto [s, freshSampler] = samplers_.emplace(wrap, 0);
        if (freshSampler) {
            Json j = Json::object();
            j["magFilter"] = 9729, j["minFilter"] = 9987, j["wrapS"] = wrap, j["wrapT"] = wrap;
            s->second = doc_.root["samplers"].push(std::move(j));
        }
        auto [t, fresh] = textures_.emplace(std::pair(image, wrap), 0);
        if (fresh) {
            Json j = Json::object();
            j["sampler"] = s->second, j["source"] = image;
            t->second = doc_.root["textures"].push(std::move(j));
        }
        return t->second;
    }

    // The values of a surface's constant channels in glTF's terms.
    struct Finish {
        V3 colour, factor, glow;
        // As displayed: the ambient light that falls on the colour, the surroundings that it
        // reflects, and all that does not depend on the colour.
        V3 ambient, reflected, constant;
        double alpha = 1, roughness = 1, highlight = 0, shininess = 0, reflection = 0;
        double facing = 0;               // the reflectance at normal incidence

        double ior() const {
            double root = std::sqrt(std::clamp(facing, 0.001, 0.98));
            return (1 + root) / (1 - root);
        }
    };

    Finish finish(const Surface& surface, bool primaryOnly, double time) const {
        auto value = [&](Channel c) { return flatValue(surface, c, primaryOnly); };
        Finish f;
        f.colour = value(kColour), f.factor = linear(f.colour);
        f.reflection = std::clamp(value(kReflection).x, 0.0, 1.0);
        // What shines by itself. The surroundings that it would reflect count as such when the
        // ambient light does.
        f.ambient = share(time) * (1 - f.reflection);
        if (opt_.ambientGlow) f.reflected = environment_ * f.reflection;
        f.constant = value(kGlow) + f.reflected;
        V3 glow = linear(f.constant + f.colour * f.ambient);
        f.glow = {std::min(glow.x, 1.0), std::min(glow.y, 1.0), std::min(glow.z, 1.0)};
        f.alpha = 1 - std::clamp(value(kTransparency).x, 0.0, 1.0);
        f.highlight = value(kHighlight).x, f.shininess = value(kShininess).x;
        f.roughness = roughnessOf(f.highlight, f.shininess);
        // Ray Dream mixes the surroundings into a reflecting surface and adds the highlight. Both
        // are the reflectance at normal incidence here, which mixes the same way.
        f.facing = f.reflection;
        if (f.highlight > 0) {
            double n = std::max(256 * f.shininess, 2.0);
            f.facing = std::max(f.facing, std::clamp(2 * f.highlight * 8 / (n + 2), 0.005, 0.18));
        } else if (f.reflection > 0.01) {
            f.roughness = 0.05;
        }
        return f;
    }

    // The glow of each texel with the ambient light on its colour.
    static Image lit(const Image& colour, const std::optional<Image>& glow, const Finish& f) {
        const Image& size = glow ? *glow : colour;
        Image out(size.width, size.height, 3);
        for (int y = 0; y < out.height; ++y)
            for (int x = 0; x < out.width; ++x)
                for (int k = 0; k < 3; ++k) {
                    double own = colour.data.empty() ? f.colour[k] : colour.at(x, y)[k] / 255.0;
                    // The constant part holds the glow only where that has no picture.
                    double add = glow ? glow->at(x, y)[k] / 255.0 + f.reflected[k] : f.constant[k];
                    out.at(x, y)[k] = uint8_t(std::lround(std::clamp(add + own * f.ambient[k], 0.0, 1.0) * 255));
                }
        return out;
    }

    Skin skin(const Mesh& mesh, int part, const Surface& surface, V3 stretch, const Chunk* instanceShader,
              const Chunk* masterShader) {
        bool primaryOnly = !mesh.parts[part].domains;
        // The colours' textures and the bump's: each a single picture where that will do, or else
        // painted for this part of the mesh.
        struct Cover {
            Layer layer;
            bool any = false, position = false;
            std::optional<Placement> picture = {};
            size_t set = 0;            // of texture coordinates
        } skinCover{Layer::Skin}, bumpCover{Layer::Bump};
        Skin s;
        std::string key = surface.fingerprint + (mesh.closed ? "" : "|open");
        V2 strength;
        for (Cover* cover : {&skinCover, &bumpCover}) {
            auto look = [&](Channel c) {
                if (!varies(surface, c, primaryOnly)) return;
                cover->any = true;
                for (auto& d : surface.domains)
                    if (!primaryOnly || d.shape == Domain::Shape::Primary)
                        cover->position = cover->position || d.channels[c].usesPosition();
                cover->position = cover->position || surface.beneath[c].usesPosition();
            };
            if (cover == &bumpCover) look(kBump);
            else
                for (Channel c : kSkinChannels) look(c);
            if (!cover->any) continue;
            cover->picture = commonPlacement(surface, cover->layer, primaryOnly);
            key += cover->picture ? "|picture" : "|part " + std::to_string(reinterpret_cast<uintptr_t>(&mesh)) + '/' + std::to_string(part);
            if (cover->position)
                for (int i = 0; i < 3; ++i) key += ',' + std::to_string(std::lround(stretch[i] * 1e4));
            else if (cover == &bumpCover) {
                // In steps of 3 %, so that like objects share their pictures.
                strength = bumpStrength(mesh, part, stretch);
                for (double* v : {&strength.x, &strength.y}) {
                    long step = std::lround(std::log(std::max(*v, 1e-6)) / 0.03);
                    *v = std::exp(step * 0.03), key += ',' + std::to_string(step);
                }
            }
            cover->set = s.coordinates.size();
            if (cover == &bumpCover && skinCover.any &&
                (cover->picture ? skinCover.picture && skinCover.picture->same(*cover->picture) : !skinCover.picture))
                cover->set = 0;
            else
                s.coordinates.push_back(cover->picture);
        }
        if (auto it = materials_.find(key); it != materials_.end()) {
            s.material = it->second;
            return s;
        }

        Finish now = finish(surface, primaryOnly, rest_);
        std::vector<double> times;
        std::vector<Finish> later;
        std::vector<double> keys = surface.keys;
        if (opt_.ambientGlow && ambient_.varies)
            for (double t : ambient_.keys()) keys.push_back(t);
        if (!keys.empty() && to_ > from_) {
            times = sampleTimes(keys, kTicksPerSecond / std::max(opt_.samplesPerSecond, 0.1));
            for (double t : times) later.push_back(finish(shaders_.read(instanceShader, masterShader, t), primaryOnly, t));
        }
        bool blend = now.alpha < 0.999, glossy = now.facing >= 0.001;
        for (auto& f : later) blend = blend || f.alpha < 0.999, glossy = glossy || f.facing >= 0.001;
        Json m = Json::object();
        Json& pbr = m["pbrMetallicRoughness"];
        std::string name;
        V3 factor = now.factor;
        double alpha = now.alpha, roughness = now.roughness;
        auto paint = [&](const Cover& cover) {
            BakeOptions b;
            b.size = opt_.textureSize;
            b.scale = stretch;
            if (cover.picture) return bakePicture(surface, cover.layer, *cover.picture, strength, b);
            bool detailed = false;
            for (auto& d : surface.domains)
                for (auto& n : d.channels) detailed = detailed || n.usesMap() || n.usesPosition() || d.shape != Domain::Shape::Primary;
            if (!detailed) b.size = std::min(b.size, 256);
            return bake(mesh, part, surface, cover.layer, b);
        };
        auto reference = [&](const Image& image, const char* what, const Cover& cover) {
            Json j = Json::object();
            j["index"] = texture(image, what, cover.picture && cover.picture->tile, cover.picture && cover.picture->mirrorTiles);
            if (cover.set) j["texCoord"] = cover.set;
            return j;
        };
        bool litTexture = false;           // the colour's picture under the ambient light
        if (skinCover.any) {
            Baked baked = paint(skinCover);
            if (baked.colour) {
                blend = blend || baked.colour->channels == 4;
                if (baked.colour->channels == 4) alpha = 1;
                pbr["baseColorTexture"] = reference(*baked.colour, "colour", skinCover);
                factor = {1, 1, 1};
            }
            if (baked.roughness) {
                pbr["metallicRoughnessTexture"] = reference(*baked.roughness, "roughness", skinCover);
                roughness = 1;
            }
            if (opt_.ambientGlow && baked.colour) {
                if (!baked.glow && length(now.constant) < 0.002) {
                    if (length(now.ambient) > 1e-6 || ambient_.varies) {
                        m["emissiveTexture"] = pbr["baseColorTexture"];
                        m["emissiveFactor"] = linear(now.ambient);
                        litTexture = true;
                    }
                } else {
                    baked.glow = lit(*baked.colour, baked.glow, now);
                }
            } else if (opt_.ambientGlow && baked.glow) {
                baked.glow = lit(Image(), baked.glow, now);
            }
            if (baked.glow) {
                m["emissiveTexture"] = reference(*baked.glow, "glow", skinCover);
                m["emissiveFactor"] = V3{1, 1, 1};
            }
            name = "surface";
        }
        if (bumpCover.any)
            if (Baked baked = paint(bumpCover); baked.normal) m["normalTexture"] = reference(*baked.normal, "bump", bumpCover);
        if (!pbr.find("baseColorTexture")) {
            char hex[16];
            auto part8 = [](double v) { return int(std::lround(std::clamp(v, 0.0, 1.0) * 255)); };
            std::snprintf(hex, sizeof hex, "#%02x%02x%02x", part8(now.colour.x), part8(now.colour.y), part8(now.colour.z));
            name = name.empty() ? hex : name + " " + hex;
        }
        m["name"] = name;
        if (!(factor == V3{1, 1, 1}) || alpha < 1) pbr["baseColorFactor"] = Json::array({factor.x, factor.y, factor.z, alpha});
        pbr["metallicFactor"] = 0.0;
        pbr["roughnessFactor"] = roughness;
        if (!m.find("emissiveTexture"))
            if (length(now.glow) > 1e-6) m["emissiveFactor"] = now.glow;
        if (blend) m["alphaMode"] = "BLEND";
        if (blend || !mesh.closed) m["doubleSided"] = true;
        if (glossy) {
            m["extensions"]["KHR_materials_ior"]["ior"] = now.ior();
            doc_.useExtension("KHR_materials_ior");
        } else {
            m["extensions"]["KHR_materials_specular"]["specularFactor"] = 0.0;
            doc_.useExtension("KHR_materials_specular");
        }
        Json& original = m["extras"]["rayDream"];
        original["highlight"] = now.highlight;
        original["shininess"] = now.shininess;
        original["reflection"] = now.reflection;
        bool colourMoves = !pbr.find("baseColorTexture"), roughnessMoves = !pbr.find("metallicRoughnessTexture");
        bool glowMoves = !m.find("emissiveTexture") || litTexture;
        if (!later.empty()) {
            auto at = [&](double t) -> const Finish& {
                return later[std::lower_bound(times.begin(), times.end(), t) - times.begin()];
            };
            extraKeys(original, times, {"highlight", "shininess", "reflection"}, [&](double t) {
                return std::vector<Numbers>{Numbers{at(t).highlight}, Numbers{at(t).shininess}, Numbers{at(t).reflection}};
            });
            s.material = doc_.root["materials"].push(std::move(m));
            std::string pointer = "/materials/" + std::to_string(s.material);
            if (colourMoves)
                pointerAnimation(pointer + "/pbrMetallicRoughness/baseColorFactor", times, [&](double t) {
                    const Finish& f = at(t);
                    return Numbers{f.factor.x, f.factor.y, f.factor.z, f.alpha};
                }, 2e-3);
            if (roughnessMoves)
                pointerAnimation(pointer + "/pbrMetallicRoughness/roughnessFactor", times, [&](double t) { return Numbers{at(t).roughness}; }, 2e-3);
            if (glowMoves)
                pointerAnimation(pointer + "/emissiveFactor", times, [&](double t) {
                    V3 g = litTexture ? linear(at(t).ambient) : at(t).glow;
                    return Numbers{g.x, g.y, g.z};
                }, 2e-3);
            if (glossy)
                pointerAnimation(pointer + "/extensions/KHR_materials_ior/ior", times, [&](double t) { return Numbers{at(t).ior()}; }, 2e-3);
            materials_.emplace(key, s.material);
            return s;
        }
        std::string text;
        m.write(text);
        auto [same, fresh] = written_.emplace(text, 0);
        if (fresh) same->second = doc_.root["materials"].push(std::move(m));
        s.material = same->second;
        materials_.emplace(key, s.material);
        return s;
    }

    const Scene& scene_;
    const ConvertOptions& opt_;
    ShaderReader shaders_;
    FontLibrary fonts_;
    ConvertReport report_;
    double rest_ = 0;
    Ambient ambient_;
    V3 environment_{1, 1, 1};
    std::optional<V3> centre_;
    std::set<std::string> warned_;
    std::map<const Chunk*, size_t> fogs_;
    std::map<const Chunk*, std::shared_ptr<const Mesh>> meshes_, deformed_;
    std::map<std::pair<const Chunk*, const Chunk*>, Surface> surfaces_;
    std::map<std::string, Geometry> geometries_;
    std::map<std::string, size_t> coordinates_, emitted_, materials_, written_;
    std::map<int, size_t> samplers_;
    std::map<std::pair<size_t, int>, size_t> textures_;
};

}  // namespace

ConvertReport convert(const Scene& scene, const ConvertOptions& options, GltfDocument& document) {
    return Converter(scene, options, document).run();
}

}  // namespace rd4
