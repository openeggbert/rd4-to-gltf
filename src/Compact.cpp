// Smaller documents: quantized geometry, lossy pictures, nothing twice.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <tuple>

#include "Gltf.hpp"

namespace rd4 {
namespace {

size_t index(const Json* j) { return size_t(j->number()); }

V3 vector(const Json* j, V3 otherwise) { return j ? V3{j->at(0).number(), j->at(1).number(), j->at(2).number()} : otherwise; }

}  // namespace

void GltfDocument::compact() {
    compactGeometry();
    compactImages();
}

void GltfDocument::compactGeometry() {
    Json* accessors = root.find("accessors");
    Json* meshes = root.find("meshes");
    if (!accessors || !meshes) return;
    enum Use { Other, Position, Normal, Place, Shift, Turn };     // the last two are of morph targets
    std::vector<Use> use(accessors->size(), Other);
    // Meshes that share positions need the same measure.
    std::vector<size_t> group(meshes->size());
    std::iota(group.begin(), group.end(), size_t(0));
    std::function<size_t(size_t)> top = [&](size_t m) { return group[m] == m ? m : group[m] = top(group[m]); };
    std::map<size_t, size_t> first;                               // the mesh that has an accessor of positions
    for (size_t m = 0; m < meshes->size(); ++m) {
        Json& primitives = (*meshes)[m]["primitives"];
        for (size_t p = 0; p < primitives.size(); ++p) {
            auto mark = [&](const Json& attributes, bool target) {
                auto own = [&](size_t a) {
                    auto [it, fresh] = first.emplace(a, m);
                    if (!fresh) group[top(m)] = top(it->second);
                };
                if (auto* a = attributes.find("POSITION")) use[index(a)] = target ? Shift : Position, own(index(a));
                if (auto* a = attributes.find("NORMAL")) use[index(a)] = target ? Turn : Normal;
                for (int k = 0; auto* a = attributes.find("TEXCOORD_" + std::to_string(k)); ++k) use[index(a)] = Place;
            };
            mark(primitives[p]["attributes"], false);
            if (auto* targets = primitives[p].find("targets"))
                for (size_t t = 0; t < targets->size(); ++t) mark(targets->at(t), true);
        }
    }

    struct Measure {
        V3 low{1e300, 1e300, 1e300}, high{-1e300, -1e300, -1e300}, middle;
        double shift = 0, size = 1;
    };
    std::vector<Measure> measures(meshes->size());
    const std::vector<uint8_t> old = std::move(buffer_);
    const Json views = std::move(root["bufferViews"]);
    buffer_.clear();
    root["bufferViews"] = Json::array();
    auto raw = [&](size_t a) { return old.data() + index(views.at(index(accessors->at(a).find("bufferView"))).find("byteOffset")); };
    auto floats = [&](size_t a) {
        std::string type = accessors->at(a).find("type")->text();
        std::vector<float> v(index(accessors->at(a).find("count")) * (type == "SCALAR" ? 1 : size_t(type[3] - '0')));
        if (!v.empty()) std::memcpy(v.data(), raw(a), v.size() * 4);
        return v;
    };
    for (auto& [a, m] : first) {
        Measure& s = measures[top(m)];
        auto v = floats(a);
        for (size_t i = 0; i < v.size(); ++i) {
            size_t k = i % 3;
            if (use[a] == Shift) s.shift = std::max(s.shift, std::abs(double(v[i])));
            else s.low[int(k)] = std::min(s.low[int(k)], double(v[i])), s.high[int(k)] = std::max(s.high[int(k)], double(v[i]));
        }
    }
    for (auto& s : measures) {
        if (s.low.x > s.high.x) continue;
        s.middle = (s.low + s.high) * 0.5;
        V3 half = (s.high - s.low) * 0.5;
        s.size = std::max({half.x, half.y, half.z, s.shift});
        if (!(s.size > 0)) s.size = 1;
    }

    // Everything again, equal data only once.
    std::map<std::tuple<int, int, std::vector<uint8_t>>, size_t> known;
    auto store = [&](size_t a, const void* data, size_t bytes, int target, int stride) {
        auto* p = static_cast<const uint8_t*>(data);
        auto [it, fresh] = known.emplace(std::tuple(target, stride, std::vector<uint8_t>(p, p + bytes)), 0);
        if (fresh) {
            it->second = addView(data, bytes, target);
            if (stride) root["bufferViews"][it->second]["byteStride"] = stride;
        }
        (*accessors)[a]["bufferView"] = it->second;
    };
    bool quantized = false;
    // Numbers between -1 and 1 (or 0 and 1) as whole ones; "n" of them and nothing else in each step.
    auto shrink = [&]<class T>(size_t a, const std::vector<float>& v, size_t n, size_t padded, int type, T) {
        const double most = std::numeric_limits<T>::max();
        std::vector<T> q(v.size() / n * padded);
        for (size_t i = 0; i < v.size(); ++i)
            q[i / n * padded + i % n] = T(std::lround(std::clamp(double(v[i]), std::is_signed_v<T> ? -1.0 : 0.0, 1.0) * most));
        store(a, q.data(), q.size() * sizeof(T), 34962, int(padded * sizeof(T)));
        Json& j = (*accessors)[a];
        j["componentType"] = type, j["normalized"] = true;
        if (j.find("min")) {
            Json lo = Json::array(), hi = Json::array();
            for (size_t c = 0; c < n; ++c) {
                T l = q[c], h = q[c];
                for (size_t i = c; i < q.size(); i += padded) l = std::min(l, q[i]), h = std::max(h, q[i]);
                lo.push(int(l)), hi.push(int(h));
            }
            j["min"] = std::move(lo), j["max"] = std::move(hi);
        }
        quantized = true;
    };
    for (size_t a = 0; a < accessors->size(); ++a) {
        const Json& view = views.at(index(accessors->at(a).find("bufferView")));
        auto v = use[a] == Other ? std::vector<float>() : floats(a);
        auto within = [&](double low, double high) { return std::all_of(v.begin(), v.end(), [&](float f) { return f >= low && f <= high; }); };
        if ((use[a] == Position || use[a] == Shift) && !v.empty()) {
            const Measure& s = measures[top(first.at(a))];
            for (size_t i = 0; i < v.size(); ++i) v[i] = float((v[i] - (use[a] == Shift ? 0 : s.middle[int(i % 3)])) / s.size);
            shrink(a, v, 3, 4, 5122, int16_t());
        } else if ((use[a] == Normal || use[a] == Turn) && !v.empty() && within(-1.0001, 1.0001)) {
            shrink(a, v, 3, 4, 5120, int8_t());
        } else if (use[a] == Place && !v.empty() && within(-1e-5, 1 + 1e-5)) {
            shrink(a, v, 2, 2, 5123, uint16_t());
        } else {
            auto* target = view.find("target");
            store(a, raw(a), index(view.find("byteLength")), target ? int(target->number()) : 0, use[a] == Other ? 0 : use[a] == Place ? 8 : 12);
        }
    }
    if (!quantized) return;
    useExtension("KHR_mesh_quantization");
    root["extensionsRequired"].push("KHR_mesh_quantization");

    // The nodes undo the measure: by their own place and scale where nothing else depends on these,
    // or by a node below.
    Json& nodes = root["nodes"];
    std::map<size_t, std::set<std::string>> moves;
    Json* animations = root.find("animations");
    auto channels = [&](auto f) {
        for (size_t i = 0; animations && i < animations->size(); ++i) {
            Json& all = (*animations)[i]["channels"];
            for (size_t c = 0; c < all.size(); ++c)
                if (auto* node = all[c]["target"].find("node")) f(*node, all[c]["target"]["path"].text());
        }
    };
    channels([&](Json& node, const std::string& path) { moves[index(&node)].insert(path); });
    std::map<size_t, size_t> below;
    for (size_t n = 0, count = nodes.size(); n < count; ++n) {
        const Json* mesh = nodes[n].find("mesh");
        if (!mesh) continue;
        const Measure& s = measures[top(index(mesh))];
        const auto& moving = moves[n];
        V3 scale = vector(nodes[n].find("scale"), {1, 1, 1});
        bool alone = !nodes[n].find("children") && !nodes[n].find("camera") && !nodes[n].find("extensions") && !nodes[n].find("matrix");
        if (alone && !moving.count("scale") && !moving.count("translation") && !moving.count("rotation")) {
            auto* r = nodes[n].find("rotation");
            Quat turn = r ? Quat{r->at(3).number(), r->at(0).number(), r->at(1).number(), r->at(2).number()} : Quat{};
            nodes[n]["translation"] = vector(nodes[n].find("translation"), {}) + toMatrix(turn) * (scale * s.middle);
            nodes[n]["scale"] = scale * s.size;
            continue;
        }
        Json child = Json::object();
        child["mesh"] = *mesh;
        if (auto* w = nodes[n].find("weights")) child["weights"] = *w;
        child["translation"] = s.middle, child["scale"] = V3{s.size, s.size, s.size};
        nodes[n].erase("mesh"), nodes[n].erase("weights");
        size_t at = nodes.push(std::move(child));
        nodes[n]["children"].push(at);
        below[n] = at;
    }
    channels([&](Json& node, const std::string& path) {
        if (auto it = below.find(index(&node)); path == "weights" && it != below.end()) node = it->second;
    });
}

void GltfDocument::compactImages() {
    // Pictures of colours may lose some of the colours' resolution, others may not.
    std::set<size_t> colours, values;
    auto* textures = root.find("textures");
    if (auto* materials = root.find("materials"); materials && textures)
        for (size_t m = 0; m < materials->size(); ++m) {
            auto mark = [&](const Json& in, const char* name, std::set<size_t>& kind) {
                if (auto* t = in.find(name)) kind.insert(index(textures->at(index(t->find("index"))).find("source")));
            };
            const Json& j = materials->at(m);
            mark(j, "emissiveTexture", colours), mark(j, "normalTexture", values);
            if (auto* p = j.find("pbrMetallicRoughness")) mark(*p, "baseColorTexture", colours), mark(*p, "metallicRoughnessTexture", values);
            if (auto* e = j.find("extensions"); e && e->find("KHR_materials_specular")) {
                mark(*e->find("KHR_materials_specular"), "specularTexture", values);
                mark(*e->find("KHR_materials_specular"), "specularColorTexture", colours);
            }
        }
    for (auto& i : images_) {
        if (!i.file.empty()) continue;
        i.file = encodePng(i.pixels);
        if (auto small = encodePalettePng(i.pixels); !small.empty() && small.size() < i.file.size()) i.file = std::move(small);
        if (i.pixels.channels == 4) continue;
        // Exact unless the loss pays.
        auto lossy = encodeJpeg(i.pixels, 90, colours.count(i.index) && !values.count(i.index));
        if (double(lossy.size()) < 0.8 * double(i.file.size())) {
            i.file = std::move(lossy);
            root["images"][i.index]["mimeType"] = "image/jpeg";
        }
    }
}

}  // namespace rd4
