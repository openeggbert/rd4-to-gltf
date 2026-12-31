// Amapi's files (big-endian): "AMAP", a version, then blocks of a tag of 8 letters, a length and the
// content. A "BLOKSHAP" holds the blocks of one object:
//
//  * "blokgeom": 3 bytes for the version; the numbers of points, edges, faces and of the integers
//    of the faces; 20 bytes; the points (x, y, z and nothing, 4 bytes each); two points an edge;
//    for each face the number of its points and the points. A curve has edges only.
//  * "blokname"; "blokinfo" with the layer; "blokcass": a byte for each edge, 1 where it is sharp;
//    "blokmatx": the object's own frame, which the points do not depend on.
//  * "blokgrup" instead of a shape: a number and that many shapes, each closed by "eof ".
//
// Its axes are left-handed with Y up: with x and z exchanged the vertices are those that Ray Dream
// has in the .rds scenes made from the same models. The scale of 1/8 is that of most of them; Ray
// Dream fitted some to another size.
#include "Model.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <functional>
#include <map>
#include <numeric>
#include <stdexcept>

namespace rd4 {
namespace {

struct Reader {
    const uint8_t* data;
    size_t size;
    bool big;

    uint32_t whole(size_t at, size_t bytes = 4) const {
        if (at > size || size - at < bytes) throw std::runtime_error("the file is cut off");
        uint32_t v = 0;
        for (size_t i = 0; i < bytes; ++i) v |= uint32_t(data[at + i]) << 8 * (big ? bytes - 1 - i : i);
        return v;
    }
    float real(size_t at) const {
        uint32_t v = whole(at);
        float f;
        std::memcpy(&f, &v, 4);
        if (!std::isfinite(f)) throw std::runtime_error("damaged numbers");
        return f;
    }
    Reader part(size_t at, size_t bytes) const {
        if (at > size || size - at < bytes) throw std::runtime_error("the file is cut off");
        return {data + at, bytes, big};
    }
    std::string text(size_t at = 0) const {              // Latin-1, up to a zero
        std::string s;
        for (; at < size && data[at]; ++at) {
            uint8_t c = data[at];
            if (c < 0x80) s += char(c);
            else s += char(0xc0 | c >> 6), s += char(0x80 | (c & 63));
        }
        return s;
    }
};

// Calls back for each block; returns where the list ended.
size_t blocks(const Reader& r, size_t at, const std::function<void(const std::string&, const Reader&)>& found) {
    while (at + 12 <= r.size) {
        std::string tag(reinterpret_cast<const char*>(r.data + at), 8);
        if (tag.starts_with("eof ") || tag.starts_with("EOF ")) break;
        Reader inside = r.part(at + 12, r.whole(at + 8));
        found(tag, inside);
        at += 12 + inside.size;
    }
    return at;
}

void readShapes(const Reader& r, size_t& at, Model& model, int depth) {
    Model::Part p;
    std::vector<uint8_t> sharp;
    std::vector<Reader> groups;
    at = blocks(r, at, [&](const std::string& tag, const Reader& b) {
        if (tag == "blokname") p.name = b.text();
        else if (tag == "blokcass") sharp.assign(b.data, b.data + b.size);
        else if (tag == "blokgrup") groups.push_back(b);
        else if (tag == "blokgeom") {
            size_t points = b.whole(3), edges = b.whole(7), faces = b.whole(11), integers = b.whole(15), from = 39;
            if (points > b.size || edges > b.size || integers > b.size || b.size != from + 16 * points + 8 * edges + 4 * integers)
                throw std::runtime_error("damaged geometry");
            for (size_t i = 0; i < points; ++i) {
                size_t q = from + 16 * i;
                p.points.push_back(V3{b.real(q + 8), b.real(q + 4), b.real(q)} * 0.125);
            }
            from += 16 * points;
            for (size_t i = 0; i < edges; ++i) p.edges.push_back({b.whole(from + 8 * i), b.whole(from + 8 * i + 4)});
            from += 8 * edges;
            for (size_t i = 0; i < integers && p.faces.size() < faces;) {
                size_t n = b.whole(from + 4 * i++);
                if (n > integers - i) throw std::runtime_error("damaged geometry");
                std::vector<uint32_t> face;
                for (size_t k = 0; k < n; ++k) face.push_back(b.whole(from + 4 * i++));
                std::reverse(face.begin(), face.end());       // mirrored, see above
                p.faces.push_back(std::move(face));
            }
        }
    });
    for (size_t i = 0; i < std::min(sharp.size(), p.edges.size()); ++i)
        if (sharp[i]) p.sharp.insert({p.edges[i][0], p.edges[i][1]}), p.sharp.insert({p.edges[i][1], p.edges[i][0]});
    if (!p.faces.empty()) p.edges.clear();
    if (!p.points.empty()) model.parts.push_back(std::move(p));
    for (const Reader& g : groups) {
        if (depth > 20) throw std::runtime_error("groups nested too deeply");
        size_t inner = 4;
        for (uint32_t n = g.whole(0); n && inner + 12 <= g.size; --n) {
            readShapes(g, inner, model, depth + 1);
            inner += 4;                                        // "eof "
        }
    }
}

void checkIndices(const Model& model) {
    for (auto& p : model.parts) {
        auto good = [&](uint32_t i) { return i < p.points.size(); };
        for (auto& f : p.faces)
            if (!std::all_of(f.begin(), f.end(), good)) throw std::runtime_error("damaged geometry");
        for (auto& e : p.edges)
            if (!good(e[0]) || !good(e[1])) throw std::runtime_error("damaged geometry");
    }
}

// Newell's normal, as long as twice the area.
V3 normalOf(const Model::Part& p, const std::vector<uint32_t>& face) {
    V3 n;
    for (size_t i = 0; i < face.size(); ++i) n += cross(p.points[face[i]] - p.points[face[0]], p.points[face[(i + 1) % face.size()]] - p.points[face[0]]);
    return n;
}

std::vector<std::array<int, 3>> split(const Model::Part& p, const std::vector<uint32_t>& face, V3 normal) {
    if (face.size() == 3) return {{0, 1, 2}};
    // Flat on the plane of the two axes that it extends in most.
    V3 n = normalized(normal), side = normalized(std::abs(n.x) < 0.9 ? cross(V3{1, 0, 0}, n) : cross(V3{0, 1, 0}, n)), up = cross(n, side);
    std::vector<V2> flat;
    for (uint32_t i : face) flat.push_back({dot(p.points[i], side), dot(p.points[i], up)});
    auto out = triangulate({flat});
    for (auto& t : out)
        if (cross(flat[size_t(t[1])] - flat[size_t(t[0])], flat[size_t(t[2])] - flat[size_t(t[0])]) < 0) std::swap(t[1], t[2]);
    return out;
}

}  // namespace

bool isA3d(const std::vector<uint8_t>& f) { return f.size() >= 16 && !std::memcmp(f.data(), "AMAP", 4) && !std::memcmp(f.data() + 8, "BLOK", 4); }

bool is3ds(const std::vector<uint8_t>& f) { return f.size() >= 16 && f[0] == 0x4d && f[1] == 0x4d && f[4] < 16 && f[5] == 0; }

Model readA3d(const std::vector<uint8_t>& file) {
    Model model;
    Reader r{file.data(), file.size(), true};
    blocks(r, 8, [&](const std::string& tag, const Reader& b) {
        size_t at = 0;
        if (tag == "BLOKSHAP") readShapes(b, at, model, 0);
    });
    if (model.parts.empty()) throw std::runtime_error("no object in the file");
    checkIndices(model);
    return model;
}

Model read3ds(const std::vector<uint8_t>& file) {
    Model model;
    std::map<std::string, int> materials;
    std::vector<std::vector<std::pair<std::string, std::vector<uint32_t>>>> uses;
    std::function<void(const Reader&, size_t, int)> walk = [&](const Reader& r, size_t at, int depth) {
        if (depth > 20) throw std::runtime_error("chunks nested too deeply");
        while (at + 6 <= r.size) {
            uint32_t type = r.whole(at, 2), size = r.whole(at + 2);
            if (size < 6) throw std::runtime_error("damaged chunk");
            Reader c = r.part(at + 6, size - 6);
            at += size;
            Model::Part* p = model.parts.empty() ? nullptr : &model.parts.back();
            switch (type) {
            case 0x4d4d: case 0x3d3d: case 0x4100: walk(c, 0, depth + 1); break;
            case 0x4000: {                                     // an object: its name, then what it is
                std::string name = c.text();
                size_t inside = 0;
                while (inside < c.size && c.data[inside]) ++inside;
                model.parts.push_back({}), uses.emplace_back();
                model.parts.back().name = name;
                walk(c, inside + 1, depth + 1);
                break;
            }
            case 0x4110:
                for (uint32_t i = 0, n = c.whole(0, 2); p && i < n; ++i)      // Z up
                    p->points.push_back({c.real(2 + 12 * i), c.real(10 + 12 * i), -c.real(6 + 12 * i)});
                break;
            case 0x4120: {
                uint32_t n = c.whole(0, 2);
                for (uint32_t i = 0; p && i < n; ++i) p->faces.push_back({c.whole(2 + 8 * i, 2), c.whole(4 + 8 * i, 2), c.whole(6 + 8 * i, 2)});
                walk(c, 2 + 8 * size_t(n), depth + 1);
                break;
            }
            case 0x4130: {
                std::string name = c.text();
                size_t inside = 0;
                while (inside < c.size && c.data[inside]) ++inside;
                std::vector<uint32_t> faces;
                for (uint32_t i = 0, n = c.whole(inside + 1, 2); i < n; ++i) faces.push_back(c.whole(inside + 3 + 2 * i, 2));
                if (!uses.empty()) uses.back().push_back({name, std::move(faces)});
                break;
            }
            case 0xafff: {
                Model::Material m;
                // The first colour in the chunk of the diffuse colour, as bytes or as numbers.
                std::function<void(const Reader&, bool)> look = [&](const Reader& k, bool diffuse) {
                    for (size_t q = 0; q + 6 <= k.size;) {
                        uint32_t t = k.whole(q, 2), s = k.whole(q + 2);
                        if (s < 6) throw std::runtime_error("damaged chunk");
                        Reader v = k.part(q + 6, s - 6);
                        q += s;
                        if (t == 0xa000) m.name = v.text();
                        else if (t == 0xa020) look(v, true);
                        else if (diffuse && (t == 0x11 || t == 0x12)) m.colour = V3{double(v.whole(0, 1)), double(v.whole(1, 1)), double(v.whole(2, 1))} * (1 / 255.0);
                        else if (diffuse && (t == 0x10 || t == 0x13)) m.colour = {v.real(0), v.real(4), v.real(8)};
                    }
                };
                look(c, false);
                materials.emplace(m.name, int(model.materials.size()));
                model.materials.push_back(std::move(m));
                break;
            }
            default: break;
            }
        }
    };
    walk({file.data(), file.size(), false}, 0, 0);
    for (size_t i = 0; i < model.parts.size(); ++i)
        for (auto& [name, faces] : uses[i]) {
            auto it = materials.find(name);
            auto& p = model.parts[i];
            if (it == materials.end()) continue;
            p.materials.resize(p.faces.size(), -1);
            for (uint32_t f : faces)
                if (f < p.materials.size()) p.materials[f] = it->second;
        }
    std::erase_if(model.parts, [](auto& p) { return p.faces.empty(); });      // lights and cameras
    if (model.parts.empty()) throw std::runtime_error("no object in the file");
    checkIndices(model);
    return model;
}

ConvertReport convertModel(const Model& model, const ConvertOptions& options, GltfDocument& doc) {
    ConvertReport report;
    doc.root["asset"]["version"] = "2.0";
    doc.root["asset"]["generator"] = "rd4-to-gltf";
    doc.root["scene"] = 0;
    Json scene = Json::object();
    if (!options.name.empty()) scene["name"] = options.name;
    scene["nodes"] = Json::array();

    std::map<std::pair<int, bool>, size_t> made;
    auto material = [&](int which, bool open) {
        auto [it, fresh] = made.emplace(std::pair(which, open), 0);
        if (!fresh) return it->second;
        Model::Material m;
        if (which >= 0) m = model.materials[size_t(which)];
        auto linear = [](double c) { return c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4); };
        Json j = Json::object();
        j["name"] = m.name.empty() ? std::string("material") : m.name;
        j["pbrMetallicRoughness"]["baseColorFactor"] = Json::array({linear(m.colour.x), linear(m.colour.y), linear(m.colour.z), 1.0});
        j["pbrMetallicRoughness"]["metallicFactor"] = 0.0, j["pbrMetallicRoughness"]["roughnessFactor"] = 0.6;
        if (open) j["doubleSided"] = true;
        return it->second = doc.root["materials"].push(std::move(j));
    };
    bool surfaces = std::any_of(model.parts.begin(), model.parts.end(), [](auto& p) { return !p.faces.empty(); });
    size_t curves = 0;
    for (auto& p : model.parts) {
        auto place = [&](V3 v) { return (options.zUp ? V3{v.x, -v.z, v.y} : v) * options.scale; };
        Json primitives = Json::array();
        if (p.faces.empty()) {
            if (surfaces && !options.hidden) {
                ++curves;
                continue;
            }
            std::vector<float> position;
            for (V3 v : p.points) v = place(v), position.insert(position.end(), {float(v.x), float(v.y), float(v.z)});
            std::vector<uint32_t> index;
            for (auto& e : p.edges) index.insert(index.end(), {e[0], e[1]});
            if (index.empty()) continue;
            Json j = Json::object();
            j["attributes"]["POSITION"] = doc.addFloats(position, 3, true, true);
            j["indices"] = doc.addIndices(index, p.points.size());
            j["mode"] = 1, j["material"] = material(-1, false);
            primitives.push(std::move(j));
        } else {
            // At a point the faces that meet at an edge of less than 40 degrees share a normal.
            std::vector<V3> across;
            for (auto& f : p.faces) across.push_back(normalOf(p, f));
            std::map<std::pair<uint32_t, uint32_t>, std::vector<uint32_t>> edges;     // the faces at each
            std::vector<std::vector<std::pair<uint32_t, uint32_t>>> around(p.points.size());    // face, corner
            bool open = false;
            double volume = 0;
            for (uint32_t f = 0; f < p.faces.size(); ++f)
                for (uint32_t k = 0, n = uint32_t(p.faces[f].size()); k < n; ++k) {
                    uint32_t a = p.faces[f][k], b = p.faces[f][(k + 1) % n];
                    edges[std::minmax(a, b)].push_back(f), around[a].push_back({f, k});
                    if (k == 0) volume += dot(p.points[a], across[f]);
                }
            for (auto& [e, f] : edges) open = open || f.size() != 2;
            bool inside = !open && volume < 0;
            std::vector<std::vector<uint32_t>> vertex(p.faces.size());
            for (size_t f = 0; f < p.faces.size(); ++f) vertex[f].resize(p.faces[f].size());
            std::vector<float> position, normal;
            uint32_t count = 0;
            for (uint32_t v = 0; v < p.points.size(); ++v) {
                auto& own = around[v];
                std::vector<size_t> group(own.size());
                std::iota(group.begin(), group.end(), size_t(0));
                std::function<size_t(size_t)> root = [&](size_t i) { return group[i] == i ? i : group[i] = root(group[i]); };
                std::map<uint32_t, size_t> place1;
                for (size_t i = 0; i < own.size(); ++i) place1.emplace(own[i].first, i);
                for (size_t i = 0; i < own.size(); ++i) {
                    auto& face = p.faces[own[i].first];
                    uint32_t next = face[(own[i].second + 1) % face.size()];
                    if (p.sharp.contains({v, next})) continue;
                    for (uint32_t other : edges[std::minmax(v, next)]) {
                        double lengths = length(across[own[i].first]) * length(across[other]);
                        if (other != own[i].first && lengths > 0 && dot(across[own[i].first], across[other]) > std::cos(40 * kPi / 180) * lengths)
                            group[root(i)] = root(place1.at(other));
                    }
                }
                std::map<size_t, uint32_t> ids;
                for (size_t i = 0; i < own.size(); ++i) {
                    auto [it, fresh] = ids.emplace(root(i), count);
                    if (fresh) {
                        ++count;
                        V3 sum;
                        for (size_t k = 0; k < own.size(); ++k)
                            if (root(k) == root(i)) sum += across[own[k].first];
                        V3 n = normalized(inside ? -sum : sum), at = place(p.points[v]);
                        if (options.zUp) n = {n.x, -n.z, n.y};
                        position.insert(position.end(), {float(at.x), float(at.y), float(at.z)});
                        normal.insert(normal.end(), {float(n.x), float(n.y), float(n.z)});
                    }
                    vertex[own[i].first][own[i].second] = it->second;
                }
            }
            std::map<int, std::vector<uint32_t>> index;
            for (size_t f = 0; f < p.faces.size(); ++f) {
                if (length(across[f]) < 1e-12) continue;
                for (auto t : split(p, p.faces[f], across[f])) {
                    if (inside) std::swap(t[1], t[2]);
                    uint32_t a = p.faces[f][size_t(t[0])], b = p.faces[f][size_t(t[1])], c = p.faces[f][size_t(t[2])];
                    if (a == b || b == c || c == a) continue;       // the outline touches itself
                    for (int k : t) index[p.materials.empty() ? -1 : p.materials[f]].push_back(vertex[f][size_t(k)]);
                }
            }
            if (index.empty()) continue;
            size_t positions = doc.addFloats(position, 3, true, true), normals = doc.addFloats(normal, 3, true, false);
            for (auto& [which, list] : index) {
                Json j = Json::object();
                j["attributes"]["POSITION"] = positions, j["attributes"]["NORMAL"] = normals;
                j["indices"] = doc.addIndices(list, count);
                j["material"] = material(which, open);
                primitives.push(std::move(j));
                report.triangles += list.size() / 3;
            }
        }
        Json mesh = Json::object();
        mesh["name"] = p.name, mesh["primitives"] = std::move(primitives);
        Json node = Json::object();
        node["name"] = p.name, node["mesh"] = doc.root["meshes"].push(std::move(mesh));
        scene["nodes"].push(doc.root["nodes"].push(std::move(node)));
        ++report.nodes, ++report.meshes;
    }
    if (curves) report.warnings.push_back(std::to_string(curves) + (curves == 1 ? " construction curve was" : " construction curves were") + " left out (--hidden keeps them)");
    if (!report.nodes) throw std::runtime_error("nothing to show in the file");
    report.materials = made.size();
    doc.root["scenes"].push(std::move(scene));
    return report;
}

}  // namespace rd4
