#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <stdexcept>

#include "Gltf.hpp"
#include "Picture.hpp"

namespace rd4 {

Json& Json::operator[](const std::string& key) {
    if (null()) value_ = Object{};
    auto& o = std::get<Object>(value_);
    for (auto& [k, v] : o)
        if (k == key) return v;
    o.emplace_back(key, Json());
    return o.back().second;
}

const Json* Json::find(const std::string& key) const {
    if (auto* o = std::get_if<Object>(&value_))
        for (auto& [k, v] : *o)
            if (k == key) return &v;
    return nullptr;
}

size_t Json::push(Json item) {
    if (null()) value_ = Array{};
    auto& a = std::get<Array>(value_);
    a.push_back(std::move(item));
    return a.size() - 1;
}

size_t Json::size() const {
    if (auto* a = std::get_if<Array>(&value_)) return a->size();
    if (auto* o = std::get_if<Object>(&value_)) return o->size();
    return 0;
}

void Json::erase(const std::string& key) {
    if (auto* o = std::get_if<Object>(&value_)) o->remove_if([&](auto& e) { return e.first == key; });
}

double Json::number(double otherwise) const {
    if (auto* i = std::get_if<int64_t>(&value_)) return double(*i);
    if (auto* d = std::get_if<double>(&value_)) return *d;
    return otherwise;
}

std::string Json::text() const {
    auto* s = std::get_if<std::string>(&value_);
    return s ? *s : std::string();
}

void Json::write(std::string& out) const {
    auto text = [&](const std::string& s) {
        out += '"';
        for (unsigned char c : s) {
            if (c == '"' || c == '\\') out += '\\', out += char(c);
            else if (c < 0x20) {
                char b[8];
                std::snprintf(b, sizeof b, "\\u%04x", c);
                out += b;
            } else out += char(c);
        }
        out += '"';
    };
    if (null()) out += "null";
    else if (auto* b = std::get_if<bool>(&value_)) out += *b ? "true" : "false";
    else if (auto* i = std::get_if<int64_t>(&value_)) out += std::to_string(*i);
    else if (auto* d = std::get_if<double>(&value_)) {
        char s[32];
        double v = std::isfinite(*d) ? *d : 0;
        if (std::abs(v) < 1e-12) v = 0;
        std::snprintf(s, sizeof s, "%.9g", v);
        for (char* p = s; *p; ++p)
            if (*p == ',') *p = '.';
        out += s;
    } else if (auto* s = std::get_if<std::string>(&value_)) text(*s);
    else if (auto* a = std::get_if<Array>(&value_)) {
        out += '[';
        for (size_t k = 0; k < a->size(); ++k) {
            if (k) out += ',';
            (*a)[k].write(out);
        }
        out += ']';
    } else {
        auto& o = std::get<Object>(value_);
        out += '{';
        for (auto it = o.begin(); it != o.end(); ++it) {
            if (it != o.begin()) out += ',';
            text(it->first);
            out += ':';
            it->second.write(out);
        }
        out += '}';
    }
}

size_t GltfDocument::addView(const void* data, size_t size, int target) {
    while (buffer_.size() % 4) buffer_.push_back(0);
    Json view = Json::object();
    view["buffer"] = 0;
    view["byteOffset"] = buffer_.size();
    view["byteLength"] = size;
    if (target) view["target"] = target;
    auto* p = static_cast<const uint8_t*>(data);
    buffer_.insert(buffer_.end(), p, p + size);
    return root["bufferViews"].push(std::move(view));
}

size_t GltfDocument::addFloats(std::vector<float> data, int n, bool vertexData, bool bounds) {
    static_assert(sizeof(float) == 4);
    static const char* types[] = {"", "SCALAR", "VEC2", "VEC3", "VEC4"};
    for (float& v : data)
        if (std::abs(v) < 1e-12f) v = 0;      // as the bounds are written
    Json a = Json::object();
    a["bufferView"] = addView(data.data(), data.size() * 4, vertexData ? 34962 : 0);
    a["componentType"] = 5126;
    a["count"] = data.size() / n;
    a["type"] = types[n];
    if (bounds && !data.empty()) {
        Json lo = Json::array(), hi = Json::array();
        for (int c = 0; c < n; ++c) {
            float l = data[c], h = data[c];
            for (size_t i = c; i < data.size(); i += n) l = std::min(l, data[i]), h = std::max(h, data[i]);
            lo.push(double(l)), hi.push(double(h));
        }
        a["min"] = std::move(lo), a["max"] = std::move(hi);
    }
    return root["accessors"].push(std::move(a));
}

size_t GltfDocument::addIndices(const std::vector<uint32_t>& data, size_t vertexCount) {
    Json a = Json::object();
    if (vertexCount <= 65535) {
        std::vector<uint16_t> small(data.begin(), data.end());
        a["bufferView"] = addView(small.data(), small.size() * 2, 34963);
        a["componentType"] = 5123;
    } else {
        a["bufferView"] = addView(data.data(), data.size() * 4, 34963);
        a["componentType"] = 5125;
    }
    a["count"] = data.size();
    a["type"] = "SCALAR";
    return root["accessors"].push(std::move(a));
}

size_t GltfDocument::addImage(Image image, const std::string& name) {
    for (auto& i : images_)
        if (i.file.empty() && i.pixels.width == image.width && i.pixels.channels == image.channels && i.pixels.data == image.data) return i.index;
    Json i = Json::object();
    if (!name.empty()) i["name"] = name;
    i["mimeType"] = "image/png";
    size_t index = root["images"].push(std::move(i));
    images_.push_back({index, std::move(image), {}});
    return index;
}

size_t GltfDocument::addImage(const std::vector<uint8_t>& file, const std::string& name) {
    for (auto& i : images_)
        if (i.file == file) return i.index;
    Json i = Json::object();
    if (!name.empty()) i["name"] = name;
    i["mimeType"] = isJpeg(file) ? "image/jpeg" : "image/png";
    size_t index = root["images"].push(std::move(i));
    images_.push_back({index, {}, file});
    return index;
}

void GltfDocument::useExtension(const std::string& name) {
    Json& used = root["extensionsUsed"];
    std::string all;
    used.write(all);
    if (all.find('"' + name + '"') == std::string::npos) used.push(name);
}

void GltfDocument::save(const std::string& path, const std::string& textures) {
    namespace fs = std::filesystem;
    fs::path file(path);
    bool binary = file.extension() != ".gltf";
    auto write = [](const fs::path& p, const void* data, size_t size) {
        std::ofstream out(p, std::ios::binary);
        out.write(static_cast<const char*>(data), std::streamsize(size));
        out.close();
        if (!out) throw std::runtime_error("cannot write " + p.string());
    };
    std::string stem = file.stem().string();
    auto escaped = [](const std::string& s) {
        std::string out;
        for (unsigned char c : s) {
            if (std::isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') out += char(c);
            else {
                char b[4];
                std::snprintf(b, sizeof b, "%%%02X", c);
                out += b;
            }
        }
        return out;
    };
    for (auto& i : images_) {
        if (i.file.empty()) i.file = encodePng(i.pixels);
        std::string ending = isJpeg(i.file) ? ".jpg" : ".png";
        if (!textures.empty()) {
            uint64_t hash = 0xcbf29ce484222325;
            for (uint8_t b : i.file) hash = (hash ^ b) * 0x100000001b3;
            char name[24];
            std::snprintf(name, sizeof name, "%016llx", static_cast<unsigned long long>(hash));
            fs::path place = fs::path(textures) / (name + ending);
            std::error_code ec;
            if (fs::file_size(place, ec) != i.file.size() || ec) {
                fs::create_directories(textures);
                // Under another name first: several converters may write at once.
                fs::path fresh = place;
                fresh += "." + std::to_string(std::random_device{}()) + ".tmp";
                write(fresh, i.file.data(), i.file.size());
                fs::rename(fresh, place);
            }
            std::string uri;
            fs::path from = fs::absolute(file).parent_path();
            for (auto& part : fs::absolute(place).lexically_normal().lexically_relative(from.lexically_normal())) {
                auto s = part.u8string();
                uri += (uri.empty() ? "" : "/") + escaped({s.begin(), s.end()});
            }
            root["images"][i.index].erase("mimeType");
            root["images"][i.index]["uri"] = uri;
        } else if (binary) {
            root["images"][i.index]["bufferView"] = addView(i.file.data(), i.file.size(), 0);
        } else {
            std::string name = stem + "_" + std::to_string(i.index) + ending;
            write(file.parent_path() / name, i.file.data(), i.file.size());
            root["images"][i.index]["uri"] = escaped(name);
        }
    }
    while (buffer_.size() % 4) buffer_.push_back(0);
    if (!buffer_.empty()) {
        Json b = Json::object();
        if (!binary) b["uri"] = escaped(stem + ".bin");
        b["byteLength"] = buffer_.size();
        root["buffers"] = Json::array({b});
    }
    std::string json;
    root.write(json);
    if (!binary) {
        if (!buffer_.empty()) write(file.parent_path() / (stem + ".bin"), buffer_.data(), buffer_.size());
        write(file, json.data(), json.size());
        return;
    }
    while (json.size() % 4) json += ' ';
    std::vector<uint8_t> out;
    auto u32 = [&](size_t v) {
        for (int s = 0; s < 32; s += 8) out.push_back(uint8_t(v >> s));
    };
    size_t total = 12 + 8 + json.size() + (buffer_.empty() ? 0 : 8 + buffer_.size());
    u32(0x46546C67), u32(2), u32(total);
    u32(json.size()), u32(0x4E4F534A);
    out.insert(out.end(), json.begin(), json.end());
    if (!buffer_.empty()) {
        u32(buffer_.size()), u32(0x004E4942);
        out.insert(out.end(), buffer_.begin(), buffer_.end());
    }
    write(file, out.data(), out.size());
}

}  // namespace rd4
