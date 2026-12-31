// A glTF 2.0 document under construction.
#pragma once

#include <cstdint>
#include <initializer_list>
#include <list>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "Math.hpp"

namespace rd4 {

class Json {
public:
    using Array = std::vector<Json>;
    using Object = std::list<std::pair<std::string, Json>>;   // in order of insertion; references stay valid

    Json() = default;
    Json(bool v) : value_(v) {}
    Json(int v) : value_(int64_t(v)) {}
    Json(size_t v) : value_(int64_t(v)) {}
    Json(double v) : value_(v) {}
    Json(const char* v) : value_(std::string(v)) {}
    Json(std::string v) : value_(std::move(v)) {}
    Json(V3 v) : value_(Array{v.x, v.y, v.z}) {}
    Json(Quat q) : value_(Array{q.x, q.y, q.z, q.w}) {}
    static Json array(std::initializer_list<Json> items = {}) {
        Json j;
        j.value_ = Array(items);
        return j;
    }
    static Json object() {
        Json j;
        j.value_ = Object{};
        return j;
    }

    Json& operator[](const std::string& key);           // makes objects as needed
    Json& operator[](size_t index) { return std::get<Array>(value_)[index]; }
    const Json* find(const std::string& key) const;
    size_t push(Json item);                             // makes arrays; returns the index
    size_t size() const;
    bool null() const { return std::holds_alternative<std::monostate>(value_); }
    void write(std::string& out) const;

private:
    std::variant<std::monostate, bool, int64_t, double, std::string, Array, Object> value_;
};

class GltfDocument {
public:
    Json root = Json::object();

    // Adds floats as an accessor of SCALAR, VEC2, VEC3 or VEC4 and returns its index.
    size_t addFloats(std::vector<float> data, int components, bool vertexData, bool bounds);
    size_t addIndices(const std::vector<uint32_t>& data, size_t vertexCount);
    size_t addImage(const std::vector<uint8_t>& png, const std::string& name);   // or a JPEG file
    void useExtension(const std::string& name);

    // ".glb": one binary file; ".gltf": JSON beside ".bin" and ".png" files.
    void save(const std::string& path);

private:
    size_t addView(const void* data, size_t size, int target);
    struct ImageData {
        size_t index;
        std::vector<uint8_t> png;
    };
    std::vector<uint8_t> buffer_;
    std::vector<ImageData> images_;
};

}  // namespace rd4
