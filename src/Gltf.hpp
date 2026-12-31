// A glTF 2.0 document under construction.
#pragma once

#include <cstdint>
#include <initializer_list>
#include <list>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "Image.hpp"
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
    Json* find(const std::string& key) { return const_cast<Json*>(std::as_const(*this).find(key)); }
    void erase(const std::string& key);
    const Json& at(size_t index) const { return std::get<Array>(value_)[index]; }
    double number(double otherwise = 0) const;
    std::string text() const;                           // empty for anything else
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
    size_t addImage(Image image, const std::string& name);
    size_t addImage(const std::vector<uint8_t>& file, const std::string& name);  // PNG or JPEG, as it is
    void useExtension(const std::string& name);

    // Makes the document smaller at the cost of some exactness: 16-bit positions and 8-bit normals
    // (KHR_mesh_quantization), JPEG pictures where nothing is transparent, nothing stored twice.
    void compact();

    // ".glb": one binary file; ".gltf": JSON beside ".bin" and ".png" files. With a directory for
    // textures the pictures are files there, named by their content, so that documents share them.
    void save(const std::string& path, const std::string& textures = "");

private:
    void compactGeometry();
    void compactImages();
    size_t addView(const void* data, size_t size, int target);
    struct ImageData {
        size_t index;
        Image pixels;
        std::vector<uint8_t> file;        // empty until the pixels are encoded
    };
    std::vector<uint8_t> buffer_;
    std::vector<ImageData> images_;
};

}  // namespace rd4
