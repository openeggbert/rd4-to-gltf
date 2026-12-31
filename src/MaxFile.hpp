// The files of 3D Studio MAX R1 to R3: an OLE compound document whose "Scene" stream is a tree of
// chunks, one for each object, that refer to each other by number.
#pragma once

#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "Math.hpp"

namespace rd4::max {

struct Bytes {
    const uint8_t* data = nullptr;
    size_t size = 0;

    template <class T>
    T get(size_t offset) const {      // zero beyond the end
        T v{};
        if (offset + sizeof(T) <= size) std::memcpy(&v, data + offset, sizeof(T));
        return v;
    }
    template <class T>
    size_t count(size_t from = 0) const { return size > from ? (size - from) / sizeof(T) : 0; }
};

struct Chunk {
    uint16_t type = 0;
    Bytes bytes;                      // of plain chunks
    std::vector<Chunk> children;      // of containers

    const Chunk* child(uint16_t wanted) const;
    std::string text() const;         // UTF-16 to UTF-8
};

struct ClassId {
    uint32_t a = 0, b = 0, super = 0;
    auto operator<=>(const ClassId&) const = default;
};

// The super classes that matter here.
enum : uint32_t {
    kNode = 0x1, kParamBlock = 0x8, kGeometry = 0x10, kCamera = 0x20, kLight = 0x30, kShape = 0x40, kHelper = 0x50,
    kParamBlock2 = 0x82, kModifier = 0x810, kWorldModifier = 0x840, kMaterial = 0xc00, kTexture = 0xc10,
    kFloatControl = 0x9003, kPoint3Control = 0x9005, kPositionControl = 0x900b, kRotationControl = 0x900c,
    kScaleControl = 0x900d, kMatrixControl = 0x9008,
};

struct Object {
    ClassId id;
    std::string className;            // in the language of the program that wrote the file
    const Chunk* chunk = nullptr;
    std::map<int, int> references;    // slot -> object
    bool derived = false;             // a stack of modifiers over an object

    const Chunk* child(uint16_t type) const { return chunk->child(type); }
};

class File {
public:
    explicit File(std::vector<uint8_t> data);          // throws std::runtime_error

    const Object* object(int index) const {
        return index >= 0 && size_t(index) < objects_.size() ? &objects_[size_t(index)] : nullptr;
    }
    const Object* reference(const Object& from, int slot) const {
        auto it = from.references.find(slot);
        return it == from.references.end() ? nullptr : object(it->second);
    }
    const std::vector<Object>& objects() const { return objects_; }
    const std::vector<Chunk>& config() const { return config_; }

    static bool recognizes(const std::vector<uint8_t>& data);

private:
    std::vector<std::vector<uint8_t>> streams_;        // what the chunks point into
    std::vector<Chunk> scene_, classes_, config_;
    std::vector<Object> objects_;
};

std::string utf8(const Bytes& utf16);

}  // namespace rd4::max
