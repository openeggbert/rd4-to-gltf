// What the objects of a 3D Studio MAX file mean: controllers, parameters, nodes, materials.
#pragma once

#include <optional>

#include "MaxFile.hpp"

namespace rd4::max {

inline constexpr double kTicksPerSecond = 4800;

struct Stretch {                      // a scale along turned axes
    V3 scale{1, 1, 1};
    Quat axes;
    M3 matrix() const {
        M3 u = toMatrix(axes);
        return u * M3::diagonal(scale) * u.transposed();
    }
};

// The value of a controller, and the times of its keys. "None" for a missing controller.
class Controls {
public:
    explicit Controls(const File& file) : file_(file) {}
    double number(const Object* c, double t, double none = 0) const;
    V3 point(const Object* c, double t, V3 none = {}) const;            // positions and colours
    Quat rotation(const Object* c, double t) const;
    Stretch stretch(const Object* c, double t) const;
    // The keys of a controller and of all the ones it is made of.
    void keyTimes(const Object* c, std::vector<double>& out) const;
    const File& file() const { return file_; }

private:
    const Object* inner(const Object* c) const;       // the first of a list of controllers
    const File& file_;
};

// A block of parameters; they are known by number.
class Parameters {
public:
    Parameters() = default;
    Parameters(const Controls& controls, const Object* block);
    explicit operator bool() const { return !values_.empty(); }
    size_t size() const { return values_.size(); }                 // versions of MAX differ in it
    double number(int id, double t, double none = 0) const;
    int integer(int id, int none = 0) const { return int(std::lround(number(id, 0, none))); }
    V3 colour(int id, double t, V3 none = {}) const;
    void keyTimes(std::vector<double>& out) const;

private:
    struct Value {
        V3 fixed;
        const Object* control = nullptr;
    };
    const Controls* controls_ = nullptr;
    std::map<int, Value> values_;
};

struct Node {
    const Object* object = nullptr;
    std::string name;
    int parent = -1;                  // index into Scene::nodes
    std::vector<int> children;
    uint32_t flags = 0;
    const Object *control = nullptr, *geometry = nullptr, *material = nullptr;
    Affine offset;                    // the object in the node's frame
};

// A node's transformation in its parent's frame: translation, rotation and a stretch.
struct Frame {
    V3 position;
    Quat rotation;
    Stretch stretch;
    Affine affine() const { return {toMatrix(rotation) * stretch.matrix(), position}; }
};

struct Scene {
    File file;
    Controls controls;
    std::vector<Node> nodes;
    double begin = 0, end = 0, now = 0;                   // ticks
    double framesPerSecond = 30;
    int width = 640, height = 480;
    double pixelAspect = 1;
    V3 ambient, background;

    explicit Scene(std::vector<uint8_t> data);
    Scene(const Scene&) = delete;

    Frame frame(const Node& node, double t) const;
    Affine world(const Node& node, double t) const;
    void keyTimes(const Node& node, std::vector<double>& out) const;

private:
    std::map<const Object*, int> index_;
};

struct Map {
    const Object* texture = nullptr;
    double amount = 1;
};

struct Material {
    enum Slot { Ambient, Diffuse, Specular, Glossiness, Strength, Glow, Opacity, Filter, Bump, Reflection, Refraction, Displacement, Slots };
    std::string name;
    V3 ambient, diffuse{0.5, 0.5, 0.5}, specular{0.9, 0.9, 0.9};
    double glossiness = 0.25, strength = 0.05, soften = 0.1, glow = 0, opacity = 1;
    std::optional<V3> glowColour;                        // instead of glow
    bool twoSided = false, metal = false, faceted = false;
    Map maps[Slots];
};

Material readMaterial(const Scene& scene, const Object& material, double t);

}  // namespace rd4::max
