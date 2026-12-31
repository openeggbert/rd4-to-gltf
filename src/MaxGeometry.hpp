// The shapes in a 3D Studio MAX scene: meshes, primitives, compound objects and modifiers.
#pragma once

#include <array>
#include <functional>
#include <set>

#include "MaxScene.hpp"

namespace rd4::max {

struct Body {
    struct Face {
        std::array<uint32_t, 3> v{};
        uint32_t smoothing = 0;       // faces that share a bit are smoothed over their common edge
        uint16_t material = 0;        // of a multi/sub-object material
        std::array<V3, 3> map{};      // texture coordinates (U, V, W), when "mapped"
        std::array<V3, 3> normal{};   // of a cut surface: what it had before; zero otherwise
        bool cut() const { return dot(normal[0], normal[0]) > 0; }
    };
    std::vector<V3> points;
    std::vector<Face> faces;
    bool mapped = false;

    double signedVolume() const;
    void flip();
    void append(const Body& other, const Affine& place);
};

struct Knot {
    V3 in, point, out;
    bool corner = false;              // straight towards both neighbours
};
struct Spline {
    std::vector<Knot> knots;
    bool closed = false;
};
struct Shape {
    std::vector<Spline> splines;
    int steps = 6;                    // points between two knots
    bool optimize = true;             // none on straight segments
};

class Geometry {
public:
    Geometry(const Scene& scene, std::function<void(const std::string&)> warn) : scene_(scene), warn_(std::move(warn)) {}

    // The object at a time, in its own frame; empty for what does not render.
    Body evaluate(const Object& object, double t) const;
    void keyTimes(const Object& object, std::vector<double>& out) const;
    static bool renders(const File& file, const Object& object);

private:
    struct Shaped {                   // what runs through a stack of modifiers
        Body body;
        std::optional<Shape> shape;
    };
    struct Context {                  // of one modifier on one object
        Affine frame;                 // from the object to the modifier
        V3 low, high;                 // the object's box there
        const Chunk* data = nullptr;  // what else the modifier keeps for it
    };
    Shaped build(const Object& object, double t) const;
    Body boolean(const Object& object, double t) const;
    void modify(Shaped& s, const Object& modifier, const Context& context, double t) const;
    Affine gizmo(const Object& modifier, const Context& context, double t, bool centre) const;
    Affine transform(const Object* control, double t) const;

    const Scene& scene_;
    std::function<void(const std::string&)> warn_;
};

// The normals of a body: which one each corner of each face has.
struct Normals {
    std::vector<std::array<uint32_t, 3>> of;
    std::vector<V3> normals;
};
Normals smoothNormals(const Body& b);

Affine inverse(const Affine& a);
double noise(V3 p);                   // about -1..1

// MaxPrimitives.cpp: false when it is not one of the parametric primitives.
bool primitive(const Object& object, const Parameters& p, double t, Body& out);

// MaxNurbs.cpp: the surfaces of a NURBS object; empty when it does not keep them.
Body nurbs(const File& file, const Object& object);

// MaxBoolean.cpp
enum class Operation { Union, Intersection, Difference };
Body combine(const Body& a, const Body& b, Operation operation);

// MaxShapes.cpp
// Repeats what was edited; false when some of it is not understood.
bool editSpline(Shape& shape, const Chunk& data);

std::optional<Shape> readShape(const Object& object, const Parameters& first, const Parameters& second, double t);
Body extrude(const Shape& shape, const Parameters& p, double t);
Body bevel(const Shape& shape, const Parameters& p, double t);
Body lathe(const Shape& shape, const Parameters& p, const Affine& axis, double t);

}  // namespace rd4::max
