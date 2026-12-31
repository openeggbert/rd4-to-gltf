// Triangle meshes of the masters, with Ray Dream's surface coordinates.
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "Math.hpp"

namespace rd4 {

struct MeshVertex {
    V3 position, normal;
    // Where the vertex lies on the picture of a texture map without flips and turns: x runs along
    // the surface's V, y (upwards) along its U, both 0..1 over the whole surface.
    V2 image;
    // The surface parameters (U, V) that the shading domains' boxes are given in.
    V2 surface;
};

struct Mesh {
    using Triangle = std::array<uint32_t, 3>;
    // A piece of the surface with its own image coordinates. Domains lie on parts that have them.
    struct Part {
        bool domains = true;
    };

    std::vector<MeshVertex> vertices;
    std::vector<Triangle> triangles;
    std::vector<uint16_t> triangleParts;   // index into parts
    std::vector<Part> parts{Part{}};
    V2 extent{1, 1};                        // of the surface parameters (U, V)
    bool periodicU = false, periodicV = false;
    bool closed = true;                     // no visible back faces
    std::vector<uint32_t> source;           // the vertices before computeNormals split them

    uint32_t add(const MeshVertex& v) {
        vertices.push_back(v);
        return uint32_t(vertices.size() - 1);
    }
    void addTriangle(uint32_t a, uint32_t b, uint32_t c, int part = 0) {
        triangles.push_back({a, b, c});
        triangleParts.push_back(uint16_t(part));
    }
    void flip();
    double signedVolume() const;
};

// Normals from the faces: neighbours within "crease" degrees are smoothed over, also across the
// seams where vertices are doubled; sharper edges split.
void computeNormals(Mesh& mesh, double creaseDegrees);
// The normals of the same mesh with its vertices moved, smoothed where the mesh itself is.
std::vector<V3> movedNormals(const Mesh& mesh, const std::vector<V3>& positions, double creaseDegrees);
// Triangles that share an edge get the same winding, and each piece faces outwards.
void orientConsistently(Mesh& mesh);
void removeDegenerate(Mesh& mesh);
// Splits triangles until no edge is longer than "length" (for the deformers).
void subdivide(Mesh& mesh, double length);

// Triangulates the area inside closed outlines (any winding; loops inside others are holes).
// The indices count through all loops in order.
std::vector<std::array<int, 3>> triangulate(const std::vector<std::vector<V2>>& loops);
bool insidePolygon(V2 p, const std::vector<V2>& polygon);
double signedArea(const std::vector<V2>& polygon);

struct Detail {
    int pathSteps = 16;       // rings per path segment of a free form
    int sectionSteps = 8;     // points per curved section segment
    int roundSegments = 64;   // around spheres, cylinders and cones
    double tolerance = 2e-4;  // simplification, as a fraction of the size
};

struct Chunk;
// Primitives.cpp
Mesh sphere(const Detail& detail);
Mesh cylinder(const Detail& detail);
Mesh cube();
Mesh cone(const Detail& detail);
Mesh star(int branches);
Mesh triangleList(const Chunk& master);   // "im"
Mesh meshForm(const Chunk& master);       // "vmda"

}  // namespace rd4
