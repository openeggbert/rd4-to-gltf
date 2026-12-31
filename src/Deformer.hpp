// Studio 5's deformers that bend the geometry: twist, wave and explode.
#pragma once

#include <vector>

#include "Chunk.hpp"
#include "Math.hpp"
#include "Mesh.hpp"

namespace rd4 {

// Applies a "defo" chunk's twist or wave; returns whether the mesh has changed.
bool deform(Mesh& mesh, const Chunk* defo);

// An exploding object: the mesh in pieces and how each one flies.
struct Piece {
    Mesh mesh;                 // around its own centre
    V3 centre, velocity, axis;
    double turn = 0;           // the angle at the end, in radians
    V3 positionAt(double progress, double fall) const { return centre + velocity * progress + V3{0, 0, -fall * progress * progress}; }
};
struct Explosion {
    std::vector<Piece> pieces;
    double fall = 0;           // by gravity until the end
};
bool isExplosion(const Chunk* defo);
Explosion explode(const Mesh& mesh, const Chunk& defo);

}  // namespace rd4
