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
    double turn = 0;           // in radians for the whole time
    double start = 0;          // when it comes loose, 0..1
};
struct Explosion {
    std::vector<Piece> pieces;
    double fall = 0;           // by gravity over the whole time
    double damping = 0;        // of the speed

    // How far a piece's flight has come, and where that leaves it.
    double flown(const Piece& p, double progress) const { return std::max(0.0, progress - p.start); }
    V3 position(const Piece& p, double progress) const;
};
bool isExplosion(const Chunk* defo);
Explosion explode(const Mesh& mesh, const Chunk& defo);

}  // namespace rd4
