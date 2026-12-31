// Ray Dream's fog ("fogg"), a cloudy volume, as crossing stacks of translucent slices.
#pragma once

#include "Chunk.hpp"
#include "Image.hpp"
#include "Mesh.hpp"

namespace rd4 {

struct Fog {
    Mesh mesh;           // every slice shows its own cell of the picture
    Image picture;       // RGBA; only the alpha varies
    V3 colour;
};
Fog fog(const Chunk& settings);

}  // namespace rd4
