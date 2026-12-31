// Turns shaders into textures where a flat colour or the plain picture is not enough.
#pragma once

#include <optional>

#include "Image.hpp"
#include "Mesh.hpp"
#include "Shader.hpp"

namespace rd4 {

struct BakeOptions {
    int size = 1024;            // the longer side of a baked texture
    V3 scale{1, 1, 1};          // master to deformed coordinates, for the patterns
    double bumpStrength = 1;
};

struct Baked {
    std::optional<Image> colour;       // sRGB; RGBA if the transparency varies
    std::optional<Image> glow;         // sRGB
    std::optional<Image> normal;
    std::optional<Image> roughness;    // glTF's metallic-roughness layout
};

// The channels that differ from place to place on the mesh's part.
bool varies(const Surface& surface, Channel channel, bool primaryOnly);
// A constant channel's value.
V3 flatValue(const Surface& surface, Channel channel, bool primaryOnly);

// Textures over the part's picture coordinates (x to the right, y up).
Baked bake(const Mesh& mesh, int part, const Surface& surface, const BakeOptions& options);

double roughnessOf(double highlight, double shininess);

}  // namespace rd4
