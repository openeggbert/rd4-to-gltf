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
};

struct Baked {
    std::optional<Image> colour;       // sRGB; RGBA if the transparency varies
    std::optional<Image> glow;         // sRGB
    std::optional<Image> normal;
    std::optional<Image> roughness;    // glTF's metallic-roughness layout
};

// The channels that a texture can carry. The bump has a texture, and perhaps a place, of its own.
enum class Layer { Skin, Bump };
constexpr Channel kSkinChannels[] = {kColour, kHighlight, kShininess, kTransparency, kGlow};

// The channels that differ from place to place on the mesh's part.
bool varies(const Surface& surface, Channel channel, bool primaryOnly);
// A constant channel's value.
V3 flatValue(const Surface& surface, Channel channel, bool primaryOnly);

// The one way in which all the layer's pictures lie on the surface. Nothing if they differ or if
// anything but pictures varies.
std::optional<Placement> commonPlacement(const Surface& surface, Layer layer, bool primaryOnly);

// How far the surface runs for a unit of its parameters, along the picture's x and y. Ray Dream
// tilts the normal by the change of the height over 1/256 of the picture times this.
V2 bumpStrength(const Mesh& mesh, int part, V3 scale);

// A layer's textures over the part's picture coordinates (x to the right, y up).
Baked bake(const Mesh& mesh, int part, const Surface& surface, Layer layer, const BakeOptions& options);
// The same over a single picture that commonPlacement() found.
Baked bakePicture(const Surface& surface, Layer layer, const Placement& placement, V2 strength, const BakeOptions& options);

double roughnessOf(double highlight, double shininess);

}  // namespace rd4
