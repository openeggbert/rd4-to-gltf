// Ray Dream shaders: channel trees, texture maps, procedural patterns and shading domains.
#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "Image.hpp"
#include "Math.hpp"
#include "Scene.hpp"

namespace rd4 {

// How a texture map lies on its surface ("MInf").
struct Placement {
    bool tile = false, mirrorTiles = false, flipH = false, flipV = false, invert = false;
    int turns = 0;                 // quarter turns
    int countH = 1, countV = 1;    // repeats, with "tile"

    // From the surface's picture coordinates (x along V, y up along U) to the picture's: x to the
    // right and y upwards, in repeats (0..count).
    V2 apply(V2 image) const;
    // The same place on the picture, whatever is done to its colours.
    bool same(const Placement& o) const {
        return tile == o.tile && flipH == o.flipH && flipV == o.flipV && turns == o.turns &&
               (!tile || (mirrorTiles == o.mirrorTiles && countH == o.countH && countV == o.countV));
    }
};

struct SurfacePoint {
    V2 image;        // MeshVertex::image, or the same within a domain's box
    V2 surface;      // MeshVertex::surface
    V3 position;     // on the deformed master, in its own units
    bool nearest = false;   // no filtering of the pictures
};

struct ShaderNode {
    enum class Kind { None, Colour, Value, Map, Mix, Wood, Marble, Spots, Wires } kind = Kind::None;
    V3 colour;                                 // Colour; Value uses all three alike
    std::shared_ptr<const Image> picture;      // Map
    Placement placement;
    bool whiteIsTransparent = false;
    std::vector<ShaderNode> inputs;            // Mix: two colours and the pattern between them
    // Patterns.
    int seed = 0, direction = 1, centre = 0;
    double perturbation = 0, spacing = 1, blend = 1, scale = 1, step = 1, threshold = 0;
    int wiresH = 1, wiresV = 1;
    double widthH = 0, widthV = 0;
    bool graded = false;

    struct Sample {
        V3 colour;
        double alpha = 1;     // 0 where the layers below show
    };
    Sample evaluate(const SurfacePoint& p) const;
    bool constant() const { return kind == Kind::None || kind == Kind::Colour || kind == Kind::Value; }
    bool usesPosition() const;
    bool usesMap() const;
};

enum Channel { kColour, kHighlight, kShininess, kBump, kReflection, kTransparency, kRefraction, kGlow, kChannels };

struct Domain {
    enum class Shape { Primary, Rectangle, Oval, Region } shape = Shape::Primary;
    V2 low, high;                             // of the surface parameters (U, V)
    std::shared_ptr<const Image> mask;        // Region
    double opacity = 1;
    ShaderNode channels[kChannels];

    // The point relative to the domain's box, if the domain covers it.
    bool covers(const SurfacePoint& p, V2 extent, bool periodicU, bool periodicV, SurfacePoint& inside) const;
};

struct Surface {
    std::vector<Domain> domains;              // the topmost first; the primary one last
    ShaderNode beneath[kChannels];            // seen through a transparent primary domain
    std::string fingerprint;                  // equal for equal surfaces
    std::vector<double> keys;                 // when it changes, for an animated one

    V3 evaluate(Channel channel, const SurfacePoint& p, V2 extent, bool periodicU, bool periodicV,
                bool primaryOnly) const;
    const Domain* primary() const;
};

class ShaderReader {
public:
    explicit ShaderReader(const Scene& scene) : scene_(scene) {}
    // An instance's own shader over its master's (either may be null) at a time.
    Surface read(const Chunk* instance, const Chunk* master, double time);
    std::vector<std::string> warnings;

private:
    ShaderNode node(const Chunk& chunk);
    bool channels(const Chunk& domain, ShaderNode (&out)[kChannels]);
    std::shared_ptr<const Image> picture(const Chunk* reference);
    const Scene& scene_;
    double time_ = 0;
    std::vector<double> keys_;
    std::map<const Chunk*, std::shared_ptr<const Image>> pictures_;
};

// Noise.cpp: smooth value noise on a unit lattice, 0..1.
double valueNoise(V3 p, int seed);
double turbulence(V3 p, int seed);

}  // namespace rd4
