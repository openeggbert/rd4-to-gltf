// Plain models without a scene around them: Amapi 3D (.a3d) and 3D Studio for DOS (.3ds).
#pragma once

#include <cstdint>
#include <set>
#include <string>
#include <vector>

#include "Converter.hpp"

namespace rd4 {

struct Model {
    struct Part {
        std::string name;
        std::vector<V3> points;                          // Y up, right-handed
        std::vector<std::vector<uint32_t>> faces;        // polygons, counterclockwise from outside
        std::vector<int> materials;                      // of the faces; empty, or -1 for none
        std::vector<std::array<uint32_t, 2>> edges;      // of a curve, which has no faces
        std::set<std::pair<uint32_t, uint32_t>> sharp;   // edges that are not smoothed, both ways
    };
    struct Material {
        std::string name;
        V3 colour{0.8, 0.8, 0.8};
    };
    std::vector<Part> parts;
    std::vector<Material> materials;
};

bool isA3d(const std::vector<uint8_t>& file);
bool is3ds(const std::vector<uint8_t>& file);
// They throw std::runtime_error on damaged files.
Model readA3d(const std::vector<uint8_t>& file);
Model read3ds(const std::vector<uint8_t>& file);

ConvertReport convertModel(const Model& model, const ConvertOptions& options, GltfDocument& document);

}  // namespace rd4
