// From a Ray Dream scene to a glTF document.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "Gltf.hpp"
#include "Mesh.hpp"
#include "Scene.hpp"

namespace rd4 {

struct ConvertOptions {
    bool animations = true;
    bool cameras = true;
    bool lights = true;
    bool hidden = false;            // also the objects Ray Dream leaves out of its renders
    bool zUp = false;               // keep Ray Dream's axes instead of glTF's Y-up
    double scale = 1;
    double samplesPerSecond = 30;
    double time = -1;               // seconds: the pose to export (with "animations" off: only that)
    int textureSize = 1024;
    bool ambientGlow = false;       // the ambient light as emission, for viewers without an environment
    Detail detail;
    std::map<std::string, std::string> fontFiles;
    std::vector<std::string> fontDirectories;
    bool systemFonts = true;
    std::vector<std::string> textureDirectories;             // for the pictures of MAX scenes
    std::map<std::string, std::string> textureFiles;         // the same by name
    std::string name;
};

struct ConvertReport {
    size_t nodes = 0, meshes = 0, triangles = 0, materials = 0, textures = 0, channels = 0;
    double seconds = 0;             // of animation
    std::vector<std::string> warnings;
};

ConvertReport convert(const Scene& scene, const ConvertOptions& options, GltfDocument& document);

}  // namespace rd4
