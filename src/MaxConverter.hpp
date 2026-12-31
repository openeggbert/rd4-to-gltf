// From a 3D Studio MAX scene to a glTF document.
#pragma once

#include "Converter.hpp"
#include "MaxScene.hpp"

namespace rd4 {

// The pictures of the scene are looked for in "directory", around it, and where the options say.
ConvertReport convertMax(const max::Scene& scene, const std::string& directory, const ConvertOptions& options, GltfDocument& document);

}  // namespace rd4
