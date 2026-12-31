// Text masters ("tx"): extruded, bevelled lettering.
#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "Chunk.hpp"
#include "Mesh.hpp"

namespace rd4 {

using Outline = std::vector<std::vector<V2>>;   // closed loops, in fractions of the em

class Font {
public:
    virtual ~Font() = default;
    // The outline and advance of a character; false if the font has none.
    virtual bool glyph(uint32_t unicode, Outline& outline, double& advance) const = 0;
    double cellHeight = 1;    // ascent + descent
    double capHeight = 0.7;
    std::string name;
};

// Throws std::runtime_error for a file that is no TrueType font.
std::unique_ptr<Font> loadTrueType(const std::string& path);
std::unique_ptr<Font> builtInFont();

class FontLibrary {
public:
    // "files" maps font names to files; "directories" are searched for fonts by name.
    FontLibrary(std::map<std::string, std::string> files, std::vector<std::string> directories, bool systemFonts);
    // The named font, or the best stand-in for it; "exact" tells which.
    const Font& find(const std::string& name, bool& exact);

private:
    void scan();
    std::map<std::string, std::string> files_;        // lower-case name -> path
    std::vector<std::string> directories_;
    bool scanned_ = false;
    std::map<std::string, std::pair<std::shared_ptr<Font>, bool>> loaded_;
};

// Fills "warnings" when a font is missing.
Mesh textMesh(const Chunk& master, FontLibrary& fonts, const Detail& detail, std::vector<std::string>& warnings);

}  // namespace rd4
