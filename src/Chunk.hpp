// Reader for Ray Dream ASCII scene files (".rd4", ".rds": "3DC { asci 1 ...").
//
// The format is a tree of tagged chunks, one item per line:
//
//     tag {          opens a chunk
//     tag value      a leaf; the value is the rest of the line
//     }              closes the innermost chunk
//
// Text is Latin-1 with CRLF line ends (a bare CR also occurs inside TILE values). Older files
// store bitmaps as raw bytes: "tile $" + 8 hex digits of length + CR + the bytes + "$".
#pragma once

#include <cstdint>
#include <list>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rd4 {

struct Chunk {
    std::string tag;
    std::string value;            // leaves only
    bool leaf = false;
    std::list<Chunk> items;      // chunks and leaves in file order

    const Chunk* chunk(std::string_view name) const;
    const Chunk* path(std::initializer_list<std::string_view> names) const;
    std::vector<const Chunk*> chunks() const;
    std::vector<const Chunk*> chunks(std::string_view name) const;
    const Chunk* firstChunk() const;

    const std::string* text(std::string_view name) const;
    std::vector<const std::string*> texts(std::string_view name) const;
    std::string string(std::string_view name, std::string_view fallback = "") const;   // unquoted, UTF-8
    double number(std::string_view name, double fallback) const;
    int integer(std::string_view name, int fallback) const;
    std::optional<std::vector<double>> numbers(std::string_view name) const;
    bool has(std::string_view name) const { return text(name) != nullptr; }
};

Chunk parseText(const std::string& data);
Chunk parseFile(const std::string& path);

// Numbers separated by commas and/or white space.
std::vector<double> parseNumbers(std::string_view text);
std::string latin1ToUtf8(std::string_view text);

}  // namespace rd4
