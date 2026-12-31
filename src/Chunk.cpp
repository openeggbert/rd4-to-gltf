#include "Chunk.hpp"

#include <cstdlib>
#include <fstream>
#include <iterator>
#include <stdexcept>

namespace rd4 {

const Chunk* Chunk::chunk(std::string_view name) const {
    for (const Chunk& c : items)
        if (!c.leaf && c.tag == name) return &c;
    return nullptr;
}

const Chunk* Chunk::path(std::initializer_list<std::string_view> names) const {
    const Chunk* c = this;
    for (std::string_view n : names) {
        c = c->chunk(n);
        if (!c) return nullptr;
    }
    return c;
}

std::vector<const Chunk*> Chunk::chunks() const {
    std::vector<const Chunk*> out;
    for (const Chunk& c : items)
        if (!c.leaf) out.push_back(&c);
    return out;
}

std::vector<const Chunk*> Chunk::chunks(std::string_view name) const {
    std::vector<const Chunk*> out;
    for (const Chunk& c : items)
        if (!c.leaf && c.tag == name) out.push_back(&c);
    return out;
}

const Chunk* Chunk::firstChunk() const {
    for (const Chunk& c : items)
        if (!c.leaf) return &c;
    return nullptr;
}

const std::string* Chunk::text(std::string_view name) const {
    for (const Chunk& c : items)
        if (c.leaf && c.tag == name) return &c.value;
    return nullptr;
}

std::vector<const std::string*> Chunk::texts(std::string_view name) const {
    std::vector<const std::string*> out;
    for (const Chunk& c : items)
        if (c.leaf && c.tag == name) out.push_back(&c.value);
    return out;
}

std::string Chunk::string(std::string_view name, std::string_view fallback) const {
    const std::string* v = text(name);
    if (!v) return std::string(fallback);
    std::string_view s = *v;
    if (s.size() >= 2 && s.front() == '"' && s.back() == '"') s = s.substr(1, s.size() - 2);
    return latin1ToUtf8(s);
}

double Chunk::number(std::string_view name, double fallback) const {
    const std::string* v = text(name);
    if (!v || v->empty()) return fallback;
    char* end = nullptr;
    const double d = std::strtod(v->c_str(), &end);
    return end == v->c_str() ? fallback : d;
}

int Chunk::integer(std::string_view name, int fallback) const {
    return static_cast<int>(static_cast<long long>(number(name, fallback)));
}

std::optional<std::vector<double>> Chunk::numbers(std::string_view name) const {
    const std::string* v = text(name);
    if (!v) return std::nullopt;
    return parseNumbers(*v);
}

std::vector<double> parseNumbers(std::string_view text) {
    std::vector<double> out;
    const std::string s(text);
    const char* p = s.c_str();
    while (*p) {
        while (*p == ',' || *p == ' ' || *p == '\t' || *p == '(' || *p == ')') ++p;
        if (!*p) break;
        char* end = nullptr;
        const double d = std::strtod(p, &end);
        if (end == p) {
            ++p;                    // a letter ("RGB(...)")
            continue;
        }
        out.push_back(d);
        p = end;
    }
    return out;
}

std::string latin1ToUtf8(std::string_view text) {
    std::string out;
    out.reserve(text.size());
    for (unsigned char c : text) {
        if (c < 0x80) {
            out += static_cast<char>(c);
        } else {
            out += static_cast<char>(0xC0 | (c >> 6));
            out += static_cast<char>(0x80 | (c & 0x3F));
        }
    }
    return out;
}

namespace {

std::string_view trimmed(std::string_view s) {
    const char* ws = " \t\r\n\v\f\xa0";     // files edited by hand are indented with no-break spaces
    const size_t a = s.find_first_not_of(ws);
    if (a == std::string_view::npos) return {};
    return s.substr(a, s.find_last_not_of(ws) - a + 1);
}

// "tile $0000003E" / "ctab $00000400": the older bitmaps' raw, length-prefixed bytes.
bool binaryLeaf(std::string_view data, size_t pos, std::string& tag, size_t& start, size_t& length) {
    while (pos < data.size() && (data[pos] == ' ' || data[pos] == '\t')) ++pos;
    const std::string_view head = data.substr(pos, 6);
    if (head != "tile $" && head != "ctab $") return false;
    if (pos + 14 > data.size()) return false;
    length = 0;
    for (size_t i = 0; i < 8; ++i) {
        const char c = data[pos + 6 + i];
        int d;
        if (c >= '0' && c <= '9') d = c - '0';
        else if (c >= 'A' && c <= 'F') d = c - 'A' + 10;
        else if (c >= 'a' && c <= 'f') d = c - 'a' + 10;
        else return false;
        length = length * 16 + static_cast<size_t>(d);
    }
    tag = std::string(head.substr(0, 4));
    start = pos + 14;
    if (start < data.size() && data[start] == '\r') ++start;
    return start + length <= data.size();
}

}  // namespace

Chunk parseText(const std::string& data) {
    Chunk root;
    root.tag = "<root>";
    std::vector<Chunk*> stack{&root};
    const std::string_view view = data;
    size_t pos = 0;
    while (pos < data.size()) {
        std::string tag;
        size_t start = 0, length = 0;
        if (binaryLeaf(view, pos, tag, start, length)) {
            Chunk leafItem;
            leafItem.tag = tag;
            leafItem.leaf = true;
            leafItem.value = data.substr(start, length);
            stack.back()->items.push_back(std::move(leafItem));
            const size_t end = data.find('\n', start + length);
            pos = end == std::string::npos ? data.size() : end + 1;
            continue;
        }
        size_t end = data.find('\n', pos);
        if (end == std::string::npos) end = data.size();
        std::string line;
        for (char c : view.substr(pos, end - pos))
            if (c != '\r') line += c;
        pos = end + 1;
        const std::string_view s = trimmed(line);
        if (s.empty()) continue;
        if (s == "}") {
            if (stack.size() == 1) throw std::runtime_error("unbalanced '}'");
            stack.pop_back();
            continue;
        }
        if (s.back() == '{' && s.find('"') == std::string_view::npos) {
            Chunk child;
            child.tag = std::string(trimmed(s.substr(0, s.size() - 1)));
            stack.back()->items.push_back(std::move(child));
            stack.push_back(&stack.back()->items.back());   // stable: std::list
            continue;
        }
        const size_t sep = s.find_first_of(" \t");
        Chunk leafItem;
        leafItem.leaf = true;
        leafItem.tag = std::string(s.substr(0, sep));
        if (sep != std::string_view::npos) leafItem.value = std::string(trimmed(s.substr(sep)));
        stack.back()->items.push_back(std::move(leafItem));
    }
    return root;
}

Chunk parseFile(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot open " + path);
    const std::string data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (data.compare(0, 3, "3DC") != 0)
        throw std::runtime_error("not a Ray Dream scene (no \"3DC\" header): " + path);
    Chunk root = parseText(data);
    if (!root.chunk("sc")) throw std::runtime_error("no scene chunk: " + path);
    return root;
}

}  // namespace rd4
