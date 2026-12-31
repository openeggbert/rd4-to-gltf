#include "MaxFile.hpp"

#include <stdexcept>

namespace rd4::max {
namespace {

constexpr uint8_t kSignature[8] = {0xd0, 0xcf, 0x11, 0xe0, 0xa1, 0xb1, 0x1a, 0xe1};
constexpr uint32_t kLastSector = 0xfffffffa;           // larger numbers are markers

// The streams of an OLE compound document.
class Compound {
public:
    explicit Compound(const std::vector<uint8_t>& data) : file_{data.data(), data.size()} {
        if (!File::recognizes(data)) throw std::runtime_error("not a 3D Studio MAX file");
        size_t shift = file_.get<uint16_t>(30), miniShift = file_.get<uint16_t>(32);
        if (shift < 7 || shift > 16 || miniShift > shift) throw std::runtime_error("damaged compound document");
        sector_ = size_t(1) << shift, miniSector_ = size_t(1) << miniShift;
        cutoff_ = file_.get<uint32_t>(56);
        // Where the allocation table lies: in the header, then in a chain of sectors.
        std::vector<uint32_t> tables;
        for (size_t i = 0; i < 109; ++i) tables.push_back(file_.get<uint32_t>(76 + 4 * i));
        size_t each = sector_ / 4 - 1, limit = data.size() / sector_ + 1;
        for (uint32_t s = file_.get<uint32_t>(68); s < kLastSector && limit--; ) {
            Bytes b = sector(s);
            for (size_t i = 0; i < each; ++i) tables.push_back(b.get<uint32_t>(4 * i));
            s = b.get<uint32_t>(4 * each);
        }
        for (uint32_t t : tables)
            if (t < kLastSector) {
                Bytes b = sector(t);
                for (size_t i = 0; i < b.count<uint32_t>(); ++i) next_.push_back(b.get<uint32_t>(4 * i));
            }
        directory_ = chain(file_.get<uint32_t>(48));
        auto mini = chain(file_.get<uint32_t>(60));
        for (size_t i = 0; i + 4 <= mini.size(); i += 4) miniNext_.push_back(Bytes{mini.data(), mini.size()}.get<uint32_t>(i));
        Bytes root{directory_.data(), directory_.size()};
        if (root.size >= 128) small_ = chain(root.get<uint32_t>(116));
    }

    // The first stream whose name starts so; empty when there is none.
    std::vector<uint8_t> stream(std::string_view name) const {
        for (size_t at = 0; at + 128 <= directory_.size(); at += 128) {
            Bytes e{directory_.data() + at, 128};
            size_t length = std::min<size_t>(e.get<uint16_t>(64), 64);
            if (e.data[66] != 2 || length < 2 || !utf8({e.data, length - 2}).starts_with(name)) continue;
            uint32_t start = e.get<uint32_t>(116);
            size_t size = e.get<uint32_t>(120);
            auto out = size < cutoff_ ? miniChain(start) : chain(start);
            if (out.size() < size) throw std::runtime_error("the file is cut off");
            out.resize(size);
            return out;
        }
        return {};
    }

private:
    Bytes sector(uint32_t index) const {
        size_t at = (size_t(index) + 1) * sector_;
        if (at >= file_.size) throw std::runtime_error("the file is cut off");
        return {file_.data + at, std::min(sector_, file_.size - at)};
    }
    std::vector<uint8_t> chain(uint32_t s) const {
        std::vector<uint8_t> out;
        for (size_t left = next_.size() + 1; s < kLastSector && left; --left) {
            Bytes b = sector(s);
            out.insert(out.end(), b.data, b.data + b.size);
            s = s < next_.size() ? next_[s] : ~0u;
        }
        return out;
    }
    std::vector<uint8_t> miniChain(uint32_t s) const {
        std::vector<uint8_t> out;
        for (size_t left = miniNext_.size() + 1; s < kLastSector && left; --left) {
            size_t at = size_t(s) * miniSector_;
            if (at + miniSector_ > small_.size()) throw std::runtime_error("the file is cut off");
            out.insert(out.end(), small_.begin() + long(at), small_.begin() + long(at + miniSector_));
            s = s < miniNext_.size() ? miniNext_[s] : ~0u;
        }
        return out;
    }

    Bytes file_;
    size_t sector_ = 512, miniSector_ = 64, cutoff_ = 4096;
    std::vector<uint32_t> next_, miniNext_;
    std::vector<uint8_t> directory_, small_;
};

std::vector<Chunk> readChunks(Bytes b, int depth = 0) {
    std::vector<Chunk> out;
    if (depth > 200) throw std::runtime_error("chunks nested too deeply");
    for (size_t at = 0; at + 6 <= b.size;) {
        Chunk c;
        c.type = b.get<uint16_t>(at);
        uint64_t length = b.get<uint32_t>(at + 2);
        size_t header = 6;
        bool container;
        if (length) {
            container = length >> 31, length &= 0x7fffffff;
        } else {
            length = b.get<uint64_t>(at + 6), header = 14;
            container = length >> 63, length &= ~(uint64_t(1) << 63);
        }
        if (length < header || length > b.size - at) throw std::runtime_error("damaged chunk");
        Bytes inside{b.data + at + header, size_t(length) - header};
        if (container) c.children = readChunks(inside, depth + 1);
        else c.bytes = inside;
        out.push_back(std::move(c));
        at += size_t(length);
    }
    return out;
}

}  // namespace

std::string utf8(const Bytes& b) {
    std::string s;
    for (size_t i = 0; i + 2 <= b.size; i += 2) {
        uint32_t c = b.get<uint16_t>(i);
        if (!c) break;
        if (c >= 0xd800 && c < 0xdc00 && i + 4 <= b.size)
            c = 0x10000 + ((c - 0xd800) << 10) + (b.get<uint16_t>(i + 2) - 0xdc00u), i += 2;
        if (c < 0x80) s += char(c);
        else if (c < 0x800) s += char(0xc0 | c >> 6), s += char(0x80 | (c & 63));
        else if (c < 0x10000) s += char(0xe0 | c >> 12), s += char(0x80 | (c >> 6 & 63)), s += char(0x80 | (c & 63));
        else s += char(0xf0 | c >> 18), s += char(0x80 | (c >> 12 & 63)), s += char(0x80 | (c >> 6 & 63)), s += char(0x80 | (c & 63));
    }
    return s;
}

const Chunk* Chunk::child(uint16_t wanted) const {
    for (auto& c : children)
        if (c.type == wanted) return &c;
    return nullptr;
}

std::string Chunk::text() const { return utf8(bytes); }

bool File::recognizes(const std::vector<uint8_t>& d) {
    return d.size() >= 512 && std::memcmp(d.data(), kSignature, sizeof kSignature) == 0;
}

File::File(std::vector<uint8_t> data) {
    Compound document(data);
    for (const char* name : {"ClassDirectory", "Scene", "Config"}) streams_.push_back(document.stream(name));
    auto chunks = [&](size_t i) {
        if (streams_[i].size() >= 2 && streams_[i][0] == 0x1f && streams_[i][1] == 0x8b)
            throw std::runtime_error("the file is compressed, which only later versions of 3ds Max write");
        return readChunks({streams_[i].data(), streams_[i].size()});
    };
    classes_ = chunks(0), scene_ = chunks(1), config_ = chunks(2);
    if (scene_.empty() || classes_.empty()) throw std::runtime_error("no 3D Studio MAX scene in the file");

    std::vector<std::pair<ClassId, std::string>> classes;
    for (auto& c : classes_) {
        const Chunk* header = c.child(0x2060);
        const Chunk* name = c.child(0x2042);
        if (c.type != 0x2040 || !header) continue;
        auto& b = header->bytes;
        classes.push_back({{b.get<uint32_t>(4), b.get<uint32_t>(8), b.get<uint32_t>(12)}, name ? name->text() : ""});
    }
    for (auto& c : scene_[0].children) {
        Object o;
        o.chunk = &c;
        if (c.type < classes.size()) o.id = classes[c.type].first, o.className = classes[c.type].second;
        o.derived = c.type == 0x2032;
        // All slots in order, or pairs of slot and object after a number.
        if (auto* all = c.child(0x2034))
            for (size_t i = 0; i < all->bytes.count<int32_t>(); ++i)
                if (int r = all->bytes.get<int32_t>(4 * i); r >= 0) o.references[int(i)] = r;
        if (auto* some = c.child(0x2035))
            for (size_t i = 4; i + 8 <= some->bytes.size; i += 8)
                if (int r = some->bytes.get<int32_t>(i + 4); r >= 0) o.references[some->bytes.get<int32_t>(i)] = r;
        objects_.push_back(std::move(o));
    }
}

}  // namespace rd4::max
