// The rules below were read off calibration renders by Ray Dream: gradient textures for the
// placements, black and white mixes for the patterns.
#include "Shader.hpp"

#include <functional>

namespace rd4 {
namespace {

double fraction(double v) { return v - std::floor(v); }

double grey(V3 c) { return 0.299 * c.x + 0.587 * c.y + 0.114 * c.z; }

// How far a ridge of the pattern has blended in: "blend" is the share of it that is not flat.
double blended(double t, double blend) { return blend > 1e-6 ? std::max(0.0, (t - (1 - blend)) / blend) : 0; }

void append(std::string& out, const Chunk& c) {
    out += c.tag;
    if (c.leaf) {
        out += '=' + c.value + ';';
        return;
    }
    out += '{';
    for (auto& i : c.items) append(out, i);
    out += '}';
}

}  // namespace

V2 Placement::apply(V2 p) const {
    if (flipH) p.x = 1 - p.x;
    if (!flipV) p.y = 1 - p.y;
    switch (turns & 3) {
        case 1: p = {1 - p.y, p.x}; break;
        case 2: p = {1 - p.x, 1 - p.y}; break;
        case 3: p = {p.y, 1 - p.x}; break;
        default: break;
    }
    if (tile) p = {p.x * countH, p.y * countV};
    return p;
}

bool ShaderNode::usesPosition() const {
    if (kind == Kind::Wood || kind == Kind::Marble || kind == Kind::Spots) return true;
    for (auto& i : inputs)
        if (i.usesPosition()) return true;
    return false;
}

bool ShaderNode::usesMap() const {
    if (kind == Kind::Map) return true;
    for (auto& i : inputs)
        if (i.usesMap()) return true;
    return false;
}

ShaderNode::Sample ShaderNode::evaluate(const SurfacePoint& p) const {
    auto pattern = [](double v) { return Sample{V3{v, v, v}, 1}; };
    switch (kind) {
        case Kind::None: return {{}, 0};
        case Kind::Colour:
        case Kind::Value: return {colour, 1};
        case Kind::Map: {
            if (!picture) return {{}, 0};
            V2 q = placement.apply(p.image);
            auto wrap = [&](double v) {
                double cell = std::floor(v), f = v - cell;
                if (!placement.tile) return std::clamp(v, 0.0, 1.0);
                return placement.mirrorTiles && std::fmod(std::abs(cell), 2) == 1 ? 1 - f : f;
            };
            double x = wrap(q.x) * picture->width - 0.5, y = (1 - wrap(q.y)) * picture->height - 0.5;
            int nearX = std::clamp(int(std::lround(x)), 0, picture->width - 1);
            int nearY = std::clamp(int(std::lround(y)), 0, picture->height - 1);
            auto white = [&](const uint8_t* t) { return t[0] == 255 && t[1] == 255 && t[2] == 255; };
            if (whiteIsTransparent && white(picture->at(nearX, nearY))) return {{}, 0};
            if (p.nearest) x = nearX, y = nearY;
            int x0 = int(std::floor(x)), y0 = int(std::floor(y));
            double fx = x - x0, fy = y - y0, weights = 0;
            V3 sum;
            for (int k = 0; k < 4; ++k) {
                const uint8_t* t = picture->at(std::clamp(x0 + (k & 1), 0, picture->width - 1),
                                               std::clamp(y0 + (k >> 1), 0, picture->height - 1));
                if (whiteIsTransparent && white(t)) continue;
                double w = (k & 1 ? fx : 1 - fx) * (k & 2 ? fy : 1 - fy);
                sum += V3{double(t[0]), double(t[1]), double(t[2])} * (w / 255);
                weights += w;
            }
            V3 c = weights > 0 ? sum * (1 / weights) : V3{};
            if (placement.invert) c = V3{1, 1, 1} - c;
            return {c, 1};
        }
        case Kind::Mix: {
            if (inputs.size() < 3) return {{}, 0};
            Sample a = inputs[0].evaluate(p), b = inputs[1].evaluate(p), m = inputs[2].evaluate(p);
            double f = m.alpha > 0 ? grey(m.colour) : 0;
            return {lerp(a.colour, b.colour, f), 1};
        }
        case Kind::Wood: {
            // Rings around an axis through the hot spot of the master's space, or far beside it.
            int axis = std::clamp(direction, 1, 3) - 1;
            double x = p.position[(axis + 1) % 3], y = p.position[(axis + 2) % 3];
            if (axis == 1) std::swap(x, y);
            if (centre == 2) x += 16, y += 16;
            if (centre == 3) x += 16, y -= 16;
            double r = std::hypot(x, y) * spacing / 4 + perturbation * valueNoise(p.position * (0.25 / step), seed);
            return pattern(blended((std::sin(2 * kPi * r / scale) + 1) / 2, blend));
        }
        case Kind::Marble: {
            // Layers across Z, Y, X or the diagonal.
            V3 q = p.position;
            double d = direction == 2 ? q.y : direction == 3 ? q.x : direction == 4 ? q.x + q.y + q.z : q.z;
            double s = std::sin(2 * kPi * (d * spacing / 8 + perturbation * turbulence(q * (0.25 / step), seed)) / scale);
            return pattern(blended((s * s * s + 1) / 2, blend));
        }
        case Kind::Spots: {
            double n = valueNoise(p.position * (256 / step), seed);
            return pattern(n >= threshold ? n : 0);
        }
        case Kind::Wires: {
            // Dark wires where the surface's length and girth divide evenly.
            auto wire = [&](double at, double width) {
                double d = std::abs(at - std::round(at));
                if (d >= width / 2) return 1.0;
                return graded ? d / (width / 2) : 0.0;
            };
            return pattern(std::min(wire(p.image.x * wiresH, widthH), wire(p.image.y * wiresV, widthV)));
        }
    }
    return {{}, 0};
}

bool Domain::covers(const SurfacePoint& p, V2 extent, bool periodicU, bool periodicV, SurfacePoint& inside) const {
    if (shape == Shape::Primary) {
        inside = p;
        return true;
    }
    V2 size = high - low;
    if (size.x <= 0 || size.y <= 0) return false;
    auto locate = [](double at, double from, double to, double period, bool periodic) {
        if (!periodic || period <= 0) return (at - from) / (to - from);
        double middle = (from + to) / 2;
        at = middle + (fraction((at - middle) / period + 0.5) - 0.5) * period;
        return (at - from) / (to - from);
    };
    double u = locate(p.surface.x, low.x, high.x, extent.x, periodicU);
    double v = locate(p.surface.y, low.y, high.y, extent.y, periodicV);
    if (u < 0 || u > 1 || v < 0 || v > 1) return false;
    if (shape == Shape::Oval && (u - 0.5) * (u - 0.5) + (v - 0.5) * (v - 0.5) > 0.25) return false;
    inside = p;
    inside.image = {v, u};
    if (shape == Shape::Region) {
        if (!mask || !mask->width) return false;
        int x = std::clamp(int(v * mask->width), 0, mask->width - 1);
        int y = std::clamp(int((1 - u) * mask->height), 0, mask->height - 1);
        return *mask->at(x, y) != 0;
    }
    return true;
}

const Domain* Surface::primary() const {
    for (auto& d : domains)
        if (d.shape == Domain::Shape::Primary) return &d;
    return nullptr;
}

V3 Surface::evaluate(Channel channel, const SurfacePoint& p, V2 extent, bool periodicU, bool periodicV,
                     bool primaryOnly) const {
    V3 sum;
    double left = 1;
    for (auto& d : domains) {
        SurfacePoint q;
        if (primaryOnly && d.shape != Domain::Shape::Primary) continue;
        if (!d.covers(p, extent, periodicU, periodicV, q)) continue;
        auto s = d.channels[channel].evaluate(q);
        double a = s.alpha * d.opacity * left;
        sum += s.colour * a;
        left -= a;
        if (left < 1e-6) return sum;
    }
    return sum + beneath[channel].evaluate(p).colour * left;
}

std::shared_ptr<const Image> ShaderReader::picture(const Chunk* cmap) {
    const Chunk* mdta = cmap ? cmap->chunk("MDTA") : nullptr;
    const Chunk* data = nullptr;
    if (mdta)
        if (auto* refn = mdta->text("REFN"))
            if (auto it = scene_.images.find(*refn); it != scene_.images.end()) data = it->second;
    if (!data && cmap && cmap->has("w")) data = cmap;       // the first version keeps it in place
    if (!data) {
        warnings.push_back("a texture map's picture is missing");
        return nullptr;
    }
    auto [it, fresh] = pictures_.emplace(data, nullptr);
    if (fresh) try {
            Image img = decodeBitmap(*data);
            if (img.channels == 1) {
                Image rgb(img.width, img.height, 3);
                for (size_t i = 0; i < img.data.size(); ++i)
                    for (int k = 0; k < 3; ++k) rgb.data[i * 3 + k] = img.data[i] ? 255 : 0;
                img = std::move(rgb);
            }
            it->second = std::make_shared<Image>(std::move(img));
        } catch (const std::exception& e) {
            warnings.push_back(std::string("a texture map's picture is damaged: ") + e.what());
        }
    return it->second;
}

ShaderNode ShaderReader::node(const Chunk& c) {
    ShaderNode n;
    using K = ShaderNode::Kind;
    auto animated = [&](const char* tag) -> std::optional<std::vector<double>> {
        const Chunk* a = c.chunk("ACom");
        Track t = readTrack(a ? a->chunk(tag) : nullptr);
        if (!t) return std::nullopt;
        if (t.varies())
            for (auto& k : t.keys) keys_.push_back(k.time);
        return t.sample(time_);
    };
    if (c.tag == "sclr") {
        n.kind = K::Colour;
        auto v = c.numbers("colr");
        if (auto a = animated("COLO"); a && a->size() >= 3) v = a;
        if (v && v->size() >= 3) n.colour = {(*v)[0], (*v)[1], (*v)[2]};
    } else if (c.tag == "sval") {
        n.kind = K::Value;
        double v = c.number("Val", 0);
        if (auto a = animated("VALU"); a && !a->empty()) v = (*a)[0];
        n.colour = {v, v, v};
    } else if (c.tag == "smap") {
        const Chunk* old = c.chunk("CMap");                    // of the first version: the picture and its placement
        n.picture = picture(old ? old : c.chunk("CMAp"));
        if (!n.picture) return n;
        n.kind = K::Map;
        n.whiteIsTransparent = c.integer("whit", 0) == 1;
        if (const Chunk* m = old ? old : c.chunk("MInf")) {
            Placement& p = n.placement;
            p.tile = m->integer("tile", 0) == 1, p.mirrorTiles = m->integer("seam", 0) == 1;
            p.flipH = m->integer("flph", 0) == 1, p.flipV = m->integer("flpv", 1) == 1;
            p.turns = m->integer("rotc", 0), p.invert = m->integer("invC", 0) == 1;
            p.countH = std::max(1, m->integer("cnth", 1)), p.countV = std::max(1, m->integer("cntv", 1));
        } else {
            n.placement.flipV = true;
        }
    } else if (c.tag == "smix") {
        n.kind = K::Mix;
        if (const Chunk* sub = c.chunk("ssub"))
            for (const Chunk* k : sub->chunks()) n.inputs.push_back(node(*k));
    } else if (c.tag == "swod" || c.tag == "smrb") {
        n.kind = c.tag == "swod" ? K::Wood : K::Marble;
        n.seed = int(c.number("SEED", 0));
        n.direction = c.integer("DIR", 1), n.centre = c.integer("CNTR", 0);
        n.perturbation = c.number("PERT", 0), n.spacing = c.number("SPAC", 1), n.blend = c.number("BLND", 1);
        n.scale = std::max(c.number("SCAL", 1), 1e-6), n.step = std::max(c.number("STEP", 1), 1e-6);
    } else if (c.tag == "sspt") {
        n.kind = K::Spots;
        n.seed = int(c.number("SEED", 0)), n.threshold = c.number("TRSH", 0);
        n.step = std::max(c.number("STEP", 1), 1e-6);
    } else if (c.tag == "swir") {
        n.kind = K::Wires;
        n.wiresH = std::max(1, c.integer("NBH", 1)), n.wiresV = std::max(1, c.integer("NBV", 1));
        n.widthH = c.number("DNSH", 0), n.widthV = c.number("DNSV", 0), n.graded = c.integer("GS", 0) == 1;
    } else if (c.tag != "void") {
        warnings.push_back("unknown shader \"" + c.tag + "\" ignored");
    }
    return n;
}

bool ShaderReader::channels(const Chunk& domain, ShaderNode (&out)[kChannels]) {
    const Chunk* shdr = domain.chunk("shdr");
    const Chunk* top = shdr ? shdr->firstChunk() : nullptr;
    if (!top) return false;
    if (top->tag != "scmp") {   // a bare colour or pattern
        out[kColour] = node(*top);
        return out[kColour].kind != ShaderNode::Kind::None;
    }
    const Chunk* sub = top->chunk("ssub");
    if (!sub) return false;
    size_t i = 0;
    for (const Chunk* k : sub->chunks())
        if (i < kChannels) out[i++] = node(*k);
    return i > 0;
}

Surface ShaderReader::read(const Chunk* instance, const Chunk* master, double time) {
    Surface s;
    time_ = time;
    keys_.clear();
    auto addDomains = [&](const Chunk* sh) {
        const Chunk* elms = sh ? sh->chunk("elms") : nullptr;
        if (!elms) return false;
        for (const Chunk* d : elms->chunks()) {
            Domain out;
            using Shape = Domain::Shape;
            if (d->tag == "sprm") out.shape = Shape::Primary;
            else if (d->tag == "srct") out.shape = Shape::Rectangle;
            else if (d->tag == "sovl") out.shape = Shape::Oval;
            else if (d->tag == "srgn") out.shape = Shape::Region;
            else continue;
            if (auto b = d->numbers("bbox"); b && b->size() >= 4) out.low = {(*b)[0], (*b)[1]}, out.high = {(*b)[2], (*b)[3]};
            out.opacity = std::clamp(d->number("opac", 1), 0.0, 1.0);
            if (out.shape == Shape::Region) {
                const Chunk* mask = d->chunk("mask");
                if (mask && !mask->has("w") && mask->firstChunk()) mask = mask->firstChunk();
                try {
                    if (mask) out.mask = std::make_shared<Image>(decodeBitmap(*mask));
                } catch (const std::exception& e) {
                    warnings.push_back(std::string("a shading region's mask is damaged: ") + e.what());
                }
            }
            if (channels(*d, out.channels)) s.domains.push_back(std::move(out));
        }
        append(s.fingerprint, *sh);
        return s.primary() != nullptr;
    };
    ShaderNode grey;
    grey.kind = ShaderNode::Kind::Colour;
    grey.colour = {0.8, 0.8, 0.8};
    s.beneath[kColour] = grey;
    bool own = addDomains(instance);
    if (master) {
        s.fingerprint += '|';
        Surface below;
        std::swap(below, s);
        bool any = addDomains(master);
        std::swap(below, s);
        s.fingerprint += below.fingerprint;
        if (!own) {
            s.domains.insert(s.domains.end(), below.domains.begin(), below.domains.end());
        } else if (any) {
            for (int c = 0; c < kChannels; ++c)
                if (auto& n = below.primary()->channels[c]; n.kind != ShaderNode::Kind::None) s.beneath[c] = n;
        }
    }
    s.keys = keys_;
    return s;
}

}  // namespace rd4
