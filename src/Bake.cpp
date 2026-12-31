#include "Bake.hpp"

#include <functional>

namespace rd4 {
namespace {

uint8_t byte(double v) { return uint8_t(std::lround(std::clamp(v, 0.0, 1.0) * 255)); }

struct Texel {
    SurfacePoint point;
    V3 right, up;            // how the position changes along the picture's x and y
    bool covered = false;
};

// Copies covered texels outwards so that filtering does not reach empty ones.
void spread(Image& img, std::vector<char> covered) {
    int w = img.width, h = img.height;
    for (int pass = 0; pass < 8; ++pass) {
        auto next = covered;
        bool any = false;
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                if (covered[size_t(y) * w + x]) continue;
                for (auto [dx, dy] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
                    int a = x + dx, b = y + dy;
                    if (a < 0 || b < 0 || a >= w || b >= h || !covered[size_t(b) * w + a]) continue;
                    std::copy_n(img.at(a, b), img.channels, img.at(x, y));
                    next[size_t(y) * w + x] = 1;
                    any = true;
                    break;
                }
            }
        covered = std::move(next);
        if (!any) break;
    }
}

}  // namespace

double roughnessOf(double highlight, double shininess) {
    if (highlight <= 0) return 1;
    // Ray Dream's highlight is cos^n between the normal and the half vector, n = 256 * shininess.
    double n = std::max(256 * shininess, 2.0);
    return std::pow(2 / (n + 2), 0.25);
}

bool varies(const Surface& s, Channel c, bool primaryOnly) {
    bool first = true;
    V3 seen;
    for (auto& d : s.domains) {
        bool primary = d.shape == Domain::Shape::Primary;
        if (primaryOnly && !primary) continue;
        const ShaderNode& n = d.channels[c];
        if (n.kind == ShaderNode::Kind::None) {
            if (primary && !s.beneath[c].constant()) return true;
            if (primary) {
                if (!first && !(seen == s.beneath[c].colour)) return true;
                return false;
            }
            continue;
        }
        if (!n.constant()) return true;
        if (!primary && d.opacity < 1) return true;
        if (!first && !(seen == n.colour)) return true;
        seen = n.colour, first = false;
        if (primary) return false;
    }
    return !first && !(seen == s.beneath[c].colour);
}

V3 flatValue(const Surface& s, Channel c, bool primaryOnly) { return s.evaluate(c, {}, {1, 1}, false, false, primaryOnly); }

namespace {

double grey(V3 c) { return 0.299 * c.x + 0.587 * c.y + 0.114 * c.z; }

constexpr double kBumpStep = 1.0 / 256;      // of the whole picture

struct Grid {               // a texture's texels with their samples, 2 x 2 each
    int width, height;
    std::vector<Texel> texels;
    std::vector<char> covered;

    Grid(int w, int h) : width(w), height(h), texels(size_t(w) * h * 4), covered(size_t(w) * h) {}
    Texel& at(int x, int y) { return texels[size_t(y) * width * 2 + x]; }     // a sample

    // The mean of what the samples of a texel give.
    template <class F>
    std::vector<V3> collect(F value) {
        std::vector<V3> out(covered.size());
        for (int y = 0; y < height; ++y)
            for (int x = 0; x < width; ++x) {
                V3 sum;
                int n = 0;
                for (int k = 0; k < 4; ++k)
                    if (const Texel& t = at(2 * x + (k & 1), 2 * y + (k >> 1)); t.covered) sum += value(t), ++n;
                if (n) out[size_t(y) * width + x] = sum * (1.0 / n), covered[size_t(y) * width + x] = 1;
            }
        return out;
    }
};

Baked paint(Grid& grid, const bool (&wanted)[kChannels], const std::function<V3(Channel, const Texel&)>& value,
            const std::function<V3(const Texel&)>& normal) {
    int w = grid.width, h = grid.height;
    auto sample = [&](Channel c) { return grid.collect([&](const Texel& t) { return value(c, t); }); };
    auto finished = [&](Image img) {
        spread(img, grid.covered);
        return img;
    };
    Baked out;
    if (wanted[kColour] || wanted[kTransparency]) {
        bool alpha = wanted[kTransparency];
        auto c = sample(kColour);
        auto t = alpha ? sample(kTransparency) : std::vector<V3>();
        Image img(w, h, alpha ? 4 : 3);
        for (size_t i = 0; i < c.size(); ++i) {
            for (int k = 0; k < 3; ++k) img.data[i * img.channels + k] = byte(c[i][k]);
            if (alpha) img.data[i * 4 + 3] = byte(1 - t[i].x);
        }
        out.colour = finished(std::move(img));
    }
    if (wanted[kGlow]) {
        auto c = sample(kGlow);
        Image img(w, h, 3);
        for (size_t i = 0; i < c.size(); ++i)
            for (int k = 0; k < 3; ++k) img.data[i * 3 + k] = byte(c[i][k]);
        out.glow = finished(std::move(img));
    }
    if (wanted[kHighlight] || wanted[kShininess]) {
        auto a = sample(kHighlight), b = sample(kShininess);
        Image img(w, h, 3);
        for (size_t i = 0; i < a.size(); ++i) img.data[i * 3 + 1] = byte(roughnessOf(a[i].x, b[i].x));
        out.roughness = finished(std::move(img));
    }
    if (wanted[kBump]) {
        auto c = grid.collect(normal);
        Image img(w, h, 3);
        for (size_t i = 0; i < c.size(); ++i) {
            V3 n = normalized(c[i], {0, 0, 1});
            for (int k = 0; k < 3; ++k) img.data[i * 3 + k] = byte(n[k] / 2 + 0.5);
        }
        out.normal = finished(std::move(img));
    }
    return out;
}

void choose(bool (&wanted)[kChannels], const Surface& surface, Layer layer, bool primaryOnly) {
    std::fill(std::begin(wanted), std::end(wanted), false);
    if (layer == Layer::Bump) wanted[kBump] = varies(surface, kBump, primaryOnly);
    else
        for (Channel c : kSkinChannels) wanted[c] = varies(surface, c, primaryOnly);
}

// Calls f with a triangle's corners and how the position changes along the picture's x and y.
void eachTriangle(const Mesh& mesh, int part, const std::function<void(const MeshVertex* const (&)[3], V3, V3, bool)>& f) {
    for (size_t t = 0; t < mesh.triangles.size(); ++t) {
        if (mesh.triangleParts[t] != part) continue;
        const MeshVertex* v[3];
        for (int k = 0; k < 3; ++k) v[k] = &mesh.vertices[mesh.triangles[t][k]];
        V2 u = v[1]->image - v[0]->image, w = v[2]->image - v[0]->image;
        V3 p = v[1]->position - v[0]->position, q = v[2]->position - v[0]->position;
        double det = cross(u, w);
        bool flat = std::abs(det) < 1e-12;
        f(v, flat ? V3{} : (p * w.y - q * u.y) * (1 / det), flat ? V3{} : (q * u.x - p * w.x) * (1 / det), !flat);
    }
}

// The mean length of a picture's sides on the surface.
V2 pictureSize(const Mesh& mesh, int part, V3 scale) {
    V2 sum;
    double weight = 0;
    eachTriangle(mesh, part, [&](const MeshVertex* const (&v)[3], V3 x, V3 y, bool good) {
        if (!good) return;
        double area = length(cross((v[1]->position - v[0]->position) * scale, (v[2]->position - v[0]->position) * scale));
        sum = sum + V2{length(x * scale), length(y * scale)} * area, weight += area;
    });
    V2 size = weight > 0 ? sum * (1 / weight) : V2{1, 1};
    return {size.x > 0 ? size.x : 1, size.y > 0 ? size.y : 1};
}

}  // namespace

V2 bumpStrength(const Mesh& mesh, int part, V3 scale) {
    V2 size = pictureSize(mesh, part, scale);
    return {size.x / mesh.extent.y, size.y / mesh.extent.x};
}

std::optional<Placement> commonPlacement(const Surface& surface, Layer layer, bool primaryOnly) {
    bool wanted[kChannels];
    choose(wanted, surface, layer, primaryOnly);
    std::optional<Placement> found;
    bool good = true;
    std::function<void(const ShaderNode&)> look = [&](const ShaderNode& n) {
        using K = ShaderNode::Kind;
        if (n.kind == K::Map) {
            if (!n.picture) return;
            if (found && !found->same(n.placement)) good = false;
            found = n.placement;
        } else if (n.kind == K::Mix) {
            for (auto& i : n.inputs) look(i);
        } else if (!n.constant()) {
            good = false;
        }
    };
    for (int c = 0; c < kChannels; ++c) {
        if (!wanted[c]) continue;
        for (auto& d : surface.domains) {
            if (d.shape == Domain::Shape::Primary) look(d.channels[c]);
            else if (!primaryOnly) good = false;
        }
        look(surface.beneath[c]);
    }
    return good ? found : std::nullopt;
}

Baked bakePicture(const Surface& surface, Layer layer, const Placement& placement, V2 strength, const BakeOptions& options) {
    bool wanted[kChannels];
    choose(wanted, surface, layer, true);
    // The surface with its pictures laid straight, once.
    Surface flat;
    if (auto* p = surface.primary()) flat.domains.push_back(*p);
    std::copy(std::begin(surface.beneath), std::end(surface.beneath), std::begin(flat.beneath));
    int w = 1, h = 1;
    std::function<void(ShaderNode&)> straighten = [&](ShaderNode& n) {
        if (n.picture) {
            w = std::max(w, n.picture->width), h = std::max(h, n.picture->height);
            bool invert = n.placement.invert;
            n.placement = {}, n.placement.flipV = true, n.placement.invert = invert;
        }
        for (auto& i : n.inputs) straighten(i);
    };
    for (int c = 0; c < kChannels; ++c) {
        if (!wanted[c]) continue;
        for (auto& d : flat.domains) straighten(d.channels[c]);
        straighten(flat.beneath[c]);
    }
    // The step of the bump on the picture, for a step to the right and one upwards on the surface.
    V2 origin = placement.apply({0, 0});
    V2 stepX = placement.apply({kBumpStep, 0}) - origin, stepY = placement.apply({0, kBumpStep}) - origin;
    if (layer == Layer::Bump) {
        // The height changes at the picture's texels, and again a step before them.
        double x = (std::abs(stepX.x) + std::abs(stepY.x)) * w, y = (std::abs(stepX.y) + std::abs(stepY.y)) * h;
        if (std::abs(x - std::round(x)) > 0.01) w *= 2;
        if (std::abs(y - std::round(y)) > 0.01) h *= 2;
    }
    bool exact = layer == Layer::Skin && w <= options.size && h <= options.size;
    while (w > options.size) w = (w + 1) / 2;
    while (h > options.size) h = (h + 1) / 2;

    Grid grid(w, h);
    for (int y = 0; y < 2 * h; ++y)
        for (int x = 0; x < 2 * w; ++x) {
            Texel& t = grid.at(x, y);
            t.covered = true;
            t.point.image = {(x + 0.5) / (2 * w), 1 - (y + 0.5) / (2 * h)};
            // All four at the middle, where filtering changes nothing.
            if (exact) t.point.image = {((x >> 1) + 0.5) / w, 1 - ((y >> 1) + 0.5) / h};
        }
    auto fold = [&](double v) {
        double cell = std::floor(v), f = v - cell;
        return placement.mirrorTiles && std::fmod(std::abs(cell), 2) == 1 ? 1 - f : f;
    };
    auto height = [&](V2 at) {
        SurfacePoint p;
        p.image = placement.tile ? V2{fold(at.x), fold(at.y)} : V2{std::clamp(at.x, 0.0, 1.0), std::clamp(at.y, 0.0, 1.0)};
        p.nearest = true;
        return grey(flat.evaluate(kBump, p, {1, 1}, false, false, true));
    };
    // The surface's own right and up as seen on the picture.
    V2 right = stepX * (1 / std::max(length(stepX), 1e-12)), up = stepY * (1 / std::max(length(stepY), 1e-12));
    return paint(
        grid, wanted, [&](Channel c, const Texel& t) { return flat.evaluate(c, t.point, {1, 1}, false, false, true); },
        [&](const Texel& t) {
            double here = height(t.point.image);
            double a = -(height(t.point.image + stepX) - here) * strength.x, b = -(height(t.point.image + stepY) - here) * strength.y;
            return normalized(V3{right.x * a + up.x * b, right.y * a + up.y * b, 1});
        });
}

Baked bake(const Mesh& mesh, int part, const Surface& surface, Layer layer, const BakeOptions& options) {
    bool primaryOnly = !mesh.parts[part].domains;
    bool wanted[kChannels];
    choose(wanted, surface, layer, primaryOnly);
    bool position = false;
    for (int c = 0; c < kChannels; ++c) {
        if (!wanted[c]) continue;
        for (auto& d : surface.domains) position = position || d.channels[c].usesPosition();
        position = position || surface.beneath[c].usesPosition();
    }

    // The picture's proportions follow the surface's.
    V2 size = pictureSize(mesh, part, options.scale);
    double ratio = std::clamp(size.x / size.y, 0.125, 8.0);
    int w = std::max(16, int(std::lround(ratio >= 1 ? options.size : options.size * ratio)));
    int h = std::max(16, int(std::lround(ratio >= 1 ? options.size / ratio : options.size)));

    // Two samples each way a texel. Without a pattern in space the point follows from the texel.
    int W = w * 2, H = h * 2;
    Grid grid(w, h);
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) {
            Texel& t = grid.at(x, y);
            t.point.image = {(x + 0.5) / W, 1 - (y + 0.5) / H};
            t.point.surface = {t.point.image.y * mesh.extent.x, t.point.image.x * mesh.extent.y};
            t.right = {size.x, 0, 0}, t.up = {0, size.y, 0};
            t.covered = !position;
        }
    if (position)
        eachTriangle(mesh, part, [&](const MeshVertex* const (&v)[3], V3 right, V3 up, bool) {
            V2 p[3];
            for (int k = 0; k < 3; ++k) p[k] = {v[k]->image.x * W, (1 - v[k]->image.y) * H};
            double area = cross(p[1] - p[0], p[2] - p[0]);
            if (std::abs(area) < 1e-9) return;
            int x0 = std::max(0, int(std::floor(std::min({p[0].x, p[1].x, p[2].x}) - 1)));
            int x1 = std::min(W - 1, int(std::ceil(std::max({p[0].x, p[1].x, p[2].x}) + 1)));
            int y0 = std::max(0, int(std::floor(std::min({p[0].y, p[1].y, p[2].y}) - 1)));
            int y1 = std::min(H - 1, int(std::ceil(std::max({p[0].y, p[1].y, p[2].y}) + 1)));
            double slack = -1.0 / std::max(std::sqrt(std::abs(area)), 1.0);
            for (int y = y0; y <= y1; ++y)
                for (int x = x0; x <= x1; ++x) {
                    V2 q{x + 0.5, y + 0.5};
                    double a = cross(p[1] - q, p[2] - q) / area, b = cross(p[2] - q, p[0] - q) / area, c = 1 - a - b;
                    double least = std::min({a, b, c});
                    Texel& out = grid.at(x, y);
                    if (least < slack || (least < 0 && out.covered)) continue;
                    out.point.position = (v[0]->position * a + v[1]->position * b + v[2]->position * c) * options.scale;
                    out.right = right * options.scale, out.up = up * options.scale;
                    out.covered = true;
                }
        });

    auto value = [&](Channel c, const SurfacePoint& p) {
        return surface.evaluate(c, p, mesh.extent, mesh.periodicU, mesh.periodicV, primaryOnly);
    };
    auto height = [&](const Texel& t, double x, double y) {
        SurfacePoint p = t.point;
        p.nearest = true;
        p.image = p.image + V2{x, y};
        p.surface = {p.image.y * mesh.extent.x, p.image.x * mesh.extent.y};
        p.position = p.position + t.right * x + t.up * y;
        return grey(value(kBump, p));
    };
    return paint(
        grid, wanted, [&](Channel c, const Texel& t) { return value(c, t.point); },
        [&](const Texel& t) {
            double here = height(t, 0, 0);
            return normalized(V3{-(height(t, kBumpStep, 0) - here) * length(t.right) / mesh.extent.y,
                                 -(height(t, 0, kBumpStep) - here) * length(t.up) / mesh.extent.x, 1});
        });
}

}  // namespace rd4
