#include "Bake.hpp"

namespace rd4 {
namespace {

uint8_t byte(double v) { return uint8_t(std::lround(std::clamp(v, 0.0, 1.0) * 255)); }

struct Texel {
    SurfacePoint point;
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

Baked bake(const Mesh& mesh, int part, const Surface& surface, const BakeOptions& options) {
    bool primaryOnly = !mesh.parts[part].domains;
    bool wanted[kChannels];
    bool position = false;
    for (int c = 0; c < kChannels; ++c) {
        wanted[c] = varies(surface, Channel(c), primaryOnly);
        if (wanted[c])
            for (auto& d : surface.domains) position = position || d.channels[c].usesPosition();
        position = position || (wanted[c] && surface.beneath[c].usesPosition());
    }

    // The picture's proportions follow the surface's.
    double alongX = 0, alongY = 0, weight = 0;
    for (size_t t = 0; t < mesh.triangles.size(); ++t) {
        if (mesh.triangleParts[t] != part) continue;
        const auto &a = mesh.vertices[mesh.triangles[t][0]], &b = mesh.vertices[mesh.triangles[t][1]],
                   &c = mesh.vertices[mesh.triangles[t][2]];
        V2 u = b.image - a.image, v = c.image - a.image;
        double det = cross(u, v), area = length(cross((b.position - a.position) * options.scale, (c.position - a.position) * options.scale));
        if (std::abs(det) < 1e-12) continue;
        V3 p = (b.position - a.position) * options.scale, q = (c.position - a.position) * options.scale;
        alongX += area * length((p * v.y - q * u.y) * (1 / det)), alongY += area * length((q * u.x - p * v.x) * (1 / det));
        weight += area;
    }
    double sizeX = weight > 0 ? alongX / weight : 1, sizeY = weight > 0 ? alongY / weight : 1;   // units per picture
    if (sizeX <= 0) sizeX = 1;
    if (sizeY <= 0) sizeY = 1;
    double ratio = std::clamp(sizeX / sizeY, 0.125, 8.0);
    int w = std::max(16, int(std::lround(ratio >= 1 ? options.size : options.size * ratio)));
    int h = std::max(16, int(std::lround(ratio >= 1 ? options.size / ratio : options.size)));

    // Two samples each way a texel. Without a pattern in space the point follows from the texel.
    int W = w * 2, H = h * 2;
    std::vector<Texel> texels(size_t(W) * H);
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) {
            Texel& t = texels[size_t(y) * W + x];
            t.point.image = {(x + 0.5) / W, 1 - (y + 0.5) / H};
            t.point.surface = {t.point.image.y * mesh.extent.x, t.point.image.x * mesh.extent.y};
            t.covered = !position;
        }
    if (position)
        for (size_t t = 0; t < mesh.triangles.size(); ++t) {
            if (mesh.triangleParts[t] != part) continue;
            const MeshVertex* v[3];
            V2 p[3];
            for (int k = 0; k < 3; ++k) {
                v[k] = &mesh.vertices[mesh.triangles[t][k]];
                p[k] = {v[k]->image.x * W, (1 - v[k]->image.y) * H};
            }
            double area = cross(p[1] - p[0], p[2] - p[0]);
            if (std::abs(area) < 1e-9) continue;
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
                    Texel& out = texels[size_t(y) * W + x];
                    if (least < slack || (least < 0 && out.covered)) continue;
                    out.point.position = v[0]->position * a + v[1]->position * b + v[2]->position * c;
                    out.covered = true;
                }
        }
    std::vector<char> covered(size_t(w) * h);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
            for (int k = 0; k < 4; ++k)
                if (texels[size_t(2 * y + (k >> 1)) * W + 2 * x + (k & 1)].covered) covered[size_t(y) * w + x] = 1;

    auto sample = [&](Channel c) {
        std::vector<V3> out(size_t(w) * h);
        V3 flat = wanted[c] ? V3{} : flatValue(surface, c, primaryOnly);
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                V3& sum = out[size_t(y) * w + x];
                if (!wanted[c]) {
                    sum = flat;
                    continue;
                }
                int n = 0;
                for (int k = 0; k < 4; ++k) {
                    Texel t = texels[size_t(2 * y + (k >> 1)) * W + 2 * x + (k & 1)];
                    if (!t.covered) continue;
                    t.point.position = t.point.position * options.scale;
                    sum += surface.evaluate(c, t.point, mesh.extent, mesh.periodicU, mesh.periodicV, primaryOnly);
                    ++n;
                }
                if (n) sum = sum * (1.0 / n);
            }
        return out;
    };
    auto finish = [&](Image img) {
        spread(img, covered);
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
        out.colour = finish(std::move(img));
    }
    if (wanted[kGlow]) {
        auto c = sample(kGlow);
        Image img(w, h, 3);
        for (size_t i = 0; i < c.size(); ++i)
            for (int k = 0; k < 3; ++k) img.data[i * 3 + k] = byte(c[i][k]);
        out.glow = finish(std::move(img));
    }
    if (wanted[kHighlight] || wanted[kShininess]) {
        auto a = sample(kHighlight), b = sample(kShininess);
        Image img(w, h, 3);
        for (size_t i = 0; i < a.size(); ++i) img.data[i * 3 + 1] = byte(roughnessOf(a[i].x, b[i].x));
        out.roughness = finish(std::move(img));
    }
    if (wanted[kBump]) {
        auto c = sample(kBump);
        std::vector<double> height(c.size());
        for (size_t i = 0; i < c.size(); ++i) height[i] = 0.299 * c[i].x + 0.587 * c[i].y + 0.114 * c[i].z;
        Image img(w, h, 3);
        double px = sizeX / w, py = sizeY / h;
        auto at = [&](int x, int y, int cx, int cy) {
            x = std::clamp(x, 0, w - 1), y = std::clamp(y, 0, h - 1);
            size_t i = size_t(y) * w + x;
            return covered[i] ? height[i] : height[size_t(cy) * w + cx];
        };
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                double dx = (at(x + 1, y, x, y) - at(x - 1, y, x, y)) / (2 * px);
                double dy = (at(x, y - 1, x, y) - at(x, y + 1, x, y)) / (2 * py);
                V3 n = normalized(V3{-dx * options.bumpStrength, -dy * options.bumpStrength, 1});
                for (int k = 0; k < 3; ++k) img.at(x, y)[k] = byte(n[k] / 2 + 0.5);
            }
        out.normal = finish(std::move(img));
    }
    return out;
}

}  // namespace rd4
