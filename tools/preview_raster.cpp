// The rasteriser behind preview.py: one call a primitive, then resolve().
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace {

struct Texture {
    int32_t width, height, channels, wrapS, wrapT;
    const uint8_t* data;
};
struct Material {
    float colour[4], glow[3], roughness, highlight, reflection;
    float ambient[3];               // how much of the ambient light it takes
    int32_t blend, twoSided, facing;
    Texture base, rough, normal, emissive;
};
struct Light {
    float position[4];      // w 0: the direction towards the light
    float direction[3];     // of a spot, from the light
    float colour[3], cosInner, cosOuter;
    float view[12];         // the camera's space to the shadow map: x, y in texels and the depth
    float shadow, slack;    // how much of the light a shadow takes away
    int32_t size, perspective;
    const float* map;
};
struct Lighting {
    float ambient[3], environment[3];
    int32_t count, orthographic;
    Light lights[16];
};
struct Fragment {
    float depth, colour[3], alpha;
};
struct V {
    float x, y, z;
};
V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V operator*(V a, float s) { return {a.x * s, a.y * s, a.z * s}; }
float dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V unit(V a) {
    float l = std::sqrt(dot(a, a));
    return l > 0 ? a * (1 / l) : a;
}

float lit(const Light& g, V p) {
    if (!g.map) return 1;
    const float* m = g.view;
    float x = m[0] * p.x + m[1] * p.y + m[2] * p.z + m[3], y = m[4] * p.x + m[5] * p.y + m[6] * p.z + m[7],
          z = m[8] * p.x + m[9] * p.y + m[10] * p.z + m[11];
    if (g.perspective) {
        if (z <= 0) return 1;
        x = x / z * g.size / 2, y = y / z * g.size / 2;
    }
    int ix = int(std::floor(x + g.size / 2.f)), iy = int(std::floor(y + g.size / 2.f)), hidden = 0;
    if (ix < 0 || iy < 0 || ix >= g.size || iy >= g.size) return 1;
    hidden = g.map[size_t(iy) * g.size + ix] < z - g.slack;
    return 1 - g.shadow * hidden;
}

int wrap(int i, int n, int mode) {
    if (mode == 33071) return std::clamp(i, 0, n - 1);
    if (mode == 33648) {
        i = ((i % (2 * n)) + 2 * n) % (2 * n);
        return i < n ? i : 2 * n - 1 - i;
    }
    return ((i % n) + n) % n;
}
void sample(const Texture& t, float u, float v, float* out) {
    float x = u * t.width - 0.5f, y = v * t.height - 0.5f;
    int ix = int(std::floor(x)), iy = int(std::floor(y));
    float fx = x - ix, fy = y - iy;
    for (int c = 0; c < t.channels; ++c) out[c] = 0;
    for (int k = 0; k < 4; ++k) {
        float w = ((k & 1) ? fx : 1 - fx) * ((k & 2) ? fy : 1 - fy);
        const uint8_t* p = t.data + (size_t(wrap(iy + (k >> 1), t.height, t.wrapT)) * t.width +
                                     wrap(ix + (k & 1), t.width, t.wrapS)) * t.channels;
        for (int c = 0; c < t.channels; ++c) out[c] += w * p[c] / 255.f;
    }
}

}  // namespace

extern "C" {

struct Canvas {
    int width, height;
    std::vector<float> depth, colour, alpha;
    std::vector<std::vector<Fragment>> blended;
};
Canvas* canvas(int w, int h) {
    auto* c = new Canvas{w, h, {}, {}, {}, {}};
    c->depth.assign(size_t(w) * h, 1e30f), c->colour.assign(size_t(w) * h * 3, 0), c->alpha.assign(size_t(w) * h, 0);
    c->blended.resize(size_t(w) * h);
    return c;
}

// screen: x, y, depth, w a vertex; eye and normals in the camera's space.
void draw(Canvas* cv, const float* screen, const float* eye, const float* normals, const float* uv, const float* bumpUv, const float* glowUv,
          const uint32_t* indices, int count, const Material* m, const Lighting* li) {
    for (int t = 0; t < count; ++t) {
        const uint32_t* id = indices + 3 * size_t(t);
        const float *a = screen + 4 * size_t(id[0]), *b = screen + 4 * size_t(id[1]), *c = screen + 4 * size_t(id[2]);
        if (a[3] <= 1e-4f || b[3] <= 1e-4f || c[3] <= 1e-4f) continue;
        double area = double(b[0] - a[0]) * (c[1] - a[1]) - double(b[1] - a[1]) * (c[0] - a[0]);
        if (area == 0 || (area > 0 && !m->twoSided)) continue;      // y down: front faces turn the other way
        bool back = area > 0;
        int x0 = std::max(0, int(std::ceil(std::min({a[0], b[0], c[0]}) - 0.5f)));
        int x1 = std::min(cv->width - 1, int(std::floor(std::max({a[0], b[0], c[0]}) - 0.5f)));
        int y0 = std::max(0, int(std::ceil(std::min({a[1], b[1], c[1]}) - 0.5f)));
        int y1 = std::min(cv->height - 1, int(std::floor(std::max({a[1], b[1], c[1]}) - 0.5f)));
        auto at = [&](const float* p, int k) { return V{p[3 * size_t(id[k])], p[3 * size_t(id[k]) + 1], p[3 * size_t(id[k]) + 2]}; };
        V tangent{}, bitangent{}, across = at(eye, 1) - at(eye, 0), along = at(eye, 2) - at(eye, 0);
        V flat = unit(V{across.y * along.z - across.z * along.y, across.z * along.x - across.x * along.z,
                        across.x * along.y - across.y * along.x});
        if (m->normal.data && bumpUv) {
            V e1 = at(eye, 1) - at(eye, 0), e2 = at(eye, 2) - at(eye, 0);
            const float *p = bumpUv + 2 * size_t(id[0]), *q = bumpUv + 2 * size_t(id[1]), *r = bumpUv + 2 * size_t(id[2]);
            float u1 = q[0] - p[0], v1 = -(q[1] - p[1]), u2 = r[0] - p[0], v2 = -(r[1] - p[1]), d = u1 * v2 - u2 * v1;
            if (d != 0) tangent = unit((e1 * v2 - e2 * v1) * (1 / d)), bitangent = unit((e2 * u1 - e1 * u2) * (1 / d));
        }
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                double px = x + 0.5, py = y + 0.5;
                double l0 = ((b[0] - px) * (c[1] - py) - (b[1] - py) * (c[0] - px)) / area;
                double l1 = ((c[0] - px) * (a[1] - py) - (c[1] - py) * (a[0] - px)) / area;
                double l2 = 1 - l0 - l1;
                if (l0 < 0 || l1 < 0 || l2 < 0) continue;
                float depth = float(l0 * a[2] + l1 * b[2] + l2 * c[2]);
                size_t i = size_t(y) * cv->width + x;
                if (depth >= cv->depth[i] || (li->orthographic && depth < 0)) continue;    // behind the camera
                double w0 = l0 / a[3], w1 = l1 / b[3], w2 = l2 / c[3], sum = w0 + w1 + w2;
                float f0 = float(w0 / sum), f1 = float(w1 / sum), f2 = float(w2 / sum);
                V n = unit(at(normals, 0) * f0 + at(normals, 1) * f1 + at(normals, 2) * f2);
                V p = at(eye, 0) * f0 + at(eye, 1) * f1 + at(eye, 2) * f2;
                if (back) n = n * -1;
                auto place = [&](const float* c, float& u, float& v) {
                    if (!c) return;
                    u = c[2 * size_t(id[0])] * f0 + c[2 * size_t(id[1])] * f1 + c[2 * size_t(id[2])] * f2;
                    v = c[2 * size_t(id[0]) + 1] * f0 + c[2 * size_t(id[1]) + 1] * f1 + c[2 * size_t(id[2]) + 1] * f2;
                };
                float u = 0, v = 0, bu = 0, bv = 0, gu = 0, gv = 0;
                place(uv, u, v), place(bumpUv, bu, bv), place(glowUv, gu, gv);
                float s[4], colour[3], alpha = m->colour[3], glow[3], rough = m->roughness;
                for (int k = 0; k < 3; ++k) colour[k] = m->colour[k], glow[k] = m->glow[k];
                if (m->base.data) {
                    sample(m->base, u, v, s);
                    for (int k = 0; k < 3; ++k) colour[k] *= s[k];
                    if (m->base.channels == 4) alpha *= s[3];
                }
                if (m->emissive.data) {
                    sample(m->emissive, gu, gv, s);
                    for (int k = 0; k < 3; ++k) glow[k] *= s[k];
                }
                if (m->rough.data) sample(m->rough, u, v, s), rough *= s[1];
                if (m->normal.data) {
                    sample(m->normal, bu, bv, s);
                    n = unit(tangent * (s[0] * 2 - 1) + bitangent * (s[1] * 2 - 1) + n * (s[2] * 2 - 1));
                }
                V view = li->orthographic ? V{0, 0, 1} : unit(p * -1);
                float shiny = 2 / std::max(std::pow(rough, 4.f), 1e-5f) - 2, out[3];
                // Ray Dream's ambient light is weaker where the surface turns away from the camera.
                float facing = m->facing ? 0.75f + 0.25f * std::abs(dot(n, view)) : 1, own = 1 - m->reflection;
                for (int k = 0; k < 3; ++k)
                    out[k] = glow[k] + own * colour[k] * m->ambient[k] * li->ambient[k] * facing + m->reflection * li->environment[k];
                for (int j = 0; j < li->count; ++j) {
                    const Light& g = li->lights[j];
                    V l{g.position[0], g.position[1], g.position[2]};
                    float strength = 1;
                    if (g.position[3] != 0) l = l - p;
                    l = unit(l);
                    if (g.cosOuter > -1) {
                        float cosine = -dot(l, V{g.direction[0], g.direction[1], g.direction[2]});
                        strength = std::clamp((cosine - g.cosOuter) / std::max(g.cosInner - g.cosOuter, 1e-4f), 0.f, 1.f);
                    }
                    strength *= lit(g, p + flat * (dot(flat, l) > 0 ? g.slack : -g.slack));
                    float nl = std::max(dot(n, l), 0.f) * strength;
                    if (nl <= 0) continue;
                    float hl = std::pow(std::max(dot(n, unit(l + view)), 0.f), shiny) * m->highlight * strength;
                    for (int k = 0; k < 3; ++k) out[k] += g.colour[k] * (own * colour[k] * nl + hl);
                }
                for (float& k : out) k = std::min(k, 1.f);
                if (m->blend) {
                    cv->blended[i].push_back({depth, {out[0], out[1], out[2]}, alpha});
                } else {
                    cv->depth[i] = depth, cv->alpha[i] = 1;
                    std::copy_n(out, 3, &cv->colour[i * 3]);
                }
            }
    }
}

// The nearest depths of triangles given in a shadow map's texels and depths.
void shadow(float* map, int size, int perspective, const float* at, const uint32_t* indices, int count) {
    for (int t = 0; t < count; ++t) {
        const float* p[3];
        for (int k = 0; k < 3; ++k) p[k] = at + 3 * size_t(indices[3 * size_t(t) + k]);
        const float *a = p[0], *b = p[1], *c = p[2];
        if (!(a[2] > 0 && b[2] > 0 && c[2] > 0)) continue;
        double area = double(b[0] - a[0]) * (c[1] - a[1]) - double(b[1] - a[1]) * (c[0] - a[0]);
        if (area == 0) continue;
        int x0 = std::max(0, int(std::ceil(std::min({a[0], b[0], c[0]}) - 0.5f)));
        int x1 = std::min(size - 1, int(std::floor(std::max({a[0], b[0], c[0]}) - 0.5f)));
        int y0 = std::max(0, int(std::ceil(std::min({a[1], b[1], c[1]}) - 0.5f)));
        int y1 = std::min(size - 1, int(std::floor(std::max({a[1], b[1], c[1]}) - 0.5f)));
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                double px = x + 0.5, py = y + 0.5;
                double l0 = ((b[0] - px) * (c[1] - py) - (b[1] - py) * (c[0] - px)) / area;
                double l1 = ((c[0] - px) * (a[1] - py) - (c[1] - py) * (a[0] - px)) / area, l2 = 1 - l0 - l1;
                if (l0 < 0 || l1 < 0 || l2 < 0) continue;
                float z = float(perspective ? 1 / (l0 / a[2] + l1 / b[2] + l2 / c[2]) : l0 * a[2] + l1 * b[2] + l2 * c[2]);
                float& m = map[size_t(y) * size + x];
                m = std::min(m, z);
            }
    }
}

void resolve(Canvas* cv, float* rgba) {
    for (size_t i = 0; i < cv->depth.size(); ++i) {
        auto& f = cv->blended[i];
        std::stable_sort(f.begin(), f.end(), [](auto& a, auto& b) { return a.depth > b.depth; });
        float* c = &cv->colour[i * 3];
        for (auto& g : f) {
            if (g.depth >= cv->depth[i]) continue;
            for (int k = 0; k < 3; ++k) c[k] = c[k] * (1 - g.alpha) + g.colour[k] * g.alpha;     // premultiplied
            cv->alpha[i] = cv->alpha[i] * (1 - g.alpha) + g.alpha;
        }
        std::copy_n(c, 3, rgba + i * 4);
        rgba[i * 4 + 3] = cv->alpha[i];
    }
    delete cv;
}
}
