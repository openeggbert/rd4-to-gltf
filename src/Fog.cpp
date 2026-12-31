#include "Fog.hpp"

#include "Shader.hpp"

namespace rd4 {

Fog fog(const Chunk& c) {
    constexpr int kSlices = 20, kCell = 48, kAcross = 10, kRows = 3 * kSlices / kAcross;
    constexpr double kRadius = 3.9;      // the volume is a ball, as far as can be seen
    Fog out;
    if (auto v = c.numbers("colo"); v && v->size() >= 3) out.colour = {(*v)[0], (*v)[1], (*v)[2]};
    int seed = int(std::fmod(std::abs(c.number("seed", 1)), 1e6));
    double density = c.number("dens", 1), quantity = c.number("quan", 1), contrast = std::max(c.number("cont", 1), 0.1);
    double patch = std::clamp(c.number("patc", 0.2), 0.05, 2.0), edge = std::clamp(c.number("edge", 1), 0.05, 1.0);

    auto thickness = [&](V3 p) {
        double r = length(p) / kRadius;
        if (r >= 1) return 0.0;
        // Wisps: the noise bent by a coarser one, in several octaves.
        V3 q = p * (0.35 / patch), bend{valueNoise(q * 0.5, seed + 1), valueNoise(q * 0.5, seed + 2), valueNoise(q * 0.5, seed + 3)};
        q += (bend - V3{0.5, 0.5, 0.5}) * 3;
        double n = 0, weight = 0, size = 1;
        for (int k = 0; k < 4; ++k, size *= 0.55) n += size * valueNoise(q * std::pow(2.0, k), seed + 7 * k), weight += size;
        double wisp = std::pow(std::clamp((n / weight - 0.35) / 0.45, 0.0, 1.0), contrast);
        return 0.75 * density * quantity * wisp * std::min(1.0, (1 - r) / edge);
    };

    out.picture = Image(kCell * kAcross, kCell * kRows, 4);
    out.mesh.closed = false;
    double gap = 2 * kRadius / kSlices;
    for (int axis = 0; axis < 3; ++axis)
        for (int i = 0; i < kSlices; ++i) {
            int cell = axis * kSlices + i, cx = cell % kAcross * kCell, cy = cell / kAcross * kCell;
            double at = -kRadius + (i + 0.5) * gap;
            auto place = [&](double x, double y) {
                V3 p;
                p[axis] = at, p[(axis + 1) % 3] = x, p[(axis + 2) % 3] = y;
                return p;
            };
            for (int y = 0; y < kCell; ++y)
                for (int x = 0; x < kCell; ++x) {
                    uint8_t* t = out.picture.at(cx + x, cy + y);
                    V3 p = place(((x + 0.5) / kCell * 2 - 1) * kRadius, (1 - (y + 0.5) / kCell * 2) * kRadius);
                    t[0] = t[1] = t[2] = 0;
                    t[3] = uint8_t(std::lround(255 * (1 - std::exp(-thickness(p) * gap))));
                }
            uint32_t base = uint32_t(out.mesh.vertices.size());
            V3 normal;
            normal[axis] = 1;
            for (int k = 0; k < 4; ++k) {
                double x = k == 1 || k == 2, y = k >= 2;
                V2 image{(cx + x * kCell) / out.picture.width, 1 - (cy + (1 - y) * kCell) / out.picture.height};
                out.mesh.add({place((x * 2 - 1) * kRadius, (y * 2 - 1) * kRadius), normal, image, {image.y, image.x}});
            }
            out.mesh.addTriangle(base, base + 1, base + 2), out.mesh.addTriangle(base, base + 2, base + 3);
        }
    return out;
}

}  // namespace rd4
