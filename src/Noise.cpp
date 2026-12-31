#include <cstdint>

#include "Shader.hpp"

namespace rd4 {
namespace {

double lattice(int64_t x, int64_t y, int64_t z, int seed) {
    uint64_t h = uint64_t(x) * 0x9E3779B97F4A7C15ull ^ uint64_t(y) * 0xC2B2AE3D27D4EB4Full ^
                 uint64_t(z) * 0x165667B19E3779F9ull ^ uint64_t(uint32_t(seed)) * 0xD6E8FEB86659FD93ull;
    h = (h ^ h >> 32) * 0xD6E8FEB86659FD93ull;
    h = (h ^ h >> 32) * 0xD6E8FEB86659FD93ull;
    return double((h ^ h >> 32) >> 11) / double(1ull << 53);
}

}  // namespace

double valueNoise(V3 p, int seed) {
    double cell[3], f[3];
    for (int i = 0; i < 3; ++i) {
        cell[i] = std::floor(p[i]);
        double t = p[i] - cell[i];
        f[i] = t * t * (3 - 2 * t);
    }
    double sum = 0;
    for (int k = 0; k < 8; ++k)
        sum += lattice(int64_t(cell[0]) + (k & 1), int64_t(cell[1]) + (k >> 1 & 1), int64_t(cell[2]) + (k >> 2), seed) *
               (k & 1 ? f[0] : 1 - f[0]) * (k & 2 ? f[1] : 1 - f[1]) * (k & 4 ? f[2] : 1 - f[2]);
    return sum;
}

double turbulence(V3 p, int seed) {
    double sum = 0, weights = 0, weight = 1;
    for (int octave = 0; octave < 8; ++octave) {
        sum += weight * valueNoise(p, seed + octave);
        weights += weight;
        weight *= 0.6;
        p = p * 2;
    }
    return sum / weights;
}

}  // namespace rd4
