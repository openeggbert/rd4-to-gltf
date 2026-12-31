// Small vector, matrix and quaternion helpers.
#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>

namespace rd4 {

inline constexpr double kPi = std::numbers::pi;

struct V2 {
    double x = 0, y = 0;
    V2 operator+(V2 o) const { return {x + o.x, y + o.y}; }
    V2 operator-(V2 o) const { return {x - o.x, y - o.y}; }
    V2 operator*(double s) const { return {x * s, y * s}; }
    bool operator==(const V2&) const = default;
};
inline double dot(V2 a, V2 b) { return a.x * b.x + a.y * b.y; }
inline double cross(V2 a, V2 b) { return a.x * b.y - a.y * b.x; }
inline double length(V2 a) { return std::hypot(a.x, a.y); }

struct V3 {
    double x = 0, y = 0, z = 0;
    double& operator[](int i) { return i == 0 ? x : i == 1 ? y : z; }
    double operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
    V3 operator+(V3 o) const { return {x + o.x, y + o.y, z + o.z}; }
    V3 operator-(V3 o) const { return {x - o.x, y - o.y, z - o.z}; }
    V3 operator-() const { return {-x, -y, -z}; }
    V3 operator*(double s) const { return {x * s, y * s, z * s}; }
    V3 operator*(V3 o) const { return {x * o.x, y * o.y, z * o.z}; }
    V3& operator+=(V3 o) { return *this = *this + o; }
    bool operator==(const V3&) const = default;
};
inline double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double length(V3 a) { return std::sqrt(dot(a, a)); }
inline V3 normalized(V3 a, V3 fallback = {0, 0, 1}) {
    double l = length(a);
    return l > 1e-300 ? a * (1 / l) : fallback;
}
inline V3 lerp(V3 a, V3 b, double f) { return a * (1 - f) + b * f; }

struct M3 {
    double m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};   // row, column
    V3 operator*(V3 v) const {
        return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z, m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
    }
    M3 operator*(const M3& o) const {
        M3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) r.m[i][j] = m[i][0] * o.m[0][j] + m[i][1] * o.m[1][j] + m[i][2] * o.m[2][j];
        return r;
    }
    M3 transposed() const {
        M3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) r.m[i][j] = m[j][i];
        return r;
    }
    V3 column(int j) const { return {m[0][j], m[1][j], m[2][j]}; }
    double det() const { return dot(column(0), cross(column(1), column(2))); }
    static M3 columns(V3 a, V3 b, V3 c) {
        M3 r;
        for (int i = 0; i < 3; ++i) r.m[i][0] = a[i], r.m[i][1] = b[i], r.m[i][2] = c[i];
        return r;
    }
    static M3 diagonal(V3 d) {
        M3 r;
        for (int i = 0; i < 3; ++i) r.m[i][i] = d[i];
        return r;
    }
    static M3 axisRotation(int axis, double angle) {
        double c = std::cos(angle), s = std::sin(angle);
        M3 r;
        int a = (axis + 1) % 3, b = (axis + 2) % 3;
        r.m[a][a] = c, r.m[a][b] = -s, r.m[b][a] = s, r.m[b][b] = c;
        return r;
    }
};

// The nearest matrix with orthonormal columns (a reflection stays one).
inline M3 orthonormalized(M3 a) {
    for (int k = 0; k < 30; ++k) {   // Newton iteration for the polar decomposition
        double d = a.det();
        if (std::abs(d) < 1e-12) return M3{};
        V3 c0 = a.column(0), c1 = a.column(1), c2 = a.column(2);
        M3 inverseTransposed = M3::columns(cross(c1, c2) * (1 / d), cross(c2, c0) * (1 / d), cross(c0, c1) * (1 / d));
        double change = 0;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) {
                double v = (a.m[i][j] + inverseTransposed.m[i][j]) / 2;
                change = std::max(change, std::abs(v - a.m[i][j]));
                a.m[i][j] = v;
            }
        if (change < 1e-14) break;
    }
    return a;
}

struct Quat {
    double w = 1, x = 0, y = 0, z = 0;
    Quat operator-() const { return {-w, -x, -y, -z}; }
};
inline double dot(Quat a, Quat b) { return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z; }
inline Quat normalized(Quat q) {
    double l = std::sqrt(dot(q, q));
    return l > 0 ? Quat{q.w / l, q.x / l, q.y / l, q.z / l} : Quat{};
}
inline Quat slerp(Quat a, Quat b, double f) {
    double d = dot(a, b);
    if (d < 0) b = -b, d = -d;
    double th = std::acos(std::min(d, 1.0));
    if (th < 1e-9) return a;
    double p = std::sin((1 - f) * th) / std::sin(th), q = std::sin(f * th) / std::sin(th);
    return normalized(Quat{p * a.w + q * b.w, p * a.x + q * b.x, p * a.y + q * b.y, p * a.z + q * b.z});
}
inline M3 toMatrix(Quat q) {
    auto [w, x, y, z] = q;
    M3 r;
    r.m[0][0] = 1 - 2 * (y * y + z * z), r.m[0][1] = 2 * (x * y - w * z), r.m[0][2] = 2 * (x * z + w * y);
    r.m[1][0] = 2 * (x * y + w * z), r.m[1][1] = 1 - 2 * (x * x + z * z), r.m[1][2] = 2 * (y * z - w * x);
    r.m[2][0] = 2 * (x * z - w * y), r.m[2][1] = 2 * (y * z + w * x), r.m[2][2] = 1 - 2 * (x * x + y * y);
    return r;
}
inline Quat toQuat(const M3& r) {   // a proper rotation
    const auto& m = r.m;
    double t = m[0][0] + m[1][1] + m[2][2];
    Quat q;
    if (t > 0) {
        double s = std::sqrt(t + 1) * 2;
        q = {s / 4, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s};
    } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
        double s = std::sqrt(1 + m[0][0] - m[1][1] - m[2][2]) * 2;
        q = {(m[2][1] - m[1][2]) / s, s / 4, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s};
    } else if (m[1][1] > m[2][2]) {
        double s = std::sqrt(1 + m[1][1] - m[0][0] - m[2][2]) * 2;
        q = {(m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, s / 4, (m[1][2] + m[2][1]) / s};
    } else {
        double s = std::sqrt(1 + m[2][2] - m[0][0] - m[1][1]) * 2;
        q = {(m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, s / 4};
    }
    return normalized(q);
}

struct Affine {
    M3 linear;
    V3 translation;
    V3 operator*(V3 v) const { return linear * v + translation; }
    Affine operator*(const Affine& o) const { return {linear * o.linear, linear * o.translation + translation}; }
};

template <class T>
T bezier(T a, T b, T c, T d, double t) {
    double s = 1 - t;
    return a * (s * s * s) + b * (3 * s * s * t) + c * (3 * s * t * t) + d * (t * t * t);
}

}  // namespace rd4
