// Colours and animation channels, for the converters.
#pragma once

#include <cmath>
#include <functional>
#include <string>
#include <vector>

#include "Gltf.hpp"
#include "Math.hpp"

namespace rd4 {

inline double linear(double c) {
    c = std::max(c, 0.0);
    return c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4);
}
inline V3 linear(V3 c) { return {linear(c.x), linear(c.y), linear(c.z)}; }
// Of a lamp whose light comes on top of other light. The programs add what is displayed, glTF adds
// amounts, which is brighter where the light falls at an angle: alike where the cosine is kAlike.
constexpr double kAlike = 0.65;
inline V3 linear(V3 c, V3 under) {
    return under == V3{} ? linear(c) : (linear(under + c * kAlike) - linear(under)) * (1 / kAlike);
}

struct Pose {
    V3 translation;
    Quat rotation;
    V3 scale{1, 1, 1};
};

class AnimationWriter {
protected:
    AnimationWriter(GltfDocument& doc, double ticksPerSecond) : doc_(doc), ticks_(ticksPerSecond) {}

    GltfDocument& doc_;
    Json animation_ = Json::object();
    double from_ = 0, to_ = 0;               // in ticks
    double ticks_;

    std::vector<double> sampleTimes(std::vector<double> keys, double step) const {
        std::vector<double> t;
        for (double k : keys)
            if (k > from_ && k < to_) t.push_back(k);
        int n = std::max(1, int(std::ceil((to_ - from_) / step - 1e-9)));
        for (int i = 0; i <= n; ++i) t.push_back(from_ + (to_ - from_) * i / n);
        std::sort(t.begin(), t.end());
        std::vector<double> out;
        for (double v : t)
            if (out.empty() || v - out.back() > 1e-3) out.push_back(v);
        return out;
    }

    // Writes one animated property, with the keys that linear interpolation reproduces left out.
    // The path is one of a node, or a pointer to any property of the document ("/materials/0/...").
    template <class T, class Error, class Mix>
    void channel(size_t node, const char* path, const std::vector<double>& times, const std::vector<T>& values,
                 double tolerance, Error error, Mix mix, const std::function<void(std::vector<float>&, const T&)>& put,
                 int components, bool step = false, double farthest = 1e300) {
        bool moves = false;
        for (auto& v : values) moves = moves || error(v, values[0]) > tolerance;
        if (!moves) return;
        std::vector<size_t> kept{0};
        if (step) {
            for (size_t i = 1; i < values.size(); ++i)
                if (error(values[i], values[kept.back()]) > tolerance) kept.push_back(i);
        } else {
            for (size_t a = 0; a + 1 < values.size();) {
                size_t b = a + 1;
                auto fits = [&](size_t end) {
                    if (error(values[a], values[end]) > farthest) return false;
                    for (size_t m = a + 1; m < end; ++m) {
                        double f = (times[m] - times[a]) / (times[end] - times[a]);
                        if (error(mix(values[a], values[end], f), values[m]) > tolerance) return false;
                    }
                    return true;
                };
                while (b + 1 < values.size() && fits(b + 1)) ++b;
                kept.push_back(a = b);
            }
        }
        std::vector<float> in, out;
        for (size_t i : kept) {
            in.push_back(float((times[i] - from_) / ticks_));
            put(out, values[i]);
        }
        Json s = Json::object();
        s["input"] = doc_.addFloats(in, 1, false, true);
        s["output"] = doc_.addFloats(out, components, false, false);
        if (step) s["interpolation"] = "STEP";
        Json c = Json::object();
        c["sampler"] = animation_["samplers"].push(std::move(s));
        if (path[0] == '/') {
            c["target"]["path"] = "pointer";
            c["target"]["extensions"]["KHR_animation_pointer"]["pointer"] = path;
            doc_.useExtension("KHR_animation_pointer");
        } else {
            c["target"]["node"] = node;
            c["target"]["path"] = path;
        }
        animation_["channels"].push(std::move(c));
    }

    using Numbers = std::vector<double>;

    static double difference(const Numbers& a, const Numbers& b) {
        double e = 0;
        for (size_t i = 0; i < a.size(); ++i) e = std::max(e, std::abs(a[i] - b[i]));
        return e;
    }
    static Numbers between(const Numbers& a, const Numbers& b, double f) {
        Numbers r(a.size());
        for (size_t i = 0; i < a.size(); ++i) r[i] = a[i] * (1 - f) + b[i] * f;
        return r;
    }

    // Animates a property that belongs to no node.
    void pointerAnimation(const std::string& pointer, const std::vector<double>& times, const std::function<Numbers(double)>& value,
                          double tolerance) {
        if (to_ <= from_) return;
        std::vector<Numbers> values;
        for (double t : times) values.push_back(value(t));
        channel<Numbers>(0, pointer.c_str(), times, values, tolerance, difference, between,
                         [](std::vector<float>& out, const Numbers& v) { out.insert(out.end(), v.begin(), v.end()); },
                         int(values[0].size()));
    }

    void poseAnimation(size_t node, const std::vector<double>& times, const std::function<Pose(double)>& pose) {
        if (to_ <= from_) return;
        std::vector<V3> t, s;
        std::vector<Quat> r;
        for (double at : times) {
            Pose p = pose(at);
            if (!r.empty() && dot(r.back(), p.rotation) < 0) p.rotation = -p.rotation;
            t.push_back(p.translation), r.push_back(p.rotation), s.push_back(p.scale);
        }
        auto distance = [](V3 a, V3 b) { return length(a - b); };
        auto turn = [](Quat a, Quat b) { return 2 * std::acos(std::min(1.0, std::abs(dot(a, b)))); };
        auto putV = [](std::vector<float>& o, const V3& v) { o.insert(o.end(), {float(v.x), float(v.y), float(v.z)}); };
        auto putQ = [](std::vector<float>& o, const Quat& q) {
            o.insert(o.end(), {float(q.x), float(q.y), float(q.z), float(q.w)});
        };
        channel<V3>(node, "translation", times, t, 2e-4, distance, [](V3 a, V3 b, double f) { return lerp(a, b, f); }, putV, 3);
        // Half a turn between two keys could go either way, and some viewers interpolate the numbers.
        channel<Quat>(node, "rotation", times, r, 3e-4, turn, slerp, putQ, 4, false, kPi / 3);
        channel<V3>(node, "scale", times, s, 1e-5, distance, [](V3 a, V3 b, double f) { return lerp(a, b, f); }, putV, 3);
    }

    static void place(Json& node, const Pose& p) {
        if (length(p.translation) > 1e-9) node["translation"] = p.translation;
        if (std::abs(std::abs(p.rotation.w) - 1) > 1e-12) node["rotation"] = p.rotation;
        if (length(p.scale - V3{1, 1, 1}) > 1e-9) node["scale"] = p.scale;
    }
};

}  // namespace rd4
