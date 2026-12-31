// The object tree of a Ray Dream scene and its animation, evaluated at any time.
//
// Conventions (found by comparing with Ray Dream's own renders and DXF export):
//  * The world is Z-up. "mat" maps local to parent coordinates, row by row.
//  * An object's hot point "hp" (local) lands on "po" (parent) and the object rotates about it.
//  * "ROTA w,x,y,z,n" keys hold the inverse rotation. A mirrored object (det mat < 0) is L * R(t)
//    with a constant reflection L.
//  * "Scal" scales the object's own geometry only; a group's "Scal" scales its contents.
//    Studio 5's "xyzS" scales the own geometry per axis. All of them act about the hot point.
//  * A "link" joint turns (or slides) the object about its hot point, inside its "mat" frame.
//  * Time runs at 1800 ticks a second.
#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "Chunk.hpp"
#include "Math.hpp"

namespace rd4 {

inline constexpr double kTicksPerSecond = 1800.0;

// Keys of one value; "ease" bends the segment that starts at a key.
struct Track {
    struct Key {
        double time = 0;
        std::vector<double> value;
        std::optional<V2> ease;     // EASE, EASO
        bool discrete = false;      // hold the value until the next key
    };
    std::vector<Key> keys;

    explicit operator bool() const { return !keys.empty(); }
    bool varies() const;
    std::pair<size_t, double> segment(double time) const;   // index of the left key and the fraction
    std::vector<double> sample(double time) const;
    double scalar(double time) const { return sample(time).at(0); }
    Quat rotation(double time) const;
};
Track readTrack(const Chunk* chunk);

struct Joint {
    enum class Kind { None, Axis, Ball, General } kind = Kind::None;
    int axis = 2;
    M3 ball;
    Track ballTrack;
    V3 angles, slides;
    Track angleTracks[3], slideTracks[3];
};

struct Spin {          // the "spin" behaviour: a constant rotation about a local axis
    int axis = 2;
    double turnsPerSecond = 0, start = 0, end = 0;
};

struct Object {
    std::string name, kind, master;   // kind: gr group, inpr instance, ca camera, li light
    const Chunk* chunk = nullptr;
    bool hidden = false;
    V3 position, hotPoint;
    M3 matrix;
    double scale = 1;
    V3 xyzScale{1, 1, 1};
    V3 affiScale{1, 1, 1}, affiTranslation;
    M3 affiRotation;
    Joint joint;
    std::vector<Spin> spins;
    Track positionTracks[3], orientationTrack, hotPointTrack, scaleTrack, affiTracks[3], xyzTrack, existsTrack;
    std::optional<M3> mirror;
    std::vector<Object> children;

    bool isGroup() const { return kind == "gr"; }
    V3 positionAt(double t) const;
    V3 hotPointAt(double t) const;
    double scaleAt(double t) const;
    V3 xyzScaleAt(double t) const;
    V3 affiScaleAt(double t) const;
    M3 rotationAt(double t) const;       // mat or the ROTA track, the joint and the spins; may mirror
    V3 slideAt(double t) const;          // the joint's slide, in the parent's coordinates
    bool existsAt(double t) const;
    Affine childFrame(double t) const;     // child coordinates to the parent's
    Affine geometryFrame(double t) const;  // master geometry to the parent's coordinates
    // Times of every key (a hint where to sample).
    void keyTimes(std::vector<double>& out) const;
};

struct Scene {
    Chunk root;
    Object universe;
    std::map<std::string, const Chunk*> masters;
    std::map<std::string, const Chunk*> images;   // REFN -> bitmap chunk
    double begin = 0, end = 0, framesPerSecond = 0;
    std::string activeCamera;
    std::string application;
    int width = 0, height = 0;

    const Chunk* master(const std::string& name) const;
};

// Throws std::runtime_error for something that is no scene.
std::unique_ptr<Scene> readScene(Chunk root);

}  // namespace rd4
