// Free forms ("ex"): cross-sections swept along a path under four scaling envelopes.
#pragma once

#include "Chunk.hpp"
#include "Mesh.hpp"

namespace rd4 {

// The sweep, in a form that can also be blended between keys (animated free forms).
struct Sweep {
    struct Segment {
        V2 c1, c2, end;
        bool line = false;
    };
    struct Loop {
        V2 start;
        std::vector<Segment> segments;
    };
    using Section = std::vector<Loop>;
    struct Envelope {
        double value = 1;
        V2 next{1, 0}, previous{1, 0};     // handles: the scale and the distance along the path
    };
    struct Point {
        V3 at, next, previous;              // handles; zero or the point itself for none
        Envelope top, bottom, left, right;
        Section section;                    // empty: the previous one stays
        bool filled = false;
    };
    std::vector<Point> points;
    bool pipeline = false;                  // sections perpendicular to the path, not all parallel
};

Sweep readSweep(const Chunk& master);
// The key times of an animated free form ("Asap", "Acro"); empty for a still one.
std::vector<double> sweepTimes(const Chunk& master);
Sweep readSweep(const Chunk& master, double time);
Mesh tessellate(const Sweep& sweep, const Detail& detail);
Mesh freeForm(const Chunk& master, const Detail& detail);

}  // namespace rd4
