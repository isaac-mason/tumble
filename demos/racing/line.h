#pragma once

#include "track.h"

struct Line {
    int length = 0;
    int path[cells]{}, index[cells];
    float distance[cells + 1]{};

    Line(const Track &track, bool prefer_turn);
    void align(const Line &base);
    float locate(Float3 p, float previous) const;
    Float3 target(float progress, float lane) const;
    float bend(float progress) const;

    int cell(int i) const { return path[(i + length) % length]; }
    Float3 direction(int i) const { return vec::scale(vec::subtract(center(cell(i + 1)), center(cell(i))), 1 / tile); }
};
