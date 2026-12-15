#include "line.h"

#include <algorithm>

static bool connects(Tile t, int edge) {
    int local = (edge + 4 - t.rotation) % 4;
    if (t.piece == CORNER) return local == 1 || local == 2;
    if (t.piece == SPLIT) return local != 3;
    return t.piece != EMPTY && local % 2 == 0;
}

Line::Line(const Track &track, bool prefer_turn) {
    std::fill_n(index, cells, -1);
    int start = track.start();
    int gates = 0;
    for (Tile t : track.grid) gates += t.piece == GATE;
    int budget = cells * cells;
    constexpr int choices[][3] = {{0, 1, 3}, {1, 3, 0}};
    auto trace = [&](auto &visit, int i, int heading, int remaining) -> bool {
        if (--budget < 0) return false;
        index[i] = length;
        path[length++] = i;
        for (int turn : choices[prefer_turn]) {
            int d = (heading + turn) % 4;
            if (!connects(track.grid[i], d)) continue;
            constexpr int step[] = {-side, 1, side, -1};
            int j = i + step[d];
            if (j < 0 || j >= cells || abs(j % side - i % side) > 1) continue;
            Tile next = track.grid[j];
            if (!connects(next, (d + 2) % 4)) continue;
            if ((next.piece == GATE || next.piece == FINISH || next.piece == RAMP) && d != next.rotation) continue;
            if (j == start && !remaining) return true;
            if (index[j] < 0 && visit(visit, j, d, remaining - (next.piece == GATE))) return true;
        }
        index[i] = -1;
        --length;
        return false;
    };
    if (start >= 0) trace(trace, start, track.grid[start].rotation, gates);
}

void Line::align(const Line &base) {
    int previous = 0;
    for (int i = 1; i <= length; ++i) {
        int at = i == length ? base.length : base.index[path[i]];
        if (at < 0) continue;
        for (int j = previous + 1; j <= i; ++j)
            distance[j] = distance[previous] + (at - distance[previous]) * (j - previous) / (i - previous);
        previous = i;
    }
}

float Line::locate(Float3 p, float previous) const {
    int cell = cell_at(p);
    int i = cell < 0 ? -1 : index[cell];
    if (i < 0) return previous;
    Float3 axis = vec::add(direction(i - 1), direction(i));
    float offset = vec::dot(vec::subtract(p, center(cell)), axis) / (half_tile * vec::dot(axis, axis));
    float at = i + std::clamp(offset, -.5f, .5f);
    if (!i && previous > length * .5f && offset < 0) at += length;
    if (i == length - 1 && previous < .5f) at -= length;
    return at;
}

Float3 Line::target(float progress, float lane) const {
    int i = int(floorf(progress + .5f));
    float t = progress + .5f - i;
    Float3 in = direction(i - 1), out = direction(i);
    Float3 p = vec::scale_and_add(center(cell(i)), in, -half_tile * (1 - t) * (1 - t));
    p = vec::scale_and_add(p, out, half_tile * t * t);
    Float3 forward = vec::normalize(vec::lerp(in, out, t));
    return vec::scale_and_add(p, {-forward.z, 0, forward.x}, lane);
}

float Line::bend(float progress) const {
    int i = int(floorf(progress + .5f));
    for (int j = i; j <= i + 2; ++j)
        if (vec::dot(direction(j - 1), direction(j)) < .5f)
            return std::max(0.f, (j - .5f - progress) * tile);
    return 3 * tile;
}
