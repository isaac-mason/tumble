#include "track.h"

#include <cstring>

static constexpr const char *layouts[][side] = {
    {
        "............",
        "..1--g---2..",
        "..|......v..",
        "..|......|..",
        "..J......X..",
        "..^......|..",
        "..C......G..",
        "..|......B..",
        "..F......T..",
        "..|......|..",
        "..4--A-k-3..",
        "............"
    },
    {
        "............",
        ".1-g---2....",
        ".|.....|....",
        ".B.....4--2.",
        ".|........G.",
        ".C..1--2..|.",
        ".|..|..|..D.",
        ".F..|..|..|.",
        ".|..G..4--3.",
        ".|..|.......",
        ".4--3.......",
        "............"
    },
    {
        "............",
        "..1g-S---2..",
        "..|..|...|..",
        "..|..v...X..",
        "..|..|...|..",
        "..B..D...|..",
        "..|..|...|..",
        "..F..|...T..",
        "..|..|...|..",
        "..|..|...|..",
        "..4k-M---3..",
        "............"
    }
};

Track layout(int number) {
    struct Symbol {
        char symbol;
        Piece piece;
        uint8_t rotation;
    };
    constexpr Symbol symbols[] = {
        {'|', STRAIGHT, 0}, {'-', STRAIGHT, 1}, {'1', CORNER, 0}, {'2', CORNER, 1},
        {'3', CORNER, 2}, {'4', CORNER, 3}, {'S', SPLIT, 1}, {'J', RAMP, 0},
        {'^', BOOST, 0}, {'v', BOOST, 2}, {'B', BUMP, 0},
        {'F', FINISH, 0}, {'g', GATE, 1}, {'G', GATE, 2}, {'k', GATE, 3},
        {'M', SPLIT, 3}, {'A', BARRIER, 3}, {'C', CONES, 0}, {'T', TYRES, 2}, {'X', CRATES, 2}, {'D', BARRELS, 2}
    };
    Track track;
    for (int i = 0; i < cells; ++i)
        for (auto s : symbols)
            if (layouts[number][i / side][i % side] == s.symbol) track.grid[i] = {s.piece, s.rotation};
    return track;
}

Float3 center(int i) {
    return {(i % side + .5f) * tile - field / 2, 0, (i / side + .5f) * tile - field / 2};
}

int cell_at(Float3 p) {
    int x = int(floorf((p.x + field / 2) / tile));
    int y = int(floorf((p.z + field / 2) / tile));
    return x < 0 || x >= side || y < 0 || y >= side ? -1 : x + side * y;
}

int Track::start() const {
    for (int i = 0; i < cells; ++i)
        if (grid[i].piece == FINISH) return i;
    return -1;
}

bool Track::asphalt(Float3 p) const {
    int i = cell_at(p);
    if (i < 0 || grid[i].piece == EMPTY) return false;
    Float4 q = grid[i].turn();
    q.w = -q.w;
    Float3 local = vec::rotate(q, vec::subtract(p, center(i)));
    constexpr float edge = tile * .39f;
    if (grid[i].piece == CORNER)
        return fabsf(hypotf(local.x - half_tile, local.z - half_tile) - half_tile) <= edge;
    if (grid[i].piece == SPLIT && local.x > 0 && fabsf(local.z) <= edge) return true;
    return fabsf(local.x) <= edge;
}

void Track::place(int at, Tile brush) {
    if (brush.piece == FINISH)
        for (auto &t : grid)
            if (t.piece == FINISH) t = {STRAIGHT, t.rotation};
    grid[at] = brush;
}

static constexpr char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";

std::string Track::encode() const {
    std::string code;
    unsigned buffer = 0;
    int bits = 0;
    for (int i = 0; i < cells;) {
        Tile t = grid[i++];
        int value = t.rotation * 16 + t.piece;
        if (t.piece == EMPTY) {
            int run = 1;
            while (i < cells && grid[i].piece == EMPTY && run < 128) {
                ++run;
                ++i;
            }
            value = 127 + run;
        }
        buffer = (buffer << 8) | value;
        bits += 8;
        while (bits >= 6) {
            bits -= 6;
            code += alphabet[(buffer >> bits) & 63];
        }
    }
    if (bits) code += alphabet[(buffer << (6 - bits)) & 63];
    return code;
}

bool Track::decode(const char *code) {
    Track track;
    unsigned buffer = 0;
    int count = 0, finishes = 0, bits = 0;
    while (*code) {
        const char *p = std::strchr(alphabet, *code++);
        if (!p || count >= cells) return false;
        buffer = (buffer << 6) | unsigned(p - alphabet);
        bits += 6;
        if (bits < 8) continue;
        bits -= 8;
        int value = (buffer >> bits) & 255;
        if (value >= 128) {
            count += value - 127;
            continue;
        }
        Piece piece = Piece(value % 16);
        if (value >= 64 || piece == EMPTY || piece >= PIECE_COUNT) return false;
        finishes += piece == FINISH;
        track.grid[count++] = {piece, uint8_t(value / 16)};
    }
    if (count != cells || finishes > 1 || bits == 6 || (buffer & ((1u << bits) - 1))) return false;
    *this = track;
    return true;
}
