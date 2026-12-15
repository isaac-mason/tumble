#include "car.h"
#include "hud.h"
#include "font.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

#include "sokol_app.h"
#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

static bool visible = true;

void toggle_hud() {
    visible = !visible;
#ifdef __EMSCRIPTEN__
    if (!visible) emscripten_set_window_title(TITLE);
#else
    if (!visible) sapp_set_window_title(TITLE);
#endif
}

static void update_title(const Frame &frame) {
    char title[80];
    snprintf(title, sizeof(title), "Tumble | %d worker%s | %.2f ms | %d/%d awake", frame.workers,
             frame.workers == 1 ? "" : "s", frame.milliseconds, frame.awake, frame.bodies);
#ifdef __EMSCRIPTEN__
    emscripten_set_window_title(title);
#else
    sapp_set_window_title(title);
#endif
}

static sg_image image;
static uint32_t pixels[360][640];

sg_view create_hud() {
#ifdef __EMSCRIPTEN__
    if (EM_ASM_INT({ return document.documentElement.classList.contains("clean"); })) toggle_hud();
#endif
    sg_image_desc desc{};
    desc.width = 640;
    desc.height = 360;
    desc.pixel_format = SG_PIXELFORMAT_RGBA8;
    desc.usage.write_transient = true;
    image = sg_make_image(desc);
    sg_view_desc view{};
    view.texture.image = image;
    return sg_make_view(view);
}

constexpr uint32_t ink = 0xf52f2031, navy = 0xff462a37, cream = 0xffdff5ff;
constexpr uint32_t yellow = 0xff48d9ff, mint = 0xffcfff53, coral = 0xff5751ff;

static void box(int x, int y, int w, int h, uint32_t color) {
    for (int row = y; row < y + h; ++row) std::fill_n(pixels[row] + x, w, color);
}

static void label(int x, int y, const char *text, uint32_t color = cream, int scale = 1) {
    for (; *text && x + 6 * scale <= 640; ++text, x += 6 * scale) {
        for (int col = 0; col < 5; ++col) {
            int bits = glyph(*text, col);
            for (int row = 0; row < 7; ++row)
                if (bits & (1 << row)) box(x + col * scale, y + row * scale, scale, scale, color);
        }
    }
}

static void arrow(int x, int y, int rotation, uint32_t color) {
    constexpr int dx[] = {0, 1, 0, -1}, dy[] = {-1, 0, 1, 0};
    int u = dx[rotation], v = dy[rotation];
    for (int i = -3; i <= 4; ++i) {
        int r = i < 0 ? 0 : 4 - i;
        for (int j = -r; j <= r; ++j) box(x + i * u - j * v, y + i * v + j * u, 1, 1, color);
    }
}

static void clock_text(int x, int y, int ticks, uint32_t color, int scale = 1) {
    char time[16];
    int cs = int(100LL * ticks / frequency);
    snprintf(time, sizeof(time), "%02d:%02d.%02d", cs / 6000 % 100, cs / 100 % 60, cs % 100);
    label(x, y, time, color, scale);
}

static uint32_t paint(int model) {
    return tint(garage[model].color) | 0xff000000;
}

static void marker(Float3 car, uint32_t color, int r) {
    int x = 592 + int(car.x / tile * 5), y = 47 + int(car.z / tile * 5);
    box(x - r - 1, y - r - 1, 2 * r + 3, 2 * r + 3, ink);
    box(x - r, y - r, 2 * r + 1, 2 * r + 1, color);
}

static void minimap(const Track &track, const Playback &sample) {
    box(555, 10, 74, 74, ink);
    for (int i = 0; i < cells; ++i) {
        auto piece = track.grid[i].piece;
        if (piece == EMPTY) continue;
        int x = 562 + i % side * 5, y = 17 + i / side * 5;
        box(x, y, 5, 5, piece == FINISH ? mint : piece == GATE ? yellow : 0xffc2a99f);
    }
    if (sample.to.race) {
        for (auto row : sample.to.standings)
            if (row.instance && !row.time) marker(sample.pose(row.instance).position, paint(row.car), 1);
    }
    marker(sample.pose(0).position, cream, 2);
}

static const char *ordinal[] = {"", "1ST", "2ND", "3RD", "4TH", "5TH"};

static void results(const Frame &frame) {
    box(201, 68, 238, 224, ink);
    for (int x = 0; x < 34; ++x)
        box(201 + x * 7, 68 + x % 2 * 7, 7, 7, cream);
    label(214, 95, "FINISH", yellow, 3);
    label(370, 102, "TIME", cream);
    for (const auto &row : frame.standings) {
        int y = 104 + row.place * 26;
        bool you = row.instance == 0;
        box(211, y, 218, 24, you ? mint : navy);
        box(211, y, 5, 24, paint(row.car));
        uint32_t color = you ? ink : cream;
        label(224, y + 8, ordinal[row.place], color);
        label(252, y + 5, garage[row.car].name, color, 2);
        if (you) label(320, y + 8, "YOU", ink);
        if (row.time) clock_text(370, y + 8, row.time, color);
        else {
            char text[16];
            snprintf(text, sizeof(text), "LAP %d/%d", row.lap, race_laps);
            label(370, y + 8, text, yellow);
        }
    }
    label(225, 270, "ENTER  RESTART    M  TIME TRIAL", yellow);
}

static void race_hud(const Frame &frame, const char *name) {
    auto &player = frame.standings[0];
    char text[32];
    box(10, 10, 138, 68, ink);
    box(10, 10, 3, 68, mint);
    label(19, 17, name, mint);
    label(19, 32, ordinal[player.place], yellow, 3);
    snprintf(text, sizeof(text), "/%d", racers);
    label(75, 39, text, cream, 2);
    label(108, 17, "LAP", mint);
    snprintf(text, sizeof(text), "%d/%d", frame.lap, race_laps);
    label(104, 39, text, cream, 2);
    label(19, 63, "RACE");
    clock_text(82, 63, player.time ? player.time : std::max(0, frame.ticks), cream);
    if (player.time) results(frame);
    else if (frame.ticks < frequency * 2 / 3) {
        int count = (frequency - 1 - frame.ticks) / frequency;
        const char *word[] = {"GO", "1", "2", "3"};
        box(264, 36, 112, 68, ink);
        for (int i = 0; i < 3; ++i)
            box(273 + i * 32, 43, 30, 5, count == 0 ? mint : i <= 3 - count ? coral : navy);
        label(count ? 305 : 287, 55, word[count], count ? cream : mint, 6);
    }
}

static void dashboard(const Playback &sample, const Editor &editor) {
    const auto &frame = sample.to;
    char text[112];
    if (frame.race) race_hud(frame, names[editor.number]);
    else {
        box(10, 10, 128, 81, ink);
        box(10, 10, 3, 81, yellow);
        snprintf(text, sizeof(text), "%s  LAP %02d", names[editor.number], frame.lap);
        label(19, 16, text, yellow);
        clock_text(19, 29, frame.ticks, cream, 2);
        label(19, 50, "BEST", mint);
        clock_text(69, 50, frame.best, mint);
        label(19, 63, "LAST");
        clock_text(69, 63, frame.last, cream);
        label(19, 77, editor.session.race ? "OPEN TRACK   SOLO" : "TIME TRIAL", yellow);
    }
    if (frame.race && frame.standings[0].time) return;
    minimap(editor.session.track, sample);
    if (frame.total) {
        box(555, 85, 74, 16, ink);
        snprintf(text, sizeof(text), "CHECK %d/%d", frame.gates, frame.total);
        label(562, 89, text, yellow);
    }
    box(10, 288, 114, 39, ink);
    int km = int(frame.speed * 3.6f + .5f);
    snprintf(text, sizeof(text), "%03d", km);
    label(16, 294, text, cream, 3);
    label(76, 295, "KM/H", yellow);
    label(76, 307, frame.boost > 0 ? "BOOST" : frame.sliding ? "DRIFT" : garage[editor.session.car].name, mint);
    for (int i = 0; i < 17; ++i)
        box(16 + i * 6, 319, 5, 4, km < (i + 1) * 9 ? navy : i < 12 ? yellow : coral);
    static float average;
    average += (frame.milliseconds - average) * .12f;
    snprintf(text, sizeof(text), "%d/%d AWAKE   %.2f MS   %d WORKER%s", frame.awake, frame.bodies, average,
             frame.workers, frame.workers == 1 ? "" : "S");
    int w = int(strlen(text)) * 6 + 12;
    box(629 - w, 311, w, 16, ink);
    label(635 - w, 315, text);
    box(10, 331, 619, 18, ink);
    snprintf(text, sizeof(text), "WASD  SPACE DRIFT  R RESET  C CAR  123 TRACK  E EDIT  M %s  N NIGHT  T CPU  H UI  ENTER RESTART",
             editor.session.race ? "TRIAL" : "RACE");
    label(17, 337, text);
}

static void icon(int x, int y, Tile t) {
    uint32_t color = tint(parts[t.piece].color) | 0xff000000;
    box(x - 7, y - 7, 15, 15, ink);
    auto stamp = [&](int u, int v) {
        for (int i = 0; i < t.rotation; ++i) {
            int next = -v;
            v = u;
            u = next;
        }
        box(x + u - 1, y + v - 1, 3, 3, color);
    };
    if (t.piece == STRAIGHT || t.piece == CORNER || t.piece == SPLIT) {
        for (int i = -5; i <= 5; ++i) {
            if (t.piece != CORNER || i >= 0) stamp(0, i);
            if (i >= 0 && t.piece != STRAIGHT) stamp(i, 0);
        }
    } else if (t.piece == EMPTY || t.piece == CRATES) {
        for (int i = -4; i <= 4; ++i) {
            stamp(i, i);
            stamp(i, -i);
        }
    } else if (t.piece == BARRIER) {
        for (int i = -5; i <= 5; ++i) {
            stamp(-4, i);
            stamp(4, i);
        }
    } else if (t.piece == TYRES || t.piece == BARRELS || t.piece == CONES) {
        for (int i = -1; i <= 1; ++i) stamp(t.piece == CONES ? (i ? 2 : -2) : 4 * i, t.piece == CONES ? 4 * i : 0);
    } else arrow(x, y, t.rotation, color);
}

static void workshop(const Editor &editor) {
    box(0, 0, 640, 24, ink);
    box(0, 336, 640, 24, ink);
    box(0, 24, board_x, 312, ink);
    box(476, 24, board_x, 312, ink);
    label(20, 15, "PIECES", yellow, 2);
    label(164, 8, "TRACK EDITOR", mint);
    label(400, 8, names[editor.number], yellow);
    label(tools_x, 15, "CIRCUITS", yellow, 2);
    for (int i = 0; i < PIECE_COUNT; ++i) {
        Piece piece = Piece((i + 1) % PIECE_COUNT);
        int y = palette_y + palette_height * i;
        bool selected = editor.brush.piece == piece;
        box(palette_x, y, 130, 19, selected ? mint : navy);
        icon(palette_x + 11, y + 9, {piece, editor.brush.rotation});
        label(palette_x + 23, y + 6, parts[piece].name, selected ? ink : cream);
        if (selected) arrow(palette_x + 116, y + 9, editor.brush.rotation, ink);
    }
    for (int i = 0; i < 3; ++i) {
        int y = palette_y + palette_height * i;
        box(tools_x, y, 130, 19, navy);
        char text[] = {char('1' + i), 0};
        label(tools_x + 8, y + 6, text, yellow);
        label(tools_x + 24, y + 6, names[i], editor.number == i ? mint : cream);
    }
    label(tools_x, 123, "BRUSH", yellow);
    label(tools_x, 141, parts[editor.brush.piece].name, cream, 2);
    arrow(tools_x + 117, 148, editor.brush.rotation, mint);
    box(tools_x, rotate_y, 130, 20, navy);
    label(tools_x + 8, rotate_y + 6, "R   ROTATE");
    box(tools_x, rotate_y + 24, 130, 20, navy);
    label(tools_x + 8, rotate_y + 30, "Z   UNDO");
    bool ready = editor.session.track.start() >= 0;
    label(tools_x, 242, ready ? "CROSS IN ARROW" : "PLACE FINISH TO START", yellow);
    label(tools_x, 256, ready ? "DIRECTION AT CHECKS" : "PASS ALL GOLD CHECKS");
    box(tools_x, drive_y, 130, 32, ready ? mint : coral);
    label(tools_x + 12, drive_y + 9, ready ? "E  DRIVE" : "NO START", ink, 2);
    for (int i = 0; i <= side; ++i) {
        box(board_x + i * cell_pixels, board_y, 1, 312, 0x70312731);
        box(board_x, board_y + i * cell_pixels, 312, 1, 0x70312731);
    }
    for (int i = 0; i < cells; ++i) {
        Tile t = editor.session.track.grid[i];
        int x = board_x + i % side * cell_pixels, y = board_y + i / side * cell_pixels;
        if (i == editor.hover) {
            box(x, y, 26, 26, 0x8853ffef);
            icon(x + 13, y + 13, editor.brush);
        } else if (t.piece == GATE || t.piece == FINISH || t.piece == BOOST || t.piece == RAMP) {
            box(x + 6, y + 6, 14, 14, ink);
            arrow(x + 13, y + 13, t.rotation, t.piece == GATE ? yellow : t.piece == RAMP ? coral : mint);
        }
    }
    label(20, 345, "LMB PAINT    RMB ERASE    MMB OR SCROLL ROTATE    E TEST DRIVE");
#ifdef __EMSCRIPTEN__
    label(481, 345, "SHARE VIA ADDRESS BAR", mint);
#endif
}

void update_hud(const Playback &sample, const Editor &editor) {
    static int cursor = -1;
    if (cursor != (visible || editor.active)) {
        cursor = visible || editor.active;
        sapp_show_mouse(cursor);
#ifdef __EMSCRIPTEN__
        EM_ASM({ document.documentElement.classList.toggle("clean", !$0); }, cursor);
#endif
    }
    memset(pixels, 0, sizeof(pixels));
    if (editor.active) workshop(editor);
    else if (visible) {
        if (sapp_frame_count() % 15 == 0) update_title(sample.to);
        dashboard(sample, editor);
    }
    sg_write_image_desc upload{};
    upload.src.data = SG_RANGE(pixels);
    upload.dst.image = image;
    upload.size = {640, 360, 1};
    sg_write_image_transient(upload);
}
