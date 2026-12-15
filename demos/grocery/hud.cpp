#include "hud.h"
#include "font.h"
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
    EM_ASM({ document.documentElement.classList.toggle("clean", !$0); }, visible);
    if (!visible) emscripten_set_window_title(TITLE);
#else
    sapp_show_mouse(visible);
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
static uint32_t pixels[32][512];

sg_view create_hud() {
#ifdef __EMSCRIPTEN__
    if (EM_ASM_INT({ return document.documentElement.classList.contains("clean"); })) toggle_hud();
#endif
    sg_image_desc desc{};
    desc.width = 512;
    desc.height = 32;
    desc.pixel_format = SG_PIXELFORMAT_RGBA8;
    desc.usage.write_transient = true;
    image = sg_make_image(desc);
    sg_view_desc view{};
    view.texture.image = image;
    return sg_make_view(view);
}

static void line(int y, const char *text) {
    int width = int(std::strlen(text)) * 6 + 9;
    for (int row = 0; row < 15; row++) {
        for (int x = 0; x < width; x++)
            pixels[y + row][x] = x < 2 ? 0xff3dcfff : 0xec382415;
    }
    for (int x = 6; *text; x += 6, text++) {
        for (int col = 0; col < 5; col++) {
            int bits = glyph(*text, col);
            for (int row = 0; row < 7; row++) {
                if (bits & (1 << row)) pixels[y + 4 + row][x + col] = (*text >= '0' && *text <= '9') ? 0xff3dcfff : 0xffecf7ff;
            }
        }
    }
}

void update_hud(const Frame &frame, int width) {
    memset(pixels, 0, sizeof(pixels));
    if (visible) {
        if (sapp_frame_count() % 15 == 0) update_title(frame);
        static float average;
        average += (frame.milliseconds - average) * .12f;
        char text[96];
        snprintf(text, sizeof(text), "CART %d  %d BODIES  %d AWAKE  %.2f MS  %d WORKER%s", frame.groceries,
                 frame.bodies, frame.awake, average, frame.workers, frame.workers == 1 ? "" : "S");
        line(0, text);
        if (frame.activity == Activity::RIDING) line(16, "A D LEAN  RELEASE SPACE TO PUSH  R RESET");
        else if (frame.activity == Activity::WALKING) line(16, "W RETURN TO CART  A D SIDESTEP  SHIFT SPRINT  R RESET");
        else if (frame.detached()) line(16, "BAIL  R RESET");
        else line(16, width >= 510   ? "WASD PUSH  SHIFT SPRINT  SPACE RIDE  R RESET  B RESTOCK  T THREADS  N NIGHT  H HIDE"
                 : width >= 340 ? "WASD PUSH  SHIFT SPRINT  SPACE RIDE  R  B  T  N  H HIDE"
                                : "WASD  SHIFT RUN  SPACE RIDE");
    }
    sg_write_image_desc upload{};
    upload.src.data = SG_RANGE(pixels);
    upload.dst.image = image;
    upload.size = {512, 32, 1};
    sg_write_image_transient(upload);
}
