#include "hud.h"
#include "font.h"
#include <cstdio>
#include <cstring>

static sg_image image;
static uint32_t pixels[32][512];

sg_view create_hud() {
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

void update_hud(const Frame &frame, bool visible, int width) {
    memset(pixels, 0, sizeof(pixels));
    if (visible) {
        static float average;
        average += (frame.milliseconds - average) * .12f;
        char text[80];
        snprintf(text, sizeof(text), "%d BODIES  %d AWAKE  %.2f MS  %d WORKER%s", frame.bodies, frame.awake, average,
                 frame.workers, frame.workers == 1 ? "" : "S");
        line(0, text);
        line(16, width >= 510   ? "WASD MOVE  SPACE BRAKE  R RESET  B RESTOCK  T THREADS  N NIGHT  J SHAKE  H: HIDE UI"
                 : width >= 312 ? "H: HIDE UI  WASD  SPACE  R  B  T  N NIGHT  J SHAKE"
                                : "H: HIDE UI  N NIGHT  J");
    }
    sg_write_image_desc upload{};
    upload.src.data = SG_RANGE(pixels);
    upload.dst.image = image;
    upload.size = {512, 32, 1};
    sg_write_image_transient(upload);
}
