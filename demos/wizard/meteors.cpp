#include "village.h"
#include "draw_math.h"

using namespace tumble;

void Village::meteors(bool cast) {
    if (cast) shower = {.center = target().point, .radius = 8, .tick = tick};
    if (!shower.tick) return;
    constexpr int interval = 6, rocks = 36;
    const int age = tick - shower.tick;
    if (age % interval) return;
    const int i = age / interval;
    const float angle = 2.4f * i;
    const float radius = shower.radius * sqrtf(((i * 17) % rocks + .5f) / rocks);
    const Float3 offset = {radius * cosf(angle) + 5, 28 + 2 * sinf(angle), radius * sinf(angle) - 3};
    launch(METEORS, vec::add(shower.center, offset), {-5, -23, 3});
    if (i + 1 == rocks) shower = {};
}
