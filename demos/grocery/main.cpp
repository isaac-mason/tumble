#include "simulation.h"
#ifdef __EMSCRIPTEN__
#include <emscripten.h>

static void draw() {
    const Frame &frame = latest_frame();
    EM_ASM({
        const ctx = document.querySelector('canvas').getContext('2d');
        ctx.clearRect(0,0,300,150);
        ctx.fillStyle='#f6aa38';
        for(let i=0;i<$1;i++) {
            const p=($0+i*$2)>>2;
            ctx.fillRect(150+HEAPF32[p]*8,135-HEAPF32[p+1]*8,7,7);
        }
        ctx.fillText($3+' workers '+$4.toFixed(2)+' ms',5,12);
        document.title=$3+' workers '+$4.toFixed(2)+' ms';
    }, frame.instances, frame.count, sizeof(Instance), frame.workers, frame.milliseconds);
}
#else
#include <cstdio>
#include <thread>
#endif

int main() {
    start_simulation();
#ifdef __EMSCRIPTEN__
    emscripten_set_main_loop(draw, 0, true);
#else
    std::this_thread::sleep_for(std::chrono::seconds(1));
    const Frame &frame = latest_frame();
    printf("%d workers %.2f ms\n", frame.workers, frame.milliseconds);
    stop_simulation();
#endif
}
