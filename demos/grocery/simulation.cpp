#include "store.h"
#include "run.h"

void Store::step(unsigned keys) {
    drive(keys);
    tumble::world::step(world, STEP);
    collapse_displays();
}

void run_simulation() { simulate<Store>(); }
