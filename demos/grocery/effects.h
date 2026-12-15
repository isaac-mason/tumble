#pragma once

#include "simulation.h"

struct Effects {
    struct Particle {
        tumble::Float3 p, v;
        float age, life, size;
        uint32_t color;
        int kind;
    };
    Particle particles[PARTICLE_LIMIT]{};
    Instance marks[MARK_LIMIT]{};
    uint32_t written = 0, emitted = 0, seen = 0, seed = 1, store = 0, generation = 0;
    uint8_t flash[sizeof(Frame::instances) / sizeof(Instance)]{};
    tumble::Float3 tires[2]{};
    bool tracking = false;
    bool shake = true;
    tumble::Float3 direction{};
    float amplitude = 0, elapsed = 0, next_puff = 0, next_debris = 0;
    tumble::Float3 shake_offset() const;
    tumble::Float4 ripple{};
    void update(const Playback &sample, float dt);
    void mark(tumble::Float3 p, float x, float z, float angle, uint32_t color, int kind);
    void burst(const Impact &hit, Mesh mesh);
    int draw_marks(Instance *out) const;
    int draw_particles(Instance *out) const;
    float random();
};
