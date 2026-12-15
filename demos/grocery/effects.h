#pragma once

#include "simulation.h"

struct Effects {
    struct Particle {
        tumble::Float3 position, velocity;
        float age, life, size;
        uint32_t color;
        int kind;
    };
    Particle particles[PARTICLE_LIMIT]{};
    Instance marks[MARK_LIMIT]{};
    uint32_t written = 0, emitted = 0, seen = 0, seed = 1, store = 0, generation = 0;
    tumble::Float3 wheels[2]{};
    bool tracking = false;
    float next_debris = 0;
    tumble::Float4 ripple{};
    void update(const Playback &sample, float dt);
    void mark(tumble::Float3 p, float x, float z, float angle, uint32_t color, int kind);
    void scuff_marks(const Playback &sample);
    void react_to_impacts(const Impacts &log, tumble::Float3 basket);
    void burst(const Impact &hit);
    int draw_marks(Instance *out) const;
    int draw_particles(Instance *out) const;
    float random();
};
