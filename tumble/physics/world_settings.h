#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/layers.h"
#include "tumble/physics/tasks.h"

TUMBLE_NAMESPACE_BEGIN

struct WorldSettings {
    struct Narrowphase {
        /** closer than this is colliding (gjk), m */
        float collision_tolerance = 1e-4f;
        /** a mesh's contact on an edge or vertex that is not active takes the triangle's normal, so its shared edges give no ghost collisions */
        bool collide_only_with_active_edges = true;
        /** speculative contacts are found within this distance, m (2 cm); too big gives ghost collisions */
        float speculative_contact_distance = 0.02f;
        /** the simulation's own collides see back facing triangles */
        bool collide_with_backfaces = false;
        /** the triangles of a mesh and the hits of a user shape with similar normals merge into one manifold; a body can turn it off for itself */
        bool use_manifold_reduction = true;
        /** cos of the largest angle between normals that still merge, and between a manifold and the last step's that it continues (5 degrees) */
        float normal_cos_max_delta_rotation = 0.996194698f;
        /**
         * a pair keeps last step's manifolds while neither body has turned 10 degrees since its last narrowphase and
         * the bodies' relative motion, their turn across their extents included, stays inside this distance, m (5 cm);
         * a pair it found apart stays apart inside the smaller of this and the speculative distance. 0 runs the narrowphase
         * every step
         */
        float contact_recycle_distance = 0.05f;
        /** squared distance under which two vertices are one for the internal edge removal, m2 */
        float internal_edge_removal_vertex_tolerance_sq = 1e-8f;
    };

    struct Solver {
        /** below this relative normal velocity restitution is 0, so things settle, m/s */
        float min_velocity_for_restitution = 1.0f;
        /** relaxing passes per substep */
        uint32_t relax_passes = 1;
        /** biased passes per substep, which push out penetration and joint drift */
        uint32_t push_passes = 1;
        bool warm_starting = true;
        uint32_t substeps = 4;
        /** passes over the contacts after the substeps that turn closing speed above min_velocity_for_restitution into bounce */
        uint32_t restitution_passes = 2;
        /** contact stiffness, capped at an eighth of the substep rate */
        float contact_hertz = 30.0f;
        float contact_damping_ratio = 10.0f;
        /** the fastest a biased pass pushes penetrating bodies apart, m/s */
        float contact_push_max_velocity = 3.0f;
    };

    struct Sleeping {
        bool allow_sleeping = true;
        /** s */
        float time_before_sleep = 0.5f;
        /** the three tracked points (centre of mass and two far bound faces) must all move slower than this, m/s */
        float point_velocity_sleep_threshold = 0.03f;
    };

    struct Ccd {
        /** a body moving less than this fraction of its inner radius takes the discrete update */
        float linear_cast_threshold = 0.05f;
        /** the fraction of the inner radius a cast may penetrate */
        float linear_cast_max_penetration = 0.25f;
        /** how far a continuously cast body may end inside what it hits, m (2 cm) */
        float max_penetration = 0.02f;
        /** points within this distance are on one plane when a cast's manifold is built between two faces, m (1 mm) */
        float manifold_tolerance = 1e-3f;
    };

    struct Tasks {
        /**
         * the threads a step spreads its work over, the one that calls it included, at most MAX_WORKER_COUNT. 1 runs all of it
         * on the calling thread. the results and their order are the same for every count, provided a contact listener's callbacks
         * are functions of their arguments alone: with more than one worker they may be called from several threads at once
         */
        uint32_t worker_count = 1;
        /** with finish_task, how a step hands work to other threads: with either missing the step runs it all on the calling thread */
        EnqueueTask enqueue_task = nullptr;
        FinishTask finish_task = nullptr;
        /** passed to both callbacks, for the task system's own state */
        void *user_task_context = nullptr;
    };

    Layers layers;
    /** m/s2 */
    Vec3f gravity = vec3f::make(0.0f, -9.81f, 0.0f);
    bool gravity_enabled = true;
    Narrowphase narrowphase;
    Solver solver;
    Sleeping sleeping;
    Ccd ccd;
    Tasks tasks;
    uint64_t (*clock_ns)() = nullptr;
};

namespace world_settings {

/** the defaults, with empty layers */
inline WorldSettings create() { return {}; }

inline uint32_t add_broadphase_layer(WorldSettings &settings) { return layers::add_broadphase_layer(settings.layers); }
inline uint32_t add_object_layer(WorldSettings &settings, uint32_t broadphase_layer) {
    return layers::add_object_layer(settings.layers, broadphase_layer);
}
inline void enable_collision(WorldSettings &settings, uint32_t object_layer_a, uint32_t object_layer_b) {
    layers::enable_collision(settings.layers, object_layer_a, object_layer_b);
}
inline void disable_collision(WorldSettings &settings, uint32_t object_layer_a, uint32_t object_layer_b) {
    layers::disable_collision(settings.layers, object_layer_a, object_layer_b);
}

}  // namespace world_settings

TUMBLE_NAMESPACE_END
