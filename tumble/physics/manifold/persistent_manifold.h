#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/sub_shape.h"
#include "tumble/physics/manifold/manifold.h"

TUMBLE_NAMESPACE_BEGIN

// a contact's record of one pair of sub shapes touching: the points the narrowphase found and the impulses the solver
// ended on, which the next narrowphase's points take over by feature

struct ContactPoint {
    /** world oriented, from each body's centre of mass, as of the pair's last narrowphase */
    Float3 anchor_a;
    Float3 anchor_b;
    /** of b's point from a's along the normal; a recycled step updates it from the bodies' motion */
    float separation;
    /** the non-penetration impulse of the solve's last substep */
    float normal_impulse;
    /** the shape features that made the point, stable while they touch: how the next narrowphase finds it again */
    uint32_t feature_id;
    /** the triangle or primitive of a mesh or compound shape's part, UINT32_MAX for none known */
    uint32_t primitive;
};

struct Manifold {
    /** unit, world space, from a to b */
    Float3 normal;
    uint32_t point_count;
    /** the friction impulses along the two tangents of the normal, and about the normal */
    float friction_impulse_1;
    float friction_impulse_2;
    float twist_impulse;
    SubShapeId sub_shape_id_a;
    SubShapeId sub_shape_id_b;
    /** made of several parts of one normal, so the next narrowphase's manifold of that normal continues it, not the one of its sub shapes */
    bool merged;
    /** its begin event was pushed, so its removal pushes the end event */
    bool began;
    /** the combined materials of its last narrowphase, which a recycled step solves with */
    float friction;
    float restitution;
    /** Contacts::frame_stamp of the last step that processed this manifold; 0 at first */
    uint32_t last_processed_frame;
    ContactPoint points[manifold::MAX_CONTACT_POINTS];
};

TUMBLE_NAMESPACE_END
