#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/aabox.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sub_shape.h"
#include "tumble/physics/constraints/contact_settings.h"
#include "tumble/physics/filter.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

// the bodies a step sweeps continuously, because they move further than a fraction of their inner radius

struct CCD {
    struct Body {
        uint32_t body_index;
        /** the body the sweep hit, or ~0u */
        uint32_t hit_body_index;
        /** the step's displacement */
        Vec3f delta_position;
        Vec3f contact_normal;
        Vec3f contact_point;
        /** along the displacement, and the same with the penetration slop added */
        float fraction;
        float fraction_plus_slop;
        float linear_cast_threshold_sq;
        float max_penetration;
        SubShapeId sub_shape_id_1;
        SubShapeId sub_shape_id_2;
        ContactSettings contact_settings;
    };

    collections::Array<Body> ccd_bodies;
    /** the sweeping body's layers, group and mask: kept, so its tables are filled again each sweep, not made */
    Filter body_filter;
    /** indices into ccd_bodies in time of impact order, so the records and every body's ccd_body_index stay put */
    collections::Array<uint32_t> order;
};

namespace ccd {

inline CCD create() {
    CCD c = {};
    return c;
}

/** no hit, fraction 1, default contact settings */
void reset_ccd_body(CCD::Body &ccd_body);
/** drops this step's entries and clears every body's ccd mark */
void clear(CCD &ccd, Bodies &bodies);
/** the body's bounds swept along the displacement */
AABox compute_swept_aabb(const RigidBody &body, Vec3f displacement);

}  // namespace ccd

TUMBLE_NAMESPACE_END
