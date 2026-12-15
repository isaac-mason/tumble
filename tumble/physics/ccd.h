#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/collision/time_of_impact.h"
#include "tumble/physics/constraints/contact_settings.h"
#include "tumble/util/collections.h"
#include "tumble/util/temp_allocator.h"

TUMBLE_NAMESPACE_BEGIN

struct World;

// the bodies a step sweeps continuously, because they move further than a fraction of their inner radius

struct CCD {
    struct Body {
        uint32_t body_index;
        Vec3f displacement;
        float threshold_sq;
        float max_penetration;
        /** the body the sweep hit, or ~0u */
        uint32_t hit_body_index;
        Vec3f contact_normal;
        Vec3f contact_point;
        /** along the displacement, and the same with the penetration slop added */
        float fraction;
        float fraction_plus_slop;
        ContactSettings contact_settings;
    };

    struct Turn {
        uint32_t index;
        Quatf end;
        float radius;
        float reach;
    };

    struct Path {
        toi::Sweep sweep;
        AABox bounds;
        bool swept;
    };

    struct Result {
        uint32_t tests;
        uint32_t distances;
        uint32_t roots;
        uint32_t initial;
        uint32_t failed;
        uint32_t fallback;
        uint32_t missing_handler;
        bool linear;
    };

    collections::Span<Body> ccd_bodies;
    collections::Span<Path> paths;
    collections::Span<Result> results;
    uint32_t downgraded;
};

namespace ccd {

inline CCD create() {
    CCD c = {};
    return c;
}

/** no hit, fraction 1, default contact settings */
void reset_ccd_body(CCD::Body &ccd_body);
/** drops this step's entries and clears every body's ccd mark */
void clear(CCD &ccd, Bodies &bodies, TempAllocator &temp);

struct HitRange {
    uint32_t worker;
    uint32_t begin;
    uint32_t end;
};

void find_contacts(World &world);
void resolve_contacts(World &world);

}  // namespace ccd

TUMBLE_NAMESPACE_END
