#include "tumble/physics/shapes/dispatch.h"

#include "tumble/physics/collision/collide_shape_vs_shape.h"
#include "tumble/physics/shapes/box.h"
#include "tumble/physics/shapes/capsule.h"
#include "tumble/physics/shapes/compound.h"
#include "tumble/physics/shapes/container.h"
#include "tumble/physics/shapes/convex.h"
#include "tumble/physics/shapes/convex_hull.h"
#include "tumble/physics/shapes/empty.h"
#include "tumble/physics/shapes/offset_center_of_mass.h"
#include "tumble/physics/shapes/plane.h"
#include "tumble/physics/shapes/scaled.h"
#include "tumble/physics/shapes/shapes.h"
#include "tumble/physics/shapes/sphere.h"
#include "tumble/physics/shapes/static_compound.h"
#include "tumble/physics/shapes/transformed.h"
#include "tumble/physics/shapes/triangle_mesh.h"
#include "tumble/util/assert.h"
#include "tumble/util/mem.h"

TUMBLE_NAMESPACE_BEGIN

namespace dispatch {

static void set_pair(ShapeType a, ShapeType b, CollideShapeVsShapeFn query, CollidePairFn pair, CastShapeVsShapeFn cast) {
    shapes::set_collide_shape_fn(a, b, query);
    shapes::set_pair_fn(a, b, pair);
    shapes::set_cast_shape_fn(a, b, cast);
}

template <CollideShapeVsShapeFn query, CastShapeVsShapeFn cast>
static void set_surface(ShapeType convex, ShapeType surface, CollidePairFn forward, CollidePairFn reverse) {
    set_pair(convex, surface, query, forward, cast);
    set_pair(surface, convex, collide_shape::reversed_collide_shape_vs_shape<query>, reverse, cast_shape::reversed_cast_shape_vs_shape<cast>);
}

template <typename Register>
static void set_wrapper(ShapeType wrapper, Register register_pair) {
    for (const ShapeDef &other : shapes::shape_defs) {
        if (other.get_surface_normal == nullptr || other.type == ShapeType::EMPTY) continue;
        register_pair(wrapper, other.type);
    }
}

void init(const ShapeDef *user_defs, uint32_t user_def_count) {
    util::zero(shapes::shape_defs, sizeof(shapes::shape_defs));
    util::zero(shapes::collide_table, sizeof(shapes::collide_table));
    util::zero(shapes::pair_table, sizeof(shapes::pair_table));
    util::zero(shapes::cast_table, sizeof(shapes::cast_table));

    // every shape's own functions
    shapes::set_shape_def(sphere::def());
    shapes::set_shape_def(box::def());
    shapes::set_shape_def(capsule::def());
    shapes::set_shape_def(compound::def());
    shapes::set_shape_def(convex_hull::def());
    shapes::set_shape_def(empty::def());
    shapes::set_shape_def(offset_center_of_mass::def());
    shapes::set_shape_def(plane::def());
    shapes::set_shape_def(scaled::def());
    shapes::set_shape_def(static_compound::def());
    shapes::set_shape_def(transformed::def());
    shapes::set_shape_def(triangle_mesh::def());
    for (uint32_t i = 0; i < user_def_count; i++) {
        TUMBLE_ASSERT(shapes::is_user_shape_type(user_defs[i].type));
        shapes::set_shape_def(user_defs[i]);
    }

    for (const ShapeDef &a : shapes::shape_defs) {
        if (a.set_support == nullptr) continue;
        for (const ShapeDef &b : shapes::shape_defs) {
            if (b.set_support != nullptr) {
                set_pair(a.type, b.type, convex::collide_convex_vs_convex, convex::collide_pair_convex_vs_convex, convex::cast_convex_vs_convex);
            }
        }
    }

    for (const ShapeDef &surface : shapes::shape_defs) {
        TUMBLE_ASSERT((surface.for_each_leaf_index == nullptr) == (surface.get_leaf == nullptr));
        if (surface.for_each_leaf_index == nullptr) continue;
        for (const ShapeDef &convex : shapes::shape_defs) {
            if (convex.set_support == nullptr) continue;
            if (surface.type == ShapeType::TRIANGLE_MESH) {
                set_surface<triangle_mesh::collide_convex_vs_triangle_mesh, triangle_mesh::cast_convex_vs_triangle_mesh>(
                    convex.type, surface.type, container::collide_pair_container<false>, container::collide_pair_container<true>);
            } else {
                set_surface<container::collide_convex_vs_container, container::cast_convex_vs_container>(
                    convex.type, surface.type, container::collide_pair_container<false>, container::collide_pair_container<true>);
            }
        }
    }
    shapes::set_cast_shape_fn(ShapeType::SPHERE, ShapeType::TRIANGLE_MESH, triangle_mesh::cast_sphere_vs_triangle_mesh);
    shapes::set_cast_shape_fn(ShapeType::TRIANGLE_MESH, ShapeType::SPHERE,
                              cast_shape::reversed_cast_shape_vs_shape<triangle_mesh::cast_sphere_vs_triangle_mesh>);

    for (const ShapeDef &convex : shapes::shape_defs) {
        if (convex.set_support == nullptr) continue;
        set_surface<plane::collide_convex_vs_plane, plane::cast_convex_vs_plane>(
            convex.type, ShapeType::PLANE, plane::collide_pair_convex_vs_plane<false>, plane::collide_pair_convex_vs_plane<true>);
    }

    set_wrapper(ShapeType::COMPOUND, [](ShapeType wrapper, ShapeType other) {
        set_pair(wrapper, other, compound::collide_compound_vs_shape,
                 container::collide_pair_container<true>, compound::cast_compound_vs_shape);
        set_pair(other, wrapper, compound::collide_shape_vs_compound,
                 container::collide_pair_container<false>, compound::cast_shape_vs_compound);
    });
    set_wrapper(ShapeType::TRANSFORMED, [](ShapeType wrapper, ShapeType other) {
        set_pair(wrapper, other, transformed::collide_transformed_vs_shape<CollideShapeCollector>,
                 transformed::collide_transformed_vs_shape<PairContext>, transformed::cast_transformed_vs_shape);
        set_pair(other, wrapper, transformed::collide_shape_vs_transformed<CollideShapeCollector>,
                 transformed::collide_shape_vs_transformed<PairContext>, transformed::cast_shape_vs_transformed);
    });
    set_wrapper(ShapeType::SCALED, [](ShapeType wrapper, ShapeType other) {
        set_pair(wrapper, other, scaled::collide_scaled_vs_shape<CollideShapeCollector>,
                 scaled::collide_scaled_vs_shape<PairContext>, scaled::cast_scaled_vs_shape);
        set_pair(other, wrapper, scaled::collide_shape_vs_scaled<CollideShapeCollector>,
                 scaled::collide_shape_vs_scaled<PairContext>, scaled::cast_shape_vs_scaled);
    });
    set_wrapper(ShapeType::OFFSET_CENTER_OF_MASS, [](ShapeType wrapper, ShapeType other) {
        set_pair(wrapper, other, offset_center_of_mass::collide_offset_center_of_mass_vs_shape<CollideShapeCollector>,
                 offset_center_of_mass::collide_offset_center_of_mass_vs_shape<PairContext>, offset_center_of_mass::cast_offset_center_of_mass_vs_shape);
        set_pair(other, wrapper, offset_center_of_mass::collide_shape_vs_offset_center_of_mass<CollideShapeCollector>,
                 offset_center_of_mass::collide_shape_vs_offset_center_of_mass<PairContext>, offset_center_of_mass::cast_shape_vs_offset_center_of_mass);
    });
    set_wrapper(ShapeType::STATIC_COMPOUND, [](ShapeType wrapper, ShapeType other) {
        set_pair(wrapper, other, static_compound::collide_static_compound_vs_shape,
                 container::collide_pair_container<true>, static_compound::cast_static_compound_vs_shape);
        set_pair(other, wrapper, static_compound::collide_shape_vs_static_compound,
                 container::collide_pair_container<false>, static_compound::cast_shape_vs_static_compound);
    });
}

}

TUMBLE_NAMESPACE_END
