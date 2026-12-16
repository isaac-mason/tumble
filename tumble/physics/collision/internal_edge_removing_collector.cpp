#include "tumble/physics/collision/internal_edge_removing_collector.h"

#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/internal_edges.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace internal_edge_removing {

static InternalEdgeRemovingCollector &wrapper_of(const CollideShapeCollector &c) {
    return *static_cast<InternalEdgeRemovingCollector *>(c.context);
}

/** forward a hit to the chained collector */
static void chain(InternalEdgeRemovingCollector &wrapper, const CollideShapeHit &hit) {
    wrapper.chained->body_id_b = hit.body_id_b;
    collide_shape::add_hit(*wrapper.chained, hit);
    // sync early out fraction from chained collector
    wrapper.collector.early_out_fraction = wrapper.chained->early_out_fraction;
}

static void add_hit(CollideShapeCollector &collector, const CollideShapeHit &hit) {
    InternalEdgeRemovingCollector &wrapper = wrapper_of(collector);
    TUMBLE_ASSERT(!wrapper.flushing);
    const SupportingFace &face = hit.face_b;
    const Vec3f normal = vec3f::negate(hit.penetration_axis);
    const auto alignment = internal_edges::face_alignment(face.vertices, face.num_vertices, normal);
    constexpr float cos_one_degree = 0.99984769515639123916f;
    if (alignment.length < 1.0e-6f || internal_edges::is_face(alignment.projection, cos_one_degree * alignment.length * vec3f::length(normal))) {
        chain(wrapper, hit);
        internal_edges::void_vertices(wrapper.voided_features, hit.sub_shape_id_a, face.vertices, face.num_vertices, wrapper.vertex_tolerance_sq);
    } else {
        wrapper.delayed_results.push(hit);
    }
}

static void add_miss(CollideShapeCollector &collector) { collide_shape::add_miss(*wrapper_of(collector).chained); }

InternalEdgeRemovingCollector create() {
    InternalEdgeRemovingCollector wrapper = {};
    wrapper.collector = collide_shape::create_collector(CollectorKind::CUSTOM);
    wrapper.collector.custom_add_hit = add_hit;
    wrapper.collector.custom_add_miss = add_miss;
    return wrapper;
}

void set(InternalEdgeRemovingCollector &wrapper, CollideShapeCollector &chained, float vertex_tolerance_sq) {
    wrapper.chained = &chained;
    wrapper.vertex_tolerance_sq = vertex_tolerance_sq;
    wrapper.collector.context = &wrapper;
    wrapper.collector.early_out_fraction = chained.early_out_fraction;
    wrapper.collector.body_id_b = chained.body_id_b;
    wrapper.voided_features.length = 0;
    wrapper.delayed_results.length = 0;
    wrapper.flushing = false;
}

void flush(InternalEdgeRemovingCollector &wrapper) {
    wrapper.flushing = true;
    const uint32_t count = wrapper.delayed_results.length;
    const CollideShapeHit *delayed = wrapper.delayed_results.data();

    auto &order = wrapper.delayed_order;
    order.length = 0;
    order.reserve(count);
    for (uint32_t i = 0; i < count; i++) order.push(i);
    internal_edges::suppress(wrapper.voided_features, order.data(), count, wrapper.vertex_tolerance_sq,
        [&](uint32_t i) { return delayed[i].penetration; },
        [&](uint32_t i) {
            const CollideShapeHit &hit = delayed[i];
            return internal_edges::Contact<Vec3f>{hit.sub_shape_id_a, hit.face_b.vertices, hit.face_b.num_vertices, hit.point_b};
        },
        [&](uint32_t i) { chain(wrapper, delayed[i]); });

    wrapper.voided_features.length = 0;
    wrapper.delayed_results.length = 0;
    wrapper.flushing = false;
}

void reset(InternalEdgeRemovingCollector &wrapper) {
    TUMBLE_ASSERT(wrapper.chained != nullptr);
    collide_shape::reset(*wrapper.chained);
    wrapper.voided_features.length = 0;
    wrapper.delayed_results.length = 0;
    wrapper.collector.early_out_fraction = collector::UNBOUNDED;
    wrapper.collector.body_id_b = body_id::INVALID_BODY_ID;
}

}  // namespace internal_edge_removing

TUMBLE_NAMESPACE_END
