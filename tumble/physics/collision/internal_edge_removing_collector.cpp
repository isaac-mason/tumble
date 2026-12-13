#include "tumble/physics/collision/internal_edge_removing_collector.h"

#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/physics/collision/internal_edges.h"
#include "tumble/util/assert.h"
#include "tumble/util/sort.h"

TUMBLE_NAMESPACE_BEGIN

namespace internal_edge_removing {


// cosine of 1 degree (for face contact detection threshold)
static constexpr float COS_1_DEGREE = 0.99984769515639123916f;

static InternalEdgeRemovingCollector &wrapper_of(const CollideShapeCollector &c) {
    return *static_cast<InternalEdgeRemovingCollector *>(c.context);
}

/** the face normal from the first 3 vertices */
static void calculate_face_normal(Vec3f &out, const SupportingFace &face) {
    if (face.num_vertices < 3) {
        out = vec3f::zero();
        return;
    }
    const Vec3f v0 = face.vertices[0];
    const Vec3f v1 = face.vertices[1];
    const Vec3f v2 = face.vertices[2];
    const Vec3f edge_01 = vec3f::subtract(v1, v0);
    const Vec3f edge_02 = vec3f::subtract(v2, v0);
    out = vec3f::cross(edge_01, edge_02);
}

static void void_features(InternalEdgeRemovingCollector &wrapper, const CollideShapeHit &hit) {
    internal_edges::void_vertices(wrapper.voided_features, hit.sub_shape_id_a, hit.face_b.vertices, hit.face_b.num_vertices, wrapper.vertex_tolerance_sq);
}

/** forward a hit to the chained collector */
static void chain(InternalEdgeRemovingCollector &wrapper, const CollideShapeHit &hit) {
    wrapper.chained->body_id_b = hit.body_id_b;
    collide_shape::add_hit(*wrapper.chained, hit);
    // sync early out fraction from chained collector
    wrapper.collector.early_out_fraction = wrapper.chained->early_out_fraction;
}

/** forward a hit to the chained collector and void its features */
static void chain_and_void(InternalEdgeRemovingCollector &wrapper, const CollideShapeHit &hit) {
    chain(wrapper, hit);
    void_features(wrapper, hit);
}

static void add_hit(CollideShapeCollector &collector, const CollideShapeHit &hit) {
    InternalEdgeRemovingCollector &wrapper = wrapper_of(collector);

    // a face of under 3 vertices has no internal edges
    if (hit.face_b.num_vertices < 3) {
        chain_and_void(wrapper, hit);
        return;
    }

    Vec3f triangle_normal;
    calculate_face_normal(triangle_normal, hit.face_b);
    const float normal_length_sq = vec3f::squared_length(triangle_normal);

    if (normal_length_sq < 1e-12f) {
        // degenerate face, forward immediately
        chain_and_void(wrapper, hit);
        return;
    }

    // a contact normal within 1 degree of the face normal is a face contact
    // contact normal is opposite of penetration axis
    const Vec3f contact_normal = vec3f::negate(hit.penetration_axis);

    const float dot_product = vec3f::dot(triangle_normal, contact_normal);
    const float contact_normal_length = vec3f::length(contact_normal);
    const float face_normal_length = scalar::sqrt(normal_length_sq);
    const float threshold = COS_1_DEGREE * face_normal_length * contact_normal_length;

    if (dot_product > threshold) {
        // face contact - process immediately
        chain_and_void(wrapper, hit);
        return;
    }

    // an edge or vertex contact waits for flush
    wrapper.delayed_results.push(hit);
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
}

void flush(InternalEdgeRemovingCollector &wrapper) {
    const uint32_t count = wrapper.delayed_results.length;
    const CollideShapeHit *delayed = wrapper.delayed_results.data();

    // deepest first, stable
    collections::LocalArray<uint32_t, InternalEdgeRemovingCollector::LOCAL_DELAYED_RESULTS> &order = wrapper.delayed_order;
    order.length = 0;
    order.reserve(count);
    for (uint32_t i = 0; i < count; i++) order.data()[i] = i;
    order.length = count;
    sort::insertion_sort(order.data(), order.data() + count,
                         [delayed](uint32_t a, uint32_t b) { return delayed[a].penetration > delayed[b].penetration; });

    for (uint32_t i = 0; i < count; i++) {
        const CollideShapeHit &result = delayed[order[i]];

        if (!internal_edges::nearest_feature_is_voided(wrapper.voided_features, result.sub_shape_id_a, result.face_b.vertices,
                                                       result.face_b.num_vertices, result.point_b, wrapper.vertex_tolerance_sq)) {
            chain(wrapper, result);
        }
        void_features(wrapper, result);
    }

    wrapper.voided_features.length = 0;
    wrapper.delayed_results.length = 0;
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
