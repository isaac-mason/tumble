#include "tumble/physics/shapes/utils/triangle_mesh_bvh.h"

#include "tumble/math/aabox.h"
#include "tumble/math/scalar.h"
#include "tumble/math/vec3f.h"
#include "tumble/util/alloc.h"
#include "tumble/util/assert.h"

TUMBLE_NAMESPACE_BEGIN

namespace triangle_mesh_bvh {


/**
 * stride for precomputed triangle build data.
 * layout per triangle: [min_x, min_y, min_z, max_x, max_y, max_z], the triangle's exact aabb, so node
 * bounds built as unions of these contain their triangles exactly.
 */
static constexpr uint32_t BUILD_DATA_STRIDE = 6;
static constexpr uint32_t BUILD_DATA_MIN_X = 0;
static constexpr uint32_t BUILD_DATA_MIN_Y = 1;
static constexpr uint32_t BUILD_DATA_MIN_Z = 2;
static constexpr uint32_t BUILD_DATA_MAX_X = 3;
static constexpr uint32_t BUILD_DATA_MAX_Y = 4;
static constexpr uint32_t BUILD_DATA_MAX_Z = 5;

/** prevents degenerate splits where all centers are at the same point */
static constexpr float MIN_SIZE = 1e-5f;

struct SahBin {
    /** aabb bounds of triangles in this bin */
    AABox bounds;
    /** accumulated bounds from right (inclusive of this bin) */
    AABox right_cache_bounds;
    /** number of triangles in this bin */
    uint32_t count;
    float min_center;
};

/** a split axis (-1 for no valid split) and position */
struct Split {
    int32_t axis;
    float pos;
};

struct BuildContext {
    TriangleMeshShape::Data &data;
    const TriangleMeshBvhBuildSettings &settings;
    collections::Array<BvhNode> &out;
    /** precomputed triangle bounds (exact min and max), BUILD_DATA_STRIDE per triangle */
    float *build_data;
    SahBin sah_bins[BIN_COUNT];
};

/** the triangle's aabb from its build data */
static inline AABox build_data_bounds(const float *entry) {
    return {vec3f::load(entry, BUILD_DATA_MIN_X), vec3f::load(entry, BUILD_DATA_MAX_X)};
}

/** the triangle's aabb center from its build data */
static inline Vec3f build_data_center(const float *entry) {
    return vec3f::scale(vec3f::add(vec3f::load(entry, BUILD_DATA_MIN_X), vec3f::load(entry, BUILD_DATA_MAX_X)), 0.5f);
}

/** the triangle's aabb center along axis (0 = x, 1 = y, 2 = z), from its build data */
static inline float build_data_center(const float *entry, int32_t axis) {
    return (entry[BUILD_DATA_MIN_X + axis] + entry[BUILD_DATA_MAX_X + axis]) * 0.5f;
}

/** io grown by box: a lane takes box's min only when below io's (`<`), its max only when above (`>`), as union_ */
static inline void expand_bounds(AABox &io, const AABox &box) { io = aabox::union_(io, box); }

static inline float axis_of(Vec3f v, int32_t axis) { return axis == 0 ? vec3f::x(v) : axis == 1 ? vec3f::y(v) : vec3f::z(v); }

static void precompute_triangle_build_data(float *out, const TriangleMeshShape::Data &data) {
    const uint32_t count = data.triangle_count;
    const Float3 *positions = data.positions;

    for (uint32_t tri_idx = 0; tri_idx < count; tri_idx++) {
        const TriangleMeshShape::Triangle &triangle = data.triangles[tri_idx];
        float *entry = out + tri_idx * BUILD_DATA_STRIDE;

        // get vertex positions
        const float *a = &positions[triangle.index_a].x;
        const float *b = &positions[triangle.index_b].x;
        const float *c = &positions[triangle.index_c].x;

        // compute min bounds
        float min_x = a[0], min_y = a[1], min_z = a[2];
        if (b[0] < min_x) min_x = b[0];
        if (b[1] < min_y) min_y = b[1];
        if (b[2] < min_z) min_z = b[2];
        if (c[0] < min_x) min_x = c[0];
        if (c[1] < min_y) min_y = c[1];
        if (c[2] < min_z) min_z = c[2];

        // compute max bounds
        float max_x = a[0], max_y = a[1], max_z = a[2];
        if (b[0] > max_x) max_x = b[0];
        if (b[1] > max_y) max_y = b[1];
        if (b[2] > max_z) max_z = b[2];
        if (c[0] > max_x) max_x = c[0];
        if (c[1] > max_y) max_y = c[1];
        if (c[2] > max_z) max_z = c[2];

        entry[BUILD_DATA_MIN_X] = min_x;
        entry[BUILD_DATA_MIN_Y] = min_y;
        entry[BUILD_DATA_MIN_Z] = min_z;
        entry[BUILD_DATA_MAX_X] = max_x;
        entry[BUILD_DATA_MAX_Y] = max_y;
        entry[BUILD_DATA_MAX_Z] = max_z;
    }
}

/** swap precomputed build data entries when swapping triangles, to keep build data in sync. */
static void swap_triangle_build_data(float *build_data, uint32_t index_a, uint32_t index_b) {
    if (index_a == index_b) return;

    float *a = build_data + index_a * BUILD_DATA_STRIDE;
    float *b = build_data + index_b * BUILD_DATA_STRIDE;
    for (uint32_t i = 0; i < BUILD_DATA_STRIDE; i++) {
        const float tmp = a[i];
        a[i] = b[i];
        b[i] = tmp;
    }
}

static Split get_optimal_split(BuildContext &ctx, uint32_t start_index, uint32_t end_index, const AABox &node_bounds,
                               Vec3f center_min, Vec3f center_max);
static float get_average_center(const float *build_data, uint32_t start_index, uint32_t end_index, int32_t axis);
static uint32_t partition_triangles(BuildContext &ctx, uint32_t start_index, uint32_t end_index, int32_t axis, float split_pos);

/**
 * builds the subtree over triangles [start_index, end_index) in pre-order: the node itself, its
 * left subtree right after it, then its right subtree. returns the node's index.
 */
static int32_t build_recursive(BuildContext &ctx, uint32_t start_index, uint32_t end_index, uint32_t depth) {
    const uint32_t count = end_index - start_index;
    const float *build_data = ctx.build_data;

    // the node goes first; its fields are written once its children are known
    const int32_t node = (int32_t)ctx.out.length;
    ctx.out.push({});

    // single-pass computation of both node bounds and center bounds
    AABox bounds = {vec3f::zero(), vec3f::zero()};
    Vec3f center_min = vec3f::splat(scalar::INF);
    Vec3f center_max = vec3f::splat(-scalar::INF);

    if (count > 0) {
        // initialize with first triangle from precomputed data
        const float *entry = build_data + start_index * BUILD_DATA_STRIDE;
        bounds = build_data_bounds(entry);
        center_min = build_data_center(entry);
        center_max = center_min;

        // expand by remaining triangles (single pass for both bounds and centers); a center lane moves
        // only when strictly below the min (above the max), as min and max do
        for (uint32_t i = start_index + 1; i < end_index; i++) {
            entry = build_data + i * BUILD_DATA_STRIDE;
            expand_bounds(bounds, build_data_bounds(entry));

            const Vec3f center = build_data_center(entry);
            center_min = vec3f::min(center_min, center);
            center_max = vec3f::max(center_max, center);
        }
    }

    aabox::store(ctx.out[node].bounds, bounds);

    // a leaf when small enough (configurable threshold), when no valid split is found, or when the
    // split puts every center on the same side
    bool leaf = count <= ctx.settings.max_leaf_tris || depth >= MAX_DEPTH;
    Split split = {-1, 0.0f};
    uint32_t mid = start_index;
    if (!leaf) {
        // get optimal split (strategy picks its own axis and position)
        split = get_optimal_split(ctx, start_index, end_index, bounds, center_min, center_max);
        leaf = split.axis == -1;
    }
    if (!leaf) {
        // partition triangles using the chosen axis and position
        mid = partition_triangles(ctx, start_index, end_index, split.axis, split.pos);
        leaf = mid == start_index || mid == end_index;
    }

    if (leaf) {
        ctx.out[node].right_or_start = (int32_t)start_index;
        ctx.out[node].axis_or_count = -((int32_t)count + 1);  // negative encodes leaf + count
        return node;
    }

    // recursively build children; the left child immediately follows this node
    build_recursive(ctx, start_index, mid, depth + 1);
    const int32_t right = build_recursive(ctx, mid, end_index, depth + 1);
    ctx.out[node].right_or_start = right;
    ctx.out[node].axis_or_count = split.axis;
    return node;
}

void build(collections::Array<BvhNode> &out, TriangleMeshShape::Data &data, const TriangleMeshBvhBuildSettings &settings) {
    out.length = 0;
    const uint32_t count = data.triangle_count;
    if (count == 0) return;

    // every leaf holds at least one triangle, so a tree has at most 2n - 1 nodes
    out.reserve(2 * count - 1);

    // precompute triangle bounds (exact min and max)
    collections::Array<float> build_data;
    build_data.resize(count * BUILD_DATA_STRIDE);
    precompute_triangle_build_data(build_data.data, data);

    BuildContext ctx = {data, settings, out, build_data.data, {}};
    build_recursive(ctx, 0, count, 0);
}

/**
 * compute optimal split axis and position for the strategy. each strategy computes its own axis:
 * - CENTER: longest center extent
 * - AVERAGE: longest node bounds extent
 * - SAH: evaluates all axes for cost
 */
static Split get_optimal_split(BuildContext &ctx, uint32_t start_index, uint32_t end_index, const AABox &node_bounds,
                               Vec3f center_min, Vec3f center_max) {
    const float *build_data = ctx.build_data;
    int32_t axis = -1;
    float pos = 0.0f;

    const TriangleMeshShape::BvhSplitStrategy strategy = ctx.settings.strategy;
    if (strategy == TriangleMeshShape::BvhSplitStrategy::CENTER) {
        // use longest center extent
        const Vec3f extent = vec3f::subtract(center_max, center_min);
        const float ex = vec3f::x(extent), ey = vec3f::y(extent), ez = vec3f::z(extent);

        if (ex < MIN_SIZE && ey < MIN_SIZE && ez < MIN_SIZE) {
            // all centers at same point, no valid split
            axis = -1;
        } else {
            axis = ex >= ey && ex >= ez ? 0 : ey >= ez ? 1 : 2;
            pos = (axis_of(center_min, axis) + axis_of(center_max, axis)) / 2.0f;
        }
    } else if (strategy == TriangleMeshShape::BvhSplitStrategy::AVERAGE) {
        const Vec3f extent = aabox::size(node_bounds);
        const float ex = vec3f::x(extent), ey = vec3f::y(extent), ez = vec3f::z(extent);
        axis = ex >= ey && ex >= ez ? 0 : ey >= ez ? 1 : 2;
        pos = get_average_center(build_data, start_index, end_index, axis);
    } else if (strategy == TriangleMeshShape::BvhSplitStrategy::SAH) {
        const uint32_t count = end_index - start_index;
        SahBin *bins = ctx.sah_bins;
        const Vec3f center_size = vec3f::subtract(center_max, center_min);
        const float root_area = aabox::surface_area(node_bounds);
        float best_cost = TRIANGLE_INTERSECT_COST * (float)count;
        for (int32_t a = 0; a < 3; a++) {
            const float extent = axis_of(center_size, a);
            if (extent < MIN_SIZE) continue;
            const float origin = axis_of(center_min, a);
            const float width = extent / (float)BIN_COUNT;
            for (uint32_t b = 0; b < BIN_COUNT; b++) {
                bins[b].bounds = aabox::empty();
                bins[b].count = 0;
                bins[b].min_center = scalar::INF;
            }
            for (uint32_t i = start_index; i < end_index; i++) {
                const float *entry = build_data + i * BUILD_DATA_STRIDE;
                const float center = build_data_center(entry, a);
                const uint32_t index = (uint32_t)scalar::floor((center - origin) / width);
                SahBin &bin = bins[index < BIN_COUNT ? index : BIN_COUNT - 1];
                bin.count++;
                bin.min_center = scalar::min(bin.min_center, center);
                expand_bounds(bin.bounds, build_data_bounds(entry));
            }

            AABox right = aabox::empty();
            for (uint32_t b = BIN_COUNT; b > 0; --b) {
                SahBin &bin = bins[b - 1];
                right = aabox::union_(bin.bounds, right);
                bin.right_cache_bounds = right;
            }

            AABox left = aabox::empty();
            uint32_t left_count = 0;
            for (uint32_t b = 0; b < BIN_COUNT; b++) {
                const SahBin &bin = bins[b];
                if (bin.count == 0) continue;
                if (left_count != 0) {
                    const float left_prob = aabox::surface_area(left) / root_area;
                    const float right_prob = aabox::surface_area(bin.right_cache_bounds) / root_area;
                    const float cost = TRAVERSAL_COST + TRIANGLE_INTERSECT_COST *
                        (left_prob * (float)left_count + right_prob * (float)(count - left_count));
                    if (cost < best_cost) {
                        best_cost = cost;
                        axis = a;
                        pos = bin.min_center;
                    }
                }
                left = aabox::union_(left, bin.bounds);
                left_count += bin.count;
            }
        }
    } else {
        TUMBLE_ASSERT(false && "invalid bvh split strategy");
    }

    return {axis, pos};
}

/** mean (not median) aabb center position along axis, for the AVERAGE strategy */
static float get_average_center(const float *build_data, uint32_t start_index, uint32_t end_index, int32_t axis) {
    float sum = 0.0f;
    const uint32_t count = end_index - start_index;

    for (uint32_t i = start_index; i < end_index; i++) {
        sum += build_data_center(build_data + i * BUILD_DATA_STRIDE, axis);
    }

    return sum / (float)count;
}

/**
 * partition triangles in place (hoare): centers < split_pos go left, >= split_pos go right.
 * reorders the triangles, so after the build every leaf holds a contiguous range of them.
 * returns the index of the first triangle in the right partition.
 */
static uint32_t partition_triangles(BuildContext &ctx, uint32_t start_index, uint32_t end_index, int32_t axis, float split_pos) {
    // signed: right walks to start_index - 1 when every center goes left
    int32_t left = (int32_t)start_index;
    int32_t right = (int32_t)end_index - 1;
    const float *build_data = ctx.build_data;

    while (left <= right) {
        const float left_center = build_data_center(build_data + (uint32_t)left * BUILD_DATA_STRIDE, axis);
        if (left_center < split_pos) {
            left++;
        } else {
            const float right_center = build_data_center(build_data + (uint32_t)right * BUILD_DATA_STRIDE, axis);
            if (right_center >= split_pos) {
                right--;
            } else {
                // swap triangles in the triangle buffer and build data
                triangle_mesh_data::swap_triangles(ctx.data, (uint32_t)left, (uint32_t)right);
                swap_triangle_build_data(ctx.build_data, (uint32_t)left, (uint32_t)right);
                left++;
                right--;
            }
        }
    }

    return (uint32_t)left;
}

TriangleMeshBvhStats stats(const BvhNode *nodes, uint32_t node_count) {
    TriangleMeshBvhStats result = {0, 0, 0, 0, 0.0f};
    if (node_count == 0) return result;

    struct StackEntry {
        int32_t node;
        uint32_t depth;
    };

    uint32_t depth_sum = 0;
    uint32_t min_depth = 0xffffffffu;
    collections::Array<StackEntry> stack = {};
    stack.push({0, 0});

    while (stack.length > 0) {
        const StackEntry entry = stack[stack.length - 1];
        stack.length--;
        result.node_count++;

        if (bvh::node_is_leaf(nodes, entry.node)) {
            result.leaf_count++;
            if (entry.depth < min_depth) min_depth = entry.depth;
            if (entry.depth > result.max_depth) result.max_depth = entry.depth;
            depth_sum += entry.depth;
        } else {
            stack.push({bvh::node_right(nodes, entry.node), entry.depth + 1});
            stack.push({bvh::node_left(entry.node), entry.depth + 1});
        }
    }

    result.min_depth = min_depth;
    result.avg_depth = result.leaf_count > 0 ? (float)depth_sum / (float)result.leaf_count : 0.0f;
    return result;
}

}  // namespace triangle_mesh_bvh

TUMBLE_NAMESPACE_END
