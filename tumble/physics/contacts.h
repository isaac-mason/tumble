#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/types.h"
#include "tumble/physics/body/bodies.h"
#include "tumble/physics/body/body_id.h"
#include "tumble/physics/body/rigid_body.h"
#include "tumble/physics/body/sub_shape.h"
#include "tumble/physics/collision/convex_manifold.h"
#include "tumble/physics/events.h"
#include "tumble/physics/island_links.h"
#include "tumble/physics/manifold/manifold.h"
#include "tumble/physics/manifold/persistent_manifold.h"
#include "tumble/physics/shapes/container.h"
#include "tumble/util/collections.h"

TUMBLE_NAMESPACE_BEGIN

struct Islands;

enum class StaticBody : uint8_t { NONE, A, B };

// a world's contacts: one per body pair that is near enough to collide, found from the move set, with the caches of its
// narrowphase and a manifold for each pair of sub shapes touching. a contact chains into each of its bodies' pair
// lists by edge keys

namespace contacts {

/** the end of a body's pair list, and a free contact's body_index[0] */
constexpr int32_t INVALID_CONTACT_KEY = -1;
/** a free contact's Contacts::contact_bodies */
constexpr uint64_t FREE_CONTACT_BODIES = ~0ull;
/** a contact not yet given a graph colour */
constexpr uint32_t NO_COLOUR = ~0u;
/** manifold blocks hold 1 << class records, up to the most a container can give */
constexpr uint32_t MANIFOLD_CLASS_COUNT = 16;
/** a manifold chunk holds 1 << this many records, or one block when that is more; a block never spans two */
constexpr uint32_t MANIFOLD_CHUNK_SHIFT = 8;
/** a leaf cache chunk holds 1 << this many caches */
constexpr uint32_t LEAF_CACHE_CHUNK_SHIFT = 7;

}  // namespace contacts

/** two body indices, the lower in the high half */
struct BodyPairKey {
    uint64_t value;
    bool operator==(const BodyPairKey &other) const { return value == other.value; }
};

inline uint32_t hash_of(const BodyPairKey &key) {
    uint64_t h = key.value;
    h ^= h >> 33;
    h *= 0xff51afd7ed558ccdull;
    h ^= h >> 33;
    h *= 0xc4ceb9fe1a85ec53ull;
    h ^= h >> 33;
    return (uint32_t)h;
}

struct Contacts {
    /** a contact's links through one body's pair list, as edge keys */
    struct Edge {
        int32_t prev;
        int32_t next;
    };

    /** at the pair's last narrowphase: body b's origin and rotation in a's frame, and each body's rotation */
    struct PoseCache {
        bool reduced;
        bool valid;
        /** whether that narrowphase made manifolds; a pair without may keep having none while it moves less */
        bool touching;
        Float3 relative_position;
        Float4 relative_rotation;
        Float4 rotation_a;
        Float4 rotation_b;
    };

    /** the gjk query the pair's last narrowphase ended on, valid while body a and both shapes are the ones it was made with */
    struct SimplexCache {
        const Shape *shape_a;
        const Shape *shape_b;
        uint32_t body_index_a;
        ConvexPairCache convex;
    };

    struct Contact {
        /** body a's index, then body b's, by side; contacts::INVALID_CONTACT_KEY first on a free contact */
        int32_t body_index[2];
        /** each body's links, by side */
        Edge edges[2];
        /** a's id is at most b's: a consistent order per pair */
        BodyId body_id_a;
        BodyId body_id_b;
        /** Contacts::frame_stamp of the last step whose collide handled it */
        uint32_t collided_frame;
        uint32_t colour;
        uint32_t graph_index;
        bool touching;
        /** a shape of the pair can give more than one manifold */
        bool multi_manifold;
        bool pair_rejected;
        /** its entry in Contacts::leaf_caches, -1 for none */
        int32_t leaf_cache_index;
        /** its manifolds, the first manifold_count of the block of 1 << manifold_class at manifold_block */
        uint32_t manifold_count;
        uint32_t manifold_class;
        uint32_t manifold_block;
        PoseCache pose_cache;
        SimplexCache simplex_cache;
    };

    /** a free list with stable indices */
    collections::Array<Contact> contacts;
    /** each contact's body_index[0] in the low half and body_index[1] in the high, contacts::FREE_CONTACT_BODIES on a free contact */
    collections::Array<uint64_t> contact_bodies;
    collections::Array<uint32_t> awake_contacts;
    struct RowRange {
        uint32_t first;
        uint16_t count;
        uint8_t points;
        StaticBody side;
    };
    collections::Array<RowRange> row_ranges;
    /**
     * each contact's island of the two dynamic bodies it makes constraints between, in its list of contacts; none when it makes
     * none, or a body is not dynamic
     */
    collections::Array<IslandLinks> contact_islands;
    /** each contact's manifold_count != 0, apart from the contact */
    collections::Array<uint8_t> contact_has_manifolds;
    /** the live contact of each body pair, by contacts::pair_key */
    collections::Map<BodyPairKey, int32_t> pair_contacts;
    collections::Array<int32_t> free_indices;
    /** live contacts (contacts.length counts live and free) */
    uint32_t contact_count;
    /** manifolds in blocks of 1 << class, by class, in chunks that never move; a freed block waits on its class's list */
    collections::Chunks<Manifold> manifold_blocks[contacts::MANIFOLD_CLASS_COUNT];
    collections::Array<uint32_t> free_manifold_blocks[contacts::MANIFOLD_CLASS_COUNT];
    /** the blocks made of each class, free or not */
    uint32_t manifold_block_count[contacts::MANIFOLD_CLASS_COUNT];
    /** the leaves of the container pairs, in chunks that never move; a freed one keeps its storage for the next */
    collections::Chunks<LeafCache> leaf_caches;
    uint32_t leaf_cache_count;
    collections::Array<int32_t> free_leaf_caches;
    /** held while a block or leaf cache is made or taken, which the pairs of a collide on several workers do */
    uint32_t allocator_lock;
    /**
     * a removed body's manifolds, reported at the start of the next step: [body_id_a, body_id_b, sub_shape_id_a,
     * sub_shape_id_b, began] each
     */
    collections::Array<uint32_t> pending_contact_removed;
    /** incremented at the top of every step; a manifold is fresh this step iff last_processed_frame == frame_stamp */
    uint32_t frame_stamp;
};

namespace contacts {

Contacts create();

/** a contact index and a side (0 = body a's edge, 1 = body b's) packed into one key */
inline int32_t edge_key(int32_t contact_index, int32_t side) { return (contact_index << 1) | side; }
inline int32_t edge_contact(int32_t key) { return key >> 1; }
inline int32_t edge_side(int32_t key) { return key & 1; }

/** reports the removals queued since the last step */
void flush_pending_contact_removed(Contacts &contacts, WorldEvents &events);

/** a new contact for the pair, the bodies in id order, linked into both bodies' lists, its caches invalid and without manifolds */
int32_t create_contact(Contacts &contacts, RigidBody &body_a, RigidBody &body_b);
inline BodyPairKey pair_key(uint32_t body_index_a, uint32_t body_index_b) {
    return {body_index_a < body_index_b ? ((uint64_t)body_index_a << 32) | body_index_b : ((uint64_t)body_index_b << 32) | body_index_a};
}

/** the contact of the pair, or INVALID_CONTACT_KEY */
inline int32_t find_contact(const Contacts &contacts, uint32_t body_index_a, uint32_t body_index_b) {
    const int32_t *index = contacts.pair_contacts.get(pair_key(body_index_a, body_index_b));
    return index != nullptr ? *index : INVALID_CONTACT_KEY;
}

/** the contact of the pair, or INVALID_CONTACT_KEY */
int32_t find_contact(const Contacts &contacts, const RigidBody &body_a, const RigidBody &body_b);
bool rejects_pair(Contacts &contacts, const WorldEvents &events, const RigidBody &body_a, const RigidBody &body_b, int32_t contact_index);
/**
 * unlinks and frees the contact, out of its island too, its manifolds reported removed to `events` now, or queued for the
 * next step's flush when `queue_events` is set (body removal)
 */
void destroy_contact(Contacts &contacts, Bodies &bodies, Islands &islands, int32_t contact_index, WorldEvents &events, bool queue_events);
/** destroys the contact of the pair, if any; the removals are reported with the next step */
void remove_contact(Contacts &contacts, Bodies &bodies, Islands &islands, const RigidBody &body_a, const RigidBody &body_b, WorldEvents &events);
/** destroys every contact of the body; the removals are reported with the next step */
void purge_body_contacts(Contacts &contacts, Bodies &bodies, Islands &islands, RigidBody &body, WorldEvents &events);

inline Manifold *manifolds_in_block(Contacts &contacts, uint32_t manifold_class, uint32_t block) {
    return &contacts.manifold_blocks[manifold_class][(size_t)block << manifold_class];
}
inline const Manifold *manifolds_in_block(const Contacts &contacts, uint32_t manifold_class, uint32_t block) {
    return &contacts.manifold_blocks[manifold_class][(size_t)block << manifold_class];
}
inline Manifold *manifolds_of(Contacts &contacts, const Contacts::Contact &contact) {
    return manifolds_in_block(contacts, contact.manifold_class, contact.manifold_block);
}
inline const Manifold *manifolds_of(const Contacts &contacts, const Contacts::Contact &contact) {
    return manifolds_in_block(contacts, contact.manifold_class, contact.manifold_block);
}

/** the manifold's impulses zeroed: its next narrowphase warm starts nothing from it */
void clear_impulses(Manifold &manifold);
/** the contact's manifold between these sub shapes, or null */
Manifold *find_manifold(Contacts &contacts, Contacts::Contact &contact, SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b);
/**
 * a new manifold after the contact's others, reset, in a larger block when its is full. the pointer holds until the
 * contact's next add_manifold
 */
Manifold *add_manifold(Contacts &contacts, Contacts::Contact &contact, SubShapeId sub_shape_id_a, SubShapeId sub_shape_id_b);
/**
 * removes every manifold of the contact, its ends pushed to `ends` and its removals told to the listener now, or queued
 * for the next step's flush when `queue_events` is set
 */
void clear_manifolds(collections::Array<ContactEndEvent> &ends, Contacts &contacts, Contacts::Contact &contact, WorldEvents &events, bool queue_events);
/** removes the manifolds the current step did not process, the others keeping their order, each reported removed as clear_manifolds does */
void remove_stale_manifolds(collections::Array<ContactEndEvent> &ends, Contacts &contacts, Contacts::Contact &contact, WorldEvents &events);

/** the contact's last narrowphase pose, from the bodies now */
void set_cache(Contacts &contacts, const Bodies &bodies, int32_t contact_index, const RigidBody &body_a, const RigidBody &body_b, bool touching);
/**
 * whether the pair may keep the manifolds of the pose it cached: each body turned under 10 degrees since, and the
 * relative translation plus twice the relative turn across the larger of the moving bodies' extents within the distance
 */
bool can_recycle(const Contacts::PoseCache &cache, const Bodies &bodies, const RigidBody &body_a, const RigidBody &body_b, float recycle_distance);
/** every contact of the body runs the narrowphase next step instead of reusing its cached manifolds, and gjk from scratch: its shape changed */
void invalidate_body_cache(Contacts &contacts, const RigidBody &body);
/** the body's contacts run the narrowphase next step instead of recycling their manifolds */
void invalidate_recycling(Contacts &contacts, const RigidBody &body);
/** every contact runs the narrowphase next step instead of recycling its manifolds */
void invalidate_all_recycling(Contacts &contacts);
/** the contact's convex cache for body a's and b's shapes in that order, emptied when it was made for others */
ConvexPairCache &get_convex_cache(Contacts &contacts, int32_t contact_index, const RigidBody &body_a, const RigidBody &body_b);
/** the contact's leaf cache, made on first use */
LeafCache &get_leaf_cache(Contacts &contacts, int32_t contact_index);
/** room in the chunk tables for `pair_count` pairs to each take a new block of every class and a new leaf cache, so workers colliding them never grow a table */
void reserve_for_pairs(Contacts &contacts, uint32_t pair_count);

}  // namespace contacts

TUMBLE_NAMESPACE_END
