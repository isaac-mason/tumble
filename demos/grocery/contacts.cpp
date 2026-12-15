#include "store.h"
#include <algorithm>
#include <cmath>

using namespace tumble;

void Store::tip_rack(BodyId body) {
    for (Fixture &rack : fixtures) {
        if (rack.body != body || !rack.tip_on_impact) continue;
        rack.tip_on_impact = false;
        const Vec3f center = rigid_body::get_center_of_mass_position(world, body);
        const Vec3f away = vec3f::subtract(center, rigid_body::get_position(world, trolley));
        const Vec3f side = vec3f::transform_quat(vec3f::axis_x(), rigid_body::get_quaternion(world, body));
        const float sign = vec3f::dot(away, side) < 0 ? -1.f : 1.f;
        const float kick = sign * scalar::min(approach_speed * .95f, 8.f) / rigid_body::get_inverse_mass(world, body);
        const Vec3f impulse = vec3f::with_y(vec3f::scale(side, kick), std::abs(kick) * .4f);
        const Vec3f point = vec3f::scale_and_add(center, vec3f::axis_y(), 1.65f);
        rigid_body::add_impulse_at_position(world, body, impulse, point);
        return;
    }
}

void Store::collapse_displays() {
    constexpr float tipping_speed = 3;
    const auto hits = world::contact_begin_events(world);
    for (uint32_t i = 0; i < hits.length && approach_speed > tipping_speed; i++) {
        const auto &hit = hits[i];
        if (hit.body_id_a != trolley && hit.body_id_b != trolley) continue;
        BodyId other = hit.body_id_a == trolley ? hit.body_id_b : hit.body_id_a;
        tip_rack(other);
    }

    for (Fixture &display : fixtures) {
        if (display.stock_begin >= display.stock_end || rigid_body::is_sleeping(world, display.body)) continue;
        for (size_t j = display.stock_begin; j < display.stock_end; j++)
            rigid_body::wake(world, objects[j].body);
        display.stock_end = display.stock_begin;
    }

    for (auto &stack : displays) {
        auto asleep = [&](BodyId body) { return rigid_body::is_sleeping(world, body); };
        if (std::all_of(stack.begin(), stack.end(), asleep)) continue;
        Vec3f center = rigid_body::get_position(world, trolley);
        float speed = vec3f::length(rigid_body::get_linear_velocity(world, trolley));
        for (BodyId body : stack) {
            rigid_body::wake(world, body);
            Vec3f delta = vec3f::subtract(rigid_body::get_position(world, body), center);
            if (speed < 5 || vec3f::squared_length(delta) > 26) continue;
            uint32_t seed = body * 2654435761u;
            float strength = scalar::min(speed, 16) * (0.3f + (seed >> 24) * 0.002f);
            Vec3f burst = vec3f::make(vec3f::x(delta) * 0.34f, 0.8f, ((seed >> 16) & 255) * 0.005f - 0.4f);
            rigid_body::add_linear_velocity(world, body, vec3f::scale(burst, strength));
        }
        stack.clear();
    }
}

float Store::record_impacts() {
    float impact = 0;
    constexpr unsigned hit_budget = 12;
    constexpr uint32_t cooldown_steps = 45;
    constexpr float trolley_threshold = 9, product_threshold = 13;
    ++tick;
    const auto hits = world::contact_begin_events(world);
    unsigned direct = 0, indirect = 0;
    for (uint32_t j = 0; j < hits.length; ++j) {
        const auto &hit = hits[j];
        const bool trolley_hit = hit.body_id_a == trolley || hit.body_id_b == trolley;
        if (!trolley_hit && indirect >= hit_budget) continue;
        if (hit.contact_index < 0) continue;
        auto &pair = world.contacts.contacts[hit.contact_index];
        const auto *manifold = contacts::find_manifold(world.contacts, pair, hit.sub_shape_id_a, hit.sub_shape_id_b);
        if (!manifold || !manifold->point_count) {
            if (trolley_hit) {
                const auto after = rigid_body::get_linear_velocity(world, trolley);
                const auto direction = vec3f::normalize(vec3f::subtract(approach, after));
                impact = scalar::max(impact, vec3f::dot(approach, direction));
            }
            continue;
        }
        float impulse = 0;
        Vec3f offset = vec3f::zero();
        for (uint32_t i = 0; i < manifold->point_count; i++) {
            impulse += manifold->points[i].normal_impulse;
            offset = vec3f::add(offset, vec3f::load(manifold->points[i].anchor_a));
        }
        float a = rigid_body::get_inverse_mass(world, hit.body_id_a), b = rigid_body::get_inverse_mass(world, hit.body_id_b);
        Vec3f normal = vec3f::load(manifold->normal);
        if (hit.body_id_a == trolley) normal = vec3f::negate(normal);
        float speed = impulse * (a + b);
        if (trolley_hit) {
            const float closing = -vec3f::dot(approach, normal);
            impact = scalar::max(impact, closing);
            if (direct >= hit_budget) continue;
            speed = scalar::max(speed, closing);
        }
        if (speed < (trolley_hit ? trolley_threshold : product_threshold)) continue;
        Float3 point;
        vec3f::store(point, vec3f::scale_and_add(rigid_body::get_center_of_mass_position(world, hit.body_id_a), offset,
                                                 1.f / manifold->point_count));
        auto record = [&](BodyId id, float inverse_mass) {
            if (id == trolley) return;
            auto &view = views[body_id::index(id)];
            if (tick < view.next_hit) return;
            const bool fixture = inverse_mass < .04f;
            if (!trolley_hit && (inverse_mass == 0 || (fixture && impulse < 100))) return;
            view.next_hit = tick + cooldown_steps;
            impacts.data[impacts.total++ % HIT_LIMIT] = {
                .point = point, .speed = scalar::min(speed, 24), .mesh = view.mesh, .fixture = fixture};
            if (trolley_hit) ++direct;
            else ++indirect;
        };
        record(hit.body_id_a, a);
        record(hit.body_id_b, b);
    }
    return impact;
}
