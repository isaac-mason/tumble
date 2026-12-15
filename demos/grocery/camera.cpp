#include "renderer.h"
#include "layout.h"
#include "draw_math.h"
#include "tumble/physics/collision/cast_utils.h"

#include <algorithm>

using tumble::Float3;

static constexpr float chase_distance = 8.5f, max_height = 9.1f;
static constexpr float default_orbit = -.22f, default_elevation = 4.4f;
static bool following = true;
static float orbit = default_orbit;
static float elevation = default_elevation;

void orbit_camera(float dx, float dy) {
    following = false;
    orbit -= dx * .007f;
    elevation = std::clamp(elevation + dy * .025f, 1.f, 11.f);
}

void reset_camera() {
    following = true;
    orbit = default_orbit;
    elevation = default_elevation;
}

static float clear_view(const Playback &sample, Float3 focus, Float3 eye) {
    using namespace tumble;
    float reach = 1;
    for (int i = 0; i < sample.to.fixture_count; i++) {
        const auto &bounds = sample.to.fixtures[i];
        const Instance fixture = sample.pose(bounds.instance);
        const auto q = fixture.rotation;
        const Float4 inverse = {-q.x, -q.y, -q.z, q.w};
        Float3 origin = vec::rotate(inverse, vec::subtract(focus, fixture.position));
        Float3 delta = vec::rotate(inverse, vec::subtract(eye, focus));
        Vec3f half = vec3f::add(vec3f::load(bounds.half_size), vec3f::splat(.3f));
        float hit = cast_utils::ray_distance_to_box3({vec3f::load(origin), vec3f::load(delta), 1}, {vec3f::negate(half), half});
        reach = std::min(reach, hit);
    }
    return std::max(.43f, reach);
}

View chase_camera(const Playback &sample, float dt) {
    const Frame &frame = sample.to;
    const Instance car = sample.pose(Frame::truck);
    static Float3 previous = car.position;
    static auto heading = car.rotation;
    static uint32_t generation = frame.generation;
    static float reach = 1;
    float movement = vec::length(vec::subtract(previous, car.position));
    previous = car.position;
    if (generation != frame.generation || movement > 3) {
        heading = car.rotation;
        generation = frame.generation;
        reach = 1;
    }
    if (following && movement > 0.01f && movement < 3) orbit *= expf(-dt * 2.1f);
    heading = vec::quat_slerp(heading, car.rotation, 1 - expf(-dt * 9));
    const Float3 offset = vec::rotate(heading, {chase_distance * sinf(orbit), 0, chase_distance * cosf(orbit)});
    Float3 eye = vec::add(car.position, offset);
    eye.x = std::clamp(eye.x, 1 - layout::WALL, layout::WALL - 1);
    eye.z = std::clamp(eye.z, 1 - layout::WALL, layout::WALL - 1);
    float distance = vec::length(vec::subtract(eye, car.position));
    eye.y = std::min(max_height, car.position.y + elevation + 0.65f * (chase_distance - distance));
    const float clear = clear_view(sample, vec::add(car.position, {0, .4f, 0}), eye);
    reach += (clear - reach) * (1 - expf(-dt * (clear < reach ? 15 : 4)));
    eye.x = car.position.x + (eye.x - car.position.x) * reach;
    eye.z = car.position.z + (eye.z - car.position.z) * reach;
    eye.y = std::min(max_height, eye.y + 2.8f * (1 - reach));
    const float near_sign = std::clamp((4.f - std::abs(eye.z - layout::SIGN_ROW)) * .35f, 0.f, 1.f);
    eye.y = std::min(eye.y, max_height - 3.3f * near_sign);
    Float3 target = vec::scale_and_add(car.position, offset, -.32f * reach);
    return {.eye = eye, .target = target};
}
