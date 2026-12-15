#include <algorithm>
#include <cmath>
#include <iterator>
#include <cstdint>
#include "models.h"
#include <cstdio>
#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

#include "sokol_app.h"
#include "sokol_gfx.h"
#include "sokol_glue.h"
#include "sokol_log.h"

#include "grocery.glsl.h"
#include "samples/app/vec.h"
#include "simulation.h"
#include "hud.h"
#include "effects.h"
#include "tumble/physics/collision/cast_utils.h"

using tumble::Float3;

static_assert(std::size(offsets) == MESH_COUNT + 1);
static sg_pipeline scene, ground_marks, post;
static sg_pass offscreen;
static sg_bindings screen;
static sg_image targets[3];
static int width;
static Effects effects;
static bool night;
static Instance grouped[(sizeof(Frame::instances) / sizeof(Instance)) + (sizeof(Frame::casters) / sizeof(uint16_t)) + MARK_LIMIT +
                        PARTICLE_LIMIT];

static void resize() {
    constexpr int height = 360;
    const int desired = std::clamp(int(height * sapp_widthf() / sapp_heightf()), 160, 1536);
    if (width == desired) return;
    if (width) {
        for (int i = 0; i < 2; i++) {
            sg_destroy_view(screen.views[i]);
            sg_destroy_view(offscreen.attachments.colors[i]);
        }
        sg_destroy_view(offscreen.attachments.depth_stencil);
        for (auto image : targets)
            sg_destroy_image(image);
    }
    width = desired;
    sg_image_desc image{};
    image.width = width;
    image.height = height;
    image.pixel_format = SG_PIXELFORMAT_RGBA8;
    image.usage.color_attachment = true;
    for (int i = 0; i < 2; i++) {
        targets[i] = sg_make_image(image);
        sg_view_desc attachment{}, texture{};
        attachment.color_attachment.image = targets[i];
        texture.texture.image = targets[i];
        offscreen.attachments.colors[i] = sg_make_view(attachment);
        screen.views[i] = sg_make_view(texture);
        offscreen.action.colors[i].load_action = SG_LOADACTION_CLEAR;
    }
    offscreen.action.colors[0].clear_value = {0.61f, 0.75f, 0.94f, 1};
    offscreen.action.colors[1].clear_value = {0.5f, 0.5f, 0.5f, 1};
    image.pixel_format = SG_PIXELFORMAT_DEPTH;
    image.usage = {};
    image.usage.depth_stencil_attachment = true;
    targets[2] = sg_make_image(image);
    sg_view_desc depth{};
    depth.depth_stencil_attachment.image = targets[2];
    offscreen.attachments.depth_stencil = sg_make_view(depth);
}

static sg_bindings bindings;

static bool show_hud = true;

static void show_ui(bool visible) {
    show_hud = visible;
#ifdef __EMSCRIPTEN__
    EM_ASM({ document.documentElement.classList.toggle("clean", !$0); }, visible);
    if (!visible) emscripten_set_window_title("Tumble | Grocery");
#else
    sapp_show_mouse(visible);
    if (!visible) sapp_set_window_title("Tumble | Grocery");
#endif
}

static void init() {
#ifdef __EMSCRIPTEN__
    show_ui(!EM_ASM_INT({ return document.documentElement.classList.contains("clean"); }));
#endif
    sg_desc gfx{};
    gfx.environment = sglue_environment();
    gfx.logger.func = slog_func;
    sg_setup(gfx);

    sg_image_desc colors{};
    colors.pixel_format = SG_PIXELFORMAT_RGBA8;
    colors.width = std::size(palette);
    colors.height = 1;
    colors.data.mip_levels[0] = SG_RANGE(palette);
    sg_view_desc map{};
    map.texture.image = sg_make_image(colors);
    bindings.views[VIEW_colormap] = sg_make_view(map);
    sg_sampler_desc sampler{};
    sampler.wrap_u = sampler.wrap_v = SG_WRAP_CLAMP_TO_EDGE;
    sampler.min_filter = sampler.mag_filter = SG_FILTER_NEAREST;
    bindings.samplers[SMP_nearest_map] = screen.samplers[SMP_pixels] = sg_make_sampler(sampler);

    sg_buffer_desc mesh{};
    mesh.data = SG_RANGE(vertices);
    bindings.vertex_buffers[0] = sg_make_buffer(mesh);
    mesh.data = SG_RANGE(indices);
    mesh.usage.index_buffer = true;
    bindings.index_buffer = sg_make_buffer(mesh);
    sg_buffer_desc stream{};
    stream.size = sizeof(grouped);
    stream.usage.write_transient = true;
    bindings.vertex_buffers[1] = sg_make_buffer(stream);

    sg_pipeline_desc pipeline{};
    pipeline.shader = sg_make_shader(scene_shader_desc(sg_query_backend()));
    pipeline.layout.buffers[1].stride = sizeof(Instance);
    pipeline.layout.buffers[1].step_func = SG_VERTEXSTEP_PER_INSTANCE;
    auto &attrs = pipeline.layout.attrs;
    attrs[ATTR_scene_point].format = SG_VERTEXFORMAT_SHORT4N;
    attrs[ATTR_scene_normal].format = SG_VERTEXFORMAT_BYTE4N;
    attrs[ATTR_scene_position] = {1, 0, SG_VERTEXFORMAT_FLOAT3};
    attrs[ATTR_scene_rotation] = {1, 0, SG_VERTEXFORMAT_FLOAT4};
    attrs[ATTR_scene_extent] = {1, 0, SG_VERTEXFORMAT_FLOAT3};
    attrs[ATTR_scene_tint] = {1, 0, SG_VERTEXFORMAT_UBYTE4N};
    attrs[ATTR_scene_mesh] = {1, 0, SG_VERTEXFORMAT_UINT};
    pipeline.index_type = SG_INDEXTYPE_UINT16;
    pipeline.color_count = 2;
    pipeline.colors[0].pixel_format = pipeline.colors[1].pixel_format = SG_PIXELFORMAT_RGBA8;
    pipeline.depth.pixel_format = SG_PIXELFORMAT_DEPTH;
    pipeline.depth.compare = SG_COMPAREFUNC_LESS_EQUAL;
    pipeline.depth.write_enabled = true;
    scene = sg_make_pipeline(pipeline);
    pipeline.depth.write_enabled = false;
    pipeline.depth.bias = -2;
    pipeline.depth.bias_slope_scale = -.5f;
    ground_marks = sg_make_pipeline(pipeline);
    sg_pipeline_desc resolve{};
    resolve.shader = sg_make_shader(post_shader_desc(sg_query_backend()));
    post = sg_make_pipeline(resolve);
    screen.views[VIEW_hud] = create_hud();
    start_simulation();
}

static camera_t camera(Float3 eye, Float3 target) {
    constexpr float zoom = 1.7f;
    const Float3 forward = vec::normalize(vec::subtract(target, eye));
    const Float3 right = vec::normalize(vec::cross(forward, {0, 1, 0}));
    const Float3 up = vec::cross(right, forward);
    const Float3 x = vec::scale(right, zoom * sapp_heightf() / sapp_widthf());
    const Float3 y = vec::scale(up, zoom);
    return {{eye.x, eye.y, eye.z},
            {x.x, x.y, x.z},
            {y.x, y.y, y.z},
            {forward.x, forward.y, forward.z},
            {effects.ripple.x, effects.ripple.y, effects.ripple.z, effects.ripple.w}};
}

static bool following = true;
static float orbit = -0.22f;
static float elevation = 4.4f;

static void event(const sapp_event *e) {
    if (e->type == SAPP_EVENTTYPE_UNFOCUSED) control(~0u, false);
    if (e->type == SAPP_EVENTTYPE_MOUSE_MOVE && (e->modifiers & SAPP_MODIFIER_LMB)) {
        following = false;
        orbit -= e->mouse_dx * 0.007f;
        elevation = fminf(11, fmaxf(1, elevation + e->mouse_dy * 0.025f));
    }
    bool down = e->type == SAPP_EVENTTYPE_KEY_DOWN;
    if ((!down && e->type != SAPP_EVENTTYPE_KEY_UP) || e->key_repeat) return;
    switch (e->key_code) {
    case SAPP_KEYCODE_W:
        control(GAS, down);
        break;
    case SAPP_KEYCODE_S:
        control(REVERSE, down);
        break;
    case SAPP_KEYCODE_A:
        control(LEFT, down);
        break;
    case SAPP_KEYCODE_D:
        control(RIGHT, down);
        break;
    case SAPP_KEYCODE_SPACE:
        control(BRAKE, down);
        break;
    case SAPP_KEYCODE_T:
        if (down) control(THREADS, true);
        break;
    case SAPP_KEYCODE_N:
        if (down) night = !night;
        break;
    case SAPP_KEYCODE_J:
        if (down) effects.shake = !effects.shake;
        break;
    case SAPP_KEYCODE_H:
        if (down) show_ui(!show_hud);
        break;
    case SAPP_KEYCODE_B:
    case SAPP_KEYCODE_R:
        if (down) {
            control(e->key_code == SAPP_KEYCODE_B ? RESTOCK : RESET, true);
            following = true;
            orbit = -0.22f;
            elevation = 4.4f;
        }
        break;
    default:
        break;
    }
}

static float clear_view(const Playback &sample, Float3 focus, Float3 eye) {
    using namespace tumble;
    float reach = 1;
    for (int i = 0; i < sample.to.fixture_count; i++) {
        const auto &bounds = sample.to.fixtures[i];
        const Instance obj = sample.pose(bounds.instance);
        const auto q = obj.rotation;
        const Float4 inverse = {-q.x, -q.y, -q.z, q.w};
        Float3 origin = vec::rotate(inverse, vec::subtract(focus, obj.position));
        Float3 delta = vec::rotate(inverse, vec::subtract(eye, focus));
        Vec3f half = vec3f::add(vec3f::load(bounds.half_size), vec3f::splat(.3f));
        float hit = cast_utils::ray_distance_to_box3({vec3f::load(origin), vec3f::load(delta), 1}, {vec3f::negate(half), half});
        reach = std::min(reach, hit);
    }
    return std::max(.43f, reach);
}

static bool contact_shadow(Instance &shadow, const Instance &item, Float3 half, Float3 eye) {
    float dx = item.position.x - eye.x, dz = item.position.z - eye.z;
    if (dx * dx + dz * dz > 36 * 36 || item.position.y > half.x + half.y + half.z + 1) return false;
    Float3 x = vec::rotate(item.rotation, {half.x, 0, 0});
    Float3 y = vec::rotate(item.rotation, {0, half.y, 0});
    Float3 z = vec::rotate(item.rotation, {0, 0, half.z});
    float gap = item.position.y - std::abs(x.y) - std::abs(y.y) - std::abs(z.y);
    if (gap >= 1) return false;
    auto horizontal = [](Float3 v) { return v.x * v.x + v.z * v.z; };
    Float3 axis = horizontal(x) > horizontal(z) ? x : z;
    if (horizontal(y) > horizontal(axis)) axis = y;
    float scale = 1.f / std::sqrt(horizontal(axis));
    float u = axis.x * scale, v = axis.z * scale;
    auto radius = [&](float a, float b) {
        return std::abs(a * x.x + b * x.z) + std::abs(a * y.x + b * y.z) + std::abs(a * z.x + b * z.z);
    };
    float w = radius(u, v), h = radius(-v, u);
    float blur = .14f + .35f * std::min(w, h);
    shadow = {{item.position.x, 0, item.position.z}, {u, v, blur, std::clamp(1 - gap, 0.f, 1.f)}, {w, 1, h}, 0, SHADOW};
    return true;
}

static void draw() {
    const Playback sample = playback();
    const Frame &frame = sample.to;
    if (!frame.count || sapp_width() <= 0 || sapp_height() <= 0) return;
    if (show_hud && sapp_frame_count() % 15 == 0) {
        char title[80];
        snprintf(title, sizeof(title), "Tumble | %d worker%s | %.2f ms | %d/%d awake", frame.workers,
                 frame.workers == 1 ? "" : "s", frame.milliseconds, frame.awake, frame.bodies);
#ifdef __EMSCRIPTEN__
        emscripten_set_window_title(title);
#else
        sapp_set_window_title(title);
#endif
    }
    const Instance car = sample.pose(0);
    static Float3 previous = car.position;
    static auto heading = car.rotation;
    static uint32_t generation = frame.generation;
    static float reach = 1;
    const float dt = fminf(float(sapp_frame_duration()), 0.05f);
    effects.update(sample, dt);
    float movement = vec::length(vec::subtract(previous, car.position));
    previous = car.position;
    if (generation != frame.generation || movement > 3) {
        heading = car.rotation;
        generation = frame.generation;
        reach = 1;
    }
    if (following && movement > 0.01f && movement < 3) orbit *= expf(-dt * 2.1f);
    heading = vec::quat_slerp(heading, car.rotation, 1 - expf(-dt * 9));
    const Float3 offset = vec::rotate(heading, {8.5f * sinf(orbit), 0, 8.5f * cosf(orbit)});
    Float3 eye = vec::add(car.position, offset);
    eye.x = std::clamp(eye.x, 1 - WALL, WALL - 1);
    eye.z = std::clamp(eye.z, 1 - WALL, WALL - 1);
    float distance = vec::length(vec::subtract(eye, car.position));
    eye.y = std::min(9.1f, car.position.y + elevation + 0.65f * (8.5f - distance));
    const float clear = clear_view(sample, vec::add(car.position, {0, .4f, 0}), eye);
    reach += (clear - reach) * (1 - expf(-dt * (clear < reach ? 15 : 4)));
    eye.x = car.position.x + (eye.x - car.position.x) * reach;
    eye.z = car.position.z + (eye.z - car.position.z) * reach;
    eye.y = std::min(9.1f, eye.y + 2.8f * (1 - reach));
    const float near_sign = std::clamp((4.f - std::abs(eye.z - SIGN_ROW)) * .35f, 0.f, 1.f);
    eye.y = std::min(eye.y, 9.1f - 3.3f * near_sign);
    Float3 target = vec::scale_and_add(car.position, offset, -.32f * reach);
    camera_t view = camera(eye, vec::add(target, effects.shake_offset()));
    Float3 beam = vec::rotate(car.rotation, {0, 0, -1});
    lighting_t light = {{car.position.x, car.position.z, beam.x, beam.z},
                        {effects.ripple.x, effects.ripple.y, effects.ripple.z, effects.ripple.w},
                        {night ? 1.f : 0.f, 0, 0, 0}};
    resize();
    update_hud(frame, show_hud, width);
    int counts[MESH_COUNT]{};
    int starts[MESH_COUNT]{};
    for (int i = 0; i < frame.count; i++)
        ++counts[frame.instances[i].mesh];
    for (int i = 1; i < MESH_COUNT; i++)
        starts[i] = starts[i - 1] + counts[i - 1];
    int fixture = 0, caster = 0;
    for (int i = 0; i < frame.count; i++) {
        Instance &item = grouped[starts[frame.instances[i].mesh]++];
        item = sample.pose(i);
        if (effects.flash[i]) item.color = (item.color & 0xffffff) | FLASH;
        bool structure = fixture < frame.fixture_count && frame.fixtures[fixture].instance == i;
        bool body = caster < frame.caster_count && frame.casters[caster] == i;
        if (!structure && !body) continue;
        if (body) ++caster;
        Float3 half = structure ? frame.fixtures[fixture++].half_size : vec::scale(item.size, .5f);
        if (contact_shadow(grouped[starts[SHADOW]], item, half, eye)) {
            ++starts[SHADOW];
            ++counts[SHADOW];
        }
    }
    counts[DECAL] = effects.draw_marks(grouped + starts[SHADOW]);
    starts[DECAL] = starts[SHADOW] + counts[DECAL];
    counts[MOTES] = effects.draw_particles(grouped + starts[DECAL]);
    starts[MOTES] = starts[DECAL] + counts[MOTES];
    sg_write_buffer_desc upload{};
    upload.src.data = {grouped, starts[MOTES] * sizeof(Instance)};
    upload.dst.buffer = bindings.vertex_buffers[1];
    sg_write_buffer_transient(upload);
    auto apply = [&](sg_pipeline pipeline) {
        sg_apply_pipeline(pipeline);
        sg_apply_uniforms(UB_camera, SG_RANGE(view));
        sg_apply_uniforms(UB_lighting, SG_RANGE(light));
    };
    auto batch = [&](int i) {
        if (!counts[i]) return;
        bindings.vertex_buffer_offsets[1] = (starts[i] - counts[i]) * sizeof(Instance);
        sg_apply_bindings(bindings);
        sg_draw(offsets[i], offsets[i + 1] - offsets[i], counts[i]);
    };
    offscreen.action.depth.store_action = SG_STOREACTION_STORE;
    sg_begin_pass(offscreen);
    apply(scene);
    batch(FLOOR);
    sg_end_pass();
    sg_pass overlay = offscreen;
    overlay.action.colors[0].load_action = overlay.action.colors[1].load_action = SG_LOADACTION_LOAD;
    overlay.action.depth.load_action = SG_LOADACTION_LOAD;
    overlay.action.depth.store_action = SG_STOREACTION_DONTCARE;
    sg_begin_pass(overlay);
    apply(ground_marks);
    batch(SHADOW);
    batch(DECAL);
    apply(scene);
    for (int i = 0; i < MESH_COUNT; i++)
        if (i != FLOOR && i != SHADOW && i != DECAL) batch(i);
    sg_end_pass();
    sg_pass pass{};
    pass.swapchain = sglue_swapchain();
    sg_begin_pass(pass);
    sg_apply_pipeline(post);
    sg_apply_bindings(screen);
    sg_draw(0, 3, 1);
    sg_end_pass();
    sg_commit();
}

static void cleanup() {
    stop_simulation();
    sg_shutdown();
}

sapp_desc sokol_main(int, char **) {
    sapp_desc app{};
    app.init_cb = init;
    app.event_cb = event;
    app.frame_cb = draw;
    app.cleanup_cb = cleanup;
    app.width = 1280;
    app.height = 720;
    app.window_title = "Tumble | Grocery";
    app.logger.func = slog_func;
    return app;
}
