#include "renderer.h"
#include "draw_math.h"
#include "effects.h"
#include "models.h"

#include "sokol_app.h"
#include "sokol_gfx.h"
#include "sokol_glue.h"
#include "sokol_log.h"
#include "grocery.glsl.h"
#include "hud.h"

#include <algorithm>
#include <cmath>
#include <iterator>

using tumble::Float3;

static_assert(std::size(offsets) == MESH_COUNT + 1);
static sg_pipeline scene, ground_marks, post;
static sg_pass offscreen;
static sg_bindings screen;
static sg_image targets[3];
static int width;
static Effects effects;
static Instance grouped[Frame::max_instances + Frame::max_casters + MARK_LIMIT + PARTICLE_LIMIT];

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

void init_renderer() {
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
    pipeline.depth.compare = SG_COMPAREFUNC_GREATER_EQUAL;
    pipeline.depth.write_enabled = true;
    scene = sg_make_pipeline(pipeline);
    pipeline.depth.write_enabled = false;
    pipeline.depth.bias = 2;
    pipeline.depth.bias_slope_scale = .5f;
    ground_marks = sg_make_pipeline(pipeline);
    sg_pipeline_desc resolve{};
    resolve.shader = sg_make_shader(post_shader_desc(sg_query_backend()));
    post = sg_make_pipeline(resolve);
    screen.views[VIEW_hud] = create_hud();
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

struct Batches {
    int counts[MESH_COUNT]{};
    int ends[MESH_COUNT]{};

    void upload(const Playback &sample, Float3 eye) {
        const auto &frame = sample.to;
        for (int i = 0; i < frame.count; i++)
            ++counts[frame.instances[i].mesh];
        for (int i = 1; i < MESH_COUNT; i++)
            ends[i] = ends[i - 1] + counts[i - 1];
        int fixture = 0, caster = 0;
        for (int i = 0; i < frame.count; i++) {
            Instance &item = grouped[ends[frame.instances[i].mesh]++];
            item = sample.pose(i);
            bool structure = fixture < frame.fixture_count && frame.fixtures[fixture].instance == i;
            bool body = caster < frame.caster_count && frame.casters[caster] == i;
            if (!structure && !body) continue;
            if (body) ++caster;
            Float3 half = structure ? frame.fixtures[fixture++].half_size : vec::scale(item.size, .5f);
            if (contact_shadow(grouped[ends[SHADOW]], item, half, eye)) {
                ++ends[SHADOW];
                ++counts[SHADOW];
            }
        }
        counts[DECAL] = effects.draw_marks(grouped + ends[SHADOW]);
        ends[DECAL] = ends[SHADOW] + counts[DECAL];
        counts[MOTES] = effects.draw_particles(grouped + ends[DECAL]);
        ends[MOTES] = ends[DECAL] + counts[MOTES];
        sg_write_buffer_desc upload{};
        upload.src.data = {grouped, ends[MOTES] * sizeof(Instance)};
        upload.dst.buffer = bindings.vertex_buffers[1];
        sg_write_buffer_transient(upload);
    }
    void draw(int i) const {
        if (!counts[i]) return;
        bindings.vertex_buffer_offsets[1] = (ends[i] - counts[i]) * sizeof(Instance);
        sg_apply_bindings(bindings);
        sg_draw(offsets[i], offsets[i + 1] - offsets[i], counts[i]);
    }
};

void render(const Playback &sample, const View &settings, float dt) {
    effects.update(sample, dt);
    const auto &frame = sample.to;
    const Instance car = sample.pose(Frame::truck);
    camera_t view = camera(settings.eye, settings.target);
    Float3 beam = vec::rotate(car.rotation, {0, 0, -1});
    lighting_t light = {{car.position.x, car.position.z, beam.x, beam.z},
                        {effects.ripple.x, effects.ripple.y, effects.ripple.z, effects.ripple.w},
                        {settings.night ? 1.f : 0.f, 0, 0, 0}};
    resize();
    update_hud(frame, settings.show_hud, width);
    Batches batches;
    batches.upload(sample, settings.eye);
    auto apply = [&](sg_pipeline pipeline) {
        sg_apply_pipeline(pipeline);
        sg_apply_uniforms(UB_camera, SG_RANGE(view));
        sg_apply_uniforms(UB_lighting, SG_RANGE(light));
    };
    offscreen.action.depth = {SG_LOADACTION_CLEAR, SG_STOREACTION_STORE, 0};
    sg_begin_pass(offscreen);
    apply(scene);
    batches.draw(FLOOR);
    sg_end_pass();
    sg_pass overlay = offscreen;
    overlay.action.colors[0].load_action = overlay.action.colors[1].load_action = SG_LOADACTION_LOAD;
    overlay.action.depth.load_action = SG_LOADACTION_LOAD;
    overlay.action.depth.store_action = SG_STOREACTION_DONTCARE;
    sg_begin_pass(overlay);
    apply(ground_marks);
    batches.draw(SHADOW);
    batches.draw(DECAL);
    apply(scene);
    for (int i = 0; i < MESH_COUNT; i++)
        if (i != FLOOR && i != SHADOW && i != DECAL) batches.draw(i);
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

void stop_renderer() { sg_shutdown(); }
