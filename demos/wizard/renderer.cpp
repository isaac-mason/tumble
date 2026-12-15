#include "renderer.h"
#include "layout.h"
#include "draw_math.h"
#include "models.h"
#include "hud.h"

#include "sokol_app.h"
#include "sokol_gfx.h"
#include "sokol_glue.h"
#include "sokol_log.h"
#include "wizard.glsl.h"

#include <algorithm>
#include <cmath>
#include <iterator>

using tumble::Float3;

static_assert(std::size(offsets) == MESH_COUNT + 1);
static sg_pipeline scene, ground_marks, outline;
static sg_pass offscreen;
static sg_bindings screen;
static sg_image targets[3];
static int width;
static Instance grouped[MAX_DRAW];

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

    sg_sampler_desc sampler{};
    sampler.wrap_u = sampler.wrap_v = SG_WRAP_CLAMP_TO_EDGE;
    sampler.min_filter = sampler.mag_filter = SG_FILTER_NEAREST;
    screen.samplers[SMP_pixels] = sg_make_sampler(sampler);

    make_meshes();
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
    attrs[ATTR_scene_point].format = SG_VERTEXFORMAT_FLOAT3;
    attrs[ATTR_scene_normal].format = SG_VERTEXFORMAT_FLOAT3;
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
    resolve.shader = sg_make_shader(outline_shader_desc(sg_query_backend()));
    outline = sg_make_pipeline(resolve);
    screen.views[VIEW_hud] = create_hud();
}

static camera_t camera(Float3 eye, Float3 target) {
    constexpr float zoom = 1.49f;
    const Float3 forward = vec::normalize(vec::subtract(target, eye));
    const Float3 right = vec::normalize(vec::cross(forward, {0, 1, 0}));
    const Float3 up = vec::cross(right, forward);
    const Float3 x = vec::scale(right, zoom * sapp_heightf() / sapp_widthf());
    const Float3 y = vec::scale(up, zoom);
    return {{eye.x, eye.y, eye.z}, {x.x, x.y, x.z}, {y.x, y.y, y.z}, {forward.x, forward.y, forward.z}};
}

static lighting_t lighting(const Frame &frame, Float3 eye, bool night) {
    lighting_t light{};
    auto set = [](float *dst, Float3 p, float w) {
        dst[0] = p.x;
        dst[1] = p.y;
        dst[2] = p.z;
        dst[3] = w;
    };
    set(light.viewer, eye, night ? 1.f : 0.f);
    int lamp = 0;
    for (int i = 0; i < frame.count && lamp < 6; ++i) {
        const Instance &item = frame.instances[i];
        if (item.color >> 24 == LANTERN) set(light.lamps[lamp++], item.position, 1);
    }
    auto illuminate = [&](Float3 p, float radius, Spell spell) {
        const uint32_t rgb = colors[spell];
        set(light.fire, p, radius);
        set(light.hue, {(rgb >> 16) / 255.f, ((rgb >> 8) & 255) / 255.f, (rgb & 255) / 255.f}, 1);
    };
    auto zone = [&](Zone z, Spell type) {
        if (z.tick) illuminate(z.center, z.radius, type);
    };
    zone(frame.lights.lift, LEVITATE);
    zone(frame.lights.hole, BLACK_HOLE);
    zone(frame.lights.ice, FREEZE);
    if (frame.flights) {
        const Flight &last = frame.flight[frame.flights - 1];
        illuminate(last.position, 6, last.spell);
    }
    uint32_t recent = 0;
    for (const Zone &blast : frame.lights.blasts) {
        if (blast.tick <= recent || frame.tick - blast.tick > 32) continue;
        recent = blast.tick;
        float strength = expf(-5.f * (frame.tick - recent) * STEP);
        illuminate(blast.center, strength * blast.radius * 3, FIREBALL);
    }
    return light;
}

struct Batches {
    int counts[MESH_COUNT]{};
    int ends[MESH_COUNT]{};

    void upload(const Playback &sample, Aim view, Float3 eye) {
        const Frame &frame = sample.to;
        for (int i = 0; i < frame.count; ++i)
            ++counts[frame.instances[i].mesh];
        Instance held[MAX_STAFF];
        int held_count = viewmodel(sample, view, eye, held);
        for (int i = 0; i < held_count; ++i)
            ++counts[held[i].mesh];
        for (int i = 1; i < MESH_COUNT; ++i)
            ends[i] = ends[i - 1] + counts[i - 1];
        for (int i = 0; i < frame.count; ++i) {
            Instance item = sample.pose(i);
            grouped[ends[item.mesh]++] = item;
            if (item.mesh >= FLOOR || item.position.y > 3 || item.position.y < 0 || std::abs(item.position.x) > layout::cliff ||
                std::abs(item.position.z) > layout::cliff || item.color >> 24 == SKY) continue;
            float width = std::min(item.size.x + .65f, 5.f), depth = std::min(item.size.z + .65f, 5.f);
            grouped[ends[SHADOW]++] = {{item.position.x, 0, item.position.z}, {0, 0, 0, 1}, {width, 1, depth}, 0, SHADOW};
            ++counts[SHADOW];
        }
        for (int i = 0; i < held_count; ++i)
            grouped[ends[held[i].mesh]++] = held[i];
        counts[MOTES] = effects(frame, grouped + ends[SHADOW]);
        ends[MOTES] = ends[SHADOW] + counts[MOTES];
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

void render(const Playback &sample, const View &settings) {
    const Frame &frame = sample.to;
    const Float3 eye = vec::lerp(sample.from.eye, frame.eye, sample.fraction);
    const camera_t view = camera(eye, vec::add(eye, settings.aim.direction()));
    const lighting_t light = lighting(frame, eye, settings.night);
    resize();
    const bool show_hud = update_hud(frame, width);
    Batches batches;
    batches.upload(sample, settings.aim, eye);
    auto apply = [&](sg_pipeline pipeline) {
        sg_apply_pipeline(pipeline);
        sg_apply_uniforms(UB_camera, SG_RANGE(view));
        sg_apply_uniforms(UB_lighting, SG_RANGE(light));
    };
    offscreen.action.depth = {SG_LOADACTION_CLEAR, SG_STOREACTION_DONTCARE, 0};
    sg_begin_pass(offscreen);
    apply(scene);
    batches.draw(FLOOR);
    apply(ground_marks);
    batches.draw(SHADOW);
    apply(scene);
    batches.draw(BLOCK);
    batches.draw(DRUM);
    batches.draw(BALL);
    batches.draw(MOTES);
    sg_end_pass();
    sg_pass pass{};
    pass.swapchain = sglue_swapchain();
    sg_begin_pass(pass);
    sg_apply_pipeline(outline);
    display_t display = {{sapp_widthf(), sapp_heightf(), show_hud ? 1.f : 0.f, 0}};
    sg_apply_uniforms(UB_display, SG_RANGE(display));
    sg_apply_bindings(screen);
    sg_draw(0, 3, 1);
    sg_end_pass();
    sg_commit();
}

void stop_renderer() { sg_shutdown(); }
