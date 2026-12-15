#include "renderer.h"
#include "draw_math.h"
#include "models.h"

#include "sokol_app.h"
#include "sokol_gfx.h"
#include "sokol_glue.h"
#include "sokol_log.h"
#include "racing.glsl.h"
#include "hud.h"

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
static std::vector<Instance> items;
constexpr int max_draws = 2 * cells * 40 + 2500;
static Instance grouped[max_draws];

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
    resolve.shader = sg_make_shader(outline_shader_desc(sg_query_backend()));
    outline = sg_make_pipeline(resolve);
    screen.views[VIEW_hud] = create_hud();
}

static camera_t camera(View view, bool editor) {
    if (editor) {
        return {{0, 100, 0, 1}, {1.f / 320, 0, 0}, {0, 0, -1.f / 180}, {0, -1, 0}};
    }
    constexpr float zoom = 1.78f;
    Float3 forward = vec::normalize(vec::subtract(view.target, view.eye));
    Float3 right = vec::normalize(vec::cross(forward, {0, 1, 0}));
    Float3 up = vec::cross(right, forward);
    Float3 x = vec::scale(right, zoom * sapp_heightf() / sapp_widthf());
    Float3 y = vec::scale(up, zoom);
    return {{view.eye.x, view.eye.y, view.eye.z}, {x.x, x.y, x.z}, {y.x, y.y, y.z}, {forward.x, forward.y, forward.z}};
}

static void shadow(const Instance &item, float scale) {
    Float3 p = item.position;
    p.y = .033f;
    items.push_back({p, item.rotation, {item.size.x * scale, 1, item.size.z * scale}, tint(0x232537), SHADOW});
}

static void collect(const Playback &sample, const Editor &editor, View view, float dt) {
    items.clear();
    for (const auto &item : editor.circuit.scenery) {
        if (editor.active) {
            if (item.mesh == TREE || item.mesh == STAND || item.mesh == ARCH) continue;
        } else if (item.mesh == TREE || item.mesh == STAND) {
            float d = vec::length(vec::subtract(item.position, view.eye));
            if (d < 8 || d > 195) continue;
            shadow(item, 1.45f);
        }
        items.push_back(item);
    }
    if (editor.active) {
        for (const auto &toy : editor.circuit.toys) items.push_back(toy.model);
        return;
    }
    for (int i = 0; i < sample.to.count; ++i) {
        Instance item = sample.pose(i);
        items.push_back(item);
        if (item.color >> 24 == GHOST || item.mesh == WHEEL || (item.mesh == BLOCK && item.color >> 24 != WOOD)) continue;
        if (item.mesh != RACER && item.position.y > 2) continue;
        if (item.mesh == RACER) {
            Float3 forward = vec::rotate(item.rotation, {0, 0, 1});
            item.rotation = vec::quat_axis_angle({0, 1, 0}, atan2f(forward.x, forward.z));
        } else item.rotation = identity;
        shadow(item, item.mesh == RACER ? 1.46f : 1.35f);
    }
    effects(sample, dt, items);
}

struct Batches {
    int counts[MESH_COUNT]{};
    int ends[MESH_COUNT]{};

    void upload() {
        for (auto &item : items) ++counts[item.mesh];
        for (int i = 1; i < MESH_COUNT; ++i) ends[i] = ends[i - 1] + counts[i - 1];
        for (auto &item : items) grouped[ends[item.mesh]++] = item;
        sg_write_buffer_desc data{};
        data.src.data = {grouped, items.size() * sizeof(Instance)};
        data.dst.buffer = bindings.vertex_buffers[1];
        sg_write_buffer_transient(data);
    }

    void draw(int mesh) const {
        if (!counts[mesh]) return;
        bindings.vertex_buffer_offsets[1] = (ends[mesh] - counts[mesh]) * sizeof(Instance);
        sg_apply_bindings(bindings);
        sg_draw(offsets[mesh], offsets[mesh + 1] - offsets[mesh], counts[mesh]);
    }
};

void render(const Playback &sample, const Editor &editor, View view, float dt) {
    resize();
    update_hud(sample, editor);
    collect(sample, editor, view, dt);
    Batches batches;
    batches.upload();
    auto lens = camera(view, editor.active);
    float night = view.night && !editor.active ? 1 : 0;
    lighting_t light{};
    light.options[0] = night;
    light.options[1] = editor.active ? 1 : 0;
    if (night) {
        static_assert(std::size(light.rigs) == racers);
        int count = sample.to.race ? racers : 1;
        light.options[3] = float(count);
        for (int i = 0; i < count; ++i) {
            auto body = sample.pose(i ? sample.to.standings[i].instance : 0);
            Float3 beam = vec::rotate(body.rotation, {0, 0, 1});
            light.rigs[i][0] = body.position.x;
            light.rigs[i][1] = body.position.z;
            light.rigs[i][2] = beam.x;
            light.rigs[i][3] = beam.z;
            light.heights[i][0] = body.position.y;
        }
    }
    auto apply = [&](sg_pipeline pipeline) {
        sg_apply_pipeline(pipeline);
        sg_apply_uniforms(UB_camera, SG_RANGE(lens));
        sg_apply_uniforms(UB_lighting, SG_RANGE(light));
    };
    offscreen.action.depth = {SG_LOADACTION_CLEAR, SG_STOREACTION_DONTCARE, 0};
    sg_begin_pass(offscreen);
    apply(scene);
    batches.draw(LAWN);
    for (int i = 0; i < LAWN; ++i) batches.draw(i);
    apply(ground_marks);
    batches.draw(SHADOW);
    batches.draw(SKID);
    batches.draw(SMOKE);
    sg_end_pass();

    sg_pass pass{};
    pass.swapchain = sglue_swapchain();
    sg_begin_pass(pass);
    sg_apply_pipeline(outline);
    display_t display = {{night, lens.forward[0], lens.forward[1], lens.forward[2]}};
    sg_apply_uniforms(UB_display, SG_RANGE(display));
    sg_apply_bindings(screen);
    sg_draw(0, 3, 1);
    sg_end_pass();
    sg_commit();
}

void stop_renderer() { sg_shutdown(); }
