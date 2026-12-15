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

#include "app.h"
#include "samples/app/vec.h"
#include "simulation.h"
#include "hud.h"

using tumble::Float3;

static_assert(std::size(offsets) == MESH_COUNT + 1);
static sg_pipeline scene, ground_marks, post;
static sg_pass offscreen;
static sg_bindings screen;
static sg_image targets[3];
static int width;
bool night;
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

bool show_hud = true;

void show_ui(bool visible) {
    show_hud = visible;
#ifdef __EMSCRIPTEN__
    EM_ASM({ document.documentElement.classList.toggle("clean", !$0); }, visible);
    if (!visible) emscripten_set_window_title(TITLE);
#else
    sapp_show_mouse(visible);
    if (!visible) sapp_set_window_title(TITLE);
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
    start_simulation();
}

camera_t camera(Float3 eye, Float3 target, tumble::Float4 ripple, float zoom) {
    const Float3 forward = vec::normalize(vec::subtract(target, eye));
    const Float3 right = vec::normalize(vec::cross(forward, {0, 1, 0}));
    const Float3 up = vec::cross(right, forward);
    const Float3 x = vec::scale(right, zoom * sapp_heightf() / sapp_widthf());
    const Float3 y = vec::scale(up, zoom);
    return {{eye.x, eye.y, eye.z},
            {x.x, x.y, x.z},
            {y.x, y.y, y.z},
            {forward.x, forward.y, forward.z},
            {ripple.x, ripple.y, ripple.z, ripple.w}};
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
    Draw draw;
    prepare(draw, sample, grouped);
    auto &counts = draw.counts;
    auto &starts = draw.starts;
    offscreen.action.colors[0].clear_value = draw.sky;
    resize();
    update_hud(frame, show_hud, width);
    sg_write_buffer_desc upload{};
    upload.src.data = {grouped, starts[MOTES] * sizeof(Instance)};
    upload.dst.buffer = bindings.vertex_buffers[1];
    sg_write_buffer_transient(upload);
    auto apply = [&](sg_pipeline pipeline) {
        sg_apply_pipeline(pipeline);
        sg_apply_uniforms(UB_camera, SG_RANGE(draw.view));
        sg_apply_uniforms(UB_lighting, SG_RANGE(draw.light));
    };
    auto batch = [&](int i) {
        if (!counts[i]) return;
        bindings.vertex_buffer_offsets[1] = (starts[i] - counts[i]) * sizeof(Instance);
        sg_apply_bindings(bindings);
        sg_draw(offsets[i], offsets[i + 1] - offsets[i], counts[i]);
    };
    offscreen.action.depth = {SG_LOADACTION_CLEAR, SG_STOREACTION_STORE, 0};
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
    app.window_title = TITLE;
    app.logger.func = slog_func;
    return app;
}
