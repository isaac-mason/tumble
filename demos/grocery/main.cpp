#include <initializer_list>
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

using tumble::Float3;

static sg_pipeline scene;
static sg_bindings bindings;

static void init() {
    sg_desc gfx{};
    gfx.environment = sglue_environment();
    gfx.logger.func = slog_func;
    sg_setup(gfx);

    struct Vertex {
        Float3 point;
        Float3 normal;
    };
    Vertex vertices[36];
    int index = 0;
    for (Float3 normal : {Float3{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}) {
        Float3 u = normal.y ? Float3{1, 0, 0} : Float3{0, 1, 0};
        Float3 v = vec::cross(normal, u);
        for (int corner : {0, 1, 3, 0, 3, 2}) {
            Float3 p = vec::scale_and_add(vec::scale(normal, 0.5f), u, corner & 1 ? 0.5f : -0.5f);
            vertices[index++] = {vec::scale_and_add(p, v, corner & 2 ? 0.5f : -0.5f), normal};
        }
    }
    sg_buffer_desc mesh{};
    mesh.data = SG_RANGE(vertices);
    bindings.vertex_buffers[0] = sg_make_buffer(mesh);
    sg_buffer_desc stream{};
    stream.size = sizeof(Frame::instances);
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
    pipeline.depth.compare = SG_COMPAREFUNC_LESS_EQUAL;
    pipeline.depth.write_enabled = true;
    scene = sg_make_pipeline(pipeline);
    start_simulation();
}

static camera_t camera(Float3 eye, Float3 target) {
    const Float3 forward = vec::normalize(vec::subtract(target, eye));
    const Float3 right = vec::normalize(vec::cross(forward, {0, 1, 0}));
    const Float3 up = vec::cross(right, forward);
    const Float3 x = vec::scale(right, 1.7f * sapp_heightf() / sapp_widthf());
    const Float3 y = vec::scale(up, 1.7f);
    return {{eye.x, eye.y, eye.z}, {x.x, x.y, x.z}, {y.x, y.y, y.z}, {forward.x, forward.y, forward.z}};
}

static float orbit;
static float elevation = 4.4f;

static void event(const sapp_event *e) {
    if (e->type == SAPP_EVENTTYPE_UNFOCUSED) control(~0u, false);
    if (e->type == SAPP_EVENTTYPE_MOUSE_MOVE && (e->modifiers & SAPP_MODIFIER_LMB)) {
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
    case SAPP_KEYCODE_R:
        if (down) {
            control(RESET, true);
            orbit = 0;
            elevation = 4.4f;
        }
        break;
    default:
        break;
    }
}

static void draw() {
    const Frame &frame = latest_frame();
    if (!frame.count) return;
    if (sapp_frame_count() % 15 == 0) {
        char title[80];
        snprintf(title, sizeof(title), "Tumble | %d workers | %.2f ms | %d/%d awake", frame.workers, frame.milliseconds,
                 frame.awake, frame.bodies);
#ifdef __EMSCRIPTEN__
        emscripten_set_window_title(title);
#else
        sapp_set_window_title(title);
#endif
    }
    const Instance &car = frame.instances[0];
    const Float3 offset = vec::rotate(car.rotation, {8.5f * sinf(orbit), elevation, 8.5f * cosf(orbit)});
    const camera_t view =
        camera(vec::add(car.position, offset), vec::scale_and_add(car.position, {offset.x, 0, offset.z}, -0.32f));
    sg_update_buffer(bindings.vertex_buffers[1], {frame.instances, frame.count * sizeof(Instance)});
    sg_pass pass{};
    pass.swapchain = sglue_swapchain();
    pass.action.colors[0].clear_value = {0.12f, 0.17f, 0.28f, 1};
    sg_begin_pass(pass);
    sg_apply_pipeline(scene);
    sg_apply_bindings(bindings);
    sg_apply_uniforms(UB_camera, SG_RANGE(view));
    sg_draw(0, 36, frame.count);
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
