#include <initializer_list>
#include <cstdio>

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
    for (Float3 normal : {Float3{1,0,0}, {-1,0,0}, {0,1,0}, {0,-1,0}, {0,0,1}, {0,0,-1}}) {
        Float3 u = normal.y ? Float3{1,0,0} : Float3{0,1,0};
        Float3 v = vec::cross(normal, u);
        for (int corner : {0,1,3,0,3,2}) {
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
    const Float3 right = vec::normalize(vec::cross(forward, {0,1,0}));
    const Float3 up = vec::cross(right, forward);
    const Float3 x = vec::scale(right, 1.7f * sapp_heightf() / sapp_widthf());
    const Float3 y = vec::scale(up, 1.7f);
    return {{eye.x,eye.y,eye.z}, {x.x,x.y,x.z}, {y.x,y.y,y.z}, {forward.x,forward.y,forward.z}};
}

static void draw() {
    const Frame &frame = latest_frame();
    if (!frame.count) return;
    if (sapp_frame_count() % 15 == 0) {
        char title[80];
        snprintf(title, sizeof(title), "Tumble | %d workers | %.2f ms", frame.workers, frame.milliseconds);
        sapp_set_window_title(title);
    }
    const camera_t view = camera({12,14,19}, {0,5,0});
    sg_update_buffer(bindings.vertex_buffers[1], {frame.instances, frame.count * sizeof(Instance)});
    sg_pass pass{};
    pass.swapchain = sglue_swapchain();
    pass.action.colors[0].clear_value = {0.12f,0.17f,0.28f,1};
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
    app.frame_cb = draw;
    app.cleanup_cb = cleanup;
    app.width = 1280;
    app.height = 720;
    app.window_title = "Tumble | Grocery";
    app.logger.func = slog_func;
    return app;
}
