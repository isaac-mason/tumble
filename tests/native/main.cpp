#include <stdio.h>
#include <string.h>

#include "tumble/config.h"
#include "digest.h"
#include "harness.h"
#include "util/out_of_memory.h"

#ifdef TUMBLE_DEBUG
#include "physics/constraints/constraint_test_scene.h"
#include "tumble/physics/constraints/slider_constraint.h"
#endif

// ctest runs each test in a process of its own: `tumble_tests <name>`. `--list` prints the names, `--digest` the digest,
// `--out-of-memory` traps (ctest expects it to)
#ifdef TUMBLE_DEBUG
void query_during_contact();

static void slider_after_body_removal() {
    ConstraintScene scene = make_constraint_scene();
    BodyId a = add_body(scene, MotionType::STATIC, {0, 0, 0});
    BodyId b = add_body(scene, MotionType::DYNAMIC, {1, 0, 0});
    ConstraintId id = slider_constraint::create(*scene.world, a, b, {});
    const SliderConstraint slider = *slider_constraint::get(*scene.world, id);
    rigid_body::remove(*scene.world, b);
    fputs("reading slider position\n", stderr);
    slider_constraint::get_current_position(*scene.world, slider);
    release_constraint_scene(scene);
}
#endif

int main(int argc, char **argv) {
#ifdef TUMBLE_DEBUG
    if (argc == 2 && strcmp(argv[1], "--slider-after-body-removal") == 0) {
        slider_after_body_removal();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--query-during-contact") == 0) {
        query_during_contact();
        return 0;
    }
#endif
    if (argc == 2 && strcmp(argv[1], "--out-of-memory") == 0) {
        out_of_memory_traps();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--list") == 0) {
        for (uint32_t i = 0; i < test_count(); i++) printf("%s\n", test_name(i));
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--digest") == 0) {
        printf("simd backend: %s\n", TUMBLE_SIMD_BACKEND_NAME);
        printf("digest: %08x\n", digest());
        return 0;
    }
    if (argc != 2) {
        fprintf(stderr, "usage: %s <test> | --list | --digest\n", argv[0]);
        return 2;
    }
    for (uint32_t i = 0; i < test_count(); i++) {
        if (strcmp(test_name(i), argv[1]) != 0) continue;
        printf("simd backend: %s\n", TUMBLE_SIMD_BACKEND_NAME);
        const TestCtx &ctx = test_run(i);
        const uint32_t recorded = ctx.failures < TEST_MAX_FAILURES ? ctx.failures : TEST_MAX_FAILURES;
        for (uint32_t f = 0; f < recorded; f++) {
            const TestFailure &failure = test_failures()[f];
            fprintf(stderr, "FAIL %s: %s:%u: %s\n", failure.test, failure.file, failure.line, failure.expr);
        }
        printf("%s: %u checks, %u failures\n", ctx.current, ctx.checks, ctx.failures);
        return ctx.failures == 0 ? 0 : 1;
    }
    fprintf(stderr, "no test %s\n", argv[1]);
    return 2;
}
