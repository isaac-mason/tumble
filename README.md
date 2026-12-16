<!-- rendered by docs/build.mjs from docs/README.template.md: edit that, not this -->

![GitHub Workflow Status](https://img.shields.io/github/actions/workflow/status/isaac-mason/tumble/release.yml?style=for-the-badge)

# tumble

tumble is a 3D physics engine in C++, built for games and simulations. It comes with JavaScript bindings,
[tumble.js](https://github.com/isaac-mason/tumble/tree/main/js#readme).

**Features**

- rigid bodies, with sleeping, sensors and continuous collision detection
- spheres, boxes, capsules, cylinders, convex hulls, triangle meshes, planes and compounds, plus your own shape types
- constraints with motors and springs: hinge, slider, distance, point, fixed, cone, swing-twist and six-dof
- a character controller that walks up slopes and stairs, slides along walls and rides moving bodies
- ray, point, overlap, sweep and bounds queries, with collision filtering
- a step you can run phase by phase, reading, rejecting and changing its contacts in between
- begin and end events for the contacts you care about
- deterministic: the same steps give the same results natively and in WebAssembly, with or without SIMD
- C++20 with no dependencies: no standard library, no exceptions and no RTTI
- all memory through one allocator that you can replace
- the whole API from one include, `tumble/tumble.h`

**Threads**

A step can spread its work over threads through your task system, or through the optional native pool, with the same results for any thread count. The tumble.js WebAssembly build steps on one thread: threads there need SharedArrayBuffer, which many game portals do not support. See [Threads](#threads).

**Demos**

Try these multithreaded C++ demos in a browser with WebGPU.

| [Grocery][Grocery] | [Destruction][Destruction] |
| --- | --- |
| [![Grocery](./website/public/demos/grocery.jpg)][Grocery] | [![Destruction](./website/public/demos/destruction.jpg)][Destruction] |
| [Wizard][Wizard] | [Racing][Racing] |
| [![Wizard](./website/public/demos/wizard.jpg)][Wizard] | [![Racing](./website/public/demos/racing.jpg)][Racing] |

[Grocery]: https://isaac-mason.github.io/tumble/next/demos/grocery/
[Destruction]: https://isaac-mason.github.io/tumble/next/demos/destruction/
[Wizard]: https://isaac-mason.github.io/tumble/next/demos/wizard/
[Racing]: https://isaac-mason.github.io/tumble/next/demos/racing/

**Examples**

[Try the C++ examples in your browser](https://isaac-mason.github.io/tumble/next/examples/) or run
`examples/native.sh` to build and launch the app locally. Each picture opens an example, and each source link
opens its file in [`examples/src/`](./examples/src). The
[tumble.js examples](https://isaac-mason.github.io/tumble/next/js/examples/) show the JavaScript bindings.

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_shapes">
        <img src="./examples/screenshots/example_shapes.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Shapes
      </a><br/>
      <sub><a href="./examples/src/example_shapes.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_triangle_mesh">
        <img src="./examples/screenshots/example_triangle_mesh.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Triangle Mesh
      </a><br/>
      <sub><a href="./examples/src/example_triangle_mesh.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_raycast_vehicle">
        <img src="./examples/screenshots/example_raycast_vehicle.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Raycast Vehicle
      </a><br/>
      <sub><a href="./examples/src/example_raycast_vehicle.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_ragdoll">
        <img src="./examples/screenshots/example_ragdoll.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Ragdoll
      </a><br/>
      <sub><a href="./examples/src/example_ragdoll.cpp">source</a></sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_kinematic_character_controller">
        <img src="./examples/screenshots/example_kinematic_character_controller.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Kinematic Character Controller
      </a><br/>
      <sub><a href="./examples/src/example_kcc.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_kcc_stress_test">
        <img src="./examples/screenshots/example_kcc_stress_test.png" width="180" height="120" style="object-fit:cover;"/><br/>
        KCC Stress Test
      </a><br/>
      <sub><a href="./examples/src/example_kcc_stress_test.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_floating_character_controller">
        <img src="./examples/screenshots/example_floating_character_controller.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Floating Character Controller
      </a><br/>
      <sub><a href="./examples/src/example_floating_character_controller.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_pointer_raycast">
        <img src="./examples/screenshots/example_pointer_raycast.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Pointer Raycast
      </a><br/>
      <sub><a href="./examples/src/example_pointer_ray.cpp">source</a></sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_cluster">
        <img src="./examples/screenshots/example_cluster.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Cluster
      </a><br/>
      <sub><a href="./examples/src/example_cluster.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_cube_heap">
        <img src="./examples/screenshots/example_cube_heap.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Cube Heap
      </a><br/>
      <sub><a href="./examples/src/example_cube_heap.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_static_compound_shapes">
        <img src="./examples/screenshots/example_static_compound_shapes.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Static Compound Shapes
      </a><br/>
      <sub><a href="./examples/src/example_static_compound.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_continuous_collision_detection">
        <img src="./examples/screenshots/example_continuous_collision_detection.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Continuous Collision Detection
      </a><br/>
      <sub><a href="./examples/src/example_ccd.cpp">source</a></sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_kinematic_body">
        <img src="./examples/screenshots/example_kinematic_body.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Kinematic Body
      </a><br/>
      <sub><a href="./examples/src/example_kinematic.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_constraints">
        <img src="./examples/screenshots/example_constraints.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Constraints
      </a><br/>
      <sub><a href="./examples/src/example_constraints.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_constraint_motors">
        <img src="./examples/screenshots/example_constraint_motors.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Constraint Motors
      </a><br/>
      <sub><a href="./examples/src/example_constraints_motors.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_hinge_motor">
        <img src="./examples/screenshots/example_hinge_motor.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Hinge Motor
      </a><br/>
      <sub><a href="./examples/src/example_hinge_motor.cpp">source</a></sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_voxel_triangle_mesh">
        <img src="./examples/screenshots/example_voxel_triangle_mesh.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Voxel Triangle Mesh
      </a><br/>
      <sub><a href="./examples/src/example_voxel_triangle_mesh.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_voxel_custom_shape">
        <img src="./examples/screenshots/example_voxel_custom_shape.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Voxel Custom Shape
      </a><br/>
      <sub><a href="./examples/src/example_voxel_custom_shape.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_restitution">
        <img src="./examples/screenshots/example_restitution.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Restitution
      </a><br/>
      <sub><a href="./examples/src/example_restitution.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_friction">
        <img src="./examples/screenshots/example_friction.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Friction
      </a><br/>
      <sub><a href="./examples/src/example_friction.cpp">source</a></sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_conveyor_belt">
        <img src="./examples/screenshots/example_conveyor_belt.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Conveyor Belt
      </a><br/>
      <sub><a href="./examples/src/example_conveyor_belt.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_linear_damping">
        <img src="./examples/screenshots/example_linear_damping.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Linear Damping
      </a><br/>
      <sub><a href="./examples/src/example_linear_damping.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_angular_damping">
        <img src="./examples/screenshots/example_angular_damping.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Angular Damping
      </a><br/>
      <sub><a href="./examples/src/example_angular_damping.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_gravity_factor">
        <img src="./examples/screenshots/example_gravity_factor.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Gravity Factor
      </a><br/>
      <sub><a href="./examples/src/example_gravity_factor.cpp">source</a></sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_mass_properties">
        <img src="./examples/screenshots/example_mass_properties.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Mass Properties
      </a><br/>
      <sub><a href="./examples/src/example_mass_properties.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_add_impulse_at_position">
        <img src="./examples/screenshots/example_add_impulse_at_position.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Add Impulse at Position
      </a><br/>
      <sub><a href="./examples/src/example_add_impulse_at_position.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_cast_ray">
        <img src="./examples/screenshots/example_cast_ray.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Cast Ray
      </a><br/>
      <sub><a href="./examples/src/example_cast_ray.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_cast_shape">
        <img src="./examples/screenshots/example_cast_shape.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Cast Shape
      </a><br/>
      <sub><a href="./examples/src/example_cast_shape.cpp">source</a></sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_collide_point">
        <img src="./examples/screenshots/example_collide_point.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Collide Point
      </a><br/>
      <sub><a href="./examples/src/example_collide_point.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_collide_shape">
        <img src="./examples/screenshots/example_collide_shape.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Collide Shape
      </a><br/>
      <sub><a href="./examples/src/example_collide_shape.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_sensor">
        <img src="./examples/screenshots/example_sensor.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Sensor
      </a><br/>
      <sub><a href="./examples/src/example_sensor.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_object_layer_filtering">
        <img src="./examples/screenshots/example_object_layer_filtering.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Object Layer Filtering
      </a><br/>
      <sub><a href="./examples/src/example_object_layer_filtering.cpp">source</a></sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_collision_filtering">
        <img src="./examples/screenshots/example_collision_filtering.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Collision Filtering
      </a><br/>
      <sub><a href="./examples/src/example_collision_filtering.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_collide_shape_vs_shape">
        <img src="./examples/screenshots/example_collide_shape_vs_shape.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Collide Shape vs Shape
      </a><br/>
      <sub><a href="./examples/src/example_collide_shape_vs_shape.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_collide_point_vs_shape">
        <img src="./examples/screenshots/example_collide_point_vs_shape.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Collide Point vs Shape
      </a><br/>
      <sub><a href="./examples/src/example_collide_point_vs_shape.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_cast_ray_vs_shape">
        <img src="./examples/screenshots/example_cast_ray_vs_shape.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Cast Ray vs Shape
      </a><br/>
      <sub><a href="./examples/src/example_cast_ray_vs_shape.cpp">source</a></sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_cast_shape_vs_shape">
        <img src="./examples/screenshots/example_cast_shape_vs_shape.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Cast Shape vs Shape
      </a><br/>
      <sub><a href="./examples/src/example_cast_shape_vs_shape.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_gjk_collision_detection">
        <img src="./examples/screenshots/example_gjk_collision_detection.png" width="180" height="120" style="object-fit:cover;"/><br/>
        GJK Collision Detection
      </a><br/>
      <sub><a href="./examples/src/example_gjk.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_get_supporting_face">
        <img src="./examples/screenshots/example_get_supporting_face.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Get Supporting Face
      </a><br/>
      <sub><a href="./examples/src/example_get_supporting_face.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_convex_hull_builder">
        <img src="./examples/screenshots/example_convex_hull_builder.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Convex Hull Builder
      </a><br/>
      <sub><a href="./examples/src/example_convex_hull_builder.cpp">source</a></sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_test_scenarios">
        <img src="./examples/screenshots/example_test_scenarios.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Test Scenarios
      </a><br/>
      <sub><a href="./examples/src/example_test_scenarios.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_debug_renderer">
        <img src="./examples/screenshots/example_debug_renderer.png" width="180" height="120" style="object-fit:cover;"/><br/>
        Debug Renderer
      </a><br/>
      <sub><a href="./examples/src/example_debug.cpp">source</a></sub>
    </td>
  </tr>
</table>

**Documentation**

This README is the guide. Every code block comes from a program in `docs/cpp/`, and the tests build and run each one.

- [Getting tumble](#getting-tumble)
  - [CMake](#cmake)
  - [Without CMake](#without-cmake)
  - [SIMD](#simd)
  - [Platforms](#platforms)
  - [Determinism](#determinism)
  - [Threads](#threads)
- [Quick start](#quick-start)
- [Conventions](#conventions)
  - [Public API](#public-api)
- [Memory](#memory)
  - [Errors](#errors)
- [The world](#the-world)
  - [Layers](#layers)
  - [Settings](#settings)
  - [Stepping](#stepping)
  - [Events](#events)
  - [Active bodies](#active-bodies)
- [Rigid bodies](#rigid-bodies)
  - [Creating and removing](#creating-and-removing)
  - [Motion types](#motion-types)
  - [Position and rotation](#position-and-rotation)
  - [Velocity](#velocity)
  - [Forces and impulses](#forces-and-impulses)
  - [Mass](#mass)
  - [Damping, limits and degrees of freedom](#damping-limits-and-degrees-of-freedom)
  - [Sleeping](#sleeping)
  - [Kinematic bodies](#kinematic-bodies)
  - [Continuous collision detection](#continuous-collision-detection)
  - [User data](#user-data)
  - [Collision groups and masks](#collision-groups-and-masks)
  - [Materials](#materials)
  - [Sensors](#sensors)
  - [Changing a body's shape](#changing-a-bodys-shape)
  - [Changing a body's layer](#changing-a-bodys-layer)
- [Shapes](#shapes)
  - [Convex shapes](#convex-shapes)
  - [Convex hulls](#convex-hulls)
  - [Planes](#planes)
  - [Triangle meshes](#triangle-meshes)
  - [Compounds](#compounds)
  - [Smooth floors](#smooth-floors)
  - [Decorators](#decorators)
  - [Empty](#empty)
  - [Freeing shapes](#freeing-shapes)
- [Queries](#queries)
  - [Rays](#rays)
  - [Points](#points)
  - [Overlaps](#overlaps)
  - [Sweeps](#sweeps)
  - [Bounds only](#bounds-only)
  - [Filters](#filters)
- [Constraints](#constraints)
  - [Hinge](#hinge)
  - [Point](#point)
  - [Distance](#distance)
  - [Slider](#slider)
  - [Fixed](#fixed)
  - [Swing-twist and cone](#swing-twist-and-cone)
  - [Six degrees of freedom](#six-degrees-of-freedom)
  - [Motors and springs](#motors-and-springs)
  - [Forces and breaking](#forces-and-breaking)
  - [Joined bodies colliding](#joined-bodies-colliding)
- [Character controller](#character-controller)
  - [Changing shape](#changing-shape)
  - [Listeners and policies](#listeners-and-policies)
  - [Your own loop](#your-own-loop)
  - [Contacts](#contacts)
- [Custom shapes](#custom-shapes)
- [Debug drawing](#debug-drawing)
- [Determinism](#determinism)
- [Acknowledgements](#acknowledgements)

## Getting tumble

### CMake

tumble's `CMakeLists.txt` defines the `tumble` library and its alias `tumble::tumble`. Fetch it with `FetchContent`, or
add a checkout such as a git submodule with `add_subdirectory(path/to/tumble)`. Then link the target:

```cmake
cmake_minimum_required(VERSION 3.20)
project(game LANGUAGES CXX)

include(FetchContent)
FetchContent_Declare(tumble GIT_REPOSITORY https://github.com/isaac-mason/tumble.git GIT_TAG main)
FetchContent_MakeAvailable(tumble)

add_executable(game main.cpp)
target_link_libraries(game PRIVATE tumble::tumble)
```

Or install it with `cmake --install`, and find it from your project:

```cmake
cmake_minimum_required(VERSION 3.20)
project(installed_game LANGUAGES CXX)

find_package(tumble CONFIG REQUIRED)
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION ON)

add_executable(game main.cpp)
target_link_libraries(game PRIVATE tumble::tumble)
```

The `release` preset builds tumble with interprocedural optimization, so its archive holds compiler bitcode. A project
that links it turns interprocedural optimization on too, or the linker reports `file format not recognized`.

The tests only build when tumble is the top-level project. It has these options:

- `TUMBLE_DEBUG` enables the library's asserts.
- `TUMBLE_INSTALL` adds the install rules.
- `TUMBLE_SIMD` is `AUTO` (the default), which picks a backend from the target, or `NONE`, which uses the scalar backend.
- `TUMBLE_DETERMINISM_FLAGS=OFF` stops tumble passing its floating point flags on to your targets.

### Without CMake

Compile every `.cpp` under `tumble/` as C++20, with the repository root on the include path. Headers are included as
`"tumble/physics/world.h"`. Add the determinism flags yourself (see [Determinism](#determinism)). To pick a SIMD
backend, define one of `TUMBLE_SIMD_NONE`, `TUMBLE_SIMD_WASM`, `TUMBLE_SIMD_SSE2` or `TUMBLE_SIMD_NEON`. With none
defined, the backend is chosen from the target.

### SIMD

The backends are WebAssembly simd128, SSE2 (x86-64), NEON (AArch64) and scalar. Every backend gives the same results,
bit for bit.

### Platforms

Tested with clang and gcc on x86-64, clang on arm64, and on wasm32. MSVC is not supported yet.

### Determinism

The same steps give the same results on every host. With CMake, `tumble::tumble` passes `-ffp-contract=off` and
`-fno-fast-math` (`/fp:precise` on MSVC) on to your targets. Without CMake, add them yourself. Do not enable
flush-to-zero or denormals-are-zero in the thread that steps. Results then differ from other hosts.

### Threads

A step runs on the thread that calls `world::step`, and on as many others as `WorldSettings::tasks` gives it. Hand it
your engine's task system through `enqueue_task` and `finish_task`, or link `tumble::thread_pool` for a ready-made one:

```cpp
// four threads per step: the one that calls world::step and three of the pool's
ThreadPool *pool = thread_pool::create(4);
WorldSettings settings = world_settings::create();
thread_pool::use(settings.tasks, *pool);
BodyId ids[CRATES];
World *world = make_crates(ids, settings, ground_shape, crate_shape);
for (int i = 0; i < 120; i++) world::step(*world, 1.0f / 60.0f);
```

```cpp
// the pool outlives every world stepped over it
world::destroy(world);
thread_pool::destroy(pool);
```

The results, and the order of the begin and end events, are the same for every thread count. A step blocks in
`finish_task` until the work it handed out is done, so call it from a thread that your task system does not need, or
from one whose `finish_task` runs other tasks while it waits, as the pool's does.

`world::step` needs exclusive access to its world until it returns. tumble takes no locks. Keep other threads out of
that world, even for reads. Callbacks run as part of the step and can read their arguments under the [event rules](#events).
Debug builds assert on spatial queries and world changes during a step.

Between steps:

- any number of threads may query one world at once
- a change to a world needs every other thread out of it
- each world is separate: different worlds may step at once, on one pool or several

```cpp
// between steps, any number of threads may query the world at once
int hits[READERS] = {};
std::thread readers[READERS];
for (int r = 0; r < READERS; r++) {
    readers[r] = std::thread([world, r, &hits] {
        Filter filter = filter::create(world->settings.layers);
        for (int i = 0; i < 16; i++) {
            const Vec3f origin = vec3f::make((float)i * 0.5f - 4.0f, 20.0f, (float)r * 0.1f);
        const Rayf ray = {origin, vec3f::make(0.0f, -1.0f, 0.0f), 40.0f};
            CastRayCollector collector = cast_ray::create_collector(CollectorKind::CLOSEST);
            query::cast_ray(*world, collector, cast_ray::default_settings(), ray, filter);
            hits[r] += collector.has_hit;
        }
    });
}
for (std::thread &reader : readers) reader.join();
```

If other threads must use a world that may be stepping, put one lock around the step and around their use of it:

```cpp
/** one lock: the step takes it, and so does every thread that reads or writes the world */
struct SharedWorld {
    World *world;
    std::mutex lock;
};

void step_shared(SharedWorld &shared, float delta_time) {
    std::lock_guard<std::mutex> guard(shared.lock);
    world::step(*shared.world, delta_time);
}

bool ray_hits_shared(SharedWorld &shared, const Rayf &ray) {
    std::lock_guard<std::mutex> guard(shared.lock);
    Filter filter = filter::create(shared.world->settings.layers);
    CastRayCollector collector = cast_ray::create_collector(CollectorKind::ANY);
    query::cast_ray(*shared.world, collector, cast_ray::default_settings(), ray, filter);
    return collector.has_hit;
}
```

An allocator you set must be thread-safe.

## Quick start

This creates a world and a floor, then drops a box and a ball onto it:

```cpp
#include <stdio.h>

#include "tumble/tumble.h"

using namespace tumble;

int main() {
    // register the shape types and their pair functions, once before anything collides
    dispatch::init();

    // one object layer for what moves and one for what does not, each with its own broadphase tree
    WorldSettings settings = world_settings::create();
    const uint32_t broadphase_moving = world_settings::add_broadphase_layer(settings);
    const uint32_t broadphase_not_moving = world_settings::add_broadphase_layer(settings);
    const uint32_t moving = world_settings::add_object_layer(settings, broadphase_moving);
    const uint32_t not_moving = world_settings::add_object_layer(settings, broadphase_not_moving);
    world_settings::enable_collision(settings, moving, moving);
    world_settings::enable_collision(settings, moving, not_moving);

    // the world copies the settings
    World *world = world::create(settings);

    // a static floor with its top at y = 0
    Ref<Shape> floor_shape = box::create({.half_extents = vec3f::make(20.0f, 0.5f, 20.0f)});
    rigid_body::create(*world, {
        .shape = floor_shape,
        .object_layer = not_moving,
        .motion_type = MotionType::STATIC,
        .position = vec3f::make(0.0f, -0.5f, 0.0f),
    });

    // a box and a ball, dropped onto it
    Ref<Shape> box_shape = box::create({.half_extents = vec3f::splat(0.5f)});
    BodyId box = rigid_body::create(*world, {
        .shape = box_shape,
        .object_layer = moving,
        .motion_type = MotionType::DYNAMIC,
        .position = vec3f::make(0.0f, 4.0f, 0.0f),
    });

    Ref<Shape> ball_shape = sphere::create({.radius = 0.5f});
    BodyId ball = rigid_body::create(*world, {
        .shape = ball_shape,
        .object_layer = moving,
        .motion_type = MotionType::DYNAMIC,
        .position = vec3f::make(0.2f, 6.0f, 0.0f),
    });

    // two seconds at 60 steps a second
    for (int i = 0; i < 120; i++) world::step(*world, 1.0f / 60.0f);
    const float box_height = vec3f::y(rigid_body::get_position(*world, box));
    const float ball_height = vec3f::y(rigid_body::get_position(*world, ball));
    printf("box at y %.2f, ball at y %.2f\n", box_height, ball_height);

    // the world frees its bodies. your shapes are freed once nothing uses them
    world::destroy(world);
    ball_shape = nullptr;
    box_shape = nullptr;
    floor_shape = nullptr;
    return 0;
}
```

`dispatch::init()` registers the shape types and the collision function for each pair of them. Call it once, before you
make any shape. Call it again only to change the shape types (see [Custom shapes](#custom-shapes)).

The rest of this guide leaves out the includes, `using namespace tumble;` and the world setup.

## Conventions

- Everything is in `namespace tumble`.
- Types are directly in `tumble`, such as `BodyId`, `Shape` and `BoxShapeSettings`. A type that is part of another
  is nested in it, such as `KCC::ContactEvent` and `ConvexHullShape::BuildResult`.
- Functions and constants are in a namespace per subject, named after its header. For example, `rigid_body::create` is
  in `tumble/physics/body/rigid_body.h`.
- Enums are scoped, such as `MotionType::DYNAMIC` and `ShapeType::BOX`.
- A function that changes a world takes the world first, then the body's id: `rigid_body::set_position(world, body, ...)`.
- Vectors, rotations and matrices are SIMD register types: `Vec3f`, `Quatf`, `Mat4f`, `AABox`, `Plane` and
  `Transform`. Functions take them, and bodies, shapes and settings hold them.
- Make them with functions like `vec3f::make`, `vec3f::splat` and `quatf::set_axis_angle`. Read a component with
  `vec3f::x` and the like.
- Settings structs work with designated initializers, which C++20 requires in declaration order.
- Packed storage types such as `Float3`, `Float4` and `Box3f` are for arrays and buffers. Convert with `vec3f::load`
  and `vec3f::store`.
- Units are metres, kilograms, seconds and radians.
- Values free their memory when they go out of scope. This covers settings, filters, collectors and debug draws.
- `world::create` makes a world and `world::destroy` frees it, with its bodies and constraints.
- Shapes and characters are reference counted. Hold one in a `Ref<Shape>` or `Ref<KCC>`. The last `Ref` to let go
  frees it.

### Public API

`tumble/tumble.h` includes the whole API, as the quick start does. You can also include only the headers you use.

These headers are tumble's API. The rest are internals. They can change without notice, and you never need them:

- **The world:** `world.h`, `world_settings.h`, `layers.h`, `filter.h`, `events.h` and
  `debug.h`. `events.h` has the contact listener a step tells of its pairs and contacts, and the begin and end events
  `world.h` reads.
- **Bodies:** `body/rigid_body.h`, `body/body_id.h`, `body/motion_type.h`, `body/dof.h`, `body/mass_properties.h` and
  `body/sub_shape.h`. You can read a body's fields. Change them only through `rigid_body` functions, which keep the
  broadphase, the pairs and the sleep state up to date.
- **Shapes:** each shape's header under `shapes/`, and `shapes/dispatch.h`. The builders and data in `shapes/utils/`
  are `convex_hull_builder.h`, `triangle_mesh_builder.h` and `triangle_mesh_data.h`.
- **Queries:** `query.h` and `broadphase_query.h`. The collectors, settings and hits are in `collision/collector.h`,
  `collision/cast_ray_vs_shape.h`, `collision/cast_shape_vs_shape.h`, `collision/collide_point_vs_shape.h` and
  `collision/collide_shape_vs_shape.h`. Also `collision/estimate_collision_response.h`.
- **Constraints:** each constraint's header under `constraints/`, plus `constraints/constraint_id.h`,
  `constraints/contact_settings.h`, `constraints/constraint_part/motor_settings.h` and
  `constraints/constraint_part/spring_settings.h`. `world::set_materials` takes `WorldMaterial` from
  `contact_constraints.h`. The rest of that header is internal.
- **Characters:** `character/kcc.h` and `character/kcc_policy.h`. Add `character/character_constraints.h` to write
  your own controller.
- **Custom shapes:** `shapes/shapes.h` has `ShapeDef`, `allocate`, and the collide and cast tables. Also
  `shapes/convex.h`, `collision/narrowphase.h` to collide or cast the shapes inside yours, `collision/support.h` for a
  convex type's support, and `utils/face.h`.
- **Maths and memory:** `tumble/math/`, `util/alloc.h`, `util/error.h`, `util/collections.h` and `util/ref.h`.

## Memory

tumble gets all its memory from one allocator. A hosted build starts with aligned `malloc` and `free`. Set your own
before anything allocates. tumble passes the size back when it frees a block, so your allocator does not need to store
it:

```cpp
/** a bump allocator over a block of its own: frees count what came back, but nothing is reused */
struct Arena {
    alignas(64) unsigned char memory[1 << 20];
    size_t used;
    size_t freed;
};

void *arena_allocate(size_t size, size_t alignment, void *user) {
    Arena &arena = *static_cast<Arena *>(user);
    const size_t at = util::align_up(arena.used, alignment);
    if (at + size > sizeof(arena.memory)) return nullptr;
    arena.used = at + size;
    return arena.memory + at;
}

void arena_free(void *, size_t size, void *user) { static_cast<Arena *>(user)->freed += size; }

static Arena arena;
```

```cpp
// set the allocator before anything allocates. from here on, every block tumble takes comes
// from the arena
util::set_allocator({arena_allocate, arena_free, &arena});
```

`util::allocated_bytes` and `util::allocated_blocks` count the memory tumble holds:

```cpp
WorldSettings settings = world_settings::create();
world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
World *world = world::create(settings);
printf("a world holds %zu bytes in %zu blocks\n",
       util::allocated_bytes(), util::allocated_blocks());

world::destroy(world);
// the settings are a value. they hold their layer tables until they leave scope
printf("after destroy: %zu bytes, the settings' own\n", util::allocated_bytes());
```

After a few hundred steps of warm-up, a step allocates nothing. So do a character update and a query. Every buffer
they use is kept from one call to the next. A buffer grows when a call needs more room than it has had before, and it
doubles each time. It never shrinks, and it is freed with whatever owns it. A scene that keeps reaching new sizes, such
as a pile that keeps growing, allocates a little each time it reaches one. `util::allocation_count` counts every
allocation made, so you can check this in your own scenes. `tests/physics/allocations.test.cpp` checks it in tumble's.

### Errors

Running out of memory stops the program. When the allocator returns null, tumble sets `Error::OUT_OF_MEMORY` in the
error word and traps. In a browser, the wasm instance cannot be used after that, and the error word says why. Nothing
else in tumble can fail for lack of memory, so nothing checks for it.

The only other error is a full pool. `rigid_body::create` and the constraint `create` functions then set
`Error::QUOTA` and return an invalid id. The first error stays set until you call `util::error_clear()`.

## The world

A world holds bodies, constraints and the simulation state. You can run several worlds at once.

### Layers

Object layers decide what collides with what. Each object layer belongs to a broadphase layer, and each broadphase
layer has its own tree. A query or the pair search only visits trees whose layers can collide. Put moving and static
bodies in separate broadphase layers.

```cpp
// object layers decide what collides with what. each one maps to a broadphase layer, which has
// its own tree. a query or the pair search only walks trees whose layers can collide
struct ObjectLayers {
    uint32_t moving;
    uint32_t not_moving;
    uint32_t debris;
};

WorldSettings make_settings(ObjectLayers &out) {
    WorldSettings settings = world_settings::create();
    const uint32_t broadphase_moving = world_settings::add_broadphase_layer(settings);
    const uint32_t broadphase_not_moving = world_settings::add_broadphase_layer(settings);

    out.moving = world_settings::add_object_layer(settings, broadphase_moving);
    out.not_moving = world_settings::add_object_layer(settings, broadphase_not_moving);
    out.debris = world_settings::add_object_layer(settings, broadphase_moving);

    world_settings::enable_collision(settings, out.moving, out.moving);
    world_settings::enable_collision(settings, out.moving, out.not_moving);
    // debris lands on the ground and nothing else
    world_settings::enable_collision(settings, out.debris, out.not_moving);
    return settings;
}
```

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_object_layer_filtering">
        <img src="./examples/screenshots/example_object_layer_filtering.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Object Layer Filtering</strong>
      </a><br/>
      <sub><a href="./examples/src/example_object_layer_filtering.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Settings

`WorldSettings` holds the layers, gravity, and the solver, narrowphase, sleeping and CCD settings. The defaults suit
most games. `world::create` copies the settings, so you can free them right after, or use them for another world:

```cpp
ObjectLayers layers;
WorldSettings settings = make_settings(layers);
settings.gravity = vec3f::make(0.0f, -20.0f, 0.0f);
settings.solver.substeps = 8;
settings.sleeping.time_before_sleep = 1.0f;
World *world = world::create(settings);

// a second world from the same settings is independent
World *preview = world::create(settings);
```

Set the optional `WorldSettings::clock_ns` callback to a monotonic nanosecond clock readable from any worker.
After each step, `world::get_profile(world)` reports stage durations and total elapsed nanoseconds.

### Stepping

After adding bodies in bulk, call `world::step(world, 0.0f)` to rebuild all dirty broadphase trees before running queries. This leaves the bodies in place and preserves accumulated forces.

`world::step(world, delta_time)` advances the world by one step. Step by a fixed time, and catch up a few steps when a
frame runs long. Then the simulation does not depend on the frame rate:

```cpp
// whatever the frame time, the world advances in steps of 1/60 s. a long frame catches up a
// few steps at most
const float step_time = 1.0f / 60.0f;
const int max_steps_per_frame = 4;
float accumulator = 0.0f;

const float frame_times[] = {0.016f, 0.017f, 0.033f, 0.2f};
for (float frame_time : frame_times) {
    accumulator += frame_time;
    for (int steps = 0; accumulator >= step_time && steps < max_steps_per_frame; steps++) {
        world::step(*world, step_time);
        accumulator -= step_time;
    }
    if (accumulator > step_time) accumulator = 0.0f;
}
```

Each step runs `settings.solver.substeps` substeps, 4 by default. Contacts are soft springs: `contact_hertz` and
`contact_damping_ratio` set how stiff they are, and overlapping bodies are pushed apart at no more than
`contact_push_max_velocity`. More substeps make stacks and joint chains stiffer, at a cost.

### Events

A step tells a `ContactListener` of its pairs and contacts as it finds them, through `world::set_contact_listener`.
Every callback is optional.

```cpp
// a contact listener hears each step's pairs and contacts as it finds them, and can reject or
// change them. here pairs with a body whose user data is 7 are rejected, so that body passes
// through everything, and no contact bounces
static bool skip_ghost(ContactListener &, const PairEvent &pair) {
    return pair.user_data_a != 7 && pair.user_data_b != 7;
}

static void no_bounce(ContactListener &, const ContactEvent &, ContactSettings &settings) {
    settings.combined_restitution = 0.0f;
}

ContactListener no_ghost_no_bounce = {
    .on_body_pair_validate = skip_ghost,
    .on_contact_added = no_bounce,
    .on_contact_persisted = no_bounce,
};
```

- `on_body_pair_validate` hears each pair of bodies whose bounds overlap and whose shapes can reach each other, before
  the narrowphase. Return false to drop the pair for this step and remove its contacts.
- `on_contact_validate` hears each contact the narrowphase makes or keeps, with its manifold. Return false to drop it
  from this step's solve.
- `on_contact_added` fires the first time a manifold passes validation. Later accepted steps call
  `on_contact_persisted`. Both callbacks can change the settings used to solve the contact.
- `on_contact_removed` runs during the step when collision processing removes a previously accepted manifold.
  Removals between steps arrive at the start of the next positive-duration step. Either body may already be gone.
  Rejecting a contact for one step skips that solve and preserves its lifetime while the sub shapes still touch.

`PairEvent` orders bodies by motion type (static, kinematic, dynamic), then by body ID. Contact callbacks and buffered
events put the lower body ID first. Match a contact across steps by both body IDs and both sub-shape IDs.
When mesh triangles merge into one manifold, the first triangle in the group supplies its sub-shape ID and material.
A change of representative starts a new contact.

During a linear cast, pair and contact validation receive `contact_index` equal to `-1`. A cast can validate several
candidates and report only its winning contact. Added and persisted callbacks and buffered begin events receive the
pair's assigned index. This index can be reused after the step.

Inside a callback, read only the supplied arguments. `PairEvent` and `ContactEvent` include `user_data_a` and
`user_data_b`. You may also call `rigid_body::get_user_data` for a live body ID supplied to the callback.
Only edit the supplied `ContactSettings`. Do not read other world state, run spatial queries, change the world or
step it again. Copy any event data you need later.

Workers can call the listener concurrently. Calls for one pair stay in order, while calls for different pairs can
interleave. Make the listener thread-safe and base its decisions on the supplied data so worker count cannot affect
results or the order of begin and end events. The conveyor belt example changes its contacts' surface velocities.

Linear and angular surface velocities affect friction during the discrete contact solve. A continuous collision
still runs the listener, but its impact impulse ignores both surface velocities. If the bodies remain in contact,
the next discrete solve can apply the conveyor effect.

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_conveyor_belt">
        <img src="./examples/screenshots/example_conveyor_belt.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Conveyor Belt</strong>
      </a><br/>
      <sub><a href="./examples/src/example_conveyor_belt.cpp">source</a></sub>
    </td>
  </tr>
</table>

A listener can keep what it hears for after the step:

```cpp
// a listener can keep what it hears for after the step: here it counts the contacts the step
// found, kept and lost
struct ContactCounts {
    uint32_t added;
    uint32_t persisted;
    uint32_t removed;
};

static ContactCounts &counts(ContactListener &listener) {
    return *static_cast<ContactCounts *>(listener.context);
}

static void count_added(ContactListener &listener, const ContactEvent &, ContactSettings &) {
    counts(listener).added++;
}

static void count_persisted(ContactListener &listener, const ContactEvent &, ContactSettings &) {
    counts(listener).persisted++;
}

static void count_removed(ContactListener &listener, const ContactRemovedEvent &) {
    counts(listener).removed++;
}

void print_counts(const World &world, const ContactCounts &counted) {
    printf("%u added, %u kept, %u removed\n", counted.added, counted.persisted, counted.removed);
    printf("%u bodies active\n", world::get_num_active_bodies(world));
}
```

A body removed between steps has its contacts reported removed by the next step.

#### Begin and end events

The listener decides and reacts during the step. To react to the contacts of a few bodies after it, set
`observes_contacts` on them. Each manifold of a pair of sub shapes touching, where either body observes, gives one begin
event when the listener keeps it and one end event when it is gone. A manifold that lasts gives no more events:

```cpp
// manifolds of a body observing contacts give events. observe the few a game reacts to
BodyId ball = rigid_body::create(*world, {
    .shape = ball_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(0.0f, 2.0f, 0.0f),
    .restitution = 0.6f,
    .observes_contacts = true,
});
```

`world::contact_begin_events` and `world::contact_end_events` hold the last step's events until the next step. A body
removed, or a contact dropped, between steps has its end events in the next step's list. A body asleep keeps its
manifolds, so sleeping and waking give none.

```cpp
// the last step's contacts that began and ended, for bodies observing contacts
void print_events(const World &world) {
    const collections::Span<const ContactBeginEvent> begins = world::contact_begin_events(world);
    for (uint32_t i = 0; i < begins.length; i++) {
        const ContactBeginEvent &begin = begins[i];
        const uint32_t a = body_id::index(begin.body_id_a);
        const uint32_t b = body_id::index(begin.body_id_b);
        printf("began: body %u touches body %u\n", a, b);
    }
    const collections::Span<const ContactEndEvent> ends = world::contact_end_events(world);
    for (uint32_t i = 0; i < ends.length; i++) {
        const ContactEndEvent &end = ends[i];
        const uint32_t a = body_id::index(end.body_id_a);
        const uint32_t b = body_id::index(end.body_id_b);
        printf("ended: body %u and body %u\n", a, b);
    }
}
```

The events name the bodies and sub shapes, and the end events can name bodies that are gone. For what a body touches
now, `rigid_body::get_contact_data` writes its touching manifolds into your array: the other body, both sub shapes, the
normal, the deepest penetration and the world points.

```cpp
// what a body touches now, as the last step left it
void print_touching(const World &world, BodyId body) {
    BodyContactData touching[8];
    const uint32_t count = rigid_body::get_contact_data(touching, 8, world, body);
    for (uint32_t i = 0; i < count; i++) {
        const BodyContactData &contact = touching[i];
        const uint32_t other = body_id::index(contact.other_body_id);
        printf("touching body %u, %u points\n", other, contact.num_points);
    }
}
```

A character's contacts are in its `contact_events`.

### Active bodies

The active list holds the dynamic and kinematic bodies that are awake. Read it with `world::get_num_active_bodies` and
`world::get_active_body`, which gives the id of the body at a place in the list, valid until the list next changes. After a
step, the list names every body the step moved, except those it put to sleep.

An activation listener hears each body join or leave the list. It hears changes from the step, and from calls such as
`rigid_body::wake`, as they happen. During a step, read only the supplied body ID and user data. To process changes
after the step, attach a recorder and flush it once `world::step` returns.

```cpp
// the listener hears each body join or leave the active list, whatever moved it. a recorder is
// a listener that keeps what it hears, so you can hand it on later, here after the steps
BodyActivationRecorder recorder;
body_activation::init_recorder(recorder);
world::set_body_activation_listener(*world, &recorder.listener);
```

```cpp
// the bodies the steps put to sleep and woke, in order
const auto on_wake = [](BodyActivationListener &, BodyId body, uint64_t) {
    printf("%u woke\n", body_id::index(body));
};
const auto on_sleep = [](BodyActivationListener &, BodyId body, uint64_t) {
    printf("%u slept\n", body_id::index(body));
};
BodyActivationListener print = {on_wake, on_sleep, nullptr};
body_activation::flush(recorder, &print);
world::set_body_activation_listener(*world, nullptr);
```

## Rigid bodies

### Creating and removing

```cpp
// a body joins the world at create, and the next step finds it. the body holds its shape
BodyId crate = rigid_body::create(*world, {
    .shape = box_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(0.0f, 2.0f, 0.0f),
    .friction = 0.6f,
});

// its id names it while it exists. is_valid is false once the body is gone
const bool exists = rigid_body::is_valid(*world, crate);

// remove takes the body out of the world, with its constraints. its contacts' removal
// events come with the next step
rigid_body::remove(*world, crate);
```

A body is named by its `BodyId`, which is safe to keep. `rigid_body::is_valid` is false for a removed body's id, even
after its slot is reused.

### Motion types

```cpp
// a static body never moves. a kinematic body moves by its velocity and pushes dynamic bodies
// aside. a dynamic body is moved by gravity, forces and contacts
BodyId platform = rigid_body::create(*world, {
    .shape = box_shape,
    .object_layer = moving,
    .motion_type = MotionType::KINEMATIC,
    .position = vec3f::make(4.0f, 1.0f, 0.0f),
});

// a body can change its motion type. `wake` wakes a body that keeps moving
rigid_body::set_motion_type(*world, platform, MotionType::DYNAMIC, true);
```

Changing a body's motion type ends its current contacts. The next positive-duration step reports the removals and
checks for overlaps even if the body hasn't moved. A pair that still touches can end and begin again in that step.

### Position and rotation

```cpp
// these teleport the body. the broadphase and the pairs update, and `wake` wakes a sleeping body
const Quatf turned = quatf::set_axis_angle(vec3f::axis_y(), 0.5f);
rigid_body::set_position(*world, body, vec3f::make(0.0f, 3.0f, 0.0f), true);
rigid_body::set_quaternion(*world, body, turned, true);
rigid_body::set_transform(*world, body, vec3f::make(0.0f, 0.5f, 0.0f), quatf::identity(), true);

// read the pose with get_position, the shape's origin, and get_quaternion.
// get_center_of_mass_position is its centre of mass
const Vec3f position = rigid_body::get_position(*world, body);
printf("at %.2f %.2f %.2f\n", vec3f::x(position), vec3f::y(position), vec3f::z(position));
```

Setting a position teleports the body and skips the simulation in between. Nothing it passes through stops it. To move
a kinematic body, set its velocity instead (see [Kinematic bodies](#kinematic-bodies)).

### Velocity

```cpp
// in metres and radians per second, in world space. setting either wakes the body
rigid_body::set_linear_velocity(*world, body, vec3f::make(2.0f, 0.0f, 0.0f));
rigid_body::set_angular_velocity(*world, body, vec3f::make(0.0f, 1.0f, 0.0f));
rigid_body::add_linear_velocity(*world, body, vec3f::make(0.0f, 1.0f, 0.0f));

// the velocity of any point on the body, from its linear and angular velocity
const Vec3f corner = vec3f::make(0.5f, 1.0f, 0.5f);
const Vec3f corner_velocity = rigid_body::get_velocity_at_point(*world, body, corner);
```

### Forces and impulses

```cpp
// a force acts over the next step, then is cleared
rigid_body::add_force(*world, body, vec3f::make(0.0f, 2000.0f, 0.0f), true);
rigid_body::add_torque(*world, body, vec3f::make(0.0f, 10.0f, 0.0f), true);

// a force away from the centre of mass turns the body too
const Vec3f push = vec3f::make(100.0f, 0.0f, 0.0f);
const Vec3f at = vec3f::make(0.0f, 1.0f, 0.0f);
rigid_body::add_force_at_position(*world, body, push, at, true);

// an impulse changes the velocity at once
rigid_body::add_impulse(*world, body, vec3f::make(0.0f, 500.0f, 0.0f));
rigid_body::add_angular_impulse(*world, body, vec3f::make(0.0f, 50.0f, 0.0f));
```

Forces and impulses only move dynamic bodies.

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_add_impulse_at_position">
        <img src="./examples/screenshots/example_add_impulse_at_position.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Add Impulse at Position</strong>
      </a><br/>
      <sub><a href="./examples/src/example_add_impulse_at_position.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Mass

```cpp
// the mass comes from the shape's density by default, which is 1000 kg/m3, so the unit box
// weighs 1000 kg. `mass` scales the shape's inertia to a mass you choose
BodyId light = rigid_body::create(*world, {
    .shape = box_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(3.0f, 0.5f, 3.0f),
    .mass = 10.0f,
});

// mass_properties_override sets the mass and inertia directly
MassProperties heavy = mass_properties::create();
mass_properties::set_mass_and_inertia_of_solid_box(heavy, vec3f::make(1.0f, 1.0f, 1.0f), 200.0f);
BodyId given = rigid_body::create(*world, {
    .shape = box_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(-3.0f, 0.5f, 3.0f),
    .mass_properties_override = &heavy,
});
```

A triangle mesh has no volume, so it has no mass. A dynamic body with a mesh shape needs `mass_properties_override`.

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_mass_properties">
        <img src="./examples/screenshots/example_mass_properties.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Mass Properties</strong>
      </a><br/>
      <sub><a href="./examples/src/example_mass_properties.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Damping, limits and degrees of freedom

```cpp
// damping slows a body a little every step, and the limits clamp its velocities.
// gravity_factor scales gravity for this body alone, and 0 makes it float.
// allowed_degrees_of_freedom locks axes: this body only slides in x and y
BodyId puck = rigid_body::create(*world, {
    .shape = box_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(6.0f, 3.0f, 0.0f),
    .allowed_degrees_of_freedom = dof::TRANSLATION_X | dof::TRANSLATION_Y,
    .gravity_factor = 0.0f,
    .linear_damping = 0.0f,
    .angular_damping = 0.0f,
    .max_linear_velocity = 20.0f,
});
rigid_body::set_linear_velocity(*world, puck, vec3f::make(30.0f, 0.0f, 5.0f));
```

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_linear_damping">
        <img src="./examples/screenshots/example_linear_damping.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Linear Damping</strong>
      </a><br/>
      <sub><a href="./examples/src/example_linear_damping.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_angular_damping">
        <img src="./examples/screenshots/example_angular_damping.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Angular Damping</strong>
      </a><br/>
      <sub><a href="./examples/src/example_angular_damping.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_gravity_factor">
        <img src="./examples/screenshots/example_gravity_factor.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Gravity Factor</strong>
      </a><br/>
      <sub><a href="./examples/src/example_gravity_factor.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Sleeping

```cpp
// a body that has barely moved for a while sleeps. it costs nothing until something touches
// or wakes it. set allow_sleeping to false to keep it awake. sleep and wake do it by hand
rigid_body::sleep(*world, body);
rigid_body::wake(*world, body);
```

### Kinematic bodies

```cpp
// a kinematic body follows a path by its velocities. move_kinematic sets the velocities that
// reach the target in one step
BodyId lift = rigid_body::create(*world, {
    .shape = box_shape,
    .object_layer = moving,
    .motion_type = MotionType::KINEMATIC,
    .position = vec3f::make(-6.0f, 0.5f, 0.0f),
});

const float step_time = 1.0f / 60.0f;
for (int i = 1; i <= 60; i++) {
    const Vec3f target = vec3f::make(-6.0f, 0.5f + 2.0f * (float)i / 60.0f, 0.0f);
    rigid_body::move_kinematic(*world, lift, target, quatf::identity(), step_time);
    world::step(*world, step_time);
}
```

`move_kinematic` wakes the body, so a lift waiting at rest starts moving.

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_kinematic_body">
        <img src="./examples/screenshots/example_kinematic_body.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Kinematic Body</strong>
      </a><br/>
      <sub><a href="./examples/src/example_kinematic.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Continuous collision detection

Choose a motion quality when you create a body. Only awake, non-sensor dynamic bodies cast.

- `DISCRETE` (default) costs least. It checks contacts at each step and can miss a thin wall between steps.
- `LINEAR_CAST` applies the full turn, then sweeps along the displacement. Use it for a fast ball. By default it
  casts when the centre travels more than 5% of the shape's inner radius. Spin alone never triggers it.
- `LINEAR_ANGULAR_CAST` sweeps translation and rotation together. It costs more. Use it when a rotor or a thrown plank can
  hit something with its tip even if its centre barely moves. The speed and travel tests include rotation and
  use half the inner radius as the travel threshold.

`LINEAR_ANGULAR_CAST` supports spheres, capsules, boxes and convex hulls, including shapes with a scale, a transform or
an offset centre of mass. Compounds of these shapes test fast children individually. Fixed planes and triangle
meshes can be targets. Unsupported movers fall back to linear casting.

When both bodies cast, only the one with the lower body ID checks the pair. It can miss a moving target if its
sweep misses the target's starting bounds.

A linear-angular hit stops the turn and translation at impact. A linear hit allows additional travel along the contact
normal, limited by `settings.ccd.max_penetration` and a fraction of the inner radius (2 cm and 25% by default).

A listener can reject a candidate during validation to let the cast keep searching. Turning the selected contact into
a sensor cancels the response and lets the body travel the full step without checking for a farther obstacle.

```cpp
// sweep the pellet along its path to the floor
Ref<Shape> pellet_shape = sphere::create({.radius = 0.05f});
BodyId pellet = rigid_body::create(*world, {
    .shape = pellet_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(10.0f, 5.0f, 0.0f),
    .motion_quality = MotionQuality::LINEAR_CAST,
});
rigid_body::set_linear_velocity(*world, pellet, vec3f::make(0.0f, -200.0f, 0.0f));

// the tip can reach the floor in one step just by turning
Ref<Shape> plank_shape = box::create({.half_extents = vec3f::make(2.0f, 0.05f, 0.2f)});
BodyId plank = rigid_body::create(*world, {
    .shape = plank_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(15.0f, 0.6f, 0.0f),
    .motion_quality = MotionQuality::LINEAR_ANGULAR_CAST,
    .gravity_factor = 0.0f,
});
rigid_body::set_angular_velocity(*world, plank, vec3f::make(0.0f, 0.0f, 30.0f));
```

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_continuous_collision_detection">
        <img src="./examples/screenshots/example_continuous_collision_detection.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Continuous Collision Detection</strong>
      </a><br/>
      <sub><a href="./examples/src/example_ccd.cpp">source</a></sub>
    </td>
  </tr>
</table>

### User data

```cpp
// your own value for the body, such as an entity id, an index or a pointer. every event with
// the body carries it
BodyId tagged = rigid_body::create(*world, {
    .shape = box_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .user_data = 42,
    .position = vec3f::make(0.0f, 0.5f, 6.0f),
});
rigid_body::set_user_data(*world, tagged, 43);
```

### Collision groups and masks

```cpp
// groups and masks filter within one object layer. two bodies collide when each one's mask
// has a bit of the other's groups
constexpr uint32_t PLAYERS = 1u << 0;
constexpr uint32_t PROJECTILES = 1u << 1;

BodyId player = rigid_body::create(*world, {
    .shape = box_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(-10.0f, 0.5f, 0.0f),
    .collision_groups = PLAYERS,
    .collision_mask = ~PROJECTILES,
});

// the player's own shots pass through the player
BodyId shot = rigid_body::create(*world, {
    .shape = box_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(-10.0f, 3.0f, 0.0f),
    .collision_groups = PROJECTILES,
    .collision_mask = ~PLAYERS,
});
```

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_collision_filtering">
        <img src="./examples/screenshots/example_collision_filtering.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Collision Filtering</strong>
      </a><br/>
      <sub><a href="./examples/src/example_collision_filtering.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Materials

```cpp
// each body's combine mode decides how friction and restitution combine in a contact. the
// more restrictive mode wins
BodyId bouncy = rigid_body::create(*world, {
    .shape = box_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(12.0f, 4.0f, 0.0f),
    .friction = 0.9f,
    .restitution = 0.8f,
    .restitution_combine_mode = MaterialCombineMode::MAX,
});
```

`world::set_materials` gives the world a table of materials. A shape's or a triangle's `material_id` picks one. On that
side of a contact, the material replaces the body's friction and restitution.

A body's friction and restitution change through `rigid_body::set_friction`, `set_restitution` and the combine mode
setters. Its resting contacts take the new values on the next step.

A query hit names the part it hit with a sub shape id. `rigid_body::get_material(world, body, hit.sub_shape_id)` returns that
part's material id.

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_friction">
        <img src="./examples/screenshots/example_friction.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Friction</strong>
      </a><br/>
      <sub><a href="./examples/src/example_friction.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_restitution">
        <img src="./examples/screenshots/example_restitution.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Restitution</strong>
      </a><br/>
      <sub><a href="./examples/src/example_restitution.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Sensors

```cpp
// a sensor reports its contacts but pushes nothing. use it as a trigger volume
BodyId trigger = rigid_body::create(*world, {
    .shape = box_shape,
    .object_layer = moving,
    .motion_type = MotionType::KINEMATIC,
    .position = vec3f::make(14.0f, 0.5f, 0.0f),
    .sensor = true,
});
```

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_sensor">
        <img src="./examples/screenshots/example_sensor.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Sensor</strong>
      </a><br/>
      <sub><a href="./examples/src/example_sensor.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Changing a body's shape

```cpp
// a new shape updates the mass and bounds. constraints keep their anchors where they were on
// the body
Ref<Shape> bigger = box::create({.half_extents = vec3f::splat(1.0f)});
rigid_body::set_shape(*world, body, bigger, true);

// after changing a shape in place, pass it to set_shape for each body that uses it
shapes::as<BoxShape>(bigger).half_extents = vec3f::make(1.0f, 2.0f, 1.0f);
box::update(bigger);
rigid_body::set_shape(*world, body, bigger, true);
```

### Changing a body's layer

```cpp
// moving a body to another object layer moves it to that layer's broadphase tree. then it
// finds its pairs again
rigid_body::set_object_layer(*world, body, not_moving);
```

Changing a body's layer immediately drops contacts the new layer excludes. Losing a supporting contact wakes the
bodies it connected. The next positive-duration step reports the removals and checks for newly allowed pairs.

## Shapes

Each shape type has a `create` function. Any number of bodies can share a shape.

Shapes are reference counted. Anything that holds a shape holds a `Ref<Shape>` to it. This includes bodies,
characters, shapes built from it, and your code. The last holder to let go frees it. A function that only reads a shape
takes a plain `Shape *`.

A shape's geometry is centred on its origin. The body's pose places it in the world.

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_shapes">
        <img src="./examples/screenshots/example_shapes.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Shapes</strong>
      </a><br/>
      <sub><a href="./examples/src/example_shapes.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_cube_heap">
        <img src="./examples/screenshots/example_cube_heap.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Cube Heap</strong>
      </a><br/>
      <sub><a href="./examples/src/example_cube_heap.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_cluster">
        <img src="./examples/screenshots/example_cluster.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Cluster</strong>
      </a><br/>
      <sub><a href="./examples/src/example_cluster.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Convex shapes

```cpp
// the convex primitives, centred on their origin. a body takes its mass from their volume and
// density
Ref<Shape> ball = sphere::create({.radius = 0.5f});
Ref<Shape> crate = box::create({.half_extents = vec3f::make(0.5f, 0.25f, 0.5f), .density = 500.0f});

// y is the long axis of a capsule and a cylinder. a cylinder is a hull of 16 sides
Ref<Shape> pill = capsule::create({.half_height_of_cylinder = 0.5f, .radius = 0.25f});
Ref<Shape> can = cylinder::create({.half_height = 0.4f, .radius = 0.3f});
```

Boxes and hulls are sharp. A cylinder is made as a convex hull, a prism of 16 sides unless you pick another number
from 3 to 32. It rolls a little bumpily; a capsule or a sphere rolls smoothly.

### Convex hulls

```cpp
// any point cloud. the shape builds its hull, and any number of bodies can share the shape
const Vec3f points[] = {
    vec3f::make(-0.5f, 0.0f, -0.5f),
    vec3f::make(0.5f, 0.0f, -0.5f),
    vec3f::make(0.5f, 0.0f, 0.5f),
    vec3f::make(-0.5f, 0.0f, 0.5f),
    vec3f::make(0.0f, 0.8f, 0.0f),
    vec3f::make(0.1f, 0.2f, 0.1f),
};
ConvexHullShape::BuildResult result;
Ref<Shape> pyramid = convex_hull::create({.positions = points, .num_positions = 6}, &result);
if (pyramid == nullptr) printf("no hull: build result %u\n", (uint32_t)result);

Ref<Shape> heavy_pyramid = convex_hull::create({
    .positions = points,
    .num_positions = 6,
    .density = 4000.0f,
});
```

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_convex_hull_builder">
        <img src="./examples/screenshots/example_convex_hull_builder.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Convex Hull Builder</strong>
      </a><br/>
      <sub><a href="./examples/src/example_convex_hull_builder.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Planes

```cpp
// an infinite ground. the plane is point . normal + constant = 0, and the normal points out of
// its front
Ref<Shape> ground = plane::create({.plane = plane3f::make(vec3f::axis_y(), 0.0f)});
rigid_body::create(*world, {
    .shape = ground,
    .object_layer = not_moving,
    .motion_type = MotionType::STATIC,
});
```

### Triangle meshes

```cpp
// static geometry from triangles, counter clockwise seen from the front. the shape builds its
// bvh and finds the edges a sliding body must not catch on
const float ramp_positions[] = {
    -2.0f, 0.0f, -2.0f,
    2.0f, 0.0f, -2.0f,
    2.0f, 1.0f, 2.0f,
    -2.0f, 1.0f, 2.0f,
};
const uint32_t ramp_indices[] = {0, 2, 1, 0, 3, 2};
Ref<Shape> ramp = triangle_mesh::create({
    .positions = ramp_positions,
    .num_positions = 4,
    .indices = ramp_indices,
    .num_indices = 6,
});
rigid_body::create(*world, {
    .shape = ramp,
    .object_layer = not_moving,
    .motion_type = MotionType::STATIC,
    .position = vec3f::make(20.0f, 0.0f, 0.0f),
});
```

Use meshes for static bodies. A mesh is hollow. It has no volume, no inside and no mass.

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_triangle_mesh">
        <img src="./examples/screenshots/example_triangle_mesh.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Triangle Mesh</strong>
      </a><br/>
      <sub><a href="./examples/src/example_triangle_mesh.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_voxel_triangle_mesh">
        <img src="./examples/screenshots/example_voxel_triangle_mesh.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Voxel Triangle Mesh</strong>
      </a><br/>
      <sub><a href="./examples/src/example_voxel_triangle_mesh.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Compounds

```cpp
// several shapes as one body, each at its own pose. the compound holds its shapes
const Quatf upright = quatf::identity();
const Quatf on_its_side = quatf::make(0.0f, 0.0f, 0.70710678f, 0.70710678f);
const CompoundShapeSettings::Child dumbbell_parts[] = {
    {.position = vec3f::make(-0.6f, 0.0f, 0.0f), .quaternion = upright, .shape = ball},
    {.position = vec3f::make(0.6f, 0.0f, 0.0f), .quaternion = upright, .shape = ball},
    {.position = vec3f::make(0.0f, 0.0f, 0.0f), .quaternion = on_its_side, .shape = pill},
};
Ref<Shape> dumbbell = compound::create({.children = dumbbell_parts, .num_children = 3});

// a static compound is built once into a bvh. use it for many children that never change
CompoundShapeSettings::Child fence_posts[16];
for (uint32_t i = 0; i < 16; i++) {
    fence_posts[i] = {.position = vec3f::make((float)i, 0.4f, 0.0f), .quaternion = upright,
                      .shape = can};
}
Ref<Shape> fence = static_compound::create({.children = fence_posts, .num_children = 16});
rigid_body::create(*world, {
    .shape = fence,
    .object_layer = not_moving,
    .motion_type = MotionType::STATIC,
    .position = vec3f::make(-20.0f, 0.0f, 0.0f),
});
```

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_static_compound_shapes">
        <img src="./examples/screenshots/example_static_compound_shapes.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Static Compound Shapes</strong>
      </a><br/>
      <sub><a href="./examples/src/example_static_compound.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Smooth floors

A body sliding across the seam between two shapes can catch on the edge where they meet. Within one mesh, heightfield or
container, internal edges are removed and bodies slide over seams as over one surface. Between separate bodies they are
not, so build a floor or a wall as one shape, not as many bodies placed edge to edge.

Use a mesh, heightfield or container that lists only exposed faces for a surface boxes slide over. Convex children of a
compound have their internal edges removed for rolling and sliding round shapes, but a box sliding flat across the seam
between two box children can still meet the next child's side face.

### Decorators

```cpp
// wrappers hold a shape and change it. they move and turn it within the body, scale it, or
// move its centre of mass
Ref<Shape> raised = transformed::create({
    .shape = crate,
    .position = vec3f::make(0.0f, 1.0f, 0.0f),
    .quaternion = quatf::identity(),
});
Ref<Shape> big_ball = scaled::create({.shape = ball, .scale = vec3f::splat(2.0f)});

// a low centre of mass keeps a tall box upright
Ref<Shape> ballasted = offset_center_of_mass::create({
    .shape = crate,
    .offset = vec3f::make(0.0f, -0.2f, 0.0f),
});
```

### Empty

```cpp
// a body with no geometry. use it as a point for constraints to hold, or for a body waiting for
// its shape
Ref<Shape> nothing = empty::create();
rigid_body::create(*world, {
    .shape = nothing,
    .object_layer = moving,
    .motion_type = MotionType::STATIC,
});
```

### Freeing shapes

```cpp
// a shape is freed when the last Ref to it lets go. the world lets go of its bodies' shapes, a
// wrapper lets go of the shape it wraps, and the Refs here let go as they leave scope
world::destroy(world);
```

## Queries

A query searches the broadphase under a filter and tests every body it reaches. It reports hits to a collector:

- `CollectorKind::CLOSEST` keeps the nearest hit.
- `CollectorKind::ANY` keeps the first hit found, then stops.
- `CollectorKind::ALL` keeps every hit. `sort` orders them nearest first.
- `CollectorKind::CUSTOM` calls your `custom_add_hit` and `custom_add_miss`, with a `context`. Lower
  `early_out_fraction` to let shapes skip hits that cannot beat it. Set `force_early_out` to stop the query.

### Rays

```cpp
// a 10 m ray down from above the crate. it finds the closest hit, its point and the surface
// normal there
Filter filter = filter::create(world->settings.layers);
CastRayCollector collector = cast_ray::create_collector(CollectorKind::CLOSEST);
const Rayf ray = {vec3f::make(0.0f, 5.0f, 0.0f), vec3f::make(0.0f, -1.0f, 0.0f), 10.0f};
query::cast_ray(*world, collector, cast_ray::default_settings(), ray, filter);

if (const CastRayHit *hit = cast_ray::hit(collector)) {
    const float distance = ray.length * hit->fraction;
    const Vec3f point = vec3f::scale_and_add(ray.origin, ray.direction, distance);
    const BodyId body = hit->body_id_b;
    const SubShapeId part = hit->sub_shape_id;
    const Vec3f normal = rigid_body::get_world_space_surface_normal(*world, body, part, point);
    printf("hit at y %.2f, normal y %.2f\n", vec3f::y(point), vec3f::y(normal));
}

// every hit along it, nearest first
CastRayCollector all = cast_ray::create_collector(CollectorKind::ALL);
query::cast_ray(*world, all, cast_ray::default_settings(), ray, filter);
cast_ray::sort(all);
printf("%u hits\n", all.hits.length);

// the collectors and the filter own memory, and free it when they leave scope
```

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_cast_ray">
        <img src="./examples/screenshots/example_cast_ray.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Cast Ray</strong>
      </a><br/>
      <sub><a href="./examples/src/example_cast_ray.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_pointer_raycast">
        <img src="./examples/screenshots/example_pointer_raycast.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Pointer Raycast</strong>
      </a><br/>
      <sub><a href="./examples/src/example_pointer_ray.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_raycast_vehicle">
        <img src="./examples/screenshots/example_raycast_vehicle.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Raycast Vehicle</strong>
      </a><br/>
      <sub><a href="./examples/src/example_raycast_vehicle.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Points

```cpp
// the bodies that contain this point
CollidePointCollector inside = collide_point::create_collector(CollectorKind::ALL);
const Vec3f point = vec3f::make(0.2f, 0.5f, 0.1f);
query::collide_point(*world, inside, collide_point::default_settings(), point, filter);
```

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_collide_point">
        <img src="./examples/screenshots/example_collide_point.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Collide Point</strong>
      </a><br/>
      <sub><a href="./examples/src/example_collide_point.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Overlaps

```cpp
// everything a 2 m sphere at the crate's corner overlaps, and how deep, such as an
// explosion's reach
Ref<Shape> blast = sphere::create({.radius = 2.0f});
Filter filter = filter::create(world->settings.layers);
CollideShapeCollector overlaps = collide_shape::create_collector(CollectorKind::ALL);
const Transform at = transform::make(vec3f::make(1.0f, 1.0f, 0.0f), quatf::identity());
query::collide_shape(*world, overlaps, collide_shape::default_settings(), blast, at, filter);

for (uint32_t i = 0; i < overlaps.hits.length; i++) {
    const CollideShapeHit &hit = overlaps.hits[i];
    printf("overlaps body %u by %.2f m\n", body_id::index(hit.body_id_b), hit.penetration);
}
```

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_collide_shape">
        <img src="./examples/screenshots/example_collide_shape.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Collide Shape</strong>
      </a><br/>
      <sub><a href="./examples/src/example_collide_shape.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Sweeps

```cpp
// the sphere swept along a path, at a quarter of its size. it finds where it first touches
// something, for a projectile with a size
Filter only_moving = filter::create(world->settings.layers);
filter::disable_object_layer(only_moving, world->settings.layers, not_moving);
CastShapeCollector sweep = cast_shape::create_collector(CollectorKind::CLOSEST);
const Transform start =
    transform::make(vec3f::make(-10.0f, 0.5f, 0.0f), quatf::identity(), vec3f::splat(0.25f));
const Vec3f path = vec3f::make(20.0f, 0.0f, 0.0f);
query::cast_shape(*world, sweep, cast_shape::default_settings(), blast, start, path, only_moving);

if (const CastShapeHit *hit = cast_shape::hit(sweep)) {
    printf("stops after %.2f m\n", 20.0f * hit->fraction);
}
```

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_cast_shape">
        <img src="./examples/screenshots/example_cast_shape.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Cast Shape</strong>
      </a><br/>
      <sub><a href="./examples/src/example_cast_shape.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Bounds only

`broadphase_query` finds bodies by their bounds alone, without testing their shapes.

- A box, a sphere, a point or an oriented box finds the bodies it overlaps.
- A ray or a moving box finds the bodies it enters, and where.

They take the same filter. An overlap has no nearest hit, so the overlap queries take `CollectorKind::ALL`, `ANY` or
`CUSTOM`. The casts also take `CollectorKind::CLOSEST`.

```cpp
// the bodies whose bounds overlap a 1 m box around the origin. their shapes are not tested
Filter filter = filter::create(world->settings.layers);
BodyCollector near_origin = broadphase_query::create_body_collector(CollectorKind::ALL);
const AABox around_origin = aabox::make(vec3f::splat(-0.5f), vec3f::splat(0.5f));
broadphase_query::collide_aabb(*world, near_origin, around_origin, filter);

// the same with a sphere
broadphase_query::reset(near_origin);
const Vec3f centre = vec3f::make(0.0f, 3.0f, 0.0f);
broadphase_query::collide_sphere(*world, near_origin, centre, 2.1f, filter);

// and a rotated box
const Quatf turn = quatf::set_axis_angle(vec3f::make(0.0f, 1.0f, 0.0f), 0.7f);
const OrientedBox turned = {
    mat4f::from_rotation_translation(turn, vec3f::make(0.0f, 0.5f, 0.0f)),
    vec3f::make(0.2f, 0.2f, 0.2f),
};
BodyCollector in_turned = broadphase_query::create_body_collector(CollectorKind::ALL);
broadphase_query::collide_oriented_box(*world, in_turned, turned, filter);

// a box swept down from above. it finds the first body whose bounds it enters, and where
BodyCastCollector first = broadphase_query::create_body_cast_collector(CollectorKind::CLOSEST);
const AABox falling = aabox::make(vec3f::make(-0.1f, 4.9f, -0.1f), vec3f::make(0.1f, 5.1f, 0.1f));
broadphase_query::cast_aabb(*world, first, falling, vec3f::make(0.0f, -10.0f, 0.0f), filter);

if (const BodyCastHit *hit = broadphase_query::hit(first)) {
    printf("bounds entered at %.2f\n", hit->fraction);
}
```

### Filters

```cpp
// a filter starts with every layer enabled. you can narrow it by object or broadphase layer,
// by group and mask, and by a function of the body
Filter filter = filter::create(world->settings.layers);
filter::disable_object_layer(filter, world->settings.layers, moving);
filter.body_filter = not_this_body;
filter.body_filter_context = &ground;

CastRayCollector collector = cast_ray::create_collector(CollectorKind::ANY);
const Rayf ray = {vec3f::make(0.0f, 5.0f, 0.0f), vec3f::make(0.0f, -1.0f, 0.0f), 10.0f};
query::cast_ray(*world, collector, cast_ray::default_settings(), ray, filter);
// the crate's layer is off and the ground is filtered out, so nothing is hit
```

```cpp
/** keeps every body but one: the caller's own, say */
bool not_this_body(BodyId body_id, void *context) {
    return body_id != *static_cast<const BodyId *>(context);
}
```

## Constraints

A constraint holds two bodies relative to each other. `<type>_constraint::create(world, body_a, body_b, settings)`
returns its id.

`get(world, id)` returns the constraint's record, so you can change its limits and motors. The record is valid until
the next create of that type. Get it again each time instead of keeping it.

Removing either body removes the constraint. You can also remove any constraint with `constraints::remove(world, id)`.

Points and axes are in world space by default. With `.space = ConstraintSpace::LOCAL`, they are relative to each body.
The two sides of a constraint are named `_a` and `_b`, like its bodies.

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_constraints">
        <img src="./examples/screenshots/example_constraints.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Constraints</strong>
      </a><br/>
      <sub><a href="./examples/src/example_constraints.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Hinge

```cpp
// a door hinged along y at its left edge. it opens a quarter turn at most, and its motor
// drives it open. a velocity motor applies no torque until it is given a maximum, so this
// one has one
BodyId frame = rigid_body::create(*world, {
    .shape = nothing,
    .object_layer = not_moving,
    .motion_type = MotionType::STATIC,
    .position = vec3f::make(0.0f, 1.0f, 0.0f),
});
BodyId door = rigid_body::create(*world, {
    .shape = door_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(0.5f, 1.0f, 0.0f),
});
const ConstraintId hinge_id = hinge_constraint::create(*world, frame, door, {
    .point_a = vec3f::make(0.0f, 1.0f, 0.0f),
    .point_b = vec3f::make(0.0f, 1.0f, 0.0f),
    .hinge_axis_a = vec3f::make(0.0f, 1.0f, 0.0f),
    .hinge_axis_b = vec3f::make(0.0f, 1.0f, 0.0f),
    .normal_axis_a = vec3f::make(1.0f, 0.0f, 0.0f),
    .normal_axis_b = vec3f::make(1.0f, 0.0f, 0.0f),
    .limits_min = 0.0f,
    .limits_max = 0.5f * scalar::PI,
    .motor_settings = {.max_motor_torque = 100.0f},
});

// the id names the constraint. get returns its record for changes, valid until the next
// hinge create
HingeConstraint *hinge = hinge_constraint::get(*world, hinge_id);
hinge_constraint::set_motor_state(*hinge, MotorState::VELOCITY);
hinge_constraint::set_target_angular_velocity(*hinge, 2.0f);
```

```cpp
// remove it, or remove either body. after that, the id resolves to nothing
constraints::remove(*world, hinge_id);
```

### Point

```cpp
// a pendulum. the ball hangs 2 m below the point it swings about. a static body with an
// empty shape is the anchor
BodyId anchor = rigid_body::create(*world, {
    .shape = nothing,
    .object_layer = not_moving,
    .motion_type = MotionType::STATIC,
    .position = vec3f::make(10.0f, 5.0f, 0.0f),
});
BodyId bob = rigid_body::create(*world, {
    .shape = ball_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(12.0f, 5.0f, 0.0f),
});
point_constraint::create(*world, anchor, bob, {
    .point_a = vec3f::make(10.0f, 5.0f, 0.0f),
    .point_b = vec3f::make(10.0f, 5.0f, 0.0f),
});
```

### Distance

```cpp
// a bungee. a spring pulls it back past 3 m. a min or max of -1 keeps the starting distance
BodyId jumper = rigid_body::create(*world, {
    .shape = ball_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(14.0f, 5.0f, 0.0f),
});
distance_constraint::create(*world, anchor, jumper, {
    .point_a = vec3f::make(10.0f, 5.0f, 0.0f),
    .point_b = vec3f::make(14.0f, 5.0f, 0.0f),
    .min_distance = 0.0f,
    .max_distance = 3.0f,
    .spring_settings = {
        .mode = SpringMode::FREQUENCY_AND_DAMPING,
        .frequency_or_stiffness = 2.0f,
        .damping = 0.5f,
    },
});
```

### Slider

```cpp
// a lift. the platform slides along y only, and its position motor holds it 2 m up the
// rail. a position motor drives through a spring, so a load makes it sag. at 10 Hz this
// spring sags by only millimetres
BodyId rail = rigid_body::create(*world, {
    .shape = nothing,
    .object_layer = not_moving,
    .motion_type = MotionType::STATIC,
    .position = vec3f::make(20.0f, 0.0f, 0.0f),
});
BodyId platform = rigid_body::create(*world, {
    .shape = block_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(20.0f, 0.0f, 0.0f),
});
const ConstraintId lift_id = slider_constraint::create(*world, rail, platform, {
    .slider_axis_a = vec3f::make(0.0f, 1.0f, 0.0f),
    .slider_axis_b = vec3f::make(0.0f, 1.0f, 0.0f),
    .normal_axis_a = vec3f::make(1.0f, 0.0f, 0.0f),
    .normal_axis_b = vec3f::make(1.0f, 0.0f, 0.0f),
    .auto_detect_point = true,
    .limits_min = 0.0f,
    .limits_max = 5.0f,
    .motor_settings = {.spring = {.frequency_or_stiffness = 10.0f, .damping = 1.0f}},
});

SliderConstraint *lift = slider_constraint::get(*world, lift_id);
slider_constraint::set_motor_state(*lift, MotorState::POSITION);
slider_constraint::set_target_position(*lift, 2.0f);
```

### Fixed

```cpp
// a weld. the two bodies keep their relative pose and move as one
BodyId left = rigid_body::create(*world, {
    .shape = block_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(30.0f, 3.0f, 0.0f),
});
BodyId right = rigid_body::create(*world, {
    .shape = block_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(31.0f, 3.0f, 0.0f),
});
fixed_constraint::create(*world, left, right, {.auto_detect_point = true});
```

### Swing-twist and cone

```cpp
// a shoulder. the arm swings within a 45 degree cone around the twist axis, here x. it
// twists up to 30 degrees either way. a cone constraint is the same without the twist limits
BodyId torso = rigid_body::create(*world, {
    .shape = nothing,
    .object_layer = not_moving,
    .motion_type = MotionType::STATIC,
    .position = vec3f::make(40.0f, 3.0f, 0.0f),
});
BodyId arm = rigid_body::create(*world, {
    .shape = ball_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(40.5f, 3.0f, 0.0f),
});
swing_twist_constraint::create(*world, torso, arm, {
    .point_a = vec3f::make(40.0f, 3.0f, 0.0f),
    .point_b = vec3f::make(40.0f, 3.0f, 0.0f),
    .twist_axis_a = vec3f::make(1.0f, 0.0f, 0.0f),
    .plane_axis_a = vec3f::make(0.0f, 0.0f, 1.0f),
    .twist_axis_b = vec3f::make(1.0f, 0.0f, 0.0f),
    .plane_axis_b = vec3f::make(0.0f, 0.0f, 1.0f),
    .normal_half_cone_angle = 0.25f * scalar::PI,
    .plane_half_cone_angle = 0.25f * scalar::PI,
    .twist_min_angle = -scalar::PI / 6.0f,
    .twist_max_angle = scalar::PI / 6.0f,
});
```

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_ragdoll">
        <img src="./examples/screenshots/example_ragdoll.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Ragdoll</strong>
      </a><br/>
      <sub><a href="./examples/src/example_ragdoll.cpp">source</a></sub>
    </td>
  </tr>
</table>

```cpp
cone_constraint::create(*world, cone_anchor, cone_arm, {
    .point_a = vec3f::make(40.0f, 6.0f, 0.0f),
    .twist_axis_a = vec3f::make(1.0f, 0.0f, 0.0f),
    .point_b = vec3f::make(40.0f, 6.0f, 0.0f),
    .twist_axis_b = vec3f::make(1.0f, 0.0f, 0.0f),
    .half_cone_angle = 0.25f * scalar::PI,
});
```

### Six degrees of freedom

```cpp
// each axis has its own setting. here the body slides along x up to a metre either way and
// turns about y. the other axes are locked
BodyId base = rigid_body::create(*world, {
    .shape = nothing,
    .object_layer = not_moving,
    .motion_type = MotionType::STATIC,
    .position = vec3f::make(50.0f, 3.0f, 0.0f),
});
BodyId cart = rigid_body::create(*world, {
    .shape = block_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(50.0f, 3.0f, 0.0f),
});

SixDOFConstraintSettings rails;
rails.point_a = vec3f::make(50.0f, 3.0f, 0.0f);
rails.point_b = vec3f::make(50.0f, 3.0f, 0.0f);
for (uint32_t axis = 0; axis < SixDOFConstraint::Axis::NUM; axis++) {
    rails.limit_min[axis] = 0.0f;
    rails.limit_max[axis] = 0.0f;
}
rails.limit_min[SixDOFConstraint::Axis::TRANSLATION_X] = -1.0f;
rails.limit_max[SixDOFConstraint::Axis::TRANSLATION_X] = 1.0f;
rails.limit_min[SixDOFConstraint::Axis::ROTATION_Y] = -scalar::PI;
rails.limit_max[SixDOFConstraint::Axis::ROTATION_Y] = scalar::PI;
six_dof_constraint::create(*world, base, cart, rails);

rigid_body::set_linear_velocity(*world, cart, vec3f::make(5.0f, 0.0f, 0.0f));
```

### Motors and springs

A motor drives a hinge, slider, swing-twist or six-dof axis.

- `MotorState::VELOCITY` drives to a target velocity.
- `MotorState::POSITION` drives to a target position, using the motor's spring.

A velocity motor applies at most `max_motor_torque` or `max_motor_force` from its `MotorSettings`. Both are 0 by
default, so give a velocity motor the strength it needs. A position motor's spring applies at most
`max_spring_torque` or `max_spring_force`, which are unbounded by default.

A limit gives way under a motor in proportion to the motor's strength. Keep a motor that drives against a limit no
stronger than it needs to be.

A spring with `frequency_or_stiffness` above 0 makes a limit or a distance soft.

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_constraint_motors">
        <img src="./examples/screenshots/example_constraint_motors.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Constraint Motors</strong>
      </a><br/>
      <sub><a href="./examples/src/example_constraints_motors.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_hinge_motor">
        <img src="./examples/screenshots/example_hinge_motor.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Hinge Motor</strong>
      </a><br/>
      <sub><a href="./examples/src/example_hinge_motor.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Forces and breaking

`constraints::get_constraint_force(world.constraints, id)` is the force a constraint held body `b` with in the last
step, in N and world space. `get_constraint_torque` is its torque in N m, not counting the torque of that force about
the anchor.

A constraint with a `force_threshold` or `torque_threshold` adds a `JointEvent` to `world.events.joints` in each step
its force or torque reaches the threshold. A threshold of 0 reports the constraint in every step it is awake. A
sleeping constraint reports nothing. `constraints::set_force_threshold` and `set_torque_threshold` change them later.

```cpp
// a breakable joint. a constraint whose force or torque reaches its threshold in a step
// makes a joint event for that step. here each one disables its constraint, so it holds
// nothing until you enable it again
BodyId hook = rigid_body::create(*world, {
    .shape = nothing,
    .object_layer = not_moving,
    .motion_type = MotionType::STATIC,
    .position = vec3f::make(60.0f, 5.0f, 0.0f),
});
BodyId weight = rigid_body::create(*world, {
    .shape = block_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(60.0f, 4.0f, 0.0f),
});
const ConstraintId rope = point_constraint::create(*world, hook, weight, {
    .point_a = vec3f::make(60.0f, 5.0f, 0.0f),
    .point_b = vec3f::make(60.0f, 5.0f, 0.0f),
    .force_threshold = 5000.0f,
});
for (int i = 0; i < 120; i++) {
    if (i >= 60) rigid_body::add_force(*world, weight, vec3f::make(0.0f, -100000.0f, 0.0f), true);
    world::step(*world, 1.0f / 60.0f);
    for (uint32_t j = 0; j < world->events.joints.length; j++) {
        const ConstraintId overloaded = world->events.joints[j].constraint_id;
        constraints::set_enabled(*world, overloaded, false);
    }
    // or read the force it holds with, N, and its torque, N m
    const Vec3f force = constraints::get_constraint_force(world->constraints, rope);
}
```

`constraint_hertz` and `constraint_damping_ratio` set how stiffly a constraint holds, 60 and 2 by default.
`constraints::set_constraint_tuning` changes them. A lower hertz lets the constraint stretch, which can calm a heavy
chain.

### Joined bodies colliding

Two bodies a constraint joins do not collide with each other. No pair is made between them, and creating the
constraint drops the contacts they had. Set `collide_connected = true` in its settings to let them collide.
`constraints::set_collide_connected(world, id, on)` changes it later: off drops their contacts at once, and on finds
them again in the next step. While any constraint between two bodies has it off, they do not collide. Removing that
constraint lets them collide again.

```cpp
// a lid hinged to the box it rests on. bodies a constraint joins do not collide unless it has
// collide_connected, so without it the lid would swing down through the box
BodyId crate = rigid_body::create(*world, {
    .shape = block_shape,
    .object_layer = not_moving,
    .motion_type = MotionType::STATIC,
    .position = vec3f::make(70.0f, 0.9f, 0.0f),
});
BodyId lid = rigid_body::create(*world, {
    .shape = block_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(70.0f, 1.1f, 0.0f),
});
const ConstraintId lid_hinge = hinge_constraint::create(*world, crate, lid, {
    .point_a = vec3f::make(69.5f, 1.0f, 0.0f),
    .point_b = vec3f::make(69.5f, 1.0f, 0.0f),
    .hinge_axis_a = vec3f::axis_z(),
    .hinge_axis_b = vec3f::axis_z(),
    .normal_axis_a = vec3f::axis_x(),
    .normal_axis_b = vec3f::axis_x(),
    .collide_connected = true,
});
```

```cpp
// turned off, the pair between them and its contacts are dropped at once. it wakes neither body
constraints::set_collide_connected(*world, lid_hinge, false);
rigid_body::wake(*world, lid);
```

## Character controller

`kcc` moves a character through the world with sweeps. It walks up slopes and stairs, slides along walls, sticks to the
floor going down, and stands on moving bodies.

A character is not a rigid body. It can have an optional inner body. This is a kinematic body that follows the
character, so other bodies and queries can see it.

```cpp
// a capsule standing on its feet. the character's position is at its feet, so the capsule is
// raised 0.8 m
Ref<Shape> standing_capsule = capsule::create({.half_height_of_cylinder = 0.5f, .radius = 0.3f});
Ref<Shape> standing = transformed::create({
    .shape = standing_capsule,
    .position = vec3f::make(0.0f, 0.8f, 0.0f),
});

// the inner body represents the character in the world. rigid bodies and queries see it
KCCSettings character_settings;
character_settings.shape = standing;
character_settings.max_slope_angle = 45.0f * scalar::DEGREES_TO_RADIANS;
character_settings.inner_rigid_body_shape = standing;
character_settings.inner_rigid_body_object_layer = moving;

Ref<KCC> character = kcc::create(character_settings, vec3f::zero(), quatf::identity());
kcc::add(*world, *character);

// the character collides with everything its layer collides with
Filter filter = filter::create(world->settings.layers);
filter::set_from_layer(filter, world->settings.layers, moving, 0xffffffffu, 0xffffffffu);
```

```cpp
// one game frame. the velocity starts from the ground's when standing, or keeps falling when
// not, and adds the input. then the character moves: it slides along walls, climbs stairs and
// sticks to floors going down. then the world steps
KCCUpdateSettings update_settings;
for (int frame = 0; frame < 180; frame++) {
    const Vec3f input = vec3f::make(3.0f, 0.0f, 0.0f);

    Vec3f velocity;
    if (character->ground.state == KCC::GroundState::ON_GROUND) {
        velocity = character->ground.velocity;
    } else {
        const float vertical = vec3f::dot(character->linear_velocity, character->up);
        velocity = vec3f::scale(character->up, vertical);
    }
    velocity = vec3f::scale_and_add(velocity, gravity, delta_time);
    character->linear_velocity = vec3f::add(velocity, input);

    kcc::update(*world, *character, delta_time, gravity, update_settings, &listener, filter);
    world::step(*world, delta_time);
}

const Vec3f position = character->position;
const bool on_ground = character->ground.state == KCC::GroundState::ON_GROUND;
printf("at x %.2f y %.2f\n", vec3f::x(position), vec3f::y(position));
printf("%s\n", on_ground ? "on the ground" : "not on the ground");
```

`character.ground` describes what the character stands on. Its `state` is one of `KCC::GroundState::ON_GROUND`,
`ON_STEEP_GROUND`, `NOT_SUPPORTED` and `IN_AIR`. It also has a `body_id`, a `normal`, and the ground's `velocity`.

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_kinematic_character_controller">
        <img src="./examples/screenshots/example_kinematic_character_controller.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Kinematic Character Controller</strong>
      </a><br/>
      <sub><a href="./examples/src/example_kcc.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_kcc_stress_test">
        <img src="./examples/screenshots/example_kcc_stress_test.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>KCC Stress Test</strong>
      </a><br/>
      <sub><a href="./examples/src/example_kcc_stress_test.cpp">source</a></sub>
    </td>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_floating_character_controller">
        <img src="./examples/screenshots/example_floating_character_controller.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Floating Character Controller</strong>
      </a><br/>
      <sub><a href="./examples/src/example_floating_character_controller.cpp">source</a></sub>
    </td>
  </tr>
</table>

### Changing shape

```cpp
// a shorter shape on the same feet. set_shape returns false and keeps the old shape if the new
// one would sink deeper than the given depth
Ref<Shape> crouching_capsule = capsule::create({.half_height_of_cylinder = 0.2f, .radius = 0.3f});
Ref<Shape> crouching = transformed::create({
    .shape = crouching_capsule,
    .position = vec3f::make(0.0f, 0.5f, 0.0f),
});

const bool crouched = kcc::set_shape(*world, *character, crouching, filter, &listener, 0.01f);
if (crouched) kcc_policy::set(policy, crate, {.can_receive_impulses = false});
```

Put the origin of every shape at the character's feet. Then you can swap shapes freely.

### Listeners and policies

A `KCC::Listener` sets how the character treats the bodies it meets. Each of its callbacks is optional:

- `on_adjust_body_velocity` changes a body's velocity as the character sees it, such as a conveyor belt.
- `on_contact_validate` lets the character pass through a contact.
- `on_contact_added` and `on_contact_persisted` set a contact's push settings.
- `on_contact_solve` changes the character's velocity against a contact.
- `on_contact_removed` reports a contact that ended.

Pass the listener to each call, or null for none.

```cpp
// a listener's callbacks run as the character meets bodies. each one is optional. this one
// keeps the character from sliding on a still, walkable surface
KCC::Listener standing_still = {};
standing_still.on_contact_solve = [](
        const KCC &self, BodyId, SubShapeId, Vec3f, Vec3f contact_normal,
        Vec3f contact_velocity, Vec3f, Vec3f &io_new_character_velocity, void *) {
    const bool still = vec3f::squared_length(contact_velocity) <= 1e-12f;
    if (still && !kcc::is_slope_too_steep(self, contact_normal)) {
        io_new_character_velocity = vec3f::zero();
    }
};
```

A policy is per body data. `kcc_policy::listener` turns a policy into a listener:

```cpp
// a policy sets how characters treat each body. bodies without their own entry use the
// defaults. one policy can serve any number of characters. here the crate can be pushed, until
// the character crouches below
KCC::Policy policy = kcc_policy::create();
kcc_policy::set(policy, crate, {.can_receive_impulses = true});

// the character asks a listener. this one reads the policy, so changes to the policy apply at
// once
const KCC::Listener listener = kcc_policy::listener(policy);
```

A policy sets how a character treats each body:

- `ignore`: the character passes through the body.
- `can_push_character = false`: the body blocks the character but does not move it.
- `can_receive_impulses = false`: the character does not push the body.
- `slide_on_walkable = false`: the character does not slide on a still, walkable surface of the body.
- `surface_linear_velocity` and `surface_angular_velocity`: the body moves the character like a conveyor belt.

The JS package's characters use policies only. A listener's callbacks would have to call from the wasm into JS.

### Your own loop

```cpp
// update does the whole move in one call. the toolkit splits it into phases, so your own loop
// can edit the contacts between collide and solve. here the character jumps up through a
// one-way platform. from below, the loop discards the platform's contacts and the sweep's hit
// on it
Ref<Shape> platform_shape = box::create({.half_extents = vec3f::make(1.5f, 0.1f, 1.5f)});
BodyId platform = rigid_body::create(*world, {
    .shape = platform_shape,
    .object_layer = not_moving,
    .motion_type = MotionType::STATIC,
    .position = vec3f::make(vec3f::x(character->position), 1.8f, 0.0f),
});
const auto from_below = [&](const KCC::Contact &contact) {
    return contact.body_id == platform && vec3f::y(contact.contact_normal) < 0.5f;
};

character->linear_velocity = vec3f::make(0.0f, 7.0f, 0.0f);
for (int frame = 0; frame < 90; frame++) {
    Vec3f velocity = vec3f::scale_and_add(character->linear_velocity, gravity, delta_time);
    character->linear_velocity = velocity;
    Vec3f position = character->position;
    float time_remaining = delta_time;

    for (uint32_t iteration = 0; iteration < character->max_collision_iterations; iteration++) {
        if (time_remaining < character->min_time_remaining) break;

        // the contacts around the character, less the platform's from below
        const Vec3f direction = vec3f::normalize_or_zero(velocity);
        kcc::collide(*world, *character, position, direction, filter, &listener);
        for (uint32_t i = 0; i < character->contacts.length; i++) {
            KCC::Contact &contact = character->contacts[i];
            if (from_below(contact)) contact.was_discarded = true;
        }

        // the velocity that slides along them, and how far it goes
        Vec3f displacement;
        float time_simulated = kcc::solve(
            *world, *character, velocity, delta_time, time_remaining, &listener, displacement);

        // stop short of what the sweep hits, unless it is the platform from below
        KCC::Contact hit;
        const bool blocked = kcc::cast(
            hit, *world, *character, position, displacement, filter, &listener);
        if (blocked && !from_below(hit)) {
            displacement = vec3f::scale(displacement, hit.fraction);
            time_simulated *= hit.fraction;
        }

        position = vec3f::add(position, displacement);
        time_remaining -= time_simulated;
    }

    kcc::set_position(*world, *character, position);
    kcc::update_ground(*world, *character, delta_time, false, &listener);

    // it lands on the platform on the way down
    const bool landed = character->ground.state == KCC::GroundState::ON_GROUND;
    if (landed && vec3f::y(character->linear_velocity) <= 0.0f) {
        character->linear_velocity = vec3f::zero();
    }
    world::step(*world, delta_time);
}
```

`collide`, `solve` and `cast` are the phases of a move. `move` runs them once per collision iteration.

Between `collide` and `solve`, you can set a contact's `was_discarded` and `linear_velocity`. The solve, the sweep and
the ground check skip discarded contacts.

`update` runs the same phases, plus a few more:

- Contact tracking, with `begin_contact_tracking` and `end_contact_tracking`.
- `cancel_velocity_towards_steep_slopes` before the move.
- `stick_to_floor` and `walk_stairs` after it.

### Contacts

```cpp
// the contacts from the last update, refresh_contacts or set_shape. each one is added,
// persisted or removed
uint32_t touching = 0;
for (uint32_t i = 0; i < character->contact_events.length; i++) {
    const KCC::ContactEvent &event = character->contact_events[i];
    if (event.kind != KCC::ContactEventKind::REMOVED) touching++;
}
printf("touching %u bodies\n", touching);
```

```cpp
// when the last Ref lets go, the inner body leaves the world and the character is freed.
// kcc::remove takes the body out sooner and keeps the character
character = nullptr;
```

## Custom shapes

A shape type of your own takes one of eight user slots, from `ShapeType::USER_1` to `ShapeType::USER_8`. Its def lists
its functions, and `dispatch::init` adds it next to the built-in types.

Its shapes are a struct of yours that derives from `Shape`, like every built-in shape such as `BoxShape`.

- `shapes::allocate<T>` makes one.
- `shapes::as<T>` reads a shape as your type.
- `shapes::release<T>` frees one. Call it from the def's `destroy`, which runs when the last `Ref` to the shape lets go.

This example is an ellipsoid:

```cpp
// an ellipsoid, a convex shape tumble does not have, in user slot 1. its struct derives from
// Shape, like the built-ins
constexpr ShapeType SHAPE_ELLIPSOID = ShapeType::USER_1;

struct EllipsoidShape : Shape {
    static constexpr ShapeType TYPE = SHAPE_ELLIPSOID;
    Vec3f radii;
    float density;
    // what it collides as: a hull of points on its surface
    Ref<Shape> hull;
};
```

A convex type gives a support function, which rays and shape casts use, and the geometry it collides as: a sphere, a capsule
or a polytope. With them it collides with every other convex shape, mesh and plane.

```cpp
// rays and shape casts see a convex shape through its support, which is the farthest point in a
// direction. for radii r and a local direction d, it is r^2 d / |r d|, per component
Vec3f ellipsoid_support(Support &support, Vec3f direction) {
    const Vec3f local = support::to_local_direction(support, direction);
    const EllipsoidShape &ellipsoid = *static_cast<const EllipsoidShape *>(support.user.data);
    const Vec3f scale = vec3f::abs(support.user.scale);
    const Vec3f radii = vec3f::multiply(ellipsoid.radii, scale);

    const Vec3f stretched = vec3f::multiply(radii, local);
    const float length = vec3f::length(stretched);
    Vec3f point = vec3f::zero();
    if (length > 0.0f) point = vec3f::scale(vec3f::multiply(radii, stretched), 1.0f / length);

    const Vec3f rounded = support::add_radius_along(point, local, support.add_radius);
    return support::to_caller_space(support, rounded);
}

// the shape has no core to round, so its radius is 0
void ellipsoid_set_support(Support &out, const Shape *shape, Vec3f scale) {
    out.get_support = ellipsoid_support;
    out.has_transform = false;
    out.add_radius = 0.0f;
    out.radius = 0.0f;
    out.user.data = shape;
    out.user.scale = scale;
}

// contacts are made between spheres, capsules and polytopes. the ellipsoid collides as its hull
bool ellipsoid_geometry(
        ConvexGeometry &out, const Shape *shape, Vec3f scale, PolytopeScratch &scratch) {
    const Shape *hull = shapes::as<EllipsoidShape>(shape).hull;
    return convex::hull_geometry(out, hull, scale, scratch);
}
```

```cpp
void ellipsoid_mass_properties(MassProperties &out, const Shape *shape) {
    const EllipsoidShape &ellipsoid = shapes::as<EllipsoidShape>(shape);
    const float a = vec3f::x(ellipsoid.radii);
    const float b = vec3f::y(ellipsoid.radii);
    const float c = vec3f::z(ellipsoid.radii);
    out.mass = 4.0f / 3.0f * scalar::PI * a * b * c * ellipsoid.density;
    const float k = out.mass / 5.0f;
    out.inertia = mat4f::from_scaling(vec3f::make(
        k * (b * b + c * c),
        k * (a * a + c * c),
        k * (a * a + b * b)));
}

// the gradient of x^2/a^2 + y^2/b^2 + z^2/c^2 at the point
void ellipsoid_surface_normal(SurfaceNormalResult &io, const Shape *shape, SubShapeId) {
    const Vec3f radii = shapes::as<EllipsoidShape>(shape).radii;
    const Vec3f gradient = vec3f::divide(io.position, vec3f::multiply(radii, radii));
    const bool at_centre = vec3f::squared_length(gradient) <= 0.0f;
    io.normal = at_centre ? vec3f::axis_y() : vec3f::normalize(gradient);
}

// the surface is curved, so there is no face to build a manifold from. contacts are single points
void ellipsoid_supporting_face(SupportingFaceResult &io, Vec3f, const Shape *, SubShapeId) {
    io.face.num_vertices = 0;
}

int32_t ellipsoid_material(const Shape *shape, SubShapeId) { return shape->material_id; }

float ellipsoid_inner_radius(const Shape *shape) {
    const Vec3f r = shapes::as<EllipsoidShape>(shape).radii;
    return scalar::min(vec3f::x(r), scalar::min(vec3f::y(r), vec3f::z(r)));
}

void ellipsoid_collide_point(
        CollidePointCollector &collector, const CollidePointSettings &, Vec3f point,
        const Shape *shape, const SubShapeIdBuilder &sub_shape_id, const Transform &transform) {
    // move the point into the shape's space. it is inside when the scaled coordinates fall within
    // the unit sphere
    const Vec3f offset = vec3f::subtract(point, transform.position);
    const Quatf inverse_rotation = quatf::conjugate(transform.quaternion);
    const Vec3f local = vec3f::transform_quat(offset, inverse_rotation);

    const EllipsoidShape &ellipsoid = shapes::as<EllipsoidShape>(shape);
    const Vec3f scale = vec3f::abs(transform.scale);
    const Vec3f radii = vec3f::multiply(ellipsoid.radii, scale);
    if (vec3f::squared_length(vec3f::divide(local, radii)) > 1.0f) return;

    CollidePointHit hit = collide_point::create_hit();
    hit.sub_shape_id_b = sub_shape_id.value;
    hit.body_id_b = collector.body_id_b;
    collide_point::add_hit(collector, hit);
}

// three rings, one in each axis plane
void ellipsoid_draw(DebugDraw &out, const Shape *shape, const Transform &transform, Color color) {
    const EllipsoidShape &ellipsoid = shapes::as<EllipsoidShape>(shape);
    const Vec3f radii = vec3f::multiply(ellipsoid.radii, transform.scale);
    const Quatf rotation = transform.quaternion;
    const Vec3f centre = transform.position;

    for (int plane = 0; plane < 3; plane++) {
        Vec3f previous = vec3f::zero();
        for (int i = 0; i <= 24; i++) {
            const float angle = 2.0f * scalar::PI * (float)i / 24.0f;
            const float u = scalar::cos(angle);
            const float v = scalar::sin(angle);

            Vec3f ring;
            if (plane == 0) ring = vec3f::make(u, v, 0.0f);
            if (plane == 1) ring = vec3f::make(u, 0.0f, v);
            if (plane == 2) ring = vec3f::make(0.0f, u, v);

            const Vec3f offset = vec3f::transform_quat(vec3f::multiply(ring, radii), rotation);
            const Vec3f point = vec3f::add(centre, offset);
            if (i > 0) debug::line(out, previous, point, color);
            previous = point;
        }
    }
}
```

```cpp
/** frees a shape of the type when the last Ref to it lets go */
void destroy_ellipsoid(Shape *shape) {
    shapes::as<EllipsoidShape>(shape).hull = nullptr;
    shapes::release<EllipsoidShape>(shape);
}

ShapeDef ellipsoid_def() {
    ShapeDef def = {};
    def.type = SHAPE_ELLIPSOID;
    def.destroy = destroy_ellipsoid;
    def.set_support = ellipsoid_set_support;
    def.get_convex_geometry = ellipsoid_geometry;
    def.compute_mass_properties = ellipsoid_mass_properties;
    def.get_surface_normal = ellipsoid_surface_normal;
    def.get_supporting_face = ellipsoid_supporting_face;
    def.get_material = ellipsoid_material;
    def.get_inner_radius = ellipsoid_inner_radius;
    // rays against a convex type use its support
    def.cast_ray = convex::cast_ray_vs_convex;
    def.collide_point = ellipsoid_collide_point;
    def.draw = ellipsoid_draw;
    // define_shape fills in the defaults for anything the def leaves out
    return shapes::define_shape(def);
}

/** a shape of the type: its own fields, and the bounds, centre of mass and volume of every shape */
Shape *create_ellipsoid(Vec3f radii, float density) {
    EllipsoidShape *shape = shapes::allocate<EllipsoidShape>();
    if (shape == nullptr) return nullptr;
    shape->radii = radii;
    shape->density = density;
    // 8 rings of 12 points and the two poles
    Vec3f points[98];
    uint32_t count = 0;
    points[count++] = vec3f::make(0.0f, vec3f::y(radii), 0.0f);
    points[count++] = vec3f::make(0.0f, -vec3f::y(radii), 0.0f);
    for (int ring = 1; ring <= 8; ring++) {
        const float polar = scalar::PI * (float)ring / 9.0f;
        for (int i = 0; i < 12; i++) {
            const float azimuth = 2.0f * scalar::PI * (float)i / 12.0f;
            const float ring_radius = scalar::sin(polar);
            const Vec3f unit = vec3f::make(ring_radius * scalar::cos(azimuth), scalar::cos(polar),
                                           ring_radius * scalar::sin(azimuth));
            points[count++] = vec3f::multiply(unit, radii);
        }
    }
    shape->hull = convex_hull::create({.positions = points, .num_positions = count});
    shape->aabb = aabox::make(vec3f::negate(radii), radii);
    shape->center_of_mass = vec3f::zero();
    shape->volume = 4.0f / 3.0f * scalar::PI * vec3f::x(radii) * vec3f::y(radii) * vec3f::z(radii);
    shape->material_id = -1;
    return shape;
}
```

```cpp
// register the type next to the built-ins. it then collides with every convex type, mesh and
// plane, in compounds and inside wrappers. a pair function of your own, set afterwards
// with shapes::set_pair_fn, replaces the generic one for a pair of types
const ShapeDef def = ellipsoid_def();
dispatch::init(&def, 1);
```

```cpp
// an egg, 0.3 m wide and 0.5 m tall, dropped on its side. it rolls to rest on its long axis
Ref<Shape> egg_shape = create_ellipsoid(vec3f::make(0.3f, 0.5f, 0.3f), 1000.0f);
BodyId body = rigid_body::create(*world, {
    .shape = egg_shape,
    .object_layer = moving,
    .motion_type = MotionType::DYNAMIC,
    .position = vec3f::make(0.0f, 2.0f, 0.0f),
    .quaternion = quatf::make(0.0f, 0.0f, 0.38268343f, 0.92387953f),
});
for (int i = 0; i < 300; i++) world::step(*world, 1.0f / 60.0f);
printf("the egg rests at y %.2f\n", vec3f::y(rigid_body::get_position(*world, body)));
```

The voxel example is a custom shape over a grid of cells:

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_voxel_custom_shape">
        <img src="./examples/screenshots/example_voxel_custom_shape.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Voxel Custom Shape</strong>
      </a><br/>
      <sub><a href="./examples/src/example_voxel_custom_shape.cpp">source</a></sub>
    </td>
  </tr>
</table>

A type that is not convex leaves `set_support` null and is a container: it lists its leaves, and the engine collides each
leaf near the other shape. A leaf is a triangle, a quad cell face or a convex child shape, with a stable sub shape id and,
for triangles, which edges are active. Every leaf of one container gives the same sub shape id count. Internal edges are
removed, so a body slides over the seams between triangle and quad leaves without catching, as it does over a triangle mesh.

Implement both hooks on `ShapeDef` for a container.

- `for_each_leaf_index(shape, bounds, visit, context)` calls `visit(context, index)` once for each candidate in strictly
  increasing index order. Include every leaf that might meet the box in unscaled local space. Stop when the visitor returns false.
- `get_leaf(out, shape, index)` fills a `ShapeLeaf` with that index, the common count, its kind and the geometry for that kind.
  Indices may have gaps and must stay below the count.

The engine caches candidate indices and collision state between steps. It fetches geometry by index whenever it collides
the pair. Keep each index bound to the same leaf until you notify the engine of a shape change with `rigid_body::set_shape`.
Set `skips_pair_cache` for containers that change without that notification.

A pair function of your own, set with `shapes::set_pair_fn`, replaces the generic one for a pair of types. `shapes::set_collide_shape_fn` and `shapes::set_cast_shape_fn` replace the
query and cast functions only. Call them after `dispatch::init`. A container with no override of its own is queried and
swept through its leaves.

A contact's material comes from its shape's `get_material`, for the contact's sub shape id. Hits carry no material.
`rigid_body::get_material` returns a hit's material. So a type made of parts with their own materials, such as the
cells of a grid, picks the material by sub shape id.

Some types use sub shape ids that name state you keep between steps, such as a pool of hits you clear each step. Such a
type sets `skips_pair_cache`. Normally, a pair that barely moved reuses the last step's contacts, which would name state
you have cleared. With the flag set, the type's pairs always collide again.

Each distinct pair of sub shape ids can produce a separate manifold for the same body pair. The solver uses the
manifolds the shape reports to build the contact rows.

## Debug drawing

```cpp
// the buffers grow as you draw into them, and keep their memory when cleared. clear and redraw
// them each frame
DebugDraw buffers;
debug::clear(buffers);

// the bodies, coloured by motion type, with their velocities
debug::bodies(buffers, *world, {
    .color_mode = DebugDraw::BodyColorMode::MOTION_TYPE,
    .show_linear_velocity = true,
});

// each contact's points and normal, and the constraints' anchors and axes
debug::contacts(buffers, *world);
debug::joints(buffers, *world, {});

// a shape at any pose, such as a preview of where something would go
const Vec3f preview_position = vec3f::make(3.0f, 0.5f, 0.0f);
debug::shape(buffers, ball_shape, preview_position, quatf::identity(), {.color = color::GREEN});
draw_lines(buffers);
printf("%u lines\n", buffers.line_count);
```

```cpp
// line_count lines of two vertices each. each vertex is x y z as floats, then r g b a as
// bytes: ready to use as a vertex array of float3 and unorm8x4
void draw_lines(const DebugDraw &buffers) {
    upload_line_vertices(buffers.lines.data, buffers.line_count * 2);
}
```

`debug::character_contacts` draws a character's contacts. A custom shape draws through its def's `draw` using
`debug::line`. Without a `draw`, it draws as its bounds.

<table>
  <tr>
    <td align="center">
      <a href="https://isaac-mason.github.io/tumble/next/examples/?example=example_debug_renderer">
        <img src="./examples/screenshots/example_debug_renderer.png" width="200" height="133" style="object-fit:cover;"/><br/>
        <strong>Debug Renderer</strong>
      </a><br/>
      <sub><a href="./examples/src/example_debug.cpp">source</a></sub>
    </td>
  </tr>
</table>

## Determinism

```cpp
// the same scene, built in the same order and stepped the same way, gives exactly the same
// result. this holds in another world, another run, another machine, or the browser
BodyId first_ids[PILE_BODIES], second_ids[PILE_BODIES];
World *first = make_pile(ground_shape, ball_shape, first_ids);
World *second = make_pile(ground_shape, ball_shape, second_ids);
for (int i = 0; i < 300; i++) {
    world::step(*first, 1.0f / 60.0f);
    world::step(*second, 1.0f / 60.0f);
}
bool same = true;
for (int i = 0; i < PILE_BODIES; i++) {
    const Vec3f a_position = rigid_body::get_position(*first, first_ids[i]);
    const Vec3f b_position = rigid_body::get_position(*second, second_ids[i]);
    const Quatf a_quaternion = rigid_body::get_quaternion(*first, first_ids[i]);
    const Quatf b_quaternion = rigid_body::get_quaternion(*second, second_ids[i]);
    if (memcmp(&a_position, &b_position, sizeof(Vec3f)) != 0) same = false;
    if (memcmp(&a_quaternion, &b_quaternion, sizeof(Quatf)) != 0) same = false;
}
printf("%s\n", same ? "bit for bit the same" : "they differ");
```

tumble uses no fused multiply-add, no fast math and no platform math library. Its trigonometry is its own. So the same
steps give exactly the same results natively and in WebAssembly, with SIMD and without. The tests check every build
against one hash of a simulated pile.

To keep results the same:

- Build tumble with its own flags, as its CMake does. That means `-ffp-contract=off`, or `/fp:precise` on MSVC, and no
  fast math.
- Build your own code that calls tumble's math headers with `-ffp-contract=off` too. The math is inline, so your flags
  compile it.
- Create bodies and constraints and step in the same order, with the same values.

## Acknowledgements

tumble draws on open source work by these authors and contributors.

- [Jorrit Rouwe](https://github.com/jrouwe) and contributors for the narrowphase, solver and broadphase structure
- [Erin Catto](https://github.com/erincatto) and contributors for contact management
- [three-mesh-bvh](https://github.com/gkjohnson/three-mesh-bvh) for the triangle mesh BVH
- [Isaac Mason](https://github.com/isaac-mason) for the earlier JavaScript implementation
