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

<Examples />

**Documentation**

This README is the guide. Every code block comes from a program in `docs/cpp/`, and the tests build and run each one.

<TOC />

## Getting tumble

### CMake

tumble's `CMakeLists.txt` defines the `tumble` library and its alias `tumble::tumble`. Fetch it with `FetchContent`, or
add a checkout such as a git submodule with `add_subdirectory(path/to/tumble)`. Then link the target:

<Snippet source="./cmake/fetch_content/CMakeLists.txt" select="fetch-content" />

Or install it with `cmake --install`, and find it from your project:

<Snippet source="./cmake/find_package/CMakeLists.txt" />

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

<Snippet source="./cpp/threads.cpp" select="pool" />

<Snippet source="./cpp/threads.cpp" select="pool-free" />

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

<Snippet source="./cpp/threads.cpp" select="readers" />

If other threads must use a world that may be stepping, put one lock around the step and around their use of it:

<Snippet source="./cpp/threads.cpp" select="mutex" />

An allocator you set must be thread-safe.

## Quick start

This creates a world and a floor, then drops a box and a ball onto it:

<Snippet source="./cpp/quick_start.cpp" select="quick-start" />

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

<Snippet source="./cpp/memory.cpp" select="arena" />

<Snippet source="./cpp/memory.cpp" select="set-allocator" />

`util::allocated_bytes` and `util::allocated_blocks` count the memory tumble holds:

<Snippet source="./cpp/memory.cpp" select="allocated" />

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

<Snippet source="./cpp/world.cpp" select="layers" />

<ExamplesTable ids="example_object_layer_filtering" />

### Settings

`WorldSettings` holds the layers, gravity, and the solver, narrowphase, sleeping and CCD settings. The defaults suit
most games. `world::create` copies the settings, so you can free them right after, or use them for another world:

<Snippet source="./cpp/world.cpp" select="settings" />

Set the optional `WorldSettings::clock_ns` callback to a monotonic nanosecond clock readable from any worker.
After each step, `world::get_profile(world)` reports stage durations and total elapsed nanoseconds.

### Stepping

After adding bodies in bulk, call `world::step(world, 0.0f)` to rebuild all dirty broadphase trees before running queries. This leaves the bodies in place and preserves accumulated forces.

`world::step(world, delta_time)` advances the world by one step. Step by a fixed time, and catch up a few steps when a
frame runs long. Then the simulation does not depend on the frame rate:

<Snippet source="./cpp/world.cpp" select="fixed-step" />

Each step runs `settings.solver.substeps` substeps, 4 by default. Contacts are soft springs: `contact_hertz` and
`contact_damping_ratio` set how stiff they are, and overlapping bodies are pushed apart at no more than
`contact_push_max_velocity`. More substeps make stacks and joint chains stiffer, at a cost.

### Events

A step tells a `ContactListener` of its pairs and contacts as it finds them, through `world::set_contact_listener`.
Every callback is optional.

<Snippet source="./cpp/world.cpp" select="listener" />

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

<ExamplesTable ids="example_conveyor_belt" />

A listener can keep what it hears for after the step:

<Snippet source="./cpp/world.cpp" select="events" />

A body removed between steps has its contacts reported removed by the next step.

#### Begin and end events

The listener decides and reacts during the step. To react to the contacts of a few bodies after it, set
`observes_contacts` on them. Each manifold of a pair of sub shapes touching, where either body observes, gives one begin
event when the listener keeps it and one end event when it is gone. A manifold that lasts gives no more events:

<Snippet source="./cpp/contacts.cpp" select="observe" />

`world::contact_begin_events` and `world::contact_end_events` hold the last step's events until the next step. A body
removed, or a contact dropped, between steps has its end events in the next step's list. A body asleep keeps its
manifolds, so sleeping and waking give none.

<Snippet source="./cpp/contacts.cpp" select="events" />

The events name the bodies and sub shapes, and the end events can name bodies that are gone. For what a body touches
now, `rigid_body::get_contact_data` writes its touching manifolds into your array: the other body, both sub shapes, the
normal, the deepest penetration and the world points.

<Snippet source="./cpp/contacts.cpp" select="data" />

A character's contacts are in its `contact_events`.

### Active bodies

The active list holds the dynamic and kinematic bodies that are awake. Read it with `world::get_num_active_bodies` and
`world::get_active_body`, which gives the id of the body at a place in the list, valid until the list next changes. After a
step, the list names every body the step moved, except those it put to sleep.

An activation listener hears each body join or leave the list. It hears changes from the step, and from calls such as
`rigid_body::wake`, as they happen. During a step, read only the supplied body ID and user data. To process changes
after the step, attach a recorder and flush it once `world::step` returns.

<Snippet source="./cpp/world.cpp" select="activation" />

<Snippet source="./cpp/world.cpp" select="activation-flush" />

## Rigid bodies

### Creating and removing

<Snippet source="./cpp/bodies.cpp" select="create" />

A body is named by its `BodyId`, which is safe to keep. `rigid_body::is_valid` is false for a removed body's id, even
after its slot is reused.

### Motion types

<Snippet source="./cpp/bodies.cpp" select="motion-types" />

Changing a body's motion type ends its current contacts. The next positive-duration step reports the removals and
checks for overlaps even if the body hasn't moved. A pair that still touches can end and begin again in that step.

### Position and rotation

<Snippet source="./cpp/bodies.cpp" select="transform" />

Setting a position teleports the body and skips the simulation in between. Nothing it passes through stops it. To move
a kinematic body, set its velocity instead (see [Kinematic bodies](#kinematic-bodies)).

### Velocity

<Snippet source="./cpp/bodies.cpp" select="velocity" />

### Forces and impulses

<Snippet source="./cpp/bodies.cpp" select="forces" />

Forces and impulses only move dynamic bodies.

<ExamplesTable ids="example_add_impulse_at_position" />

### Mass

<Snippet source="./cpp/bodies.cpp" select="mass" />

A triangle mesh has no volume, so it has no mass. A dynamic body with a mesh shape needs `mass_properties_override`.

<ExamplesTable ids="example_mass_properties" />

### Damping, limits and degrees of freedom

<Snippet source="./cpp/bodies.cpp" select="tuning" />

<ExamplesTable ids="example_linear_damping,example_angular_damping,example_gravity_factor" />

### Sleeping

<Snippet source="./cpp/bodies.cpp" select="sleeping" />

### Kinematic bodies

<Snippet source="./cpp/bodies.cpp" select="kinematic" />

`move_kinematic` wakes the body, so a lift waiting at rest starts moving.

<ExamplesTable ids="example_kinematic_body" />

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

<Snippet source="./cpp/bodies.cpp" select="ccd" />

<ExamplesTable ids="example_continuous_collision_detection" />

### User data

<Snippet source="./cpp/bodies.cpp" select="user-data" />

### Collision groups and masks

<Snippet source="./cpp/bodies.cpp" select="groups" />

<ExamplesTable ids="example_collision_filtering" />

### Materials

<Snippet source="./cpp/bodies.cpp" select="materials" />

`world::set_materials` gives the world a table of materials. A shape's or a triangle's `material_id` picks one. On that
side of a contact, the material replaces the body's friction and restitution.

A body's friction and restitution change through `rigid_body::set_friction`, `set_restitution` and the combine mode
setters. Its resting contacts take the new values on the next step.

A query hit names the part it hit with a sub shape id. `rigid_body::get_material(world, body, hit.sub_shape_id)` returns that
part's material id.

<ExamplesTable ids="example_friction,example_restitution" />

### Sensors

<Snippet source="./cpp/bodies.cpp" select="sensors" />

<ExamplesTable ids="example_sensor" />

### Changing a body's shape

<Snippet source="./cpp/bodies.cpp" select="shape" />

### Changing a body's layer

<Snippet source="./cpp/bodies.cpp" select="layer" />

Changing a body's layer immediately drops contacts the new layer excludes. Losing a supporting contact wakes the
bodies it connected. The next positive-duration step reports the removals and checks for newly allowed pairs.

## Shapes

Each shape type has a `create` function. Any number of bodies can share a shape.

Shapes are reference counted. Anything that holds a shape holds a `Ref<Shape>` to it. This includes bodies,
characters, shapes built from it, and your code. The last holder to let go frees it. A function that only reads a shape
takes a plain `Shape *`.

A shape's geometry is centred on its origin. The body's pose places it in the world.

<ExamplesTable ids="example_shapes,example_cube_heap,example_cluster" />

### Convex shapes

<Snippet source="./cpp/shapes.cpp" select="convex" />

Boxes and hulls are sharp. A cylinder is made as a convex hull, a prism of 16 sides unless you pick another number
from 3 to 32. It rolls a little bumpily; a capsule or a sphere rolls smoothly.

### Convex hulls

<Snippet source="./cpp/shapes.cpp" select="convex-hull" />

<ExamplesTable ids="example_convex_hull_builder" />

### Planes

<Snippet source="./cpp/shapes.cpp" select="plane" />

### Triangle meshes

<Snippet source="./cpp/shapes.cpp" select="triangle-mesh" />

Use meshes for static bodies. A mesh is hollow. It has no volume, no inside and no mass.

<ExamplesTable ids="example_triangle_mesh,example_voxel_triangle_mesh" />

### Compounds

<Snippet source="./cpp/shapes.cpp" select="compound" />

<ExamplesTable ids="example_static_compound_shapes" />

### Smooth floors

A body sliding across the seam between two shapes can catch on the edge where they meet. Within one mesh, heightfield or
container, internal edges are removed and bodies slide over seams as over one surface. Between separate bodies they are
not, so build a floor or a wall as one shape, not as many bodies placed edge to edge.

Use a mesh, heightfield or container that lists only exposed faces for a surface boxes slide over. Convex children of a
compound have their internal edges removed for rolling and sliding round shapes, but a box sliding flat across the seam
between two box children can still meet the next child's side face.

### Decorators

<Snippet source="./cpp/shapes.cpp" select="decorators" />

### Empty

<Snippet source="./cpp/shapes.cpp" select="empty" />

### Freeing shapes

<Snippet source="./cpp/shapes.cpp" select="freeing" />

## Queries

A query searches the broadphase under a filter and tests every body it reaches. It reports hits to a collector:

- `CollectorKind::CLOSEST` keeps the nearest hit.
- `CollectorKind::ANY` keeps the first hit found, then stops.
- `CollectorKind::ALL` keeps every hit. `sort` orders them nearest first.
- `CollectorKind::CUSTOM` calls your `custom_add_hit` and `custom_add_miss`, with a `context`. Lower
  `early_out_fraction` to let shapes skip hits that cannot beat it. Set `force_early_out` to stop the query.

### Rays

<Snippet source="./cpp/queries.cpp" select="cast-ray" />

<ExamplesTable ids="example_cast_ray,example_pointer_raycast,example_raycast_vehicle" />

### Points

<Snippet source="./cpp/queries.cpp" select="collide-point" />

<ExamplesTable ids="example_collide_point" />

### Overlaps

<Snippet source="./cpp/queries.cpp" select="collide-shape" />

<ExamplesTable ids="example_collide_shape" />

### Sweeps

<Snippet source="./cpp/queries.cpp" select="cast-shape" />

<ExamplesTable ids="example_cast_shape" />

### Bounds only

`broadphase_query` finds bodies by their bounds alone, without testing their shapes.

- A box, a sphere, a point or an oriented box finds the bodies it overlaps.
- A ray or a moving box finds the bodies it enters, and where.

They take the same filter. An overlap has no nearest hit, so the overlap queries take `CollectorKind::ALL`, `ANY` or
`CUSTOM`. The casts also take `CollectorKind::CLOSEST`.

<Snippet source="./cpp/queries.cpp" select="broadphase" />

### Filters

<Snippet source="./cpp/queries.cpp" select="filters" />

<Snippet source="./cpp/queries.cpp" select="body-filter" />

## Constraints

A constraint holds two bodies relative to each other. `<type>_constraint::create(world, body_a, body_b, settings)`
returns its id.

`get(world, id)` returns the constraint's record, so you can change its limits and motors. The record is valid until
the next create of that type. Get it again each time instead of keeping it.

Removing either body removes the constraint. You can also remove any constraint with `constraints::remove(world, id)`.

Points and axes are in world space by default. With `.space = ConstraintSpace::LOCAL`, they are relative to each body.
The two sides of a constraint are named `_a` and `_b`, like its bodies.

<ExamplesTable ids="example_constraints" />

### Hinge

<Snippet source="./cpp/constraints.cpp" select="hinge" />

<Snippet source="./cpp/constraints.cpp" select="remove" />

### Point

<Snippet source="./cpp/constraints.cpp" select="point" />

### Distance

<Snippet source="./cpp/constraints.cpp" select="distance" />

### Slider

<Snippet source="./cpp/constraints.cpp" select="slider" />

### Fixed

<Snippet source="./cpp/constraints.cpp" select="fixed" />

### Swing-twist and cone

<Snippet source="./cpp/constraints.cpp" select="ragdoll" />

<ExamplesTable ids="example_ragdoll" />

<Snippet source="./cpp/constraints.cpp" select="cone" />

### Six degrees of freedom

<Snippet source="./cpp/constraints.cpp" select="six-dof" />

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

<ExamplesTable ids="example_constraint_motors,example_hinge_motor" />

### Forces and breaking

`constraints::get_constraint_force(world.constraints, id)` is the force a constraint held body `b` with in the last
step, in N and world space. `get_constraint_torque` is its torque in N m, not counting the torque of that force about
the anchor.

A constraint with a `force_threshold` or `torque_threshold` adds a `JointEvent` to `world.events.joints` in each step
its force or torque reaches the threshold. A threshold of 0 reports the constraint in every step it is awake. A
sleeping constraint reports nothing. `constraints::set_force_threshold` and `set_torque_threshold` change them later.

<Snippet source="./cpp/constraints.cpp" select="breaking" />

`constraint_hertz` and `constraint_damping_ratio` set how stiffly a constraint holds, 60 and 2 by default.
`constraints::set_constraint_tuning` changes them. A lower hertz lets the constraint stretch, which can calm a heavy
chain.

### Joined bodies colliding

Two bodies a constraint joins do not collide with each other. No pair is made between them, and creating the
constraint drops the contacts they had. Set `collide_connected = true` in its settings to let them collide.
`constraints::set_collide_connected(world, id, on)` changes it later: off drops their contacts at once, and on finds
them again in the next step. While any constraint between two bodies has it off, they do not collide. Removing that
constraint lets them collide again.

<Snippet source="./cpp/constraints.cpp" select="collide-connected" />

<Snippet source="./cpp/constraints.cpp" select="collide-connected-off" />

## Character controller

`kcc` moves a character through the world with sweeps. It walks up slopes and stairs, slides along walls, sticks to the
floor going down, and stands on moving bodies.

A character is not a rigid body. It can have an optional inner body. This is a kinematic body that follows the
character, so other bodies and queries can see it.

<Snippet source="./cpp/character.cpp" select="create" />

<Snippet source="./cpp/character.cpp" select="update" />

`character.ground` describes what the character stands on. Its `state` is one of `KCC::GroundState::ON_GROUND`,
`ON_STEEP_GROUND`, `NOT_SUPPORTED` and `IN_AIR`. It also has a `body_id`, a `normal`, and the ground's `velocity`.

<ExamplesTable ids="example_kinematic_character_controller,example_kcc_stress_test,example_floating_character_controller" />

### Changing shape

<Snippet source="./cpp/character.cpp" select="crouch" />

Put the origin of every shape at the character's feet. Then you can swap shapes freely.

### Listeners and policies

A `KCC::Listener` sets how the character treats the bodies it meets. Each of its callbacks is optional:

- `on_adjust_body_velocity` changes a body's velocity as the character sees it, such as a conveyor belt.
- `on_contact_validate` lets the character pass through a contact.
- `on_contact_added` and `on_contact_persisted` set a contact's push settings.
- `on_contact_solve` changes the character's velocity against a contact.
- `on_contact_removed` reports a contact that ended.

Pass the listener to each call, or null for none.

<Snippet source="./cpp/character.cpp" select="listener" />

A policy is per body data. `kcc_policy::listener` turns a policy into a listener:

<Snippet source="./cpp/character.cpp" select="policy" />

A policy sets how a character treats each body:

- `ignore`: the character passes through the body.
- `can_push_character = false`: the body blocks the character but does not move it.
- `can_receive_impulses = false`: the character does not push the body.
- `slide_on_walkable = false`: the character does not slide on a still, walkable surface of the body.
- `surface_linear_velocity` and `surface_angular_velocity`: the body moves the character like a conveyor belt.

The JS package's characters use policies only. A listener's callbacks would have to call from the wasm into JS.

### Your own loop

<Snippet source="./cpp/character.cpp" select="toolkit" />

`collide`, `solve` and `cast` are the phases of a move. `move` runs them once per collision iteration.

Between `collide` and `solve`, you can set a contact's `was_discarded` and `linear_velocity`. The solve, the sweep and
the ground check skip discarded contacts.

`update` runs the same phases, plus a few more:

- Contact tracking, with `begin_contact_tracking` and `end_contact_tracking`.
- `cancel_velocity_towards_steep_slopes` before the move.
- `stick_to_floor` and `walk_stairs` after it.

### Contacts

<Snippet source="./cpp/character.cpp" select="events" />

<Snippet source="./cpp/character.cpp" select="remove" />

## Custom shapes

A shape type of your own takes one of eight user slots, from `ShapeType::USER_1` to `ShapeType::USER_8`. Its def lists
its functions, and `dispatch::init` adds it next to the built-in types.

Its shapes are a struct of yours that derives from `Shape`, like every built-in shape such as `BoxShape`.

- `shapes::allocate<T>` makes one.
- `shapes::as<T>` reads a shape as your type.
- `shapes::release<T>` frees one. Call it from the def's `destroy`, which runs when the last `Ref` to the shape lets go.

This example is an ellipsoid:

<Snippet source="./cpp/custom_shapes.cpp" select="data" />

A convex type gives a support function, which rays and shape casts use, and the geometry it collides as: a sphere, a capsule
or a polytope. With them it collides with every other convex shape, mesh and plane.

<Snippet source="./cpp/custom_shapes.cpp" select="support" />

<Snippet source="./cpp/custom_shapes.cpp" select="functions" />

<Snippet source="./cpp/custom_shapes.cpp" select="def" />

<Snippet source="./cpp/custom_shapes.cpp" select="register" />

<Snippet source="./cpp/custom_shapes.cpp" select="use" />

The voxel example is a custom shape over a grid of cells:

<ExamplesTable ids="example_voxel_custom_shape" />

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

<Snippet source="./cpp/debug_draw.cpp" select="draw" />

<Snippet source="./cpp/debug_draw.cpp" select="read" />

`debug::character_contacts` draws a character's contacts. A custom shape draws through its def's `draw` using
`debug::line`. Without a `draw`, it draws as its bounds.

<ExamplesTable ids="example_debug_renderer" />

## Determinism

<Snippet source="./cpp/determinism.cpp" select="replay" />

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
