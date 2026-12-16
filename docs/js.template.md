[![Version](https://img.shields.io/npm/v/tumble.js?style=for-the-badge)](https://www.npmjs.com/package/tumble.js)
![GitHub Workflow Status](https://img.shields.io/github/actions/workflow/status/isaac-mason/tumble/release.yml?style=for-the-badge)

```bash
> npm install tumble.js
```

# tumble.js

tumble.js is a 3D physics engine for JavaScript, built for games, simulations and creative websites. It runs in
WebAssembly, with a TypeScript API.

**Features**

- rigid bodies, with sleeping, sensors and continuous collision detection
- spheres, boxes, capsules, cylinders, convex hulls, triangle meshes, planes and compounds
- constraints with motors and springs: hinge, slider, distance, point, fixed, cone, swing-twist and six-dof
- a character controller that walks up slopes and stairs, slides along walls and rides moving bodies
- ray, point, overlap and sweep queries, with collision filtering
- hooks that read and change contacts during a step
- begin and end events for the contacts you care about
- deterministic: the same steps give the same results in the browser, in Node and in the native library
- getters fill arrays you keep, so reading state allocates nothing
- works with three.js, babylon.js, playcanvas or your own engine

**Examples**

[All the examples](https://isaac-mason.github.io/tumble/next/js/examples/), among them:

- [Falling shapes](https://isaac-mason.github.io/tumble/next/js/examples/#example-falling-shapes)
- [Kinematic character controller](https://isaac-mason.github.io/tumble/next/js/examples/#example-kcc)
- [Ragdoll](https://isaac-mason.github.io/tumble/next/js/examples/#example-ragdoll)
- [Debug drawing](https://isaac-mason.github.io/tumble/next/js/examples/#example-debug-drawing)

**Documentation**

This README is the guide. Every code block comes from a program in `js/docs/`, and the tests run each one.

tumble is also a C++ library, with its own guide at
[github.com/isaac-mason/tumble](https://github.com/isaac-mason/tumble#readme).

<TOC />

## Quick start

This creates a world and a floor, then drops a box and a ball onto it:

<Snippet source="../js/docs/quick_start.ts" select="quick-start" />

The rest of this guide leaves out the imports and the world setup.

## Loading the wasm

The package holds ES modules, their types, and `tumble.wasm`.

Load the wasm once, before anything else, with `await init()`. With no options, `init` finds the wasm with
`new URL('../dist/tumble.wasm', import.meta.url)`. Node follows that URL. So do bundlers that copy the file it names,
such as Vite, webpack and Parcel. You can also pass the wasm as a URL, as bytes or as a compiled `WebAssembly.Module`.
This example passes bytes:

<Snippet source="../js/docs/memory.ts" select="init" />

Vite's dev server bundles dependencies into a folder of its own, where that URL finds nothing. Leave the package out of
that step in your Vite config:

```ts
export default defineConfig({ optimizeDeps: { exclude: ['tumble.js'] } });
```

Or import the wasm yourself and pass its URL. The package exports it as `tumble.js/tumble.wasm`:

```ts
import wasm from 'tumble.js/tumble.wasm?url';

await init({ wasm });
```

## Conventions

- Each subject is a namespace of functions, such as `rigidBody.create`, `box.create` and
  `hingeConstraint.setMotorState`.
- World functions and queries are not in a namespace. Examples are `createWorld`, `updateWorld`, `setGravity`,
  `castRay` and `collideShape`.
- A function that reads or changes a world takes the world first, after any out parameter:
  `rigidBody.setPosition(world, body, ...)`.
- A getter takes the object it fills first, and returns it or a success flag: `rigidBody.getPosition(out, world, body)`.
  Getters allocate nothing, so keep your arrays and reuse them.
- Vectors are arrays. A `Vec3` is `[x, y, z]`. A `Quat` is `[x, y, z, w]`, and the identity is `[0, 0, 0, 1]`.
- Bodies and constraints are ids. An id is a plain number, and every call checks it. The id of a removed body names
  nothing, even after its slot is reused.
- Settings are object literals. Leave out what you do not need, and the defaults fill in the rest at every depth. For
  example, `motorSettings: { maxMotorTorque: 100 }` keeps the motor's default spring.
- The simulation uses 32-bit floats. Values you read back are float32 values.
- Units are metres, kilograms, seconds and radians.

## Memory and errors

The garbage collector does not free wasm memory. Free what you create:

<Snippet source="../js/docs/memory.ts" select="freeing" />

A call that cannot do what you asked throws, and undoes anything it started:

<Snippet source="../js/docs/memory.ts" select="errors" />

Running out of memory is different. The wasm stops, the call throws a `WebAssembly.RuntimeError`, and the instance
cannot be used again.

A view into wasm memory, such as one from `debugDraw.read`, breaks when the memory grows. Read new views each time
instead of keeping them.

After warm-up, a step, a character update and a query allocate no wasm memory. The objects they hand back are reused
from call to call: event objects, collector hits, character contacts and the outs you pass in. The garbage collector
has nothing to do. Your own code can still allocate: V8 gives a number that is not a small integer a 16-byte box when it
passes it to a function it did not inline, such as a `deltaTime` that varies. `pnpm run bench:allocations` in `js/`
checks tumble's side.

## The world

A world holds bodies, constraints and the simulation state. You can run several worlds at once.

### Layers

<Snippet source="../js/docs/world.ts" select="layers" />

### Settings

<Snippet source="../js/docs/world.ts" select="settings" />

### Stepping

After adding bodies in bulk, call `updateWorld(world, undefined, 0)` to rebuild all dirty broadphase trees before running queries. This leaves the bodies in place and preserves accumulated forces.

`updateWorld(world, listener, deltaTime)` advances the world by one step. It sends the step's events to the listener
(see [Events](#events)). Pass `undefined` to ignore them. Step by a fixed time:

<Snippet source="../js/docs/world.ts" select="fixed-step" />

### Materials

<Snippet source="../js/docs/world.ts" select="materials" />

A query hit names the part it hit with a sub shape id. `rigidBody.getMaterial(world, hit.bodyIdB, hit.subShapeId)`
returns that part's material id. `rigidBody.getSurfaceNormal(out, world, hit.bodyIdB, hit.subShapeId, point)` returns
the part's normal at a point on it, in world space.

## Rigid bodies

### Creating and removing

<Snippet source="../js/docs/bodies.ts" select="create" />

### Motion types

<Snippet source="../js/docs/bodies.ts" select="motion-types" />

Changing a body's motion type ends its current contacts. The next positive-duration step reports the removals and
checks for overlaps even if the body hasn't moved. A pair that still touches can end and begin again in that step.

### Position and rotation

<Snippet source="../js/docs/bodies.ts" select="transform" />

Setting a position teleports the body and skips the simulation in between. To move a kinematic body, set its velocity
instead (see [Kinematic bodies](#kinematic-bodies)).

### Velocity

<Snippet source="../js/docs/bodies.ts" select="velocity" />

### Forces and impulses

<Snippet source="../js/docs/bodies.ts" select="forces" />

### Mass

`rigidBody.getMass` returns the stored mass in kilograms for dynamic, kinematic and static bodies. It returns zero for a missing body.

<Snippet source="../js/docs/bodies.ts" select="mass" />

A triangle mesh has no volume, so it has no mass. A dynamic body with a mesh shape needs `massPropertiesOverride`.

`rigidBody.getInverseInertia` returns a body's inverse inertia in world space, as it turns. It is zero for a body that
is not dynamic.

### Damping, limits and degrees of freedom

<Snippet source="../js/docs/bodies.ts" select="tuning" />

`rigidBody.setGravityFactor` changes how much gravity a body feels after it is made, to fall faster than it rises, say.

### Sleeping

<Snippet source="../js/docs/bodies.ts" select="sleeping" />

### Kinematic bodies

<Snippet source="../js/docs/bodies.ts" select="kinematic" />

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
normal, limited by `settings.ccd.maxPenetration` and a fraction of the inner radius (2 cm and 25% by default).

A listener can reject a candidate during validation to let the cast keep searching. Turning the selected contact into
a sensor cancels the response and lets the body travel the full step without checking for a farther obstacle.

<Snippet source="../js/docs/bodies.ts" select="ccd" />

### User data

<Snippet source="../js/docs/bodies.ts" select="user-data" />

### Collision groups and masks

<Snippet source="../js/docs/bodies.ts" select="groups" />

### Sensors

<Snippet source="../js/docs/bodies.ts" select="sensors" />

### Changing a body's shape or layer

<Snippet source="../js/docs/bodies.ts" select="shape" />

<Snippet source="../js/docs/bodies.ts" select="layer" />

Changing a body's layer immediately drops contacts the new layer excludes. Losing a supporting contact wakes the
bodies it connected. The next positive-duration step reports the removals and checks for newly allowed pairs.

## Shapes

Each shape type has a `create` function. Any number of bodies can share a shape.

Shapes are reference counted. A body, a character, or a shape built from another shape holds the shape it uses. The
shape you create is held for you until you call `releaseShape`. The last holder to let go frees it. So release a shape
when you stop making things with it, in any order. `getShapeRefCount` returns how many holders a shape has.

A shape's geometry is centred on its origin. The body's pose places it in the world.

### Convex shapes

<Snippet source="../js/docs/shapes.ts" select="convex" />

### Convex hulls

<Snippet source="../js/docs/shapes.ts" select="convex-hull" />

### Planes

<Snippet source="../js/docs/shapes.ts" select="plane" />

### Triangle meshes

<Snippet source="../js/docs/shapes.ts" select="triangle-mesh" />

Use meshes for static bodies. A mesh is hollow. It has no volume, no inside and no mass.

### Compounds

<Snippet source="../js/docs/shapes.ts" select="compound" />

### Decorators

<Snippet source="../js/docs/shapes.ts" select="decorators" />

### Empty

<Snippet source="../js/docs/shapes.ts" select="empty" />

### Reading a shape

<Snippet source="../js/docs/shapes.ts" select="reading" />

A getter reads only its own type's shapes, so check `getShapeType` first.

### Freeing shapes

<Snippet source="../js/docs/shapes.ts" select="freeing" />

## Events

The wasm step has exclusive access to the world. It calls only the pair and contact hooks you set. With no hooks,
it makes no listener calls into JS.

During validation, addition and persistence, read only the arguments supplied to the hook. You may also call
`rigidBody.getUserData(world, id)` for a live body ID passed to the hook. Only edit the supplied contact settings.
Do not read other world state, run spatial queries, change the world or call `updateWorld` again.

`onBodyPairValidate` receives bodies in motion type order (static, kinematic, dynamic), then by body ID. Contact callbacks
and buffered events put the lower body ID first. Match contacts across steps by both body IDs and both sub-shape IDs.
When mesh triangles merge into one manifold, the first triangle in the group supplies its sub-shape ID and material.
A change of representative starts a new contact.

The first time a manifold passes validation, the listener gets `onContactAdded`. Later accepted steps call
`onContactPersisted`. Rejecting one step skips that solve and preserves the lifetime while the sub shapes still touch.

Linear and angular surface velocities affect friction during the discrete contact solve. A continuous collision
still runs the listener, but its impact impulse ignores both surface velocities. If the bodies remain in contact,
the next discrete solve can apply the conveyor effect.

JS buffers removals and calls `onContactRemoved` after the solve, before `updateWorld` returns. Only previously
accepted contacts produce a removal. Read the supplied IDs without looking up the bodies, which may already be gone.
Defer spatial queries and world changes until `updateWorld` returns.

<Snippet source="../js/docs/events.ts" select="listener" />

The hooks reuse event objects. Copy the fields you need later. If a hook throws, the step finishes without calling
any more hooks and `updateWorld` rethrows the error.

<Snippet source="../js/docs/events.ts" select="rules" />

### Begin and end events

The listener decides and reacts during the step. To react to the contacts of a few bodies after it, set
`observesContacts` on them. Each manifold of a pair of sub shapes touching, where either body observes, gives one begin
event when the listener keeps it and one end event when it is gone. A manifold that lasts gives no more events:

<Snippet source="../js/docs/contact_events.ts" select="observe" />

`getContactBeginEventCount` and `getContactEndEventCount` give the last step's events, which stay until the next
step. Read each into an event you made once, so nothing is allocated. A body removed, or a contact dropped, between
steps has its end events in the next step's list. A body asleep keeps its manifolds, so sleeping and waking give none.
The events name the bodies and sub shapes, and an end event can name a body that is gone.

<Snippet source="../js/docs/contact_events.ts" select="read" />

For what a body touches now, `rigidBody.getContactData` reads its touching manifolds: the other body, both sub shapes,
the normal, the deepest penetration and the points in world space. It is valid until the next read.

<Snippet source="../js/docs/contact_events.ts" select="data" />

A character's contacts are in its `contactEvents`.

## Queries

A query searches the world and reports hits to a collector. An optional filter decides what it can hit. A collector
keeps the closest hit, any one hit, or every hit. An any-hit collector stops at the first hit.

### Rays

<Snippet source="../js/docs/queries.ts" select="cast-ray" />

### Points

<Snippet source="../js/docs/queries.ts" select="collide-point" />

### Overlaps

<Snippet source="../js/docs/queries.ts" select="collide-shape" />

### Sweeps

<Snippet source="../js/docs/queries.ts" select="cast-shape" />

### Filters

<Snippet source="../js/docs/queries.ts" select="filters" />

<Snippet source="../js/docs/queries.ts" select="body-filter" />

## Constraints

A constraint holds two bodies relative to each other. Each type's `create(world, bodyA, bodyB, settings)` returns an id.
The type's other functions take that id. Removing either body removes the constraint. You can also remove it with
`constraints.remove`.

Points and axes are in world space by default. With `space: ConstraintSpace.LOCAL`, they are relative to each body.

### Hinge

<Snippet source="../js/docs/constraints.ts" select="hinge" />

<Snippet source="../js/docs/constraints.ts" select="remove" />

### Point

<Snippet source="../js/docs/constraints.ts" select="point" />

### Distance

<Snippet source="../js/docs/constraints.ts" select="distance" />

### Slider

<Snippet source="../js/docs/constraints.ts" select="slider" />

### Fixed

<Snippet source="../js/docs/constraints.ts" select="fixed" />

### Swing-twist and cone

<Snippet source="../js/docs/constraints.ts" select="ragdoll" />

<Snippet source="../js/docs/constraints.ts" select="cone" />

### Six degrees of freedom

<Snippet source="../js/docs/constraints.ts" select="six-dof" />

### Motors and springs

A motor drives a hinge, slider, swing-twist or six-dof axis.

- `MotorState.VELOCITY` drives to a target velocity.
- `MotorState.POSITION` drives to a target position, using the motor's spring.

A velocity motor applies at most `maxMotorTorque` or `maxMotorForce` from its `motorSettings`. Both are 0 by
default, so give a velocity motor the strength it needs. A position motor's spring applies at most
`maxSpringTorque` or `maxSpringForce`, which are unbounded by default.

A limit gives way under a motor in proportion to the motor's strength. Keep a motor that drives against a limit no
stronger than it needs to be.

A spring with `frequencyOrStiffness` above 0 makes a limit or a distance soft.

Invalid settings throw a `RangeError`. One example is hinge limits outside [-pi, pi].

### Forces and breaking

`constraints.getForce(out, world, id)` is the force a constraint held body b with in the last step, in N and world
space. `constraints.getTorque` is its torque in N m, not counting the torque of that force about the anchor.

A constraint with a `forceThreshold` or `torqueThreshold` calls the listener's `onJointThreshold` after each step its
force or torque reaches the threshold. A threshold of 0 reports the constraint in every step it is awake. A sleeping
constraint reports nothing. `constraints.setForceThreshold` and `setTorqueThreshold` change them later.

<Snippet source="../js/docs/constraints.ts" select="breaking" />

`constraintHertz` and `constraintDampingRatio` set how stiffly a constraint holds, 60 and 2 by default.
`constraints.setTuning` changes them. A lower hertz lets the constraint stretch, which can calm a heavy chain.

### Joined bodies colliding

Two bodies a constraint joins do not collide with each other. No pair is made between them, and creating the
constraint drops the contacts they had. Set `collideConnected: true` in its settings to let them collide.
`constraints.setCollideConnected` changes it later: false drops their contacts at once, and true finds them again in
the next step. While any constraint between two bodies has it false, they do not collide. Removing that constraint lets
them collide again.

<Snippet source="../js/docs/constraints.ts" select="collide-connected" />

<Snippet source="../js/docs/constraints.ts" select="collide-connected-off" />

## Character controller

`KCC` moves a character through the world with sweeps. It walks up slopes and stairs, slides along walls, sticks to the
floor going down, and stands on moving bodies.

A character is not a rigid body. It can have an optional inner body. This is a kinematic body that follows the
character, so other bodies and queries can see it.

The character is a plain object. Its `position`, `quaternion`, `ground` and `contacts` show the result of its last call.
You set its `linearVelocity`.

<Snippet source="../js/docs/character.ts" select="create" />

<Snippet source="../js/docs/character.ts" select="policy" />

<Snippet source="../js/docs/character.ts" select="update" />

`character.ground` describes what the character stands on. It has a `state`, which is one of `ON_GROUND`,
`ON_STEEP_GROUND`, `NOT_SUPPORTED` and `IN_AIR`. It also has a `bodyId`, a `normal`, and the ground's `velocity`.

### Policy

A policy sets how a character treats each body it meets:

- `ignore`: the character passes through the body.
- `canPushCharacter: false`: the body blocks the character but does not move it.
- `canReceiveImpulses: false`: the character does not push the body.
- `slideOnWalkable: false`: the character does not slide on a still, walkable surface of the body.
- `surfaceLinearVelocity` and `surfaceAngularVelocity`: the body moves the character like a conveyor belt.

### Changing shape

<Snippet source="../js/docs/character.ts" select="crouch" />

Put the origin of every shape at the character's feet. Then you can swap shapes freely.

<Snippet source="../js/docs/character.ts" select="tuning" />

### Your own loop

<Snippet source="../js/docs/character.ts" select="toolkit" />

`collide`, `solve` and `cast` are the phases of a move. `move` runs them once per collision iteration.

Between `collide` and `solve`, each entry in `character.contacts` is a plain object you can edit. Set `wasDiscarded`
to skip a contact, or give it a different `linearVelocity`. The solve, the sweep and the ground check skip discarded
contacts.

`update` runs the same phases, plus a few more:

- Contact tracking, with `beginContactTracking` and `endContactTracking`.
- `cancelVelocityTowardsSteepSlopes` before the move.
- `stickToFloor` and `walkStairs` after it.

A character's queries run in the wasm, so a filter's `bodyFilter` does not apply to them. Set `ignore` in the
character's policy instead.

### Contacts

<Snippet source="../js/docs/character.ts" select="events" />

<Snippet source="../js/docs/character.ts" select="remove" />

## Rendering

### Active bodies

<Snippet source="../js/docs/rendering.ts" select="active-bodies" />

`onBodyActivated` runs when a body joins the active list. `onBodyDeactivated` runs when one leaves it. Both run after
the step, in order. They report every change to the list, whether the step made it or a call you made since the last
step.

### Debug drawing

<Snippet source="../js/docs/rendering.ts" select="debug" />

`debug.characterContacts` draws a character's contacts. `debug.shape` draws a shape at a pose. `debug.line` draws a
line.

## Determinism

<Snippet source="../js/docs/determinism.ts" select="replay" />

The wasm and the native library build the same way. Neither uses fused multiply-add or fast math, and both use their
own trigonometry. So the same steps give exactly the same results in the browser, in Node and natively. The tests check
that the JS package matches the native library's hash of a simulated pile.

To get the same results, create bodies and constraints and step in the same order, with the same values. A number
becomes a float32 when it crosses into the wasm. So a value computed in JS, with 64-bit floats, may round differently
from the same sum computed in C++.

## Migrating from the JavaScript implementation

- A body is an id, not an object. You read its state with getters, such as `rigidBody.getPosition(out, world, body)`,
  and change it with setters. `getActiveBodies` lists the bodies that moved in a step.
- The world and everything in it live in the wasm. You free them yourself with `destroyWorld`, `releaseShape`,
  `filter.destroy` and `kcc.release`.
- A shape changes in place with its type's `update`. Then pass it to `rigidBody.setShape` for each body that uses it.
  There is no `updateShape`, and `body.shape` is not writable.
