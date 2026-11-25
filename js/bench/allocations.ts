// what a warmed up step allocates, js side and wasm side.
//
// the library's own paths are checked: a step with no listener and with every hook set (changing and rejecting
// contacts), a character roaming a mesh, and the all collectors' queries sorted. each must allocate nothing once warmed
// up, and the run exits 1 when one does. the bench scenarios are reported too, but not checked: their own per-step
// code (rng, trigonometry into objects) allocates, which is theirs and not the library's.
//
// known: a double passed into a wasm export is boxed, 16 bytes a call, wherever v8 does not inline the call into the
// export (the bindings reach their exports through an object, so it often cannot). the checked paths still show it,
// a box per call with a double argument that varies; passing doubles through the scratch memory instead would end it.
//
// js: the young generation is made too big to fill in a window, so no gc runs and the heap's growth over the window,
// less an empty window's, is what it allocated. wasm: util::allocation_count.
//
// run: pnpm run bench:allocations

import { PerformanceObserver } from 'node:perf_hooks';
import { getHeapSpaceStatistics } from 'node:v8';
import {
    box,
    capsule,
    castRay,
    collideShape,
    collideShapeWithInternalEdgeRemoval,
    createAllCastRayCollector,
    createAllCollideShapeCollector,
    createDefaultCastRaySettings,
    createDefaultCollideShapeSettings,
    filter,
    init,
    kcc,
    type Listener,
    MotionType,
    type Quat,
    rigidBody,
    sphere,
    updateWorld,
    type Vec3,
    type World,
} from 'tumble.js';
import * as Low from '../src/generated/tumble.js';
import { SCENARIOS } from './scenarios';
import { createStandardWorld, createTerrainShape, LAYER_MOVING, LAYER_STATIC, TIME_STEP } from './scenarios/common';
import { runWindow, type Scenario, warm } from './scenarios/scenario';

const WARM_UP_STEPS = 3000;
const MEASURED_STEPS = 600;

let gcs = 0;
new PerformanceObserver((list) => {
    gcs += list.getEntries().length;
}).observe({ entryTypes: ['gc'] });

function heapUsed(): number {
    let used = 0;
    for (const space of getHeapSpaceStatistics()) used += space.space_used_size;
    return used;
}

type Measured = { name: string; jsBytesPerStep: number; wasmAllocations: number; gcs: number; checked: boolean };

/** a window's heap growth, before the empty window's is taken off */
function window(step: (i: number) => void): { bytes: number; wasm: number; gcs: number } {
    (globalThis as { gc?: () => void }).gc?.();
    const gcsBefore = gcs;
    const wasmBefore = Low.allocationCount();
    const before = heapUsed();
    for (let i = 0; i < MEASURED_STEPS; i++) step(i);
    const bytes = heapUsed() - before;
    return { bytes, wasm: Low.allocationCount() - wasmBefore, gcs: gcs - gcsBefore };
}

const empty = (() => {
    const nothing = (_i: number) => {};
    for (let w = 0; w < 4; w++) window(nothing);
    return window(nothing).bytes;
})();

function measure(name: string, checked: boolean, step: (i: number) => void): Measured {
    for (let i = 0; i < WARM_UP_STEPS; i++) step(i);
    const result = window(step);
    return {
        name,
        jsBytesPerStep: Math.max(0, result.bytes - empty) / MEASURED_STEPS,
        wasmAllocations: result.wasm,
        gcs: result.gcs,
        checked,
    };
}

/** a scenario's steps after the bench's own warm-up, carrying on from where the windows left the world */
function measureScenario(scenario: Scenario): Measured {
    const instance = scenario.create();
    warm(scenario, instance, 4);
    runWindow(scenario, instance);
    let i = 0;
    return measure(scenario.name, false, () => instance.step(i++ % scenario.steps));
}

/** a 4 x 4 x 4 pile of boxes that never sleeps */
function boxPile(): World {
    const world = createStandardWorld();
    const shape = box.create({ halfExtents: [0.5, 0.5, 0.5] });
    for (let y = 0; y < 4; y++) {
        for (let z = 0; z < 4; z++) {
            for (let x = 0; x < 4; x++) {
                rigidBody.create(world, {
                    shape,
                    objectLayer: LAYER_MOVING,
                    motionType: MotionType.DYNAMIC,
                    position: [x * 1.01 - 1.5, 0.5 + y * 1.01, z * 1.01 - 1.5],
                    allowSleeping: false,
                });
            }
        }
    }
    return world;
}

function measurePlainStep(): Measured {
    const world = boxPile();
    return measure('step, no listener', true, () => updateWorld(world, undefined, TIME_STEP));
}

/** every hook set: one in three contacts rejected, others' friction changed */
function measureHooks(): Measured {
    const world = boxPile();
    let seen = 0;
    const listener: Listener = {
        onBodyPairValidate: () => true,
        onContactValidate: () => seen++ % 3 !== 0,
        onContactAdded: (_contact, settings) => {
            settings.combinedFriction = 0.8;
        },
        onContactPersisted: (_contact, settings) => {
            if (seen++ % 2 === 0) settings.combinedFriction = 0.2;
        },
        onContactRemoved: () => {},
        onBodyActivated: () => {},
        onBodyDeactivated: () => {},
    };
    return measure('step, every hook', true, () => updateWorld(world, listener, TIME_STEP));
}

/** a character walking back and forth across a mesh terrain, as a game drives one */
function measureCharacter(): Measured {
    const world = createStandardWorld([0, -20, 0]);
    rigidBody.create(world, {
        shape: createTerrainShape(64, 60),
        objectLayer: LAYER_STATIC,
        motionType: MotionType.STATIC,
        position: [0, 0, 0],
    });
    const shape = capsule.create({ halfHeightOfCylinder: 0.5, radius: 0.4 });
    const character = kcc.create(
        { shape, mass: 70, innerRigidBody: { shape, objectLayer: LAYER_MOVING }, supportingVolumePlane: [0, 1, 0, -0.4] },
        [0, 3, 0],
        [0, 0, 0, 1],
    );
    kcc.add(world, character);
    const characterFilter = filter.create(world);
    const settings = kcc.createDefaultUpdateSettings();
    const gravity: Vec3 = [0, -20, 0];
    return measure('character on a mesh', true, (i) => {
        kcc.updateGroundVelocity(world, character, undefined);
        const velocity = character.linearVelocity;
        velocity[0] = i % 240 < 120 ? 3 : -3;
        velocity[1] = character.ground.state === kcc.GroundState.ON_GROUND ? 0 : velocity[1] + gravity[1] * TIME_STEP;
        kcc.update(world, character, TIME_STEP, gravity, settings, undefined, characterFilter);
        updateWorld(world, undefined, TIME_STEP);
    });
}

/** the all collectors through a column of 64 boxes, the rays sorted, every frame */
function measureQueries(): Measured {
    const world = createStandardWorld();
    const plate = box.create({ halfExtents: [0.5, 0.2, 0.5] });
    for (let i = 0; i < 64; i++) {
        rigidBody.create(world, {
            shape: plate,
            objectLayer: LAYER_STATIC,
            motionType: MotionType.STATIC,
            position: [0, i * 0.5, 0],
        });
    }
    const rays = createAllCastRayCollector();
    const overlaps = createAllCollideShapeCollector();
    const raySettings = createDefaultCastRaySettings();
    const collideSettings = createDefaultCollideShapeSettings();
    const probe = sphere.create({ radius: 3 });
    const origin: Vec3 = [0, 40, 0];
    const down: Vec3 = [0, -1, 0];
    const at: Vec3 = [0, 10, 0];
    const rotation: Quat = [0, 0, 0, 1];
    const scale: Vec3 = [1, 1, 1];
    return measure('all collectors, 64 hits, sorted', true, (i) => {
        origin[0] = (i % 7) * 0.05;
        rays.reset();
        castRay(world, rays, raySettings, origin, down, 50);
        rays.sort();
        overlaps.reset();
        collideShape(world, overlaps, collideSettings, probe, at, rotation, scale);
        overlaps.reset();
        collideShapeWithInternalEdgeRemoval(world, overlaps, collideSettings, probe, at, rotation, scale);
    });
}

await init();

const only = process.argv[2];
const results: Measured[] = [];
const checks: [string, () => Measured][] = [
    ['plain', measurePlainStep],
    ['hooks', measureHooks],
    ['character', measureCharacter],
    ['queries', measureQueries],
];
for (const [name, run] of checks) {
    if (!only || name.includes(only)) results.push(run());
}
for (const scenario of SCENARIOS) {
    if (!only || scenario.name.includes(only)) results.push(measureScenario(scenario));
}

console.log(['what'.padEnd(36), 'js B/step'.padStart(10), 'wasm allocs'.padStart(12), 'gcs'.padStart(4)].join(' '));
let failed = false;
for (const r of results) {
    // a gc in the window hides what it allocated
    const clean = r.gcs === 0 && r.jsBytesPerStep < 1 && r.wasmAllocations === 0;
    if (r.checked && !clean) failed = true;
    const mark = r.checked ? (clean ? '' : '  <- allocates') : '  (bench scenario, not checked)';
    console.log(
        [
            r.name.padEnd(36),
            r.jsBytesPerStep.toFixed(1).padStart(10),
            String(r.wasmAllocations).padStart(12),
            String(r.gcs).padStart(4),
        ].join(' ') + mark,
    );
}
process.exit(failed ? 1 : 0);
