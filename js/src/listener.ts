// the wasm's listener imports: a step calls one per pair or contact, for the hooks the step was given

import type { Listener } from './events.js';
import * as Low from './generated/tumble.js';

let u32: Uint32Array;
let i32: Int32Array;
let f32: Float32Array;

function views(): void {
    if (u32?.length) return;
    const wasm = Low.getWasm();
    wasm.grew();
    ({ u32, i32, f32 } = wasm.mem);
}

let event = 0;

function readVec3(out: Low.Vec3, address: number): Low.Vec3 {
    const at = address >> 2;
    out[0] = f32[at]!;
    out[1] = f32[at + 1]!;
    out[2] = f32[at + 2]!;
    return out;
}

function u64(address: number): number {
    return u32[address >> 2]! + u32[(address >> 2) + 1]! * 0x100000000;
}

const normal: Low.Vec3 = [0, 0, 0];
const pointsA: Low.Vec3[] = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
];
const pointsB: Low.Vec3[] = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
];

function readPoints(out: Low.Vec3[], offset: number): Low.Vec3[] {
    for (let i = 0; i < out.length; i++) readVec3(out[i]!, event + offset + i * Low.CONTACT_EVENT_POINT_STRIDE);
    return out;
}

function ignore(): void {}

/** the contact a hook is given: each field read from the wasm's memory as it is used */
const contact = Object.defineProperties({} as Low.ContactEvent, {
    bodyIdA: { enumerable: true, get: () => u32[(event + Low.CONTACT_EVENT_BODY_ID_A) >> 2]!, set: ignore },
    bodyIdB: { enumerable: true, get: () => u32[(event + Low.CONTACT_EVENT_BODY_ID_B) >> 2]!, set: ignore },
    userDataA: { enumerable: true, get: () => u64(event + Low.CONTACT_EVENT_USER_DATA_A), set: ignore },
    userDataB: { enumerable: true, get: () => u64(event + Low.CONTACT_EVENT_USER_DATA_B), set: ignore },
    subShapeIdA: { enumerable: true, get: () => u32[(event + Low.CONTACT_EVENT_SUB_SHAPE_ID_A) >> 2]!, set: ignore },
    subShapeIdB: { enumerable: true, get: () => u32[(event + Low.CONTACT_EVENT_SUB_SHAPE_ID_B) >> 2]!, set: ignore },
    materialIdA: { enumerable: true, get: () => i32[(event + Low.CONTACT_EVENT_MATERIAL_ID_A) >> 2]!, set: ignore },
    materialIdB: { enumerable: true, get: () => i32[(event + Low.CONTACT_EVENT_MATERIAL_ID_B) >> 2]!, set: ignore },
    normal: { enumerable: true, get: () => readVec3(normal, event + Low.CONTACT_EVENT_NORMAL), set: ignore },
    penetration: { enumerable: true, get: () => f32[(event + Low.CONTACT_EVENT_PENETRATION) >> 2]!, set: ignore },
    numPoints: { enumerable: true, get: () => u32[(event + Low.CONTACT_EVENT_NUM_POINTS) >> 2]!, set: ignore },
    pointsA: { enumerable: true, get: () => readPoints(pointsA, Low.CONTACT_EVENT_POINTS_A), set: ignore },
    pointsB: { enumerable: true, get: () => readPoints(pointsB, Low.CONTACT_EVENT_POINTS_B), set: ignore },
});

const settings = Low.ContactSettings.create();
const linearSurfaceVelocity = settings.relativeLinearSurfaceVelocity;
const angularSurfaceVelocity = settings.relativeAngularSurfaceVelocity;

let pairHook: Listener['onBodyPairValidate'];
let validateHook: Listener['onContactValidate'];
let addedHook: Listener['onContactAdded'];
let persistedHook: Listener['onContactPersisted'];

const NO_FAILURE = Symbol();
let failure: unknown = NO_FAILURE;

export function stepWithHooks(world: Low.World, deltaTime: number, listener: Listener, reportRemoved: boolean): void {
    const { onBodyPairValidate, onContactValidate, onContactAdded, onContactPersisted } = listener;
    const mask =
        (onBodyPairValidate !== undefined ? Low.ListenerHook.BODY_PAIR_VALIDATE : 0) |
        (onContactValidate !== undefined ? Low.ListenerHook.CONTACT_VALIDATE : 0) |
        (onContactAdded !== undefined ? Low.ListenerHook.CONTACT_ADDED : 0) |
        (onContactPersisted !== undefined ? Low.ListenerHook.CONTACT_PERSISTED : 0) |
        (reportRemoved ? Low.ListenerHook.CONTACT_REMOVED : 0);
    pairHook = onBodyPairValidate;
    validateHook = onContactValidate;
    addedHook = onContactAdded;
    persistedHook = onContactPersisted;
    try {
        Low.World.step(world, deltaTime, mask);
        if (failure !== NO_FAILURE) throw failure;
    } finally {
        pairHook = undefined;
        validateHook = undefined;
        addedHook = undefined;
        persistedHook = undefined;
        failure = NO_FAILURE;
    }
}

function bodyPairValidate(bodyA: number, bodyB: number): number {
    if (failure !== NO_FAILURE) return 1;
    try {
        return pairHook!(bodyA, bodyB) ? 1 : 0;
    } catch (error) {
        failure = error;
        return 1;
    }
}

function contactValidate(address: number): number {
    if (failure !== NO_FAILURE) return 1;
    views();
    event = address;
    try {
        return validateHook!(contact) ? 1 : 0;
    } catch (error) {
        failure = error;
        return 1;
    } finally {
        event = 0;
    }
}

function changeSettings(hook: NonNullable<Listener['onContactAdded']>, address: number, settingsAddress: number): void {
    if (failure !== NO_FAILURE) return;
    views();
    event = address;
    try {
        Low.ContactSettings.read(settings, settingsAddress);
        hook(contact, settings);
        Low.ContactSettings.write(settingsAddress, settings);
    } catch (error) {
        failure = error;
    } finally {
        settings.relativeLinearSurfaceVelocity = linearSurfaceVelocity;
        settings.relativeAngularSurfaceVelocity = angularSurfaceVelocity;
        event = 0;
    }
}

function contactAdded(event: number, address: number): void {
    changeSettings(addedHook!, event, address);
}

function contactPersisted(event: number, address: number): void {
    changeSettings(persistedHook!, event, address);
}

/** the functions the wasm imports */
export const listenerImports = {
    tumble_body_pair_validate: bodyPairValidate,
    tumble_contact_validate: contactValidate,
    tumble_contact_added: contactAdded,
    tumble_contact_persisted: contactPersisted,
};
