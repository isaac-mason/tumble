// the wasm's listener imports: a step calls one per pair or contact, for the hooks the step was given

import type { BodyId } from './body.js';
import * as Low from './generated/tumble.js';

type PairHook = (bodyA: BodyId, bodyB: BodyId) => boolean;
type ValidateHook = (contact: Low.ContactEvent) => boolean;
type SettingsHook = (contact: Low.ContactEvent, settings: Low.ContactSettings) => void;

let u8 = new Uint8Array(0);
let u32 = new Uint32Array(0);
let i32 = new Int32Array(0);
let f32 = new Float32Array(0);

/** the views over the wasm's memory, made again only when it grew */
function views(): void {
    if (u8.length !== 0) return;
    const buffer = Low.getWasm().mem.memory.buffer;
    u8 = new Uint8Array(buffer);
    u32 = new Uint32Array(buffer);
    i32 = new Int32Array(buffer);
    f32 = new Float32Array(buffer);
}

/** the event and settings the hook running now was given; 0 outside a hook */
let event = 0;
let settingsAt = 0;

function readVec3(out: Low.Vec3, address: number): Low.Vec3 {
    const at = address >> 2;
    out[0] = f32[at]!;
    out[1] = f32[at + 1]!;
    out[2] = f32[at + 2]!;
    return out;
}

function writeVec3(address: number, from: Low.Vec3): void {
    const at = address >> 2;
    f32[at] = from[0];
    f32[at + 1] = from[1];
    f32[at + 2] = from[2];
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

const linearSurfaceVelocity: Low.Vec3 = [0, 0, 0];
const angularSurfaceVelocity: Low.Vec3 = [0, 0, 0];
/** whether the hook took a surface velocity, which it may change in place */
let linearTaken = false;
let angularTaken = false;

function scalarSetting(offset: number): PropertyDescriptor {
    return {
        enumerable: true,
        get: () => f32[(settingsAt + offset) >> 2]!,
        set: (value: number) => {
            if (settingsAt !== 0) f32[(settingsAt + offset) >> 2] = value;
        },
    };
}

/** the settings a hook is given: read from and written to the wasm's memory as they are used */
const settings = Object.defineProperties({} as Low.ContactSettings, {
    combinedFriction: scalarSetting(Low.CONTACT_SETTINGS_COMBINED_FRICTION),
    combinedRestitution: scalarSetting(Low.CONTACT_SETTINGS_COMBINED_RESTITUTION),
    isSensor: {
        enumerable: true,
        get: () => u8[settingsAt + Low.CONTACT_SETTINGS_IS_SENSOR] !== 0,
        set: (value: boolean) => {
            if (settingsAt !== 0) u8[settingsAt + Low.CONTACT_SETTINGS_IS_SENSOR] = value ? 1 : 0;
        },
    },
    invMassScale1: scalarSetting(Low.CONTACT_SETTINGS_INV_MASS_SCALE_1),
    invMassScale2: scalarSetting(Low.CONTACT_SETTINGS_INV_MASS_SCALE_2),
    invInertiaScale1: scalarSetting(Low.CONTACT_SETTINGS_INV_INERTIA_SCALE_1),
    invInertiaScale2: scalarSetting(Low.CONTACT_SETTINGS_INV_INERTIA_SCALE_2),
    relativeLinearSurfaceVelocity: {
        enumerable: true,
        get: () => {
            linearTaken = true;
            return readVec3(linearSurfaceVelocity, settingsAt + Low.CONTACT_SETTINGS_RELATIVE_LINEAR_SURFACE_VELOCITY);
        },
        set: (value: Low.Vec3) => {
            if (settingsAt === 0) return;
            linearTaken = false;
            writeVec3(settingsAt + Low.CONTACT_SETTINGS_RELATIVE_LINEAR_SURFACE_VELOCITY, value);
        },
    },
    relativeAngularSurfaceVelocity: {
        enumerable: true,
        get: () => {
            angularTaken = true;
            return readVec3(angularSurfaceVelocity, settingsAt + Low.CONTACT_SETTINGS_RELATIVE_ANGULAR_SURFACE_VELOCITY);
        },
        set: (value: Low.Vec3) => {
            if (settingsAt === 0) return;
            angularTaken = false;
            writeVec3(settingsAt + Low.CONTACT_SETTINGS_RELATIVE_ANGULAR_SURFACE_VELOCITY, value);
        },
    },
});

let pairHook: PairHook = () => true;
let validateHook: ValidateHook = () => true;
let addedHook: SettingsHook = () => {};
let persistedHook: SettingsHook = () => {};

let failed = false;
let failure: unknown;

/** the hooks the next step calls; unset ones are never called */
export function setHooks(pair: PairHook | undefined, validate: ValidateHook | undefined, added: SettingsHook | undefined, persisted: SettingsHook | undefined): void {
    if (pair !== undefined) pairHook = pair;
    if (validate !== undefined) validateHook = validate;
    if (added !== undefined) addedHook = added;
    if (persisted !== undefined) persistedHook = persisted;
    failed = false;
    failure = undefined;
}

/** the first error a hook threw since setHooks; the rest of the step's hooks are skipped */
export function fail(error: unknown): void {
    if (failed) return;
    failed = true;
    failure = error;
}

export function hasFailed(): boolean {
    return failed;
}

/** the error, now cleared */
export function takeFailure(): unknown {
    const error = failure;
    failure = undefined;
    return error;
}

function bodyPairValidate(bodyA: number, bodyB: number): number {
    if (failed) return 1;
    try {
        return pairHook(bodyA as BodyId, bodyB as BodyId) ? 1 : 0;
    } catch (error) {
        fail(error);
        return 1;
    }
}

function contactValidate(address: number): number {
    if (failed) return 1;
    views();
    event = address;
    try {
        return validateHook(contact) ? 1 : 0;
    } catch (error) {
        fail(error);
        return 1;
    }
}

function changeSettings(hook: SettingsHook, address: number, settingsAddress: number): void {
    if (failed) return;
    views();
    event = address;
    settingsAt = settingsAddress;
    linearTaken = false;
    angularTaken = false;
    try {
        hook(contact, settings);
    } catch (error) {
        fail(error);
        settingsAt = 0;
        return;
    }
    if (linearTaken) writeVec3(settingsAddress + Low.CONTACT_SETTINGS_RELATIVE_LINEAR_SURFACE_VELOCITY, linearSurfaceVelocity);
    if (angularTaken) writeVec3(settingsAddress + Low.CONTACT_SETTINGS_RELATIVE_ANGULAR_SURFACE_VELOCITY, angularSurfaceVelocity);
    settingsAt = 0;
}

function contactAdded(event: number, address: number): void {
    changeSettings(addedHook, event, address);
}

function contactPersisted(event: number, address: number): void {
    changeSettings(persistedHook, event, address);
}

/** the functions the wasm imports */
export const listenerImports = {
    tumble_body_pair_validate: bodyPairValidate,
    tumble_contact_validate: contactValidate,
    tumble_contact_added: contactAdded,
    tumble_contact_persisted: contactPersisted,
};
