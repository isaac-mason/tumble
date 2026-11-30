// the wasm's listener imports: a step calls one per pair or contact, for the hooks the step was given

import type { BodyId } from './body.js';
import * as Low from './generated/tumble.js';

type PairHook = (bodyA: BodyId, bodyB: BodyId) => boolean;
type ValidateHook = (contact: Low.ContactEvent) => boolean;
type SettingsHook = (contact: Low.ContactEvent, settings: Low.ContactSettings) => void;

const contact = Low.ContactEvent.create();
const settings = Low.ContactSettings.create();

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

function views(): void {
    const wasm = Low.getWasm();
    if (wasm.mem.u8.length === 0) wasm.grew();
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

function contactValidate(event: number): number {
    if (failed) return 1;
    views();
    Low.ContactEvent.read(contact, event);
    try {
        return validateHook(contact) ? 1 : 0;
    } catch (error) {
        fail(error);
        return 1;
    }
}

function changeSettings(hook: SettingsHook, event: number, address: number): void {
    if (failed) return;
    views();
    Low.ContactEvent.read(contact, event);
    Low.ContactSettings.read(settings, address);
    try {
        hook(contact, settings);
    } catch (error) {
        fail(error);
        return;
    }
    Low.ContactSettings.write(address, settings);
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
