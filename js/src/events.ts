import type { BodyId } from './body.js';
import type { ConstraintId } from './constraints/common.js';
import * as Low from './generated/tumble.js';
import { setListenerDispatch } from './module.js';
import type { World } from './world.js';

/** how a contact is solved: its combined material, and the scales and surface velocities a hook may change */
export type ContactSettings = Low.ContactSettings;

/**
 * a contact the narrowphase made or kept, with its manifold: up to four points on each body (numPoints of them), the
 * normal from a to b. materialIdA and materialIdB are -1 for none
 */
export type ContactEvent = Low.ContactEvent;

/** a contact that was there last step and is gone; its bodies may be gone too */
export type ContactRemovedEvent = Low.ContactRemovedEvent;

/**
 * what a step tells you, and asks you, as it runs. every hook is optional, and a step with no pair or contact hook runs
 * as one call. the events a hook is given are reused: copy what you keep. the world is mid-step while the pair and
 * contact hooks run, so read it but do not change it. a hook that throws ends the hooks for the step, which finishes and
 * then throws it
 */
export type Listener = {
    /** two bodies whose bounds overlap, before the narrowphase: false and they do not collide this step. the cheapest place to filter a pair */
    onBodyPairValidate?: (bodyA: BodyId, bodyB: BodyId) => boolean;
    /** every contact, new or kept, each step before onContactAdded or onContactPersisted: false drops it from this step's solve */
    onContactValidate?: (contact: ContactEvent) => boolean;
    /** a contact new this step; change the settings to solve it differently */
    onContactAdded?: (contact: ContactEvent, settings: ContactSettings) => void;
    /** a contact kept from the last step; change the settings to solve it differently */
    onContactPersisted?: (contact: ContactEvent, settings: ContactSettings) => void;
    /** after the solve: a contact gone since the last step, a removed body's included */
    onContactRemoved?: (removed: ContactRemovedEvent) => void;
    /** after the solve: an awake constraint whose force or torque reached its threshold this step, once a step, with its userData */
    onJointThreshold?: (constraint: ConstraintId, userData: number) => void;
    /**
     * after the step: a body joined the active list, woken by the step or by a call since the last step. heard in the
     * order it happened, with onBodyDeactivated; here the world can be changed, and what that wakes is heard too
     */
    onBodyActivated?: (body: BodyId) => void;
    /** after the step: a body left the active list, put to sleep, made static or removed, by the step or a call since */
    onBodyDeactivated?: (body: BodyId) => void;
};

const activation = Low.ActivationEvent.create();
const pair = Low.PairEvent.create();
const contact = Low.ContactEvent.create();
const settings = Low.ContactSettings.create();
const removed = Low.ContactRemovedEvent.create();
const joint = Low.JointEvent.create();

let failed = false;
let failure: unknown;

function fail(error: unknown): void {
    if (failed) return;
    failed = true;
    failure = error;
}

let hooks: Listener = {};
/** the contact the validate hook just read, so its added or persisted hook does not read it again */
let validated = 0;

function dispatch(hook: number, event: number, settingsAddress: number): number {
    if (failed) return 1;
    const wasm = Low.getWasm();
    if (wasm.mem.u8.length === 0) wasm.grew();
    try {
        switch (hook) {
            case Low.ListenerHook.BODY_PAIR_VALIDATE:
                Low.PairEvent.read(pair, event);
                return hooks.onBodyPairValidate!(pair.bodyIdA, pair.bodyIdB) ? 1 : 0;
            case Low.ListenerHook.CONTACT_VALIDATE:
                Low.ContactEvent.read(contact, event);
                validated = event;
                return hooks.onContactValidate!(contact) ? 1 : 0;
            default: {
                if (validated !== event) Low.ContactEvent.read(contact, event);
                validated = 0;
                Low.ContactSettings.read(settings, settingsAddress);
                const settingsHook = hook === Low.ListenerHook.CONTACT_ADDED ? hooks.onContactAdded! : hooks.onContactPersisted!;
                settingsHook(contact, settings);
                Low.ContactSettings.write(settingsAddress, settings);
                return 1;
            }
        }
    } catch (error) {
        fail(error);
        return 1;
    }
}

setListenerDispatch(dispatch);

const NO_LISTENER: Listener = Object.freeze({});

/** a step, its hooks called by the wasm as it finds pairs and contacts */
export function stepWith(world: World, listener: Listener | undefined, deltaTime: number): void {
    hooks = listener ?? NO_LISTENER;
    const { onBodyPairValidate, onContactValidate, onContactAdded, onContactPersisted, onContactRemoved } = hooks;
    failed = false;
    failure = undefined;
    validated = 0;
    const mask =
        (onBodyPairValidate !== undefined ? Low.ListenerHook.BODY_PAIR_VALIDATE : 0) |
        (onContactValidate !== undefined ? Low.ListenerHook.CONTACT_VALIDATE : 0) |
        (onContactAdded !== undefined ? Low.ListenerHook.CONTACT_ADDED : 0) |
        (onContactPersisted !== undefined ? Low.ListenerHook.CONTACT_PERSISTED : 0) |
        (onContactRemoved !== undefined ? Low.ListenerHook.CONTACT_REMOVED : 0);
    if (mask === 0) Low.World.step(world, deltaTime);
    else Low.World.stepWithListener(world, deltaTime, mask);
    if (onContactRemoved !== undefined) {
        const count = Low.World.contactsRemovedCount(world);
        for (let i = 0; i < count && !failed; i++) {
            Low.World.readContactRemoved(removed, world, i);
            try {
                onContactRemoved(removed);
            } catch (error) {
                fail(error);
            }
        }
    }
    const { onJointThreshold } = hooks;
    if (onJointThreshold !== undefined) {
        const count = Low.World.jointEventsCount(world);
        for (let i = 0; i < count && !failed; i++) {
            Low.World.readJointEvent(joint, world, i);
            try {
                onJointThreshold(joint.constraintId, joint.userData);
            } catch (error) {
                fail(error);
            }
        }
    }
    const { onBodyActivated, onBodyDeactivated } = hooks;
    if (onBodyActivated !== undefined || onBodyDeactivated !== undefined) {
        // the count read each time round: a hook that wakes a body records another change
        for (let i = 0; i < Low.Activation.events(world) && !failed; i++) {
            Low.Activation.readEvent(activation, world, i);
            const hook = activation.activated !== 0 ? onBodyActivated : onBodyDeactivated;
            if (hook === undefined) continue;
            try {
                hook(activation.body);
            } catch (error) {
                fail(error);
            }
        }
    }
    Low.Activation.clear(world);
    if (failed) {
        const error = failure;
        failure = undefined;
        throw error;
    }
}
