import type { BodyId } from './body.js';
import type { ConstraintId } from './constraints/common.js';
import * as Low from './generated/tumble.js';
import { fail, hasFailed, setHooks, takeFailure } from './listener.js';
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

/** a manifold of a body observing contacts that began touching, and was kept by the listener, if any */
export type ContactBeginEvent = Low.ContactBeginEvent;

/** a manifold that began is gone; its bodies may be gone too */
export type ContactEndEvent = Low.ContactEndEvent;

/**
 * what a step tells you, and asks you, as it runs. every hook is optional, and a step with no pair or contact hook runs
 * as one call. the events a hook is given are reused: copy what you keep. the world is mid-step while the pair and
 * contact hooks run, so only read the supplied bodies and contact. a hook that throws ends the hooks for the step, which finishes and
 * then throws it
 */
export type Listener = {
    /** two bodies whose bounds overlap and whose shapes can reach each other, before the narrowphase: false and they do not collide this step. the cheapest place to filter a pair */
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
const removed = Low.ContactRemovedEvent.create();
const joint = Low.JointEvent.create();

const NO_LISTENER: Listener = Object.freeze({});

/** a step, its hooks called by the wasm as it finds pairs and contacts */
export function stepWith(world: World, listener: Listener | undefined, deltaTime: number): void {
    const hooks = listener ?? NO_LISTENER;
    const { onBodyPairValidate, onContactValidate, onContactAdded, onContactPersisted, onContactRemoved } = hooks;
    setHooks(onBodyPairValidate, onContactValidate, onContactAdded, onContactPersisted);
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
        const first = Low.World.contactsRemoved(world);
        for (let i = 0; i < count && !hasFailed(); i++) {
            Low.ContactRemovedEvent.read(removed, first + i * Low.ContactRemovedEvent.size);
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
        const first = Low.World.jointEvents(world);
        for (let i = 0; i < count && !hasFailed(); i++) {
            Low.JointEvent.read(joint, first + i * Low.JointEvent.size);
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
        for (let i = 0; i < Low.Activation.events(world) && !hasFailed(); i++) {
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
    if (hasFailed()) throw takeFailure();
}

/** a ContactBeginEvent for getContactBeginEventAt to fill, made once and reused */
export function createContactBeginEvent(): ContactBeginEvent {
    return Low.ContactBeginEvent.create();
}

/** a ContactEndEvent for getContactEndEventAt to fill, made once and reused */
export function createContactEndEvent(): ContactEndEvent {
    return Low.ContactEndEvent.create();
}

/** the manifolds of bodies observing contacts that began touching in the last step, until the next */
export function getContactBeginEventCount(world: World): number {
    return Low.World.contactBeginEventsCount(world);
}

export function getContactBeginEventAt(out: ContactBeginEvent, world: World, index: number): ContactBeginEvent {
    return Low.ContactBeginEvent.read(out, Low.World.contactBeginEvents(world) + index * Low.ContactBeginEvent.size);
}

/** the manifolds that ended in the last step, or since the step before it: a removed body's are in the next step's */
export function getContactEndEventCount(world: World): number {
    return Low.World.contactEndEventsCount(world);
}

export function getContactEndEventAt(out: ContactEndEvent, world: World, index: number): ContactEndEvent {
    return Low.ContactEndEvent.read(out, Low.World.contactEndEvents(world) + index * Low.ContactEndEvent.size);
}
