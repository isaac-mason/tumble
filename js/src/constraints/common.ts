import * as Low from '../generated/tumble.js';
import { type Given, over } from '../settings.js';

/** a constraint in a world: its index, type and sequence in one number, so the id of a removed constraint names nothing */
export type ConstraintId = number;

/** the id naming no constraint */
export const INVALID_CONSTRAINT_ID = 0xffffffff;

export const ConstraintType = Low.ConstraintType;
export type ConstraintType = Low.ConstraintType;
export const ConstraintSpace = Low.ConstraintSpace;
export type ConstraintSpace = Low.ConstraintSpace;
export const SpringMode = Low.SpringMode;
export type SpringMode = Low.SpringMode;
export const MotorState = Low.MotorState;
export type MotorState = Low.MotorState;
export const SwingType = Low.SwingType;
export type SwingType = Low.SwingType;
export const SixDOFAxis = Low.SixDOFAxis;
export type SixDOFAxis = Low.SixDOFAxis;

/** a soft limit or a position motor's drive; hard (no spring) when frequencyOrStiffness is 0 or less */
export type SpringSettings = {
    mode: SpringMode;
    frequencyOrStiffness: number;
    /** ignored by a hard spring */
    damping: number;
};

/** a motor's drive: its spring drives a position motor, and its maximums bound what it may apply either way */
export type MotorSettings = {
    spring: SpringSettings;
    /** N, the most a linear velocity motor applies; 0 by default, so a velocity motor does nothing until it is given one */
    maxMotorForce: number;
    /** N m, the most an angular velocity motor applies; 0 by default, so a velocity motor does nothing until it is given one */
    maxMotorTorque: number;
    /** N, the most the spring of a linear position motor applies; unbounded by default */
    maxSpringForce: number;
    /** N m, the most the spring of an angular position motor applies; unbounded by default */
    maxSpringTorque: number;
};

/** what every constraint's settings have */
export type Common = {
    /** WORLD (the default), or LOCAL: relative to each body's centre of mass and orientation */
    space?: ConstraintSpace;
    /** hertz, 60 by default: how stiffly it holds, capped at a quarter of the substep rate */
    constraintHertz?: number;
    /** 2 by default; 1 is critically damped */
    constraintDampingRatio?: number;
    /** N: a joint event each step its force reaches this; none by default, and 0 reports each step it is awake */
    forceThreshold?: number;
    /** N m: a joint event each step its torque reaches this; none by default */
    torqueThreshold?: number;
    /** given back with its joint events */
    userData?: number;
    /** whether the two bodies collide with each other; false (the default) makes no pair between them */
    collideConnected?: boolean;
};

/** float pi, the bound the C++ holds angles to */
export const PI = Math.fround(Math.PI);

export function expect(holds: boolean, what: string): void {
    if (!holds) throw new RangeError(`tumble: ${what}`);
}

export const motor = Low.MotorSettings.create();

/** a constraint's motor settings into out: false for an id naming no constraint of the type */
export function readMotor(out: MotorSettings, read: (scratch: Low.MotorSettings) => boolean): boolean {
    if (!read(motor)) return false;
    out.spring.mode = motor.spring.mode as SpringMode;
    out.spring.frequencyOrStiffness = motor.spring.frequencyOrStiffness;
    out.spring.damping = motor.spring.damping;
    out.maxMotorForce = motor.maxMotorForce;
    out.maxMotorTorque = motor.maxMotorTorque;
    out.maxSpringForce = motor.maxSpringForce;
    out.maxSpringTorque = motor.maxSpringTorque;
    return true;
}

/** the given fields over a constraint's current motor settings: false for an id naming no constraint of the type */
export function writeMotor(
    given: Given<MotorSettings>,
    read: (scratch: Low.MotorSettings) => boolean,
    write: (settings: Low.MotorSettings) => boolean,
): boolean {
    if (!read(motor)) return false;
    const settings = over(motor, given);
    expectMotor(settings);
    return write(settings);
}

/** what a motor is held to before it runs */
export function expectMotor(settings: Low.MotorSettings): void {
    const { spring } = settings;
    expect(
        spring.frequencyOrStiffness >= 0 && spring.damping >= 0,
        'a motor spring has no negative frequency, stiffness or damping',
    );
    expect(
        settings.maxMotorForce >= 0 &&
            settings.maxMotorTorque >= 0 &&
            settings.maxSpringForce >= 0 &&
            settings.maxSpringTorque >= 0,
        'a motor has no negative maximum force or torque',
    );
}

/** limits equal to each other hold the bodies still, which takes a fixed constraint unless the limits are soft */
export function expectRange(min: number, max: number, spring: Low.SpringSettings): void {
    expect(
        Math.fround(min) !== Math.fround(max) || spring.frequencyOrStiffness > 0,
        'equal limits need a spring; a fixed constraint holds still',
    );
}

export function expectHingeLimits(min: number, max: number): void {
    expect(Math.fround(min) <= 0 && Math.fround(min) >= -PI, 'a hinge limitsMin is in [-pi, 0]');
    expect(Math.fround(max) >= 0 && Math.fround(max) <= PI, 'a hinge limitsMax is in [0, pi]');
}

export function expectSliderLimits(min: number, max: number): void {
    expect(min <= 0, 'a slider limitsMin is at most 0');
    expect(max >= 0, 'a slider limitsMax is at least 0');
}

export function expectAxis(axis: number, count: number): void {
    expect(Number.isInteger(axis) && axis >= 0 && axis < count, `an axis is an integer in [0, ${count})`);
}

export function expectTuning(hertz: number, dampingRatio: number): void {
    expect(hertz >= 0 && Number.isFinite(hertz), 'a constraint hertz is finite and at least 0');
    expect(dampingRatio >= 0 && Number.isFinite(dampingRatio), 'a constraint damping ratio is finite and at least 0');
}

export function expectThreshold(threshold: number): void {
    expect(threshold >= 0, 'a force or torque threshold is at least 0');
}

/** what every type's settings are held to */
export function expectCommon(settings: {
    constraintHertz: number;
    constraintDampingRatio: number;
    forceThreshold: number;
    torqueThreshold: number;
}): void {
    expectTuning(settings.constraintHertz, settings.constraintDampingRatio);
    expectThreshold(settings.forceThreshold);
    expectThreshold(settings.torqueThreshold);
}

export function created(id: ConstraintId): ConstraintId {
    if (id === INVALID_CONSTRAINT_ID) Low.getWasm().check();
    return id;
}

// each type: create(world, bodyA, bodyB, settings) gives the id, throwing when a body id names no body. its setters and
// readers return false, or 0 for one number, when the id names no constraint of the type. a change wakes neither body
