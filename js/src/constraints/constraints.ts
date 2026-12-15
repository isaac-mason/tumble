import * as Low from '../generated/tumble.js';
import type { Vec3 } from '../math.js';
import type { World } from '../world.js';
import { type ConstraintId, type ConstraintType, expectThreshold, expectTuning } from './common.js';

// what every constraint has, whatever its type
/** the type the id encodes, whether or not it names a live constraint */
export function getType(constraint: ConstraintId): ConstraintType {
    return Low.Constraint.getType(constraint) as ConstraintType;
}

/** whether the id names a constraint in the world; one goes with either of its bodies */
export function exists(world: World, constraint: ConstraintId): boolean {
    return Low.Constraint.exists(world, constraint);
}

/** a disabled constraint holds nothing and does not join its bodies' islands, so they may sleep apart; false when the id names no constraint */
export function setEnabled(world: World, constraint: ConstraintId, enabled: boolean): boolean {
    return Low.Constraint.setEnabled(world, constraint, enabled);
}

export function isEnabled(world: World, constraint: ConstraintId): boolean {
    return Low.Constraint.isEnabled(world, constraint);
}

/** false when the id names no constraint */
export function remove(world: World, constraint: ConstraintId): boolean {
    return Low.Constraint.remove(world, constraint);
}

/** the constraint's world space force on body b as of the last step, N; false when the id names no constraint */
export function getForce(out: Vec3, world: World, constraint: ConstraintId): boolean {
    return Low.Constraint.getConstraintForce(out, world, constraint);
}

/** the constraint's world space torque on body b as of the last step, N m, the torque of its force about the anchor aside */
export function getTorque(out: Vec3, world: World, constraint: ConstraintId): boolean {
    return Low.Constraint.getConstraintTorque(out, world, constraint);
}

/** how stiffly a constraint holds */
export type ConstraintTuning = {
    hertz: number;
    dampingRatio: number;
};

/** hertz and damping ratio, each finite and at least 0 */
export function setTuning(world: World, constraint: ConstraintId, hertz: number, dampingRatio: number): boolean {
    expectTuning(hertz, dampingRatio);
    return Low.Constraint.setConstraintTuning(world, constraint, hertz, dampingRatio);
}

export function getTuning(out: ConstraintTuning, world: World, constraint: ConstraintId): boolean {
    if (!Low.Constraint.exists(world, constraint)) return false;
    out.hertz = Low.Constraint.getConstraintHertz(world, constraint);
    out.dampingRatio = Low.Constraint.getConstraintDampingRatio(world, constraint);
    return true;
}

/** N, at least 0: a joint event each step its force reaches this, so 0 reports each step it is awake */
export function setForceThreshold(world: World, constraint: ConstraintId, threshold: number): boolean {
    expectThreshold(threshold);
    return Low.Constraint.setForceThreshold(world, constraint, threshold);
}

export function getForceThreshold(world: World, constraint: ConstraintId): number {
    return Low.Constraint.getForceThreshold(world, constraint);
}

/** N m, at least 0 */
export function setTorqueThreshold(world: World, constraint: ConstraintId, threshold: number): boolean {
    expectThreshold(threshold);
    return Low.Constraint.setTorqueThreshold(world, constraint, threshold);
}

export function getTorqueThreshold(world: World, constraint: ConstraintId): number {
    return Low.Constraint.getTorqueThreshold(world, constraint);
}

/**
 * whether the constraint's bodies collide with each other. false drops the pair between them and its contacts; true
 * finds it again by the next step unless another constraint between them is false. false when the id names no constraint
 */
export function setCollideConnected(world: World, constraint: ConstraintId, collideConnected: boolean): boolean {
    return Low.Constraint.setCollideConnected(world, constraint, collideConnected);
}

export function getCollideConnected(world: World, constraint: ConstraintId): boolean {
    return Low.Constraint.getCollideConnected(world, constraint);
}
