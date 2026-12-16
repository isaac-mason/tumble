import { describe, expect, test } from 'vitest';
import {
    box,
    ConstraintType,
    coneConstraint,
    constraints,
    destroyWorld,
    distanceConstraint,
    emptyShape,
    fixedConstraint,
    hingeConstraint,
    INVALID_BODY_ID,
    init,
    MotionType,
    MotorState,
    pointConstraint,
    releaseShape,
    rigidBody,
    type Shape,
    SixDOFAxis,
    type SixDOFValues,
    SpringMode,
    sixDOFConstraint,
    sliderConstraint,
    sphere,
    swingTwistConstraint,
    updateWorld,
    type Vec3,
} from '../src';
import * as Low from '../src/generated/tumble';
import { makeScene, releaseScene, type Scene, steps } from './helpers';

type Parts = { nothing: Shape; door: Shape; ball: Shape; block: Shape };

function makeParts(): Parts {
    return {
        nothing: emptyShape.create(),
        door: box.create({ halfExtents: [0.5, 1, 0.05] }),
        ball: sphere.create({ radius: 0.25 }),
        block: box.create({ halfExtents: [0.5, 0.1, 0.5] }),
    };
}

function releaseParts(parts: Parts): void {
    releaseShape(parts.nothing);
    releaseShape(parts.door);
    releaseShape(parts.ball);
    releaseShape(parts.block);
}

/** a static body with no shape: a fixed anchor */
function anchor(scene: Scene, parts: Parts, position: Vec3): number {
    return rigidBody.create(scene.world, {
        shape: parts.nothing,
        objectLayer: scene.notMoving,
        motionType: MotionType.STATIC,
        position,
    });
}

function dynamic(scene: Scene, shape: Shape, position: Vec3): number {
    return rigidBody.create(scene.world, { shape, objectLayer: scene.moving, motionType: MotionType.DYNAMIC, position });
}

const position: Vec3 = [0, 0, 0];

function positionOf(scene: Scene, body: number): Vec3 {
    rigidBody.getPosition(position, scene.world, body);
    return position;
}

describe('constraints', () => {
    test('a hinge motor opens a door to its limit; a removed hinge is gone', async () => {
        const scene = await makeScene();
        const parts = makeParts();
        const { world } = scene;
        // clear of the floor, whose friction would hold it shut
        const frame = anchor(scene, parts, [0, 3, 0]);
        const door = dynamic(scene, parts.door, [0.5, 3, 0]);
        const hinge = hingeConstraint.create(world, frame, door, {
            pointA: [0, 3, 0],
            pointB: [0, 3, 0],
            limitsMin: 0,
            limitsMax: 0.5 * Math.PI,
            motorSettings: { maxMotorTorque: 100 },
        });
        expect(constraints.getType(hinge)).toBe(ConstraintType.HINGE);
        expect(hingeConstraint.setMotorState(world, hinge, MotorState.VELOCITY)).toBe(true);
        hingeConstraint.setTargetAngularVelocity(world, hinge, 2);
        steps(world, 90);
        expect(hingeConstraint.getCurrentAngle(world, hinge)).toBeCloseTo(0.5 * Math.PI, 1);

        expect(constraints.remove(world, hinge)).toBe(true);
        expect(constraints.exists(world, hinge)).toBe(false);
        expect(constraints.remove(world, hinge)).toBe(false);
        expect(hingeConstraint.setTargetAngle(world, hinge, 0)).toBe(false);
        expect(hingeConstraint.getCurrentAngle(world, hinge)).toBe(0);
        releaseScene(scene);
        releaseParts(parts);
    });

    test('motor settings read back, and set in part over what the motor has', async () => {
        const scene = await makeScene();
        const parts = makeParts();
        const { world } = scene;
        const frame = anchor(scene, parts, [0, 3, 0]);
        const door = dynamic(scene, parts.door, [0.5, 3, 0]);
        const hinge = hingeConstraint.create(world, frame, door, {
            pointA: [0, 3, 0],
            pointB: [0, 3, 0],
            motorSettings: { spring: { frequencyOrStiffness: 7, damping: 0.5 } },
        });
        // only the torque given: the spring stays as created
        expect(hingeConstraint.setMotorSettings(world, hinge, { maxMotorTorque: 40 })).toBe(true);
        const read = {
            spring: { mode: SpringMode.FREQUENCY_AND_DAMPING, frequencyOrStiffness: 0, damping: 0 },
            maxMotorForce: 1,
            maxMotorTorque: 0,
            maxSpringForce: 0,
            maxSpringTorque: 0,
        };
        expect(hingeConstraint.getMotorSettings(read, world, hinge)).toBe(true);
        expect(read.maxMotorTorque).toBe(40);
        expect(read.maxMotorForce).toBe(0);
        expect(read.maxSpringTorque).toBe(Math.fround(3.4028234663852886e38));
        expect(read.spring.frequencyOrStiffness).toBe(7);
        expect(read.spring.damping).toBe(0.5);
        expect(() => hingeConstraint.setMotorSettings(world, hinge, { maxMotorTorque: -1 })).toThrow(RangeError);

        constraints.remove(world, hinge);
        expect(hingeConstraint.getMotorSettings(read, world, hinge)).toBe(false);
        expect(hingeConstraint.setMotorSettings(world, hinge, { maxMotorTorque: 1 })).toBe(false);
        releaseScene(scene);
        releaseParts(parts);
    });

    test('a pendulum swings at its length; a bungee stops at its most', async () => {
        const scene = await makeScene();
        const parts = makeParts();
        const { world } = scene;
        const pivot = anchor(scene, parts, [10, 5, 0]);
        const bob = dynamic(scene, parts.ball, [12, 5, 0]);
        pointConstraint.create(world, pivot, bob, { pointA: [10, 5, 0], pointB: [10, 5, 0] });
        const jumper = dynamic(scene, parts.ball, [14, 5, 0]);
        distanceConstraint.create(world, pivot, jumper, {
            pointA: [10, 5, 0],
            pointB: [14, 5, 0],
            minDistance: 0,
            maxDistance: 3,
            springSettings: { mode: SpringMode.FREQUENCY_AND_DAMPING, frequencyOrStiffness: 2, damping: 0.5 },
        });
        let lowest = 5;
        for (let i = 0; i < 90; i++) {
            steps(world, 1);
            lowest = Math.min(lowest, positionOf(scene, bob)[1]);
        }
        const [x, y] = positionOf(scene, bob);
        expect(Math.hypot(x - 10, y - 5)).toBeCloseTo(2, 1);
        expect(lowest).toBeLessThan(4.9);
        steps(world, 150);
        const [jx, jy] = positionOf(scene, jumper);
        expect(Math.hypot(jx - 10, jy - 5)).toBeLessThan(3.3);
        releaseScene(scene);
        releaseParts(parts);
    });

    test('a lift holds on its position motor, a partial spring keeping the other motor defaults', async () => {
        const scene = await makeScene();
        const parts = makeParts();
        const { world } = scene;
        const rail = anchor(scene, parts, [20, 0, 0]);
        const platform = dynamic(scene, parts.block, [20, 0, 0]);
        // only the spring's frequency and damping given: its mode and the unbounded force limits are the C++ defaults
        const lift = sliderConstraint.create(world, rail, platform, {
            sliderAxisA: [0, 1, 0],
            sliderAxisB: [0, 1, 0],
            normalAxisA: [1, 0, 0],
            normalAxisB: [1, 0, 0],
            autoDetectPoint: true,
            limitsMin: 0,
            limitsMax: 5,
            motorSettings: { spring: { frequencyOrStiffness: 10, damping: 1 } },
        });
        sliderConstraint.setMotorState(world, lift, MotorState.POSITION);
        sliderConstraint.setTargetPosition(world, lift, 2);
        steps(world, 240);
        expect(Math.abs(sliderConstraint.getCurrentPosition(world, lift) - 2)).toBeLessThan(0.005);
        expect(Math.abs(positionOf(scene, platform)[1] - 2)).toBeLessThan(0.005);
        releaseScene(scene);
        releaseParts(parts);
    });

    test('a weld moves as one', async () => {
        const scene = await makeScene();
        const parts = makeParts();
        const { world } = scene;
        const left = dynamic(scene, parts.block, [30, 3, 0]);
        const right = dynamic(scene, parts.block, [31, 3, 0]);
        fixedConstraint.create(world, left, right, { autoDetectPoint: true });
        steps(world, 60);
        const [lx, ly] = positionOf(scene, left);
        const [rx, ry] = positionOf(scene, right);
        expect(rx - lx).toBeCloseTo(1, 1);
        expect(ry - ly).toBeCloseTo(0, 1);
        expect(ly).toBeLessThan(2.5);
        releaseScene(scene);
        releaseParts(parts);
    });

    test('a shoulder and a cone stop the arm 45 degrees below the twist axis', async () => {
        const scene = await makeScene();
        const parts = makeParts();
        const { world } = scene;
        const torso = anchor(scene, parts, [40, 3, 0]);
        const arm = dynamic(scene, parts.ball, [40.5, 3, 0]);
        swingTwistConstraint.create(world, torso, arm, {
            pointA: [40, 3, 0],
            pointB: [40, 3, 0],
            twistAxisA: [1, 0, 0],
            planeAxisA: [0, 0, 1],
            twistAxisB: [1, 0, 0],
            planeAxisB: [0, 0, 1],
            normalHalfConeAngle: 0.25 * Math.PI,
            planeHalfConeAngle: 0.25 * Math.PI,
            twistMinAngle: -Math.PI / 6,
            twistMaxAngle: Math.PI / 6,
        });
        const coneAnchor = anchor(scene, parts, [40, 6, 0]);
        const coneArm = dynamic(scene, parts.ball, [40.5, 6, 0]);
        const cone = coneConstraint.create(world, coneAnchor, coneArm, {
            pointA: [40, 6, 0],
            twistAxisA: [1, 0, 0],
            pointB: [40, 6, 0],
            twistAxisB: [1, 0, 0],
            halfConeAngle: 0.25 * Math.PI,
        });
        expect(coneConstraint.getHalfConeAngle(world, cone)).toBeCloseTo(0.25 * Math.PI, 5);
        steps(world, 120);
        const [ax, ay] = positionOf(scene, arm);
        expect(Math.atan2(-(ay - 3), ax - 40)).toBeCloseTo(0.25 * Math.PI, 1);
        const [cx, cy] = positionOf(scene, coneArm);
        expect(Math.atan2(-(cy - 6), cx - 40)).toBeCloseTo(0.25 * Math.PI, 1);
        releaseScene(scene);
        releaseParts(parts);
    });

    test('a six dof cart slides along x within its rail, held up against gravity', async () => {
        const scene = await makeScene();
        const parts = makeParts();
        const { world } = scene;
        const base = anchor(scene, parts, [50, 3, 0]);
        const cart = dynamic(scene, parts.block, [50, 3, 0]);
        const limitMin: SixDOFValues = [0, 0, 0, 0, 0, 0];
        const limitMax: SixDOFValues = [0, 0, 0, 0, 0, 0];
        limitMin[SixDOFAxis.TRANSLATION_X] = -1;
        limitMax[SixDOFAxis.TRANSLATION_X] = 1;
        limitMin[SixDOFAxis.ROTATION_Y] = -Math.PI;
        limitMax[SixDOFAxis.ROTATION_Y] = Math.PI;
        sixDOFConstraint.create(world, base, cart, { pointA: [50, 3, 0], pointB: [50, 3, 0], limitMin, limitMax });
        rigidBody.setLinearVelocity(world, cart, [5, 0, 0]);
        steps(world, 60);
        const [x, y] = positionOf(scene, cart);
        expect(Math.abs(y - 3)).toBeLessThan(0.02);
        expect(x).toBeLessThan(51.05);
        releaseScene(scene);
        releaseParts(parts);
    });

    test('a disabled constraint holds nothing; enabled again, it holds', async () => {
        const scene = await makeScene((settings) => {
            settings.gravity = [0, 0, 0];
        });
        const parts = makeParts();
        const { world } = scene;
        const pivot = anchor(scene, parts, [0, 5, 0]);
        const bob = dynamic(scene, parts.ball, [2, 5, 0]);
        const rod = pointConstraint.create(world, pivot, bob, { pointA: [0, 5, 0], pointB: [0, 5, 0] });
        expect(constraints.isEnabled(world, rod)).toBe(true);
        expect(constraints.setEnabled(world, rod, false)).toBe(true);
        rigidBody.setLinearVelocity(world, bob, [1, 0, 0]);
        steps(world, 60);
        expect(positionOf(scene, bob)[0]).toBeGreaterThan(2.9);
        constraints.setEnabled(world, rod, true);
        steps(world, 60);
        const [x, y] = positionOf(scene, bob);
        expect(Math.hypot(x, y - 5)).toBeCloseTo(2, 1);
        releaseScene(scene);
        releaseParts(parts);
    });

    test('a constraint goes with its body', async () => {
        const scene = await makeScene();
        const parts = makeParts();
        const { world } = scene;
        const pivot = anchor(scene, parts, [0, 5, 0]);
        const bob = dynamic(scene, parts.ball, [2, 5, 0]);
        const rod = pointConstraint.create(world, pivot, bob, { pointA: [0, 5, 0], pointB: [0, 5, 0] });
        rigidBody.remove(world, bob);
        expect(constraints.exists(world, rod)).toBe(false);
        expect(constraints.setEnabled(world, rod, false)).toBe(false);
        releaseScene(scene);
        releaseParts(parts);
    });

    test('what the C++ holds settings to throws, as does a body id naming no body', async () => {
        const scene = await makeScene();
        const parts = makeParts();
        const { world } = scene;
        const frame = anchor(scene, parts, [0, 1, 0]);
        const door = dynamic(scene, parts.door, [0.5, 1, 0]);
        expect(() => hingeConstraint.create(world, frame, door, { limitsMin: 0.1 })).toThrow(RangeError);
        expect(() => hingeConstraint.create(world, frame, door, { limitsMin: 0, limitsMax: 0 })).toThrow(RangeError);
        expect(() => hingeConstraint.create(world, frame, door, { motorSettings: { spring: { damping: -1 } } })).toThrow(
            RangeError,
        );
        expect(() => sliderConstraint.create(world, frame, door, { limitsMax: -1 })).toThrow(RangeError);
        expect(() => distanceConstraint.create(world, frame, door, { minDistance: 2, maxDistance: 1 })).toThrow(RangeError);
        expect(() => coneConstraint.create(world, frame, door, { halfConeAngle: 4 })).toThrow(RangeError);
        // equal limits on a soft spring are allowed
        const soft = hingeConstraint.create(world, frame, door, {
            limitsMin: 0,
            limitsMax: 0,
            limitsSpringSettings: { frequencyOrStiffness: 5 },
        });
        expect(constraints.exists(world, soft)).toBe(true);
        // pi as js has it is the C++'s float pi
        expect(hingeConstraint.setLimits(world, soft, -Math.PI, Math.PI)).toBe(true);
        const six = sixDOFConstraint.create(world, frame, door);
        expect(() => sixDOFConstraint.makeFixedAxis(world, six, 6 as SixDOFAxis)).toThrow(RangeError);
        expect(() =>
            sixDOFConstraint.setLimitsSpringSettings(world, six, SixDOFAxis.ROTATION_X, {
                mode: SpringMode.FREQUENCY_AND_DAMPING,
                frequencyOrStiffness: 1,
                damping: 1,
            }),
        ).toThrow(RangeError);
        expect(() => pointConstraint.create(world, frame, INVALID_BODY_ID)).toThrow('tumble: BAD_HANDLE');
        releaseScene(scene);
        releaseParts(parts);
    });

    test('a hanging weight pulls its point and hinge with its weight; a cantilever turns its hinge by weight times lever', async () => {
        const scene = await makeScene((settings) => {
            settings.sleeping.allowSleeping = false;
        });
        const parts = makeParts();
        const { world } = scene;
        const pivot = anchor(scene, parts, [0, 5, 0]);
        const hanging = dynamic(scene, parts.ball, [0, 4, 0]);
        const point = pointConstraint.create(world, pivot, hanging, { pointA: [0, 5, 0], pointB: [0, 5, 0] });
        const beam = dynamic(scene, parts.ball, [5, 5, 0]);
        const hinge = hingeConstraint.create(world, pivot, beam, {
            pointA: [3, 5, 0],
            pointB: [3, 5, 0],
            hingeAxisA: [1, 0, 0],
            hingeAxisB: [1, 0, 0],
            normalAxisA: [0, 1, 0],
            normalAxisB: [0, 1, 0],
        });
        const force: Vec3 = [0, 0, 0];
        const torque: Vec3 = [0, 0, 0];
        expect(constraints.getForce(force, world, point)).toBe(true);
        expect(force).toEqual([0, 0, 0]);
        steps(world, 120);
        const weight = rigidBody.getMass(world, hanging) * 9.81;
        expect(constraints.getForce(force, world, point)).toBe(true);
        expect(force[1] / weight).toBeCloseTo(1, 2);
        expect(constraints.getTorque(torque, world, point)).toBe(true);
        expect(torque).toEqual([0, 0, 0]);
        expect(constraints.getForce(force, world, hinge)).toBe(true);
        expect(force[1] / weight).toBeCloseTo(1, 2);
        expect(constraints.getTorque(torque, world, hinge)).toBe(true);
        expect(torque[2] / (weight * 2)).toBeCloseTo(1, 1);
        constraints.remove(world, point);
        expect(constraints.getForce(force, world, point)).toBe(false);
        releaseScene(scene);
        releaseParts(parts);
    });

    test('a joint threshold is heard once a step while it is reached, and not once asleep', async () => {
        const scene = await makeScene();
        const parts = makeParts();
        const { world } = scene;
        const pivot = anchor(scene, parts, [0, 5, 0]);
        const hanging = dynamic(scene, parts.ball, [0, 4, 0]);
        const weight = rigidBody.getMass(world, hanging) * 9.81;
        const over = pointConstraint.create(world, pivot, hanging, {
            pointA: [0, 5, 0],
            pointB: [0, 5, 0],
            forceThreshold: 0.5 * weight,
            userData: 7,
        });
        const held = dynamic(scene, parts.ball, [3, 4, 0]);
        const under = pointConstraint.create(world, pivot, held, {
            pointA: [3, 5, 0],
            pointB: [3, 5, 0],
            forceThreshold: 2 * weight,
        });
        const heard: [number, number][] = [];
        const listener = { onJointThreshold: (constraint: number, userData: number) => heard.push([constraint, userData]) };
        for (let i = 0; i < 10; i++) {
            heard.length = 0;
            updateWorld(world, listener, 1 / 60);
            expect(heard).toEqual([[over, 7]]);
        }
        expect(constraints.getForceThreshold(world, under)).toBe(Math.fround(2 * weight));
        expect(constraints.setForceThreshold(world, under, 0)).toBe(true);
        heard.length = 0;
        updateWorld(world, listener, 1 / 60);
        expect(heard.map(([constraint]) => constraint).sort()).toEqual([over, under].sort());
        for (let i = 0; i < 300; i++) updateWorld(world, listener, 1 / 60);
        expect(rigidBody.isSleeping(world, hanging) && rigidBody.isSleeping(world, held)).toBe(true);
        heard.length = 0;
        updateWorld(world, listener, 1 / 60);
        expect(heard).toEqual([]);
        expect(() => constraints.setTorqueThreshold(world, under, -1)).toThrow(RangeError);
        expect(() => pointConstraint.create(world, pivot, held, { forceThreshold: -1 })).toThrow(RangeError);
        releaseScene(scene);
        releaseParts(parts);
    });

    test('tuning reads back, and a lower constraint hertz lets a heavy chain stretch more', async () => {
        const chainBottom = async (hertz: number): Promise<number> => {
            const scene = await makeScene();
            const parts = makeParts();
            const { world } = scene;
            let previous = anchor(scene, parts, [0, 20, 0]);
            let link = previous;
            for (let i = 0; i < 10; i++) {
                const top = 20 - i;
                link = dynamic(scene, parts.ball, [0, top - 0.5, 0]);
                const id = pointConstraint.create(world, previous, link, {
                    pointA: [0, top, 0],
                    pointB: [0, top, 0],
                    constraintHertz: hertz,
                });
                const tuning = { hertz: 0, dampingRatio: 0 };
                expect(constraints.getTuning(tuning, world, id)).toBe(true);
                expect(tuning).toEqual({ hertz, dampingRatio: 2 });
                previous = link;
            }
            steps(world, 240);
            const bottom = positionOf(scene, link)[1];
            releaseScene(scene);
            releaseParts(parts);
            return bottom;
        };
        expect(await chainBottom(5)).toBeLessThan((await chainBottom(60)) - 0.01);

        const scene = await makeScene();
        const parts = makeParts();
        const { world } = scene;
        const pivot = anchor(scene, parts, [0, 5, 0]);
        const id = pointConstraint.create(world, pivot, dynamic(scene, parts.ball, [0, 4, 0]));
        expect(constraints.setTuning(world, id, 30, 1)).toBe(true);
        const tuning = { hertz: 0, dampingRatio: 0 };
        expect(constraints.getTuning(tuning, world, id)).toBe(true);
        expect(tuning).toEqual({ hertz: 30, dampingRatio: 1 });
        expect(() => constraints.setTuning(world, id, -1, 1)).toThrow(RangeError);
        expect(constraints.getTorqueThreshold(world, id)).toBe(Math.fround(3.4028234663852886e38));
        constraints.remove(world, id);
        expect(constraints.setTuning(world, id, 30, 1)).toBe(false);
        expect(constraints.getTuning(tuning, world, id)).toBe(false);
        releaseScene(scene);
        releaseParts(parts);
    });

    test('joined bodies make no pair unless a constraint between them has collideConnected', async () => {
        const scene = await makeScene((settings) => {
            settings.gravity = [0, 0, 0];
        });
        const parts = makeParts();
        const { world } = scene;
        const pairs: [number, number][] = [];
        const listener = {
            onBodyPairValidate: (a: number, b: number) => {
                pairs.push([a, b]);
                return true;
            },
        };
        const heard = (a: number, b: number): boolean => {
            pairs.length = 0;
            updateWorld(world, listener, 1 / 60);
            return pairs.some(([x, y]) => (x === a && y === b) || (x === b && y === a));
        };
        const creates = [
            (a: number, b: number, collideConnected?: boolean) => pointConstraint.create(world, a, b, { collideConnected }),
            (a: number, b: number, collideConnected?: boolean) => distanceConstraint.create(world, a, b, { collideConnected }),
            (a: number, b: number, collideConnected?: boolean) => hingeConstraint.create(world, a, b, { collideConnected }),
            (a: number, b: number, collideConnected?: boolean) => sliderConstraint.create(world, a, b, { collideConnected }),
            (a: number, b: number, collideConnected?: boolean) => fixedConstraint.create(world, a, b, { collideConnected }),
            (a: number, b: number, collideConnected?: boolean) => coneConstraint.create(world, a, b, { collideConnected }),
            (a: number, b: number, collideConnected?: boolean) => swingTwistConstraint.create(world, a, b, { collideConnected }),
            (a: number, b: number, collideConnected?: boolean) => sixDOFConstraint.create(world, a, b, { collideConnected }),
        ];
        creates.forEach((create, i) => {
            const a = dynamic(scene, parts.ball, [3 * i, 5, 0]);
            const b = dynamic(scene, parts.ball, [3 * i + 0.4, 5, 0]);
            const joint = create(a, b);
            expect(constraints.getCollideConnected(world, joint)).toBe(false);
            expect(heard(a, b)).toBe(false);
            const c = dynamic(scene, parts.ball, [3 * i, 8, 0]);
            const d = dynamic(scene, parts.ball, [3 * i + 0.4, 8, 0]);
            expect(constraints.getCollideConnected(world, create(c, d, true))).toBe(true);
            expect(heard(c, d)).toBe(true);
        });
        releaseScene(scene);
        releaseParts(parts);
    });

    test('collideConnected set on a live joint drops or finds the pair, and removing the joint finds it', async () => {
        const scene = await makeScene((settings) => {
            settings.gravity = [0, 0, 0];
        });
        const parts = makeParts();
        const { world } = scene;
        let paired = false;
        const a = dynamic(scene, parts.ball, [0, 5, 0]);
        const b = dynamic(scene, parts.ball, [0.4, 5, 0]);
        const listener = {
            onBodyPairValidate: (x: number, y: number) => {
                if ((x === a && y === b) || (x === b && y === a)) paired = true;
                return true;
            },
        };
        const heard = (): boolean => {
            paired = false;
            updateWorld(world, listener, 1 / 60);
            return paired;
        };
        expect(heard()).toBe(true);
        const joint = hingeConstraint.create(world, a, b);
        expect(heard()).toBe(false);
        expect(constraints.setCollideConnected(world, joint, true)).toBe(true);
        expect(heard()).toBe(true);
        // a second joint with it off keeps them apart
        const second = pointConstraint.create(world, a, b);
        expect(heard()).toBe(false);
        expect(constraints.setCollideConnected(world, second, true)).toBe(true);
        expect(heard()).toBe(true);
        expect(constraints.setCollideConnected(world, joint, false)).toBe(true);
        expect(constraints.getCollideConnected(world, joint)).toBe(false);
        expect(heard()).toBe(false);
        constraints.remove(world, joint);
        expect(heard()).toBe(true);
        constraints.remove(world, second);
        expect(constraints.setCollideConnected(world, joint, true)).toBe(false);
        expect(constraints.getCollideConnected(world, joint)).toBe(false);
        releaseScene(scene);
        releaseParts(parts);
    });

    test('a world with constraints, destroyed, leaves the heap as it was', async () => {
        await init();
        const before = Low.allocatedBytes();
        const scene = await makeScene();
        const parts = makeParts();
        const { world } = scene;
        const pivot = anchor(scene, parts, [0, 5, 0]);
        for (let i = 0; i < 40; i++) {
            const bob = dynamic(scene, parts.ball, [i, 4, 0]);
            pointConstraint.create(world, pivot, bob, { pointA: [i, 5, 0], pointB: [i, 5, 0] });
            hingeConstraint.create(world, pivot, bob);
            sixDOFConstraint.create(world, pivot, bob);
        }
        steps(world, 10);
        destroyWorld(world);
        releaseShape(scene.floor);
        releaseParts(parts);
        expect(Low.allocatedBytes()).toBe(before);
    });
});
