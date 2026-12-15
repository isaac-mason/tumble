import { describe, expect, onTestFinished, test } from 'vitest';
import { box, type Listener, MotionType, releaseShape, rigidBody, updateWorld, type Vec3 } from '../src';
import { makeScene, releaseScene } from './helpers';

async function crateOnFloor() {
    const scene = await makeScene();
    const { world } = scene;
    const shape = box.create({ halfExtents: [0.5, 0.5, 0.5] });
    const body = rigidBody.create(world, {
        shape,
        objectLayer: scene.moving,
        motionType: MotionType.DYNAMIC,
        position: [0, 0.5, 0],
        allowSleeping: false,
    });
    onTestFinished(() => {
        releaseScene(scene);
        releaseShape(shape);
    });
    return {
        step(listener?: Listener) {
            updateWorld(world, listener, 1 / 60);
        },
        motion() {
            const linear: Vec3 = [0, 0, 0];
            const angular: Vec3 = [0, 0, 0];
            rigidBody.getLinearVelocity(linear, world, body);
            rigidBody.getAngularVelocity(angular, world, body);
            return { linear, angular };
        },
    };
}

describe('contact settings', () => {
    test('component edits drive the same conveyor and turntable as whole vectors', async () => {
        async function run(move: NonNullable<Listener['onContactAdded']>) {
            const crate = await crateOnFloor();
            const listener = { onContactAdded: move, onContactPersisted: move };
            for (let i = 0; i < 30; i++) crate.step(listener);
            return crate.motion();
        }

        const assigned = await run((_, settings) => {
            settings.relativeLinearSurfaceVelocity = [-1, 0, -0.5];
            settings.relativeAngularSurfaceVelocity = [0.25, -1, 0];
        });
        expect(assigned.linear[0]).toBeGreaterThan(0);
        expect(assigned.linear[2]).toBeGreaterThan(0);
        expect(assigned.angular[1]).toBeGreaterThan(0);
        const edited = await run((_, settings) => {
            settings.relativeLinearSurfaceVelocity[0] = -1;
            settings.relativeLinearSurfaceVelocity[2] = -0.5;
            settings.relativeAngularSurfaceVelocity[0] = 0.25;
            settings.relativeAngularSurfaceVelocity[1] = -1;
        });
        expect(edited).toEqual(assigned);
    });

    test('reads see earlier edits and later hooks leave assigned vectors alone', async () => {
        const first = await crateOnFloor();
        const second = await crateOnFloor();
        const linear: Vec3 = [1, 0, 0];
        const angular: Vec3 = [0, 2, 0];
        first.step({
            onContactAdded(_, settings) {
                settings.combinedFriction = 0.7;
                settings.relativeLinearSurfaceVelocity = linear;
                settings.relativeAngularSurfaceVelocity = angular;
                settings.relativeLinearSurfaceVelocity[2] = 3;
                settings.relativeAngularSurfaceVelocity[0] = 4;
                expect(settings.combinedFriction).toBe(0.7);
                expect(settings.relativeLinearSurfaceVelocity).toBe(linear);
                expect(settings.relativeAngularSurfaceVelocity).toBe(angular);
                expect(settings.relativeLinearSurfaceVelocity).toEqual([1, 0, 3]);
                expect(settings.relativeAngularSurfaceVelocity).toEqual([4, 2, 0]);
            },
        });
        second.step({
            onContactAdded(_, settings) {
                expect(settings.relativeLinearSurfaceVelocity).toEqual([0, 0, 0]);
                expect(settings.relativeAngularSurfaceVelocity).toEqual([0, 0, 0]);
            },
        });
        expect(linear).toEqual([1, 0, 3]);
        expect(angular).toEqual([4, 2, 0]);
    });

    test('a throwing hook discards all its edits and the next step can edit the contact', async () => {
        const control = await crateOnFloor();
        const crate = await crateOnFloor();
        control.step();
        const linear: Vec3 = [-2, 0, 0];
        const error = new Error('contact failed');
        let activations = 0;
        const onBodyActivated = () => activations++;
        expect(() =>
            crate.step({
                onBodyActivated,
                onContactAdded(_, settings) {
                    settings.isSensor = true;
                    settings.invMassScale2 = 0;
                    settings.relativeLinearSurfaceVelocity = linear;
                    settings.relativeAngularSurfaceVelocity[1] = 3;
                    throw error;
                },
            }),
        ).toThrow(error);
        expect(crate.motion()).toEqual(control.motion());
        crate.step({
            onBodyActivated,
            onContactPersisted(_, settings) {
                expect(settings.isSensor).toBe(false);
                expect(settings.invMassScale2).toBe(1);
                expect(settings.relativeLinearSurfaceVelocity).toEqual([0, 0, 0]);
                expect(settings.relativeAngularSurfaceVelocity).toEqual([0, 0, 0]);
                settings.relativeLinearSurfaceVelocity[0] = -1;
            },
        });
        expect(activations).toBe(0);
        expect(linear).toEqual([-2, 0, 0]);
        expect(crate.motion().linear[0]).toBeGreaterThan(0);
    });
});
