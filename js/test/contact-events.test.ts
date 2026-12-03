import { describe, expect, test } from 'vitest';
import {
    box,
    createContactBeginEvent,
    createContactEndEvent,
    getContactBeginEventAt,
    getContactBeginEventCount,
    getContactEndEventAt,
    getContactEndEventCount,
    MotionType,
    releaseShape,
    rigidBody,
    sphere,
    updateWorld,
} from '../src';
import { makeScene, releaseScene } from './helpers';

describe('contact events', () => {
    test('a bouncing ball observing its contacts begins on the floor, ends in the air, and begins again', async () => {
        const scene = await makeScene();
        const { world } = scene;
        const ball = sphere.create({ radius: 0.5 });
        const body = rigidBody.create(world, {
            shape: ball,
            objectLayer: scene.moving,
            motionType: MotionType.DYNAMIC,
            position: [0, 2, 0],
            restitution: 0.6,
            observesContacts: true,
        });
        rigidBody.create(world, { shape: ball, objectLayer: scene.moving, motionType: MotionType.DYNAMIC, position: [3, 2, 0] });
        const begin = createContactBeginEvent();
        const end = createContactEndEvent();
        let began = 0;
        let ended = 0;
        for (let step = 0; step < 240; step++) {
            updateWorld(world, undefined, 1 / 60);
            for (let i = 0; i < getContactBeginEventCount(world); i++) {
                getContactBeginEventAt(begin, world, i);
                expect(begin.bodyIdA === body || begin.bodyIdB === body).toBe(true);
                began++;
            }
            for (let i = 0; i < getContactEndEventCount(world); i++) {
                getContactEndEventAt(end, world, i);
                expect(end.bodyIdA === body || end.bodyIdB === body).toBe(true);
                ended++;
            }
        }
        expect(began).toBeGreaterThanOrEqual(2);
        expect(ended).toBeGreaterThanOrEqual(1);
        expect(ended).toBeLessThanOrEqual(began);
        releaseScene(scene);
        releaseShape(ball);
    });

    test('a removed body ends its manifolds in the next step, and what a body touches is readable', async () => {
        const scene = await makeScene();
        const { world } = scene;
        const crate = box.create({ halfExtents: [0.4, 0.4, 0.4] });
        const body = rigidBody.create(world, {
            shape: crate,
            objectLayer: scene.moving,
            motionType: MotionType.DYNAMIC,
            position: [0, 0.39, 0],
            allowSleeping: false,
        });
        const observed = rigidBody.create(world, {
            shape: crate,
            objectLayer: scene.moving,
            motionType: MotionType.DYNAMIC,
            position: [5, 0.39, 0],
            allowSleeping: false,
            observesContacts: true,
        });
        updateWorld(world, undefined, 1 / 60);
        updateWorld(world, undefined, 1 / 60);
        expect(getContactBeginEventCount(world)).toBe(0);
        const data = rigidBody.createContactData();
        expect(rigidBody.getContactData(world, body, 4)).toBe(1);
        rigidBody.getContactDataAt(data, 0);
        expect(data.numPoints).toBe(4);
        expect(data.normal[1]).toBeLessThan(-0.99);
        expect(data.penetration).toBeGreaterThan(-0.05);
        expect(rigidBody.getContactData(world, observed, 4)).toBe(1);

        expect(rigidBody.remove(world, observed)).toBe(true);
        expect(getContactEndEventCount(world)).toBe(0);
        updateWorld(world, undefined, 1 / 60);
        expect(getContactEndEventCount(world)).toBe(1);
        const end = createContactEndEvent();
        getContactEndEventAt(end, world, 0);
        expect(end.bodyIdA === observed || end.bodyIdB === observed).toBe(true);
        updateWorld(world, undefined, 1 / 60);
        expect(getContactEndEventCount(world)).toBe(0);
        expect(rigidBody.getContactData(world, 0xffffffff, 4)).toBe(0);
        releaseScene(scene);
        releaseShape(crate);
    });
});
