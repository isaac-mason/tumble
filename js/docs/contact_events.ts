import {
    addBroadphaseLayer,
    addObjectLayer,
    box,
    createContactBeginEvent,
    createContactEndEvent,
    createWorld,
    createWorldSettings,
    destroyWorld,
    enableCollision,
    getContactBeginEventAt,
    getContactBeginEventCount,
    getContactEndEventAt,
    getContactEndEventCount,
    init,
    MotionType,
    releaseShape,
    rigidBody,
    sphere,
    updateWorld,
} from 'tumble.js';

await init();
const settings = createWorldSettings();
const moving = addObjectLayer(settings, addBroadphaseLayer(settings));
const notMoving = addObjectLayer(settings, addBroadphaseLayer(settings));
enableCollision(settings, moving, moving);
enableCollision(settings, moving, notMoving);
const world = createWorld(settings);
const floorShape = box.create({ halfExtents: [20, 0.5, 20] });
rigidBody.create(world, { shape: floorShape, objectLayer: notMoving, motionType: MotionType.STATIC, position: [0, -0.5, 0] });
const ballShape = sphere.create({ radius: 0.5 });

/* SNIPPET_START: observe */
// manifolds of a body observing contacts give events. observe the few a game reacts to
const ball = rigidBody.create(world, {
    shape: ballShape,
    objectLayer: moving,
    motionType: MotionType.DYNAMIC,
    position: [0, 2, 0],
    restitution: 0.6,
    observesContacts: true,
});
/* SNIPPET_END: observe */

let began = 0;
let ended = 0;
const lines: string[] = [];
/* SNIPPET_START: read */
// the last step's contacts that began and ended. the events are read into objects you keep
const begin = createContactBeginEvent();
const end = createContactEndEvent();
function readEvents(): void {
    for (let i = 0; i < getContactBeginEventCount(world); i++) {
        getContactBeginEventAt(begin, world, i);
        lines.push(`began: ${begin.bodyIdA} touches ${begin.bodyIdB}`);
        /* HIDE_START */
        began++;
        /* HIDE_END */
    }
    for (let i = 0; i < getContactEndEventCount(world); i++) {
        getContactEndEventAt(end, world, i);
        lines.push(`ended: ${end.bodyIdA} and ${end.bodyIdB}`);
        /* HIDE_START */
        ended++;
        /* HIDE_END */
    }
}
/* SNIPPET_END: read */

/* SNIPPET_START: data */
// what a body touches now, as the last step left it
const contact = rigidBody.createContactData();
function readTouching(): void {
    const count = rigidBody.getContactData(world, ball, 8);
    for (let i = 0; i < count; i++) {
        rigidBody.getContactDataAt(contact, i);
        lines.push(`touching ${contact.otherBodyId}, ${contact.numPoints} points, ${contact.penetration.toFixed(2)} m deep`);
    }
}
/* SNIPPET_END: data */

for (let i = 0; i < 120; i++) {
    updateWorld(world, undefined, 1 / 60);
    readEvents();
    readTouching();
}
// the ball bounced: it touched the floor, left it in the air, and touched it again
if (began < 2 || ended < 1 || !lines.some((line) => line.startsWith('touching')))
    throw new Error(`began ${began}, ended ${ended}`);

destroyWorld(world);
releaseShape(floorShape);
releaseShape(ballShape);
