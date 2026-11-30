// usage: node check-imports.mjs <file.wasm>
import { readFileSync } from 'node:fs';

const path = process.argv[2];
if (!path) {
    console.error('usage: check-imports.mjs <file.wasm>');
    process.exit(2);
}
const bytes = new Uint8Array(readFileSync(path));

let pos = 0;
const u8 = () => bytes[pos++];
const leb = () => {
    let result = 0;
    let shift = 0;
    for (;;) {
        const b = u8();
        result |= (b & 0x7f) << shift;
        if ((b & 0x80) === 0) return result >>> 0;
        shift += 7;
    }
};
const name = () => {
    const len = leb();
    const s = new TextDecoder().decode(bytes.subarray(pos, pos + len));
    pos += len;
    return s;
};

if (bytes[0] !== 0 || bytes[1] !== 0x61 || bytes[2] !== 0x73 || bytes[3] !== 0x6d) {
    console.error(`${path}: not a wasm module`);
    process.exit(1);
}
pos = 8;

const imports = [];
const exports = [];
while (pos < bytes.length) {
    const id = u8();
    const size = leb();
    const end = pos + size;
    if (id === 2) {
        const count = leb();
        for (let i = 0; i < count; i++) {
            const module = name();
            const field = name();
            const kind = u8();
            imports.push({ module, field, kind });
            // skip the descriptor
            if (kind === 0) leb();
            else if (kind === 1) {
                u8();
                const flags = u8();
                leb();
                if (flags & 1) leb();
            } else if (kind === 2) {
                const flags = u8();
                leb();
                if (flags & 1) leb();
            } else if (kind === 3) {
                u8();
                u8();
            }
        }
    } else if (id === 7) {
        const count = leb();
        for (let i = 0; i < count; i++) {
            const field = name();
            const kind = u8();
            leb();
            exports.push({ field, kind });
        }
    }
    pos = end;
}

const KIND = ['function', 'table', 'memory', 'global'];
const ALLOWED = [
    { field: 'memory', kind: 2 },
    { field: 'tumble_body_pair_validate', kind: 0 },
    { field: 'tumble_contact_validate', kind: 0 },
    { field: 'tumble_contact_added', kind: 0 },
    { field: 'tumble_contact_persisted', kind: 0 },
];
const bad = imports.filter((i) => !(i.module === 'env' && ALLOWED.some((a) => a.field === i.field && a.kind === i.kind)));
if (bad.length > 0) {
    console.error(`${path}: the wasm may import only env.memory and the listener's functions, but imports:`);
    for (const i of imports) console.error(`  ${i.module}.${i.field} (${KIND[i.kind]})`);
    process.exit(1);
}
if (exports.some((e) => e.field === '__wasm_call_ctors')) {
    console.error(`${path}: exports __wasm_call_ctors, so something has a global constructor; the wasm has none`);
    process.exit(1);
}
console.log(`${path}: imports ${imports.map((i) => `${i.module}.${i.field}`).join(', ') || 'nothing'}; ${exports.length} exports`);
