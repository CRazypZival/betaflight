// Pass a bundled, unmodified Betaflight Explorer flightlog_parser.js as argument 3.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { pathToFileURL } from 'node:url';

const { FlightLogParser } = await import(pathToFileURL(path.resolve(process.argv[3])));
const directory = process.argv[2];
let scenarios = 0, decoded = 0, packetsChecked = 0, multipleI = 0;
const types = new Set();

function decode(header, packets) {
    const data = Buffer.concat([header, ...packets]);
    const parser = new FlightLogParser(data);
    parser.parseHeader(0, data.length);
    const result = [];
    parser.onFrameReady = (valid, fields, type, offset, size) => {
        assert(valid, `Invalid ${type} at ${offset}`);
        result.push({ type, fields: structuredClone(fields), offset: offset - header.length, size });
    };
    parser.parseLogData(false);
    // Explorer includes its one-byte lookahead in callback sizes.
    for (let i = 0; i < result.length; i++) {
        result[i].size = (result[i + 1]?.offset ?? data.length - header.length) - result[i].offset;
    }
    return result;
}

for (const name of fs.readdirSync(directory).filter(name => name.endsWith('.packets')).sort()) {
    const header = fs.readFileSync(path.join(directory, name.replace('.packets', '.header')));
    const data = fs.readFileSync(path.join(directory, name));
    const packets = [];
    for (let offset = 0; offset < data.length;) {
        const size = data.readUInt16LE(offset);
        offset += 2;
        assert(size > 0 && size <= 247 && offset + size <= data.length);
        const packet = data.subarray(offset, offset + size);
        assert.equal(packet[0], 73);
        packets.push(packet);
        offset += size;
    }
    assert(packets.length > 0, name);
    const baseline = decode(header, packets);
    let position = 0;
    const byPacket = packets.map(packet => {
        const frames = baseline.filter(frame => frame.offset >= position && frame.offset < position + packet.length);
        assert.equal(frames[0].type, 'I', name);
        for (const frame of frames) {
            assert(frame.offset + frame.size <= position + packet.length, `${name}: split ${frame.type}`);
            types.add(frame.type);
        }
        if (frames.filter(frame => frame.type === 'I').length > 1) multipleI++;
        position += packet.length;
        return frames.filter(frame => frame.type === 'I' || frame.type === 'P').map(frame => frame.fields);
    });
    const [drops, oversized] = fs.readFileSync(path.join(directory, name + '.stats'), 'utf8').trim().split(/\s+/).map(Number);
    assert.equal(oversized, 0);
    if (!drops) assert(baseline.some(frame => frame.type === 'E' && frame.fields.event === 255), `${name}: log end`);
    const main = byPacket.flat();
    const [looptime, rate, mode] = name.replace('.packets', '').split('-').map(Number);
    const iInterval = Math.floor(32000 / looptime);
    const pInterval = 2 ** rate > iInterval ? 0 : 2 ** rate;
    assert(header.toString().includes(`H I interval:${iInterval}\nH P interval:${pInterval}\n`));
    if (pInterval && pInterval < iInterval) {
        assert(baseline.some(frame => frame.type === 'P'), `${name}: expected P frames`);
    }
    const names = header.toString().match(/^H Field I name:(.+)$/m)[1].split(',');
    const expectedField = (field, t) => {
        const [, base, index] = field.match(/^(\w+)(?:\[(\d+)\])?$/);
        const i = Number(index);
        switch (base) {
        case 'loopIteration': return t;
        case 'time': return 1000000 + t * looptime;
        case 'axisP': return t * (i + 1) % 2000 - 1000;
        case 'axisI': return Math.floor(t / (i + 1)) - 100;
        case 'axisD': return t * 13 % 800 - 400;
        case 'axisF': return t % 500 - 250;
        case 'rcCommand': return i === 3 ? 1000 + t % 800 : t % 800 - 400;
        case 'setpoint': return t % 500 - 250;
        case 'gyroADC': return mode === 2 ? ((t * 7919 + i * 1597 + 32768) % 65536) - 32768 : (t * 7 + i) % 1000 - 500;
        case 'gyroUnfilt': return t * 11 % 2000 - 1000;
        case 'magADC': return t % 300 + i;
        case 'debug': return t % 900 - 450 + i;
        case 'motor': return 1000 + t * (i + 1) % 700;
        case 'vbatLatest': return 1600 - Math.floor(t / 100);
        case 'amperageLatest': return t % 200;
        case 'baroAlt': return t * 7 - 1000;
        case 'rssi': return t % 1024;
        default: throw new Error(`Missing fixture expectation for ${field}`);
        }
    };
    for (const frame of main) {
        assert.deepEqual(Array.from(frame), names.map(field => expectedField(field, frame[0])), `${name}: source values at ${frame[0]}`);
    }
    const expected = [];
    for (let loop = 0; loop * looptime < 400000; loop++) {
        if (loop % iInterval === 0 || (pInterval && (loop % iInterval) % pInterval === 0)) expected.push(loop);
    }
    const iterations = main.map(frame => frame[0]);
    assert.deepEqual(iterations, expected.filter(iteration => iterations.includes(iteration)), `${name}: sampling changed`);
    if (!drops) assert.deepEqual(iterations, expected, `${name}: missing samples without drop accounting`);
    for (const frame of main) assert.equal(frame[1], 1000000 + frame[0] * looptime, `${name}: time`);
    for (const frame of baseline.filter(frame => frame.type === 'I' || frame.type === 'P')) {
        if (frame.fields[0] % iInterval === 0) assert.equal(frame.type, 'I', `${name}: missing periodic I`);
    }
    // Each packet alone, every single loss, and every three-packet loss.
    for (let i = 0; i < packets.length; i++) {
        const isolated = decode(header, [packets[i]]).filter(frame => frame.type === 'I' || frame.type === 'P');
        assert.deepEqual(isolated.map(frame => frame.fields), byPacket[i], `${name}: isolated ${i}`);
        for (const loss of [1, 3]) {
            const retained = packets.filter((_, n) => n < i || n >= i + loss);
            if (!retained.length) continue;
            const actual = decode(header, retained).filter(frame => frame.type === 'I' || frame.type === 'P').map(frame => frame.fields);
            assert.deepEqual(actual, byPacket.filter((_, n) => n < i || n >= i + loss).flat(), `${name}: loss ${i}+${loss}`);
        }
    }
    console.log(`${name}: ${packets.length} packets, ${main.length}/${expected.length} samples, max ${Math.max(...packets.map(p => p.length))} bytes, drops ${drops}`);
    decoded += main.length;
    packetsChecked += packets.length;
    scenarios++;
}
assert(multipleI > 0);
for (const type of ['I', 'P', 'S', 'G', 'H', 'E']) assert(types.has(type), `Missing ${type} coverage`);
console.log(`PASS ${scenarios} scenarios, ${packetsChecked} packets, ${decoded} samples; all I/P fields match after isolated/single/consecutive loss; ${multipleI} packets contain multiple I`);
