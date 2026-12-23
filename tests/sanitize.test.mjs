// Unit tests for sanitize.js (parseFeed, cleanMessage, LIMITS). Run from the project root:
//   node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/sanitize.test.mjs
// Written from the specification in the header of sanitize.js and the bridge's feed facts:
//   object l/w/h of exactly 0 = "unknown" (legitimate), ego.speed missing = 0 (legitimate), lanes may be [], path may be [].
// Second round: the limits on input counts (lanes, strips, list scans), the NONFINITE_MARK, the yaw/steer/minDim ranges, the path that
// stops at its first bad point, silent point cap, owned point buffer, read-once fields and the never-throw guarantee are pinned in
// section 7 at the end; the fuzz invariant checker (checkOut) knows all of them.
import test from 'node:test';
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { parseFeed, cleanMessage, LIMITS, NONFINITE_MARK } from '../sanitize.js';
import { Sim } from '../sim.js';

// ------------------------------------------------------------------------------------------------ helpers

const INF = JSON.parse('1e999');          // Infinity, the way a real parser produces it
const NINF = JSON.parse('-1e999');
const MAXP = 30000;                        // default opts.maxPoints
const isNum = (v) => typeof v === 'number';
const fin = (v) => isNum(v) && Number.isFinite(v);
const inBox = (v) => fin(v) && Math.abs(v) <= LIMITS.pos;
const inRange = (v, lo, hi) => fin(v) && v >= lo && v <= hi;
const isObj = (v) => v !== null && typeof v === 'object' && !Array.isArray(v);
const deepEq = (a, b) => { try { assert.deepEqual(a, b); return true; } catch { return false; } };
/** What cleanMessage does with opts.maxPoints: a positive finite number is floored, anything else means the default. */
const effMax = (v) => (typeof v === 'number' && Math.floor(v) > 0 && Number.isFinite(v) ? Math.floor(v) : MAXP);

/** Number-ish and structured junk, none of it a valid finite number. NaN/Infinity are real JS values here (raw input,
 *  e.g. from the simulator); JSON text with NaN is covered through parseFeed. */
const BAD_NUM = [NaN, Infinity, -Infinity, INF, NINF, '5', '', 'abc', 'NaN', 'Infinity', true, false, {}, [], [1], { a: 1 }, [[2]]];

/** Walk every value of a cleanMessage() result; fail on any non-finite number or any non-plain thing. */
function walkNumbers(v, path, seen = new Set()) {
  if (isNum(v)) { assert.ok(Number.isFinite(v), `non-finite number at ${path}`); return; }
  if (v === null || v === undefined || typeof v === 'string' || typeof v === 'boolean') return;
  assert.ok(typeof v === 'object', `unexpected type ${typeof v} at ${path}`);
  assert.ok(!seen.has(v), `cycle / shared node at ${path}`);
  seen.add(v);
  if (ArrayBuffer.isView(v)) { for (let i = 0; i < v.length; i++) assert.ok(Number.isFinite(v[i]), `non-finite typed value at ${path}[${i}]`); return; }
  for (const k of Object.keys(v)) walkNumbers(v[k], `${path}.${k}`, seen);
  seen.delete(v);
}

/** Fail on the NaN/Infinity marker (or any NUL-led string) anywhere in an output: it must never reach the scene. */
function walkStrings(v, path, seen = new Set()) {
  if (typeof v === 'string') { assert.ok(v !== NONFINITE_MARK, `marker string at ${path}`); return; }
  if (v === null || typeof v !== 'object' || seen.has(v) || ArrayBuffer.isView(v)) return;
  seen.add(v);
  for (const k of Object.keys(v)) walkStrings(v[k], `${path}.${k}`, seen);
}

/** The invariants of a ground grid in an output: the contract's limits, exactly. */
function checkGround(g) {
  assert.deepEqual(Object.keys(g).sort(), ['cell', 'nx', 'ny', 'rows', 'seq', 'x0', 'y0']);
  assert.ok(g.seq === null || Number.isInteger(g.seq), `ground.seq ${g.seq}`);
  assert.ok(fin(g.x0) && Math.abs(g.x0) <= 200 && fin(g.y0) && Math.abs(g.y0) <= 200, 'ground origin');
  assert.ok(inRange(g.cell, 0.1, 5), `ground.cell ${g.cell}`);
  assert.ok(Number.isInteger(g.nx) && g.nx >= 1 && g.nx <= 400 && Number.isInteger(g.ny) && g.ny >= 1 && g.ny <= 400 && g.nx * g.ny <= 40000, 'ground size');
  assert.equal(typeof g.rows, 'string');
  assert.equal(g.rows.length, g.nx * g.ny, 'ground.rows length is nx*ny');
  assert.ok(!/[^0-?]/.test(g.rows), 'ground.rows characters are 48..63');
}

/** The invariants of the structures list in an output: the contract's limits, exactly. */
function checkStructures(list) {
  assert.ok(Array.isArray(list) && list.length <= LIMITS.structures, `structures ${Array.isArray(list) ? list.length : typeof list}`);
  const ids = new Set();
  for (const st of list) {
    assert.deepEqual(Object.keys(st).sort(), ['closed', 'h', 'id', 'pts', 't']);
    assert.ok(Number.isSafeInteger(st.id) && st.id >= 0, `structure id ${st.id}`);
    assert.ok(!ids.has(st.id), `duplicate structure id ${st.id}`); ids.add(st.id);
    assert.ok(inRange(st.h, ...LIMITS.structH), `structure h ${st.h}`);
    assert.ok(inRange(st.t, ...LIMITS.structT), `structure t ${st.t}`);
    assert.equal(typeof st.closed, 'boolean');
    assert.ok(Array.isArray(st.pts) && st.pts.length >= (st.closed ? 3 : 2) && st.pts.length <= LIMITS.structPts, `structure pts ${st.pts.length}`);
    for (const p of st.pts) assert.ok(Array.isArray(p) && p.length === 2 && inBox(p[0]) && inBox(p[1]), 'structure vertex');
  }
}

/** The invariants every cleanMessage() output must satisfy, whatever went in. */
function checkOut(res, maxPoints = MAXP, raw) {
  assert.ok(res && typeof res === 'object');
  const { msg, bad } = res;
  assert.ok(bad && Number.isInteger(bad.total) && bad.total >= 0);
  let sum = 0;
  for (const [k, n] of Object.entries(bad.kinds)) { assert.ok(Number.isInteger(n) && n > 0, `kind ${k}=${n}`); sum += n; }
  assert.equal(sum, bad.total, 'tally total equals the sum of its kinds');
  if (msg === null) {
    assert.ok(deepEq(bad.kinds, { message: 1 }) || deepEq(bad.kinds, { message_unreadable: 1 }), `null msg with ${JSON.stringify(bad.kinds)}`);
    return res;
  }
  assert.ok(!('points_too_many' in bad.kinds), 'the point cap is silent');
  assert.deepEqual(Object.keys(msg).sort().filter((k) => k !== 'ground'), ['ego', 'lanes', 'lights', 'objects', 'path', 'points', 'structures']);   // 'ground' only when valid
  checkStructures(msg.structures);
  if ('ground' in msg) checkGround(msg.ground);
  else assert.ok(!('ground' in msg));
  walkNumbers(msg, 'msg');
  walkStrings(msg, 'msg');

  const e = msg.ego;
  assert.ok(e && typeof e === 'object' && !Array.isArray(e));
  assert.ok(e.speed === null || (fin(e.speed) && Math.abs(e.speed) <= LIMITS.speed), `ego.speed ${e.speed}`);
  assert.ok(fin(e.steer) && Math.abs(e.steer) <= LIMITS.steer, `ego.steer ${e.steer}`);
  if ('length' in e) assert.ok(inRange(e.length, ...LIMITS.egoLength), `ego.length ${e.length}`);
  if ('width' in e) assert.ok(inRange(e.width, ...LIMITS.egoWidth), `ego.width ${e.width}`);
  if ('yaw_rate' in e) assert.ok(fin(e.yaw_rate) && Math.abs(e.yaw_rate) <= LIMITS.yawRate, `ego.yaw_rate ${e.yaw_rate}`);

  assert.ok(Array.isArray(msg.objects) && msg.objects.length <= LIMITS.objects);
  const ids = new Set();
  for (const o of msg.objects) {
    assert.ok((typeof o.id === 'string' && o.id.length >= 1 && o.id.length <= LIMITS.idLength) || fin(o.id), `id ${String(o.id)}`);
    assert.ok(!ids.has(o.id), `duplicate id ${o.id}`); ids.add(o.id);
    assert.equal(typeof o.cls, 'string');
    assert.ok(inBox(o.x) && inBox(o.y), 'object pose in box');
    assert.ok(o.yaw === undefined || (fin(o.yaw) && Math.abs(o.yaw) <= LIMITS.yaw), `object.yaw=${o.yaw}`);
    for (const [k, max] of [['l', LIMITS.length], ['w', LIMITS.width], ['h', LIMITS.height]]) {
      assert.ok(o[k] === undefined || (fin(o[k]) && o[k] >= LIMITS.minDim && o[k] <= max), `object.${k}=${o[k]}`);
    }
    for (const k of ['vx', 'vy']) assert.ok(fin(o[k]) && Math.abs(o[k]) <= LIMITS.vel, `object.${k}=${o[k]}`);
  }

  assert.ok(Array.isArray(msg.lanes));
  assert.ok(msg.lanes.length <= LIMITS.strips, `strips ${msg.lanes.length}`);
  if (raw !== undefined && isObj(raw) && Array.isArray(raw.lanes)) {
    // LIMITS.lanes counts INPUT lanes: at most that many lanes are looked at, each gives at most stripsPerLane strips
    assert.ok(msg.lanes.length <= Math.min(raw.lanes.length, LIMITS.lanes) * LIMITS.stripsPerLane, 'more strips than the lanes read can give');
  } else if (raw !== undefined && isObj(raw)) assert.equal(msg.lanes.length, 0, 'lanes from a non-array');
  let laneTotal = 0;
  for (const ln of msg.lanes) {
    assert.ok(ln.type === 'solid' || ln.type === 'dashed');
    assert.ok(Array.isArray(ln.pts) && ln.pts.length >= 2 && ln.pts.length <= LIMITS.lanePoints, `strip length ${ln.pts.length}`);
    for (const p of ln.pts) assert.ok(Array.isArray(p) && p.length === 2 && inBox(p[0]) && inBox(p[1]));
    laneTotal += ln.pts.length;
  }
  assert.ok(laneTotal <= LIMITS.laneTotal, `lane points total ${laneTotal}`);

  assert.ok(Array.isArray(msg.path) && msg.path.length <= LIMITS.pathPoints);
  for (const p of msg.path) assert.ok(Array.isArray(p) && p.length === 2 && inBox(p[0]) && inBox(p[1]));

  assert.ok(Array.isArray(msg.lights) && msg.lights.length <= LIMITS.lights);
  for (const l of msg.lights) {
    assert.ok(inBox(l.x) && inBox(l.y));
    assert.ok(['red', 'yellow', 'green', 'off'].includes(l.state), `light state ${l.state}`);
  }

  if (msg.points !== null) {
    assert.ok(msg.points instanceof Float32Array);
    assert.equal(msg.points.byteOffset, 0, 'points own their buffer');
    assert.equal(msg.points.buffer.byteLength, msg.points.length * 4, 'points buffer is exactly sized');
    assert.equal(msg.points.length % 3, 0);
    assert.ok(msg.points.length <= effMax(maxPoints) * 3);
    for (let i = 0; i < msg.points.length; i++) assert.ok(Number.isFinite(msg.points[i]) && Math.abs(msg.points[i]) <= LIMITS.pos);
  }
  return res;
}

const clean = (raw, opts) => checkOut(cleanMessage(raw, opts), opts && opts.maxPoints !== undefined ? opts.maxPoints : MAXP, raw);
const kinds = (res) => res.bad.kinds;

/** A small valid message. cleanMessage on it gives a zero tally. */
const base = () => ({
  t: 1.5,
  ego: { speed: 10, steer: 0.1, length: 4.7, width: 1.95 },
  objects: [
    { id: 1, cls: 'car', x: 10, y: 2, yaw: 0.1, l: 4.5, w: 1.9, h: 1.5, vx: 3, vy: -0.5 },
    { id: 'two', cls: 'truck', x: -20, y: 3.5, yaw: 3.1, l: 8.5, w: 2.5, h: 3.3, vx: 0, vy: 0 },
  ],
  lanes: [{ type: 'solid', pts: [[0, 0], [5, 0], [10, 0]] }, { type: 'dashed', pts: [[0, 3.5], [5, 3.5]] }],
  path: [[0, 0], [5, 0.1], [10, 0.4]],
  lights: [{ x: 30, y: 4, state: 'green' }],
  points: [1, 2, 3, 4, 5, 6],
});

/** Returns a base message with `fn(msg)` applied. */
const make = (fn) => { const m = base(); fn(m); return m; };
const objWith = (fn) => make((m) => fn(m.objects[0]));

/** Deep-freeze (guards against mutation of the input), cycle-safe. */
function deepFreeze(v, seen = new Set()) {
  if (v === null || typeof v !== 'object' || seen.has(v) || ArrayBuffer.isView(v)) return v;
  seen.add(v);
  for (const k of Object.keys(v)) deepFreeze(v[k], seen);
  return Object.freeze(v);
}

/** All object/array nodes reachable from v. */
function refsOf(v, set = new Set()) {
  if (v === null || typeof v !== 'object' || set.has(v)) return set;
  set.add(v);
  if (!ArrayBuffer.isView(v)) for (const k of Object.keys(v)) refsOf(v[k], set);
  return set;
}

function ms(fn) { const t0 = performance.now(); const r = fn(); return { ms: performance.now() - t0, r }; }

// seeded PRNG (mulberry32)
function prng(seed) {
  let a = seed >>> 0;
  const next = () => {
    a = (a + 0x6D2B79F5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  const r = {
    next,
    int: (n) => Math.floor(next() * n),
    pick: (arr) => arr[Math.floor(next() * arr.length)],
    num: (lo, hi) => lo + next() * (hi - lo),
    chance: (p) => next() < p,
  };
  return r;
}

// ------------------------------------------------------------------------------------------------ baseline

test('a valid message comes out equal to the input values with a zero tally', () => {
  const input = base();
  const { msg, bad } = clean(input);
  assert.equal(bad.total, 0);
  assert.deepEqual(bad.kinds, {});
  assert.deepEqual(msg.ego, input.ego);
  assert.deepEqual(msg.objects, input.objects);
  assert.deepEqual(msg.lanes, input.lanes);
  assert.deepEqual(msg.path, input.path);
  assert.deepEqual(msg.lights, input.lights);
  assert.ok(msg.points instanceof Float32Array);
  assert.deepEqual(Array.from(msg.points), input.points);
});

test('values at the limits are kept exactly, not rounded or clamped', () => {
  const m = {
    ego: { speed: LIMITS.speed, steer: -3.14159265358979, length: LIMITS.egoLength[0], width: LIMITS.egoWidth[1] },
    objects: [{ id: 0, cls: 'bus', x: LIMITS.pos, y: -LIMITS.pos, yaw: -3.141592653589793, l: LIMITS.length, w: LIMITS.width, h: LIMITS.height, vx: LIMITS.vel, vy: -LIMITS.vel }],
    lanes: [[[LIMITS.pos, -LIMITS.pos], [0.123456789012345, 1e-9]]],
    path: [[LIMITS.pos, LIMITS.pos]],
    lights: [{ x: -LIMITS.pos, y: LIMITS.pos, state: 'red' }],
    points: [LIMITS.pos, -LIMITS.pos, 0],
  };
  const { msg, bad } = clean(m);
  assert.equal(bad.total, 0, JSON.stringify(bad));
  assert.deepEqual(msg.ego, m.ego);
  assert.deepEqual(msg.objects, m.objects);
  assert.deepEqual(msg.lanes[0].pts, m.lanes[0]);
  assert.deepEqual(msg.path, m.path);
  assert.deepEqual(msg.lights, m.lights);
  assert.deepEqual(Array.from(msg.points), m.points);
});

test('empty message {} gives an empty, safe scene with no tally', () => {
  const { msg, bad } = clean({});
  assert.equal(bad.total, 0);
  assert.deepEqual(msg.ego, { speed: 0, steer: 0 });
  assert.deepEqual([msg.objects, msg.lanes, msg.path, msg.lights], [[], [], [], []]);
  assert.equal(msg.points, null);
});

test('bridge-shaped message: lanes [] and path [] and zero-size objects are legitimate', () => {
  const m = {
    t: 12.345,
    ego: { speed: 13.4, steer: 0.0 },
    objects: [
      { id: 7, cls: 'car', x: 12.34, y: -1.5, yaw: 0.0, l: 0.0, w: 0.0, h: 0.0, vx: 0.0, vy: 0.0 },
      { id: 8, cls: 'pedestrian', x: 5.5, y: 3.21, yaw: -1.571, l: 0.6, w: 0.55, h: 1.75, vx: -0.4, vy: 1.2 },
    ],
    lanes: [],
    path: [],
    points: [1.25, -2.5, 0.31, 10.2, 3.3, 0.8],
  };
  const { msg, bad } = clean(m);
  assert.equal(bad.total, 0, JSON.stringify(bad));
  assert.equal(msg.objects.length, 2);
  assert.equal(msg.objects[0].l, undefined);   // 0 = unknown -> class default
  assert.equal(msg.objects[0].w, undefined);
  assert.equal(msg.objects[0].h, undefined);
  assert.deepEqual(msg.lanes, []);
  assert.deepEqual(msg.path, []);
  assert.deepEqual(msg.lights, []);
  assert.equal(msg.points.length, 6);
});

// ------------------------------------------------------------------------------------------------ 1. bad-input tables

test('ego.speed: unusable -> null + ego_speed; missing/null -> 0 with no tally', () => {
  const bads = [...BAD_NUM, 151, -151, 150.0001, 1e6, -1e6, Number.MAX_VALUE, -Number.MAX_VALUE];
  for (const v of bads) {
    const { msg, bad } = clean(make((m) => { m.ego.speed = v; }));
    assert.equal(msg.ego.speed, null, `speed ${String(v)}`);
    assert.deepEqual(bad.kinds, { ego_speed: 1 }, `speed ${String(v)}`);
  }
  for (const v of [150, -150, 0, -0, 1e-12, 33.3, -2]) {
    const { msg, bad } = clean(make((m) => { m.ego.speed = v; }));
    assert.equal(msg.ego.speed, v);
    assert.equal(bad.total, 0);
  }
  let r = clean(make((m) => { delete m.ego.speed; }));
  assert.equal(r.msg.ego.speed, 0); assert.equal(r.bad.total, 0);
  r = clean(make((m) => { m.ego.speed = null; }));
  assert.equal(r.msg.ego.speed, 0); assert.equal(r.bad.total, 0);
  r = clean(make((m) => { m.ego.speed = undefined; }));
  assert.equal(r.msg.ego.speed, 0); assert.equal(r.bad.total, 0);
  r = clean(make((m) => { m.ego = {}; }));
  assert.equal(r.msg.ego.speed, 0); assert.equal(r.bad.total, 0);
});

test('ego.speed pins: "5" -> null (ego_speed), 151 -> null, -150 -> -150', () => {
  assert.equal(clean({ ego: { speed: '5' } }).msg.ego.speed, null);
  assert.deepEqual(kinds(clean({ ego: { speed: '5' } })), { ego_speed: 1 });
  assert.equal(clean({ ego: { speed: 151 } }).msg.ego.speed, null);
  assert.equal(clean({ ego: { speed: -150 } }).msg.ego.speed, -150);
});

test('ego.steer: unusable -> 0 + ego_field; missing/null -> 0 silently', () => {
  for (const v of BAD_NUM) {
    const { msg, bad } = clean(make((m) => { m.ego.steer = v; }));
    assert.equal(msg.ego.steer, 0, `steer ${String(v)}`);
    assert.deepEqual(bad.kinds, { ego_field: 1 }, `steer ${String(v)}`);
  }
  for (const v of [null, undefined]) {
    const { msg, bad } = clean(make((m) => { m.ego.steer = v; }));
    assert.equal(msg.ego.steer, 0); assert.equal(bad.total, 0);
  }
  assert.equal(clean({ ego: { steer: -0.5 } }).msg.ego.steer, -0.5);
});

test('ego.length / ego.width: out of range or unusable -> field dropped + ego_field; missing/null -> absent silently', () => {
  for (const [key, [lo, hi]] of [['length', LIMITS.egoLength], ['width', LIMITS.egoWidth]]) {
    for (const v of [...BAD_NUM, 0, -0, -1, lo - 1e-6, hi + 1e-6, 1e6, Number.MAX_VALUE]) {
      const { msg, bad } = clean(make((m) => { m.ego[key] = v; }));
      assert.ok(!(key in msg.ego), `${key}=${String(v)} should be dropped`);
      assert.deepEqual(bad.kinds, { ego_field: 1 }, `${key}=${String(v)}`);
    }
    for (const v of [lo, hi, (lo + hi) / 2]) {
      const { msg, bad } = clean(make((m) => { m.ego[key] = v; }));
      assert.equal(msg.ego[key], v); assert.equal(bad.total, 0);
    }
    for (const setNull of [true, false]) {
      const { msg, bad } = clean(make((m) => { if (setNull) m.ego[key] = null; else delete m.ego[key]; }));
      assert.ok(!(key in msg.ego)); assert.equal(bad.total, 0);
    }
  }
});

test('ego that is not an object -> ego tally, defaults; null/missing ego -> defaults silently', () => {
  for (const v of [5, 'x', true, [], [1, 2], NaN, Infinity]) {
    const { msg, bad } = clean({ ego: v });
    assert.deepEqual(msg.ego, { speed: 0, steer: 0 }, String(v));
    assert.deepEqual(bad.kinds, { ego: 1 }, String(v));
  }
  for (const v of [null, undefined]) {
    const { msg, bad } = clean({ ego: v });
    assert.deepEqual(msg.ego, { speed: 0, steer: 0 }); assert.equal(bad.total, 0);
  }
});

test('object id: bad -> object dropped + object_id, neighbours survive', () => {
  const longId = 'x'.repeat(LIMITS.idLength + 1);
  for (const v of [...BAD_NUM.filter((x) => typeof x !== 'string' || x === ''), longId, null, undefined]) {
    const m = make((mm) => { mm.objects[0].id = v; });
    const { msg, bad } = clean(m);
    assert.deepEqual(msg.objects.map((o) => o.id), ['two'], `id ${String(v)}`);
    assert.deepEqual(bad.kinds, { object_id: 1 }, `id ${String(v)}`);
  }
  // key missing entirely
  const m = make((mm) => { delete mm.objects[0].id; });
  assert.deepEqual(kinds(clean(m)), { object_id: 1 });
  // valid ids
  for (const v of [0, -3, 1.5, 7, 'abc', 'NaN', '5', 'x'.repeat(LIMITS.idLength), ' ']) {
    const { msg, bad } = clean(make((mm) => { mm.objects[0].id = v; }));
    assert.equal(msg.objects[0].id, v); assert.equal(bad.total, 0, `id ${String(v)}`);
  }
});

test('object x / y: bad or outside +-LIMITS.pos -> object dropped + object_pose', () => {
  for (const key of ['x', 'y']) {
    const bads = [...BAD_NUM, null, undefined, LIMITS.pos + 1e-6, -LIMITS.pos - 1e-6, 1e4, -1e300, Number.MAX_VALUE];
    for (const v of bads) {
      const { msg, bad } = clean(make((m) => { m.objects[0][key] = v; }));
      assert.deepEqual(msg.objects.map((o) => o.id), ['two'], `${key}=${String(v)}`);
      assert.deepEqual(bad.kinds, { object_pose: 1 }, `${key}=${String(v)}`);
    }
    for (const v of [LIMITS.pos, -LIMITS.pos, 0, -0, 999.999]) {
      const { msg, bad } = clean(make((m) => { m.objects[0][key] = v; }));
      assert.equal(msg.objects[0][key], v); assert.equal(bad.total, 0);
    }
  }
});

test('object yaw: unusable -> yaw absent + object_field (object kept); null/missing silent', () => {
  for (const v of BAD_NUM) {
    const { msg, bad } = clean(objWith((o) => { o.yaw = v; }));
    assert.equal(msg.objects.length, 2, `yaw ${String(v)}`);
    assert.equal(msg.objects[0].yaw, undefined);
    assert.deepEqual(bad.kinds, { object_field: 1 }, `yaw ${String(v)}`);
  }
  for (const v of [null, undefined]) {
    const { msg, bad } = clean(objWith((o) => { o.yaw = v; }));
    assert.equal(msg.objects[0].yaw, undefined); assert.equal(bad.total, 0);
  }
  assert.equal(clean(objWith((o) => { o.yaw = -3.2; })).msg.objects[0].yaw, -3.2);
});

test('object l / w / h: bad, negative, under minDim or over the cap -> undefined + object_field; 0 / null / missing -> undefined silently', () => {
  for (const [key, max] of [['l', LIMITS.length], ['w', LIMITS.width], ['h', LIMITS.height]]) {
    for (const v of [...BAD_NUM, -1, -1e-9, -1e300, max + 1e-6, max * 2, 1e9, Number.MAX_VALUE, 1e-300, 1e-9, 1e-6, 0.0099, LIMITS.minDim / 2, Number.MIN_VALUE]) {
      const { msg, bad } = clean(objWith((o) => { o[key] = v; }));
      assert.equal(msg.objects.length, 2, `${key}=${String(v)} must not drop the object`);
      assert.equal(msg.objects[0][key], undefined, `${key}=${String(v)}`);
      assert.deepEqual(bad.kinds, { object_field: 1 }, `${key}=${String(v)}`);
    }
    // legitimate "unknown"
    for (const v of [0, -0, 0.0, null, undefined]) {
      const { msg, bad } = clean(objWith((o) => { o[key] = v; }));
      assert.equal(msg.objects[0][key], undefined, `${key}=${String(v)}`);
      assert.equal(bad.total, 0, `${key}=${String(v)} is legitimate and must not be tallied`);
    }
    // key absent
    const r = clean(objWith((o) => { delete o[key]; }));
    assert.equal(r.msg.objects[0][key], undefined); assert.equal(r.bad.total, 0);
    // valid, incl. the cap itself and the smallest accepted size (LIMITS.minDim)
    for (const v of [max, LIMITS.minDim, 0.0100001, 0.5, max / 2]) {
      const { msg, bad } = clean(objWith((o) => { o[key] = v; }));
      assert.equal(msg.objects[0][key], v); assert.equal(bad.total, 0);
    }
  }
});

test('object vx / vy: unusable -> 0 + object_field; null/missing -> 0 silently; +-200 kept', () => {
  for (const key of ['vx', 'vy']) {
    for (const v of [...BAD_NUM, LIMITS.vel + 1e-6, -LIMITS.vel - 1e-6, 1e5, -1e300, Number.MAX_VALUE]) {
      const { msg, bad } = clean(objWith((o) => { o[key] = v; }));
      assert.equal(msg.objects.length, 2);
      assert.equal(msg.objects[0][key], 0, `${key}=${String(v)}`);
      assert.deepEqual(bad.kinds, { object_field: 1 }, `${key}=${String(v)}`);
    }
    for (const v of [null, undefined]) {
      const { msg, bad } = clean(objWith((o) => { o[key] = v; }));
      assert.equal(msg.objects[0][key], 0); assert.equal(bad.total, 0);
    }
    for (const v of [LIMITS.vel, -LIMITS.vel, 0, -0.25]) {
      const { msg, bad } = clean(objWith((o) => { o[key] = v; }));
      assert.equal(msg.objects[0][key], v); assert.equal(bad.total, 0);
    }
  }
});

test('object cls: non-strings become "unknown" without dropping the object', () => {
  for (const v of [5, null, undefined, {}, [], true, NaN]) {
    const { msg } = clean(objWith((o) => { o.cls = v; }));
    assert.equal(msg.objects.length, 2);
    assert.equal(msg.objects[0].cls, 'unknown');
  }
  assert.equal(clean(objWith((o) => { o.cls = 'bicycle'; })).msg.objects[0].cls, 'bicycle');
  assert.equal(clean(objWith((o) => { o.cls = 'Infinity'; })).msg.objects[0].cls, 'Infinity');
});

test('several bad fields in one object are all counted; the object is dropped only for id / pose', () => {
  const { msg, bad } = clean(objWith((o) => { o.yaw = 'a'; o.l = -1; o.w = INF; o.h = 'x'; o.vx = NaN; o.vy = 1e9; }));
  assert.equal(msg.objects.length, 2);
  assert.deepEqual(bad.kinds, { object_field: 6 });
});

test('objects container: non-array -> "objects"; null/missing silent; bad entries -> "object" each', () => {
  for (const v of [{}, 'x', 5, true, NaN, Infinity, { 0: { id: 1, x: 0, y: 0 }, length: 1 }]) {
    const { msg, bad } = clean({ objects: v });
    assert.deepEqual(msg.objects, [], String(v));
    assert.deepEqual(bad.kinds, { objects: 1 }, String(v));
  }
  for (const v of [null, undefined]) assert.equal(clean({ objects: v }).bad.total, 0);
  const { msg, bad } = clean({ objects: [null, 5, [], 'x', true, undefined, { id: 1, x: 1, y: 1 }, NaN] });
  assert.equal(msg.objects.length, 1);
  assert.deepEqual(bad.kinds, { object: 7 });
});

test('objects: exactly LIMITS.objects kept when more arrive, the rest is counted', () => {
  const list = Array.from({ length: LIMITS.objects + 50 }, (_, i) => ({ id: i, cls: 'car', x: i, y: 0 }));
  const { msg, bad } = clean({ objects: list });
  assert.equal(msg.objects.length, LIMITS.objects);
  assert.deepEqual(msg.objects.map((o) => o.id), list.slice(0, LIMITS.objects).map((o) => o.id), 'the first ones win, in order');
  assert.ok((bad.kinds.object_too_many || 0) >= 1, 'overflow is tallied');
  assert.equal(bad.total, bad.kinds.object_too_many);
  // exactly the limit: nothing to complain about
  const exact = clean({ objects: list.slice(0, LIMITS.objects) });
  assert.equal(exact.msg.objects.length, LIMITS.objects); assert.equal(exact.bad.total, 0);
});

test('duplicate ids: first wins, later ones dropped and counted; string "1" and number 1 are different ids', () => {
  const { msg, bad } = clean({ objects: [
    { id: 1, cls: 'car', x: 1, y: 0 }, { id: 1, cls: 'bus', x: 2, y: 0 }, { id: 'a', cls: 'car', x: 3, y: 0 },
    { id: 'a', cls: 'suv', x: 4, y: 0 }, { id: '1', cls: 'truck', x: 5, y: 0 }, { id: 1, x: 6, y: 0 },
  ] });
  assert.deepEqual(msg.objects.map((o) => [o.id, o.cls, o.x]), [[1, 'car', 1], ['a', 'car', 3], ['1', 'truck', 5]]);
  assert.deepEqual(bad.kinds, { object_duplicate: 3 });
});

test('a duplicate id with an invalid pose does not block a later valid object with that id', () => {
  const { msg, bad } = clean({ objects: [{ id: 5, x: NaN, y: 0 }, { id: 5, x: 1, y: 1 }] });
  assert.deepEqual(msg.objects.map((o) => o.x), [1]);
  assert.deepEqual(bad.kinds, { object_pose: 1 });
});

test('lanes container: non-array -> "lanes"; bad lane entries -> "lane" each', () => {
  for (const v of [{}, 'x', 5, true, NaN, { pts: [[0, 0], [1, 1]] }]) {
    const { msg, bad } = clean({ lanes: v });
    assert.deepEqual(msg.lanes, []); assert.deepEqual(bad.kinds, { lanes: 1 }, String(v));
  }
  for (const v of [null, undefined, []]) assert.equal(clean({ lanes: v }).bad.total, 0);
  for (const v of [5, 'x', null, undefined, true, {}, { pts: 5 }, { pts: null, points: 'x' }, { type: 'solid' }, NaN]) {
    const { msg, bad } = clean({ lanes: [v] });
    assert.deepEqual(msg.lanes, [], String(v)); assert.deepEqual(bad.kinds, { lane: 1 }, JSON.stringify(v));
  }
});

test('lane point forms: bare array, {pts}, {points}, with type solid / dashed / other', () => {
  const pts = [[0, 0], [1, 1], [2, 0]];
  const { msg, bad } = clean({ lanes: [pts, { type: 'dashed', pts }, { points: pts }, { type: 'dashed', points: pts }, { type: 'weird', pts }, { type: 5, pts }, { pts }] });
  assert.equal(bad.total, 0);
  assert.deepEqual(msg.lanes.map((l) => l.type), ['solid', 'dashed', 'solid', 'dashed', 'solid', 'solid', 'solid']);
  for (const l of msg.lanes) assert.deepEqual(l.pts, pts);
  // pts wins over points when both are arrays
  const both = clean({ lanes: [{ pts: [[0, 0], [1, 1]], points: [[5, 5], [6, 6]] }] });
  assert.deepEqual(both.msg.lanes[0].pts, [[0, 0], [1, 1]]);
});

test('lane points: each bad point -> lane_point, splits the strip, nothing joins across the gap', () => {
  const badPoints = [[1], [], null, undefined, 5, 'ab', {}, { x: 1, y: 2 }, [NaN, 0], [0, NaN], [Infinity, 0], [0, -Infinity], [INF, 0], [0, NINF],
    ['1', '2'], [1001, 0], [0, -1001], [null, 0], [0, null], [true, true], [[1], [2]], [undefined, 1], [1e300, 1e300], true];
  for (const bp of badPoints) {
    const good = (x) => [x, 0];
    const lane = [good(0), good(1), bp, good(3), good(4)];
    const { msg, bad } = clean({ lanes: [lane] });
    assert.deepEqual(bad.kinds, { lane_point: 1 }, JSON.stringify(bp));
    assert.deepEqual(msg.lanes.map((l) => l.pts), [[[0, 0], [1, 0]], [[3, 0], [4, 0]]], `two strips for ${JSON.stringify(bp)}`);
    for (const l of msg.lanes) {
      const xs = l.pts.map((p) => p[0]);
      assert.ok(!(xs.includes(1) && xs.includes(3)), 'no strip crosses the gap');
    }
  }
});

test('lane strips: lone points vanish, bad first/last points do not matter, adjacent bad points are each counted', () => {
  let r = clean({ lanes: [[null, [0, 0], [1, 0], [2, 0], null]] });
  assert.deepEqual(r.msg.lanes.map((l) => l.pts.length), [3]); assert.deepEqual(kinds(r), { lane_point: 2 });
  r = clean({ lanes: [[[0, 0], null, [1, 0], null, [2, 0]]] });          // every piece is a single point
  assert.deepEqual(r.msg.lanes, []); assert.deepEqual(kinds(r), { lane_point: 2 });
  r = clean({ lanes: [[[0, 0], [1, 0], null, null, null, [5, 0], [6, 0]]] });
  assert.equal(r.msg.lanes.length, 2); assert.deepEqual(kinds(r), { lane_point: 3 });
  r = clean({ lanes: [[[0, 0]]] });                                       // a single valid point draws nothing, and is not "bad"
  assert.deepEqual(r.msg.lanes, []); assert.equal(r.bad.total, 0);
  r = clean({ lanes: [{ type: 'dashed', pts: [[0, 0], [1, 1], [NaN, 0], [3, 3], [4, 4]] }] });
  assert.deepEqual(r.msg.lanes.map((l) => l.type), ['dashed', 'dashed']);          // type survives the split
});

test('lane points: [x, y, z] extra element is ignored; boundary values accepted', () => {
  const r = clean({ lanes: [[[1, 2, 3], [LIMITS.pos, -LIMITS.pos, 9]]] });
  assert.deepEqual(r.msg.lanes[0].pts, [[1, 2], [LIMITS.pos, -LIMITS.pos]]); assert.equal(r.bad.total, 0);
});

test('lane limits: LIMITS.lanes lanes kept, LIMITS.lanePoints points per lane, LIMITS.laneTotal overall', () => {
  const lane = (n, x0 = 0) => Array.from({ length: n }, (_, i) => [x0 + i * 0.1, 0]);
  let r = clean({ lanes: Array.from({ length: LIMITS.lanes + 10 }, () => lane(3)) });
  assert.equal(r.msg.lanes.length, LIMITS.lanes); assert.ok(kinds(r).lane_too_many >= 1);
  r = clean({ lanes: [lane(LIMITS.lanePoints + 500)] });
  assert.equal(r.msg.lanes.length, 1); assert.equal(r.msg.lanes[0].pts.length, LIMITS.lanePoints); assert.ok(kinds(r).lane_too_long >= 1);
  r = clean({ lanes: Array.from({ length: LIMITS.lanes }, () => lane(LIMITS.lanePoints)) });
  const total = r.msg.lanes.reduce((s, l) => s + l.pts.length, 0);
  assert.ok(total <= LIMITS.laneTotal, `total ${total}`); assert.ok(kinds(r).lane_too_long >= 1);
  // exactly at the per-lane limit: untouched
  r = clean({ lanes: [lane(LIMITS.lanePoints)] });
  assert.equal(r.msg.lanes[0].pts.length, LIMITS.lanePoints); assert.equal(r.bad.total, 0);
});

test('path: non-array -> "path"; the path STOPS at the first bad point + path_point once; cap applies', () => {
  for (const v of [{}, 'x', 5, true, NaN]) {
    const { msg, bad } = clean({ path: v }); assert.deepEqual(msg.path, []); assert.deepEqual(bad.kinds, { path: 1 });
  }
  for (const v of [null, undefined, []]) { const r = clean({ path: v }); assert.deepEqual(r.msg.path, []); assert.equal(r.bad.total, 0); }
  const badPoints = [[1], [], null, 5, 'ab', {}, [NaN, 0], [0, NaN], [Infinity, 0], [0, -Infinity], [INF, 0], ['1', '2'], [1001, 0], [0, -1001], [null, 0], [[1], [2]], [true, true]];
  for (const bp of badPoints) {
    const { msg, bad } = clean({ path: [[0, 0], [5, 5], bp, [1, 1], [2, 2], bp, [3, 3]] });
    assert.deepEqual(msg.path, [[0, 0], [5, 5]], JSON.stringify(bp));   // nothing after the bad point, so no shortcut across the gap
    assert.deepEqual(bad.kinds, { path_point: 1 }, 'tallied once, not per later bad point');
  }
  const long = Array.from({ length: LIMITS.pathPoints + 100 }, (_, i) => [i * 0.1, 0]);
  const r = clean({ path: long });
  assert.equal(r.msg.path.length, LIMITS.pathPoints); assert.deepEqual(kinds(r), { path_too_long: 1 });
  const exact = clean({ path: long.slice(0, LIMITS.pathPoints) });
  assert.equal(exact.msg.path.length, LIMITS.pathPoints); assert.equal(exact.bad.total, 0);
});

test('lights: bad entries -> "light"; unknown state -> "off" silently; non-array -> "lights"; cap', () => {
  for (const v of [{}, 'x', 5, true]) { const r = clean({ lights: v }); assert.deepEqual(r.msg.lights, []); assert.deepEqual(kinds(r), { lights: 1 }); }
  for (const v of [null, undefined, []]) assert.equal(clean({ lights: v }).bad.total, 0);
  for (const v of [null, 5, 'x', [], [1, 2], true, { y: 1 }, { x: 1 }, { x: NaN, y: 1 }, { x: 1, y: Infinity }, { x: INF, y: 1 }, { x: 1, y: NINF },
    { x: '1', y: 1 }, { x: 1001, y: 0 }, { x: 0, y: -1001 }, { x: null, y: 0 }]) {
    const r = clean({ lights: [v, { x: 1, y: 2, state: 'red' }] });
    assert.deepEqual(r.msg.lights, [{ x: 1, y: 2, state: 'red' }], JSON.stringify(v)); assert.deepEqual(kinds(r), { light: 1 });
  }
  for (const s of [undefined, null, 5, 'blue', 'RED', '', {}, [], NaN]) {
    const r = clean({ lights: [{ x: 1, y: 2, state: s }] });
    assert.equal(r.msg.lights[0].state, 'off', String(s)); assert.equal(r.bad.total, 0);
  }
  for (const s of ['red', 'yellow', 'green']) assert.equal(clean({ lights: [{ x: 0, y: 0, state: s }] }).msg.lights[0].state, s);
  const r = clean({ lights: Array.from({ length: LIMITS.lights + 5 }, (_, i) => ({ x: i, y: 0, state: 'green' })) });
  assert.equal(r.msg.lights.length, LIMITS.lights); assert.ok(kinds(r).light_too_many >= 1);
});

test('points: absent/null -> null; [] -> empty Float32Array; non-array -> "points" + null', () => {
  for (const m of [{}, { points: null }, { points: undefined }]) { const r = clean(m); assert.equal(r.msg.points, null); assert.equal(r.bad.total, 0); }
  const e = clean({ points: [] });
  assert.ok(e.msg.points instanceof Float32Array); assert.equal(e.msg.points.length, 0); assert.equal(e.bad.total, 0);
  for (const v of ['abc', 5, {}, true, NaN, { length: 3, 0: 1, 1: 2, 2: 3 }, new Float32Array(3), 'x'.repeat(30)]) {
    const r = clean({ points: v }); assert.equal(r.msg.points, null, String(v)); assert.deepEqual(kinds(r), { points: 1 }, String(v));
  }
});

test('points: length not a multiple of 3 -> points_length, whole triples kept', () => {
  for (const extra of [1, 2]) {
    const flat = [1, 2, 3, 4, 5, 6, ...Array(extra).fill(9)];
    const r = clean({ points: flat });
    assert.deepEqual(Array.from(r.msg.points), [1, 2, 3, 4, 5, 6]); assert.deepEqual(kinds(r), { points_length: 1 });
  }
  const four = clean({ points: [1, 2, 3, 4] });
  assert.deepEqual(Array.from(four.msg.points), [1, 2, 3]); assert.deepEqual(kinds(four), { points_length: 1 });
  for (const n of [1, 2]) { const r = clean({ points: Array(n).fill(1) }); assert.equal(r.msg.points.length, 0); assert.deepEqual(kinds(r), { points_length: 1 }); }
});

test('points: invalid triples removed (the whole triple) and counted', () => {
  const badVals = [NaN, Infinity, -Infinity, INF, NINF, '1', null, undefined, true, {}, [], 1001, -1001, 1e300];
  for (const bv of badVals) for (const slot of [0, 1, 2]) {
    const t = [1, 2, 3]; t[slot] = bv;
    const flat = [10, 11, 12, ...t, 20, 21, 22];
    const r = clean({ points: flat });
    assert.deepEqual(Array.from(r.msg.points), [10, 11, 12, 20, 21, 22], `slot ${slot} = ${String(bv)}`);
    assert.deepEqual(kinds(r), { points_point: 1 });
  }
  const many = clean({ points: [NaN, 0, 0, 1, 1, 1, 0, INF, 0, 2, 2, 2, 0, 0, NINF] });
  assert.deepEqual(Array.from(many.msg.points), [1, 1, 1, 2, 2, 2]); assert.deepEqual(kinds(many), { points_point: 3 });
});

test('points: capped at opts.maxPoints (default 30000), the overflow is dropped SILENTLY', () => {
  const n = 1000;
  const flat = Array.from({ length: n * 3 }, (_, i) => (i % 100) * 0.5);
  let r = clean({ points: flat }, { maxPoints: 100 });
  assert.equal(r.msg.points.length, 300); assert.deepEqual(Array.from(r.msg.points), flat.slice(0, 300).map(Math.fround)); assert.equal(r.bad.total, 0);
  r = clean({ points: flat }, { maxPoints: 1000 });
  assert.equal(r.msg.points.length, 3000); assert.equal(r.bad.total, 0);
  r = clean({ points: flat }, { maxPoints: 999 });
  assert.equal(r.msg.points.length, 2997); assert.equal(r.bad.total, 0);
  r = clean({ points: flat }, { maxPoints: 1 });
  assert.equal(r.msg.points.length, 3); assert.equal(r.bad.total, 0);
  const big = Array.from({ length: (MAXP + 5) * 3 }, () => 1);
  r = clean({ points: big });
  assert.equal(r.msg.points.length, MAXP * 3); assert.equal(r.bad.total, 0);
  // invalid points that come before the cap do not use up the allowance
  const mixed = [];
  for (let i = 0; i < 20; i++) mixed.push(i % 2 ? NaN : 1, 1, 1);
  r = clean({ points: mixed }, { maxPoints: 10 });
  assert.equal(r.msg.points.length, 30); assert.equal(kinds(r).points_point, 9); assert.equal(kinds(r).points_too_many, undefined);   // scanning ends at the 10th good triple (9 bad ones before it)
});

test('points hold float32-rounded values only (documented Float32Array); values are otherwise unaltered', () => {
  const vals = [0.1, -0.2, 123.456, 999.999, -999.999, 1e-7];
  const r = clean({ points: [...vals, 1, 2, 3] });
  assert.deepEqual(Array.from(r.msg.points), [...vals, 1, 2, 3].map(Math.fround));
});

test('message that is not a plain object -> msg null + "message" tally, no throw', () => {
  for (const v of [null, undefined, [], [1, 2], 5, 'x', '', true, false, NaN, Infinity, () => 1, Symbol('s'), 10n]) {
    const r = cleanMessage(v);
    assert.equal(r.msg, null); assert.deepEqual(r.bad.kinds, { message: 1 }); assert.equal(r.bad.total, 1);
  }
});

// ------------------------------------------------------------------------------------------------ 2. nasty messages + fuzz

test('hand-made nasty messages never throw and always satisfy the invariants', () => {
  const nasty = [
    null, [], 5, 'x', {}, true, [[]], 'NaN',
    { objects: {} }, { objects: [] }, { objects: [null, 5, [], 'x'] }, { objects: [{}] }, { objects: [{ id: 1 }] }, { objects: [[{ id: 1, x: 0, y: 0 }]] },
    { objects: [{ id: 1, x: 0, y: 0, l: [], w: {}, h: 'x', vx: [], vy: {} }] },
    { objects: [{ id: [1], x: 0, y: 0 }, { id: { a: 1 }, x: 0, y: 0 }] },
    { objects: [{ id: 'nonfinite', x: 'nonfinite', y: 0 }] },
    { objects: { length: 2, 0: {}, 1: {} } },
    { lanes: [[[1]], [[1, 2, 3]], 'x', { pts: 5 }] },
    { lanes: [[[]], [[], []], [[null, null]], [[[]]], [{}], [[0, 0], [0, 0]]] },
    { lanes: [{ pts: [[0, 0], [1, 1]], type: { toString: 'x' } }] },
    { lanes: [[['nonfinite', 0], [0, 'nonfinite']]] },
    { lanes: [[[INF, 0], [0, INF], [NINF, NINF]]] },
    { lanes: { 0: [[0, 0]], length: 1 } },
    { path: [['nonfinite', 'nonfinite'], null] }, { path: [[0, 0, 0, 0], [[1], [2]]] }, { path: 'abc' }, { path: [[], [[]], [null]] },
    { lights: [null, [], { x: [], y: [] }, 'x'] }, { lights: { x: 1, y: 1 } },
    { points: 'abc' }, { points: [1, 2, 3, 4] }, { points: [1] }, { points: [null, null, null] }, { points: [[1, 2, 3]] },
    { points: ['1', '2', '3'] }, { points: { 0: 1, length: 3 } }, { points: [NaN, NaN, NaN, NaN] }, { points: new Array(7) },
    { ego: { speed: 'fast', steer: [], length: {}, width: null } }, { ego: [] }, { ego: [{ speed: 5 }] }, { ego: 'x' },
    { ego: { speed: { valueOf: () => 5 } } }, { ego: { speed: new Number(5) } },
    { __proto__: { objects: [{ id: 1, x: 1, y: 1 }] } },
    { constructor: 5, hasOwnProperty: 5, toString: 5, objects: [{ id: 1, x: 1, y: 1, constructor: 1, __proto__: null }] },
    JSON.parse('{"__proto__": {"objects": 5}, "objects": [{"id": 1, "x": 0, "y": 0}]}'),
    { objects: Array(50).fill({ id: 1, x: 0, y: 0 }) },
    { lanes: Array(100).fill([[0, 0], [1, 1]]) },
    { lights: Array(100).fill({ x: 0, y: 0 }) },
    { t: NaN, junk: { a: [NaN] }, objects: [], extra: 1 },
  ];
  // sparse arrays and arrays with holes
  nasty.push({ objects: [, , { id: 1, x: 0, y: 0 }], lanes: [, [[0, 0], , [1, 1]]], path: [, [0, 0]], lights: [, { x: 0, y: 0 }], points: [1, , 3] });
  // a getter that throws is out of scope (JSON.parse cannot make one); a plain accessor that returns junk is fine
  nasty.push({ get objects() { return [{ id: 1, x: NaN, y: 0 }]; } });
  for (const raw of nasty) {
    assert.doesNotThrow(() => clean(raw), `message ${(() => { try { return JSON.stringify(raw); } catch { return String(raw); } })()}`);
  }
});

test('hand-made nasty messages: spot checks of what survives', () => {
  let r = clean({ objects: [{ id: 'nonfinite', x: 1, y: 1 }] });
  assert.equal(r.msg.objects.length, 1);   // a plain string id; the text marker itself is just a string
  r = clean({ lanes: [[[1]], [[1, 2, 3]], 'x', { pts: 5 }] });
  assert.deepEqual(r.msg.lanes, []); assert.deepEqual(kinds(r), { lane_point: 1, lane: 2 });   // [[1]] one bad point, "x" and {pts:5} bad lanes; [[1,2,3]] is one lone good point
  r = clean({ path: [['nonfinite', 'nonfinite'], null] });
  assert.deepEqual(r.msg.path, []); assert.deepEqual(kinds(r), { path_point: 1 });   // the path stops at its first bad point
  r = clean({ points: [1, 2, 3, 4] });
  assert.deepEqual(Array.from(r.msg.points), [1, 2, 3]);
  r = clean(JSON.parse('{"__proto__": {"objects": 5}, "objects": [{"id": 1, "x": 0, "y": 0}]}'));
  assert.equal(r.msg.objects.length, 1);
  assert.equal(Object.prototype.objects, undefined, 'no prototype pollution');
  assert.equal({}.id, undefined);
});

const NAN_MARK = '__NAN__', INF_MARK = '__INF__', NINF_MARK = '__NINF__';

function validMessage(rng) {
  const objects = [];
  const n = rng.int(12);
  for (let i = 0; i < n; i++) {
    objects.push({ id: rng.chance(0.3) ? `t${i}` : i + 1, cls: rng.pick(['car', 'truck', 'bus', 'pedestrian', 'bicycle', 'suv']),
      x: rng.num(-100, 150), y: rng.num(-15, 15), yaw: rng.num(-3.14, 3.14),
      l: rng.chance(0.3) ? 0 : rng.num(0.5, 12), w: rng.chance(0.3) ? 0 : rng.num(0.4, 3), h: rng.chance(0.3) ? 0 : rng.num(0.5, 4),
      vx: rng.num(-20, 20), vy: rng.num(-3, 3) });
  }
  const lanes = [];
  for (let i = rng.int(5); i > 0; i--) {
    const pts = []; for (let k = rng.int(30); k > 0; k--) pts.push([k * 3 - 15, rng.num(-6, 6)]);
    lanes.push(rng.chance(0.5) ? { type: rng.pick(['solid', 'dashed']), pts } : rng.chance(0.5) ? pts : { points: pts });
  }
  const path = []; for (let k = rng.int(30); k > 0; k--) path.push([k * 3, rng.num(-2, 2)]);
  const lights = []; for (let k = rng.int(3); k > 0; k--) lights.push({ x: rng.num(10, 90), y: rng.num(-6, 6), state: rng.pick(['red', 'yellow', 'green']) });
  const points = []; for (let k = rng.int(60); k > 0; k--) points.push(rng.num(-40, 40), rng.num(-20, 20), rng.num(0, 3));
  return { t: rng.num(0, 1000), ego: { speed: rng.num(0, 40), steer: rng.num(-0.5, 0.5), length: 4.7, width: 1.95 }, objects, lanes, path, lights, points };
}

function junk(rng, depth = 0) {
  const k = depth >= 3 ? rng.int(17) : rng.int(26);   // deep down: scalars only, so the junk stays finite in size
  switch (k) {
    case 0: return NaN;
    case 1: return Infinity;
    case 2: return -Infinity;
    case 3: return INF;
    case 4: return NINF;
    case 5: return null;
    case 6: return undefined;
    case 7: return true;
    case 8: return false;
    case 9: return 'abc';
    case 10: return '';
    case 11: return '5';
    case 12: return rng.pick([NAN_MARK, INF_MARK, NINF_MARK, NONFINITE_MARK, 'nonfinite']);
    case 13: return {};
    case 14: return [];
    case 15: return rng.num(-1e6, 1e6);
    case 16: return rng.pick([1e300, -1e300, Number.MAX_VALUE, 1001, -1001, 1000, -1000, 1000.0001, 151, -151, 201, 61, 31, 16, -1, 0, -0, 1e-300, 0.0099, 0.01]);
    case 17: return [junk(rng, depth + 1), junk(rng, depth + 1)];
    case 18: return { id: junk(rng, depth + 1), x: junk(rng, depth + 1) };
    case 19: return [[junk(rng, depth + 1)]];
    case 20: return Array.from({ length: rng.pick([3, 4, 7, 100, 3001]) }, () => (rng.chance(0.5) ? rng.num(-1500, 1500) : junk(rng, 9)));
    case 21: return 'x'.repeat(rng.pick([1, 127, 128, 129, 1000]));
    case 22: return rng.int(1000);
    case 23: return rng.pick(['red', 'green', 'yellow', 'dashed', 'solid', 'car']);
    case 24: return [rng.num(-1200, 1200), rng.num(-1200, 1200)];
    default: return { pts: [[0, 0], [1, 1], junk(rng, 9)] };
  }
}

/** Nodes (parent, key) reachable up to a depth, so a mutation can land anywhere in the message. */
function slots(root) {
  const out = [];
  const walk = (node, depth) => {
    if (node === null || typeof node !== 'object' || depth > 5) return;
    for (const k of Object.keys(node)) { out.push([node, k]); walk(node[k], depth + 1); }
  };
  walk(root, 0);
  return out;
}

function mutate(msg, rng) {
  const steps = 1 + rng.int(5);
  for (let s = 0; s < steps; s++) {
    const all = slots(msg);
    if (!all.length) break;
    const [node, key] = rng.pick(all);
    const kind = rng.int(8);
    if (kind <= 2) node[key] = junk(rng);
    else if (kind === 3) { if (Array.isArray(node)) node.splice(Number(key), 1); else delete node[key]; }
    else if (kind === 4) node[key] = [node[key]];                                        // wrong nesting
    else if (kind === 5) { if (Array.isArray(msg.objects) && msg.objects.length >= 2 && msg.objects.every((o) => o && typeof o === 'object')) msg.objects[rng.int(msg.objects.length)].id = msg.objects[0].id; }   // duplicate ids
    else if (kind === 6) { const f = rng.pick(['objects', 'lanes', 'path', 'lights']); msg[f] = Array.from({ length: rng.pick([300, 3000, 6000]) }, (_, i) => (f === 'objects' ? { id: i, x: i % 900, y: 0 } : f === 'lights' ? { x: i % 900, y: 0 } : [i % 900, 0])); }
    else if (kind === 7 && rng.chance(0.3)) msg.lanes = Array.from({ length: rng.pick([3, 70]) }, () => Array.from({ length: rng.pick([40, 200]) }, (_, i) => (i % 3 === 2 ? [1e9, 0] : [i % 90, 0])));   // fragmented lanes
    else { const f = rng.pick(['ego', 'objects', 'lanes', 'path', 'lights', 'points']); if (rng.chance(0.5)) msg[f] = junk(rng); else delete msg[f]; }
  }
  if (rng.chance(0.05)) return junk(rng);   // sometimes the whole message
  return msg;
}

/** JSON text for a mutated message where the marker strings become real NaN / Infinity / -Infinity. */
function toFeedText(msg) {
  const text = JSON.stringify(msg);
  if (text === undefined) return 'null';
  return text.split(`"${NAN_MARK}"`).join('NaN').split(`"${INF_MARK}"`).join('Infinity').split(`"${NINF_MARK}"`).join('-Infinity');
}

test('fuzz: 4000 seeded mutations of valid messages (raw and through parseFeed) always satisfy the invariants', () => {
  const rng = prng(20240229);
  let repairedSeen = 0, nullSeen = 0, tallied = 0;
  for (let i = 0; i < 4000; i++) {
    const msg = mutate(validMessage(rng), rng);
    // raw path
    const frozen = deepFreeze(msg);
    const inputRefs = refsOf(frozen);
    let res;
    try { res = clean(frozen); } catch (err) { err.message = `iteration ${i} raw: ${err.message}`; throw err; }
    if (res.msg === null) nullSeen++;
    if (res.bad.total > 0) tallied++;
    // the output must not share anything with the input
    if (res.msg) for (const ref of refsOf(res.msg)) assert.ok(!inputRefs.has(ref), `iteration ${i}: output shares a node with the input`);
    // text path
    let parsed;
    const text = toFeedText(msg);
    try { parsed = parseFeed(text); } catch (err) { assert.ok(err instanceof SyntaxError, `iteration ${i}: parseFeed threw ${err}`); continue; }
    if (parsed.repaired) repairedSeen++;
    try { clean(parsed.value); } catch (err) { err.message = `iteration ${i} text: ${err.message}`; throw err; }
  }
  assert.ok(repairedSeen > 100, `fuzz exercised the NaN repair only ${repairedSeen} times`);
  assert.ok(tallied > 1000 && nullSeen > 0, `fuzz too tame: tallied ${tallied}, null ${nullSeen}`);
});

test('fuzz: a valid message mutated by NOTHING stays clean (no false positives), 500 random valid messages', () => {
  const rng = prng(7);
  for (let i = 0; i < 500; i++) {
    const m = validMessage(rng);
    const r = clean(deepFreeze(m));
    assert.equal(r.bad.total, 0, `iteration ${i}: ${JSON.stringify(r.bad)}`);
    assert.equal(r.msg.objects.length, m.objects.length);
    assert.equal(r.msg.path.length, m.path.length);
    assert.equal(r.msg.points.length, m.points.length);
    // non-empty lanes of >= 2 points survive; shorter ones draw nothing
    assert.equal(r.msg.lanes.length, m.lanes.filter((l) => (Array.isArray(l) ? l : l.pts || l.points).length >= 2).length);
  }
});

test('fuzz: the same seed gives the same verdicts (the fuzz itself is deterministic)', () => {
  const run = () => { const rng = prng(99); const out = []; for (let i = 0; i < 100; i++) out.push(JSON.stringify(cleanMessage(mutate(validMessage(rng), rng)).bad)); return out; };
  assert.deepEqual(run(), run());
});

// ------------------------------------------------------------------------------------------------ 3. parseFeed

test('parseFeed: valid JSON is returned unchanged, repaired false', () => {
  const m = base();
  const r = parseFeed(JSON.stringify(m));
  assert.equal(r.repaired, false);
  assert.deepEqual(r.value, m);
  for (const t of ['null', '5', '"x"', '[]', '{}', '[1,2,3]', ' {"a" : 1 } \n']) assert.equal(parseFeed(t).repaired, false);
  assert.equal(parseFeed('"NaN"').repaired, false);
  assert.equal(parseFeed('{"objects":[{"id":"NaN-1","cls":"Infinity","x":1,"y":2}]}').repaired, false);
});

test('parseFeed: NaN / Infinity / -Infinity as values are repaired at any depth', () => {
  for (const lit of ['NaN', 'Infinity', '-Infinity']) {
    for (const [text, pick] of [
      [`{"a":${lit}}`, (v) => v.a], [`[${lit}]`, (v) => v[0]], [`[1,${lit},3]`, (v) => v[1]], [`{"a":{"b":[[{"c":${lit}}]]}}`, (v) => v.a.b[0][0].c],
      [` { "a" : ${lit} } `, (v) => v.a], [`{"a":[${lit},${lit}]}`, (v) => v.a[1]], [`[\n${lit}\n]`, (v) => v[0]], [`{"a":${lit}\t,"b":2}`, (v) => v.a], [`{"a":${lit}}\n`, (v) => v.a],
    ]) {
      const r = parseFeed(text);
      assert.equal(r.repaired, true, text);
      assert.ok(typeof pick(r.value) === 'string' || !Number.isFinite(pick(r.value)), `${text} gives ${String(pick(r.value))}`);
      assert.ok(!isNum(pick(r.value)) || Number.isFinite(pick(r.value)), 'never a non-finite number out of parseFeed');
    }
  }
  assert.equal(parseFeed('NaN').repaired, true);          // bare top-level literal
  assert.equal(clean(parseFeed('NaN').value).msg, null);   // ... which cleanMessage rejects as "not a message"
});

test('parseFeed + cleanMessage: a NaN/Infinity drops only that thing, the rest of the message survives', () => {
  const text = '{"t":NaN,"ego":{"speed":NaN,"steer":-Infinity,"length":4.7,"width":1.95},' +
    '"objects":[{"id":1,"cls":"car","x":Infinity,"y":0},{"id":2,"cls":"car","x":3,"y":4,"vx":NaN,"vy":1.5,"yaw":NaN,"l":-Infinity,"w":1.8,"h":0},{"id":3,"cls":"bus","x":9,"y":1}],' +
    '"lanes":[[[0,0],[1,NaN],[2,2],[3,3]],{"type":"dashed","pts":[[0,5],[1,5],[2,Infinity],[3,5],[4,5]]}],' +
    '"path":[[0,0],[-Infinity,1],[2,2]],"lights":[{"x":NaN,"y":1,"state":"red"},{"x":5,"y":1,"state":"green"}],' +
    '"points":[1,2,3,NaN,5,6,7,8,9,Infinity,0,0]}';
  const p = parseFeed(text);
  assert.equal(p.repaired, true);
  const { msg, bad } = clean(p.value);
  assert.equal(msg.ego.speed, null); assert.equal(msg.ego.steer, 0);
  assert.equal(msg.ego.length, 4.7); assert.equal(msg.ego.width, 1.95);
  assert.deepEqual(msg.objects.map((o) => o.id), [2, 3]);
  const o2 = msg.objects[0];
  assert.equal(o2.vx, 0); assert.equal(o2.vy, 1.5); assert.equal(o2.yaw, undefined); assert.equal(o2.l, undefined); assert.equal(o2.w, 1.8); assert.equal(o2.h, undefined);
  assert.deepEqual(msg.lanes.map((l) => [l.type, l.pts]), [['solid', [[2, 2], [3, 3]]], ['dashed', [[0, 5], [1, 5]]], ['dashed', [[3, 5], [4, 5]]]]);
  assert.deepEqual(msg.path, [[0, 0]]);   // stops at the -Infinity point; [2,2] after it is not joined to [0,0]
  assert.deepEqual(msg.lights, [{ x: 5, y: 1, state: 'green' }]);
  assert.deepEqual(Array.from(msg.points), [1, 2, 3, 7, 8, 9]);
  assert.deepEqual(bad.kinds, {
    ego_speed: 1, ego_field: 1, object_pose: 1, object_field: 3, lane_point: 2, path_point: 1, light: 1, points_point: 2,
  });
});

test('parseFeed: NaN / Infinity inside strings are not touched, also after escapes', () => {
  const ids = ['NaN-1', 'Infinity', '-Infinity', 'NaN', 'say "NaN" now', 'a\\"NaN\\"b', 'back\\', 'back\\\\', '\\"', 'x"Infinity"', 'tab\tNaN', 'NaN"', '"NaN', '\\', 'a\\NaN', '-Infinity\\"-Infinity', 'uéNaN', 'NaN '];
  for (const id of ids) {
    for (const tail of ['', ',"vx":NaN', ',"vx":-Infinity,"z":"Infinity"']) {
      const text = `{"objects":[{"id":${JSON.stringify(id)},"cls":${JSON.stringify(id + ' cls')},"x":1,"y":2${tail}}],"after":${JSON.stringify(id)}}`;
      const r = parseFeed(text);
      assert.equal(r.repaired, tail !== '', `${id} / ${tail}`);
      assert.equal(r.value.objects[0].id, id, `id ${JSON.stringify(id)} intact`);
      assert.equal(r.value.objects[0].cls, id + ' cls');
      assert.equal(r.value.after, id);
      if (tail) {
        const { msg, bad } = clean(r.value);
        assert.equal(msg.objects[0].id, id);
        assert.equal(bad.kinds.object_field, 1);
      }
    }
  }
  // a NaN literal after a string that ends in a backslash pair
  const t2 = '{"a":"x\\\\","b":NaN,"c":"NaN"}';
  const r2 = parseFeed(t2);
  assert.equal(r2.repaired, true); assert.equal(r2.value.a, 'x\\'); assert.equal(r2.value.c, 'NaN'); assert.notEqual(r2.value.b, 'NaN');
  assert.ok(!isNum(r2.value.b), 'the repaired literal is never a number');
});

test('parseFeed: the id "NaN-1" and cls "Infinity" survive a NaN elsewhere in the same message end to end', () => {
  const { msg, bad } = clean(parseFeed('{"objects":[{"id":"NaN-1","cls":"Infinity","x":1,"y":2,"vx":NaN},{"id":"-Infinity","cls":"NaN","x":1,"y":2}]}').value);
  assert.deepEqual(msg.objects.map((o) => [o.id, o.cls]), [['NaN-1', 'Infinity'], ['-Infinity', 'NaN']]);
  assert.deepEqual(bad.kinds, { object_field: 1 });
});

test('parseFeed: genuinely broken JSON still throws SyntaxError (with or without NaN in it)', () => {
  const broken = ['', ' ', '{', '{"a":', '{"a":1', '{"a":1,}', '[1,2', '{a:1}', "{'a':1}", '{"a":undefined}', 'nope', '{"a":NaN', '{"a":NaN,}', '{a:NaN}',
    "{'a':NaN}", '[NaN,]', '{"a":"NaN" ', '{"a":"NaN}', '{"a":NaNa}', '{"a":NaN1}', '{"a":Infinityx}', '{"a":Infinity_}', '{"a":NaN.5}', '{"a":- Infinity}', '{"a":+Infinity}', '{"a":-NaN}',
    '{"a":nan}', '{"a":infinity}', '{"a":INFINITY}', 'NaN NaN', '[NaN NaN]', '{"a":NaN "b":1}', 'NaN}', '{"a":"x"NaN}', '{"a":--Infinity}', '{"a":Infinity-}', 'Infinit', 'Na', '{"a":"x\\"NaN"', '[1,2,3]]', '{"a":1}{"b":NaN}', '<html>NaN</html>'];
  for (const t of broken) assert.throws(() => parseFeed(t), SyntaxError, JSON.stringify(t));
  assert.throws(() => parseFeed(undefined), SyntaxError);
  assert.throws(() => parseFeed({}), SyntaxError);
});

test('parseFeed: the number literals around NaN are not misread', () => {
  for (const [t, expected] of [['[-1, 1e5, -0.5, 2E-3]', [-1, 1e5, -0.5, 0.002]], ['{"a":-1}', { a: -1 }]]) {
    const r = parseFeed(t); assert.equal(r.repaired, false); assert.deepEqual(r.value, expected);
  }
  const r = parseFeed('[-1,NaN,-2,-Infinity,-3,Infinity,-4]');
  assert.equal(r.repaired, true);
  assert.deepEqual([r.value[0], r.value[2], r.value[4], r.value[6]], [-1, -2, -3, -4]);
  for (const i of [1, 3, 5]) assert.equal(typeof r.value[i], 'string');
});

test('parseFeed: 1 MB of messages with many NaN / Infinity is repaired quickly', () => {
  const one = '{"id":%ID%,"cls":"car","x":NaN,"y":-Infinity,"yaw":Infinity,"vx":NaN,"vy":1.5,"name":"NaN \\"Infinity\\" -Infinity"}';
  const parts = [];
  let size = 0;
  for (let i = 0; size < 1_000_000; i++) { const s = one.replace('%ID%', String(i)); parts.push(s); size += s.length + 1; }
  const text = `{"objects":[${parts.join(',')}],"ego":{"speed":NaN}}`;
  assert.ok(text.length >= 1_000_000);
  const t = ms(() => parseFeed(text));
  assert.ok(t.ms < 1500, `parseFeed took ${t.ms.toFixed(0)} ms`);
  assert.equal(t.r.repaired, true);
  assert.equal(t.r.value.objects.length, parts.length);
  assert.equal(t.r.value.objects[5].name, 'NaN "Infinity" -Infinity');
  const c = ms(() => clean(t.r.value));
  assert.ok(c.ms < 1500, `cleanMessage took ${c.ms.toFixed(0)} ms`);
  assert.equal(c.r.msg.objects.length, 0);          // every object had x = NaN
  assert.equal(c.r.bad.kinds.object_pose, LIMITS.objects * LIMITS.scan);   // only the first 800 entries are read
  assert.equal(c.r.bad.kinds.object_too_many, 1);
  assert.equal(c.r.msg.ego.speed, null);
});

test('parseFeed: 1 MB of NaN text that is otherwise broken throws SyntaxError quickly', () => {
  const body = '{"x":NaN,"y":[NaN,Infinity,-Infinity]},'.repeat(26000);
  const text = `[${body}{"x":NaN,]`;
  assert.ok(text.length > 900_000);
  const t0 = performance.now();
  assert.throws(() => parseFeed(text), SyntaxError);
  assert.ok(performance.now() - t0 < 1500);
  assert.throws(() => parseFeed('NaN'.repeat(300000)), SyntaxError);
});

test('parseFeed: a text containing "NaN" only inside strings, but otherwise broken, throws SyntaxError', () => {
  for (const t of ['{"a":"NaN"', '{"a":"NaN",}', '["NaN" "Infinity"]', '{"NaN":1,}', '{"id":"NaN-1" "x":1}']) {
    assert.throws(() => parseFeed(t), SyntaxError, t);
  }
});

// ------------------------------------------------------------------------------------------------ 4. pins

test('output shares no object or array with the input, and the (deep-frozen) input is not mutated', () => {
  const inputs = [base(), { objects: [{ id: 1, x: 1, y: 1 }], lanes: [[[0, 0], [1, 1]], { pts: [[0, 0], [1, 1]] }], path: [[0, 0]], lights: [{ x: 1, y: 1, state: 'red' }], points: [1, 2, 3], ego: { speed: 3 } },
    make((m) => { m.objects[0].x = NaN; m.lanes[0].pts[1] = null; m.path[1] = 5; m.points.push(NaN, 1, 1); })];
  for (const m of inputs) {
    const snapshot = JSON.stringify(m);
    const refs = refsOf(m);
    deepFreeze(m);
    const r = clean(m);
    for (const ref of refsOf(r.msg)) assert.ok(!refs.has(ref), 'output node is a reference into the input');
    assert.equal(JSON.stringify(m), snapshot, 'input changed');
    // changing the output must not change the input either
    r.msg.objects.forEach((o) => { o.x = 12345; });
    r.msg.lanes.forEach((l) => { l.pts.forEach((p) => { p[0] = 12345; }); });
    r.msg.path.forEach((p) => { p[0] = 12345; });
    assert.equal(JSON.stringify(m), snapshot);
  }
  const raw = { points: [1, 2, 3] };
  const r = clean(raw);
  r.msg.points[0] = 99;
  assert.equal(raw.points[0], 1);
});

test('cleanMessage is repeatable: the same input gives the same output (no hidden state between calls)', () => {
  const m = make((mm) => { mm.objects.push({ id: 1, x: 5, y: 5 }); mm.lanes[0].pts[1] = null; });
  const a = cleanMessage(m), b = cleanMessage(m);
  assert.deepEqual(a.msg.objects, b.msg.objects); assert.deepEqual(a.msg.lanes, b.msg.lanes); assert.deepEqual(a.bad, b.bad);
  // the tally of one call never leaks into the next
  assert.equal(cleanMessage(base()).bad.total, 0);
});

test('LIMITS is exported with the documented values', () => {
  assert.equal(LIMITS.pos, 1000); assert.equal(LIMITS.speed, 150); assert.equal(LIMITS.vel, 200);
  assert.equal(LIMITS.length, 60); assert.equal(LIMITS.width, 30); assert.equal(LIMITS.height, 15);
  assert.deepEqual(LIMITS.egoLength, [0.5, 30]); assert.deepEqual(LIMITS.egoWidth, [0.3, 10]);
  assert.equal(LIMITS.objects, 200); assert.equal(LIMITS.lanes, 64); assert.equal(LIMITS.lanePoints, 2000); assert.equal(LIMITS.laneTotal, 20000);
  assert.equal(LIMITS.pathPoints, 2000); assert.equal(LIMITS.lights, 64); assert.equal(LIMITS.idLength, 128);
  assert.equal(LIMITS.stripsPerLane, 16); assert.equal(LIMITS.strips, 256); assert.equal(LIMITS.scan, 4);
  assert.equal(LIMITS.minDim, 0.01); assert.equal(LIMITS.yaw, 1000); assert.equal(LIMITS.steer, 1000);
  assert.equal(NONFINITE_MARK, '\u0000nonfinite');
});

// ------------------------------------------------------------------------------------------------ 5. realism

function realisticCheck(input, label) {
  const r = clean(input);
  assert.equal(r.bad.total, 0, `${label}: realistic data was counted as bad ${JSON.stringify(r.bad)}`);
  assert.equal(r.msg.objects.length, input.objects.length, `${label}: objects`);
  assert.equal(r.msg.lanes.length, input.lanes.length, `${label}: lanes`);
  assert.equal(r.msg.path.length, input.path.length, `${label}: path`);
  assert.equal(r.msg.lights.length, (input.lights || []).length, `${label}: lights`);
  assert.equal(r.msg.points.length, (input.points || []).length, `${label}: points`);
  assert.equal(r.msg.ego.speed, input.ego.speed);
  return r;
}

for (const noise of [true, false]) {
  test(`realism: 3000 Sim steps (noise ${noise}) lose nothing and tally nothing`, () => {
    const sim = new Sim(() => {}, { noise });
    let objs = 0, lanes = 0, lastLights = 0;
    for (let i = 0; i < 3000; i++) {
      const input = sim.step(0.1);
      const r = realisticCheck(input, `step ${i}`);
      // the values themselves are untouched
      input.objects.forEach((o, k) => {
        const c = r.msg.objects[k];
        assert.equal(c.id, o.id); assert.equal(c.cls, o.cls); assert.equal(c.x, o.x); assert.equal(c.y, o.y); assert.equal(c.yaw, o.yaw);
        for (const key of ['l', 'w', 'h']) assert.equal(c[key], o[key]);
        assert.equal(c.vx, o.vx); assert.equal(c.vy, o.vy);
      });
      input.lanes.forEach((l, k) => { assert.deepEqual(r.msg.lanes[k].pts, l.pts); assert.equal(r.msg.lanes[k].type, l.type); });
      assert.deepEqual(r.msg.path, input.path);
      assert.deepEqual(r.msg.ego, input.ego);
      assert.deepEqual(r.msg.lights, input.lights);
      objs += input.objects.length; lanes += input.lanes.length; lastLights += input.lights.length;
    }
    assert.ok(objs > 3000, `sim produced only ${objs} objects`);
    assert.ok(lanes >= 3000 * 4 - 8, 'sim produced lanes');
  });
}

test('realism: Sim messages also survive a JSON round trip through parseFeed unchanged', () => {
  const sim = new Sim(() => {}, { noise: true });
  for (let i = 0; i < 200; i++) {
    const input = sim.step(0.1);
    const p = parseFeed(JSON.stringify(input));
    assert.equal(p.repaired, false);
    realisticCheck(p.value, `round trip ${i}`);
  }
});

test('realism: a message shaped exactly like the bridge output (rounded numbers, empty lanes/path) has zero tally', () => {
  const rng = prng(5);
  const r2 = (v) => Math.round(v * 100) / 100;
  for (let n = 0; n < 200; n++) {
    const objects = [];
    for (let i = 0; i < rng.int(40); i++) {
      objects.push({ id: 100 + i, cls: rng.pick(['car', 'truck', 'bus', 'person', 'bicycle', 'motorcycle', 'unknown']),
        x: r2(rng.num(-60, 120)), y: r2(rng.num(-25, 25)), yaw: Math.round(rng.num(-3.14, 3.14) * 1000) / 1000,
        l: rng.chance(0.2) ? 0 : r2(rng.num(0.3, 12)), w: rng.chance(0.2) ? 0 : r2(rng.num(0.3, 3)), h: rng.chance(0.2) ? 0 : r2(rng.num(0.3, 4)),
        vx: r2(rng.num(-40, 40)), vy: r2(rng.num(-8, 8)) });
    }
    const points = [];
    for (let i = 0; i < rng.int(8000); i++) points.push(r2(rng.num(-80, 120)), r2(rng.num(-40, 40)), r2(rng.num(-2, 5)));
    const msg = { t: Math.round(n * 100) / 1000, ego: { speed: Math.round(rng.num(0, 35) * 1000) / 1000, steer: 0.0 }, objects, lanes: [], path: [] };
    if (n % 2) msg.points = points;
    if (n % 5 === 0) { msg.ego.length = 4.7; msg.ego.width = 1.85; }
    if (n % 7 === 0) msg.path = Array.from({ length: 12 }, (_, i) => [r2(i * 3), r2(i * 0.1)]);
    const r = clean(JSON.parse(JSON.stringify(msg)));
    assert.equal(r.bad.total, 0, JSON.stringify(r.bad));
    assert.equal(r.msg.objects.length, objects.length);
    assert.deepEqual(r.msg.lanes, []);
    assert.equal(r.msg.path.length, msg.path.length);
    assert.equal(r.msg.points === null ? 0 : r.msg.points.length, (msg.points || []).length);
    assert.equal(r.msg.points === null, !('points' in msg));
  }
  // and the very small one: nothing detected
  const empty = clean({ t: 0, ego: { speed: 0, steer: 0 }, objects: [], lanes: [], path: [] });
  assert.equal(empty.bad.total, 0); assert.equal(empty.msg.points, null);
});

// ------------------------------------------------------------------------------------------------ 7. second round: limits, marker, ranges, getters

/** [list as a Proxy, counter]: counts how many array elements were read from `list`. */
function counted(list) {
  const c = { reads: 0 };
  const p = new Proxy(list, { get(t, k, r) { if (typeof k === 'string' && /^\d+$/.test(k)) c.reads++; return Reflect.get(t, k, r); } });
  return [p, c];
}

/** A lane of `pairs` strips of two points, each separated by one bad point. */
const pairLane = (pairs, x0 = 0) => {
  const out = [];
  for (let k = 0; k < pairs; k++) { out.push([x0 + k * 10, 0], [x0 + k * 10 + 1, 0]); if (k < pairs - 1) out.push(null); }
  return out;
};
const goodLane = (n, x0 = 0) => Array.from({ length: n }, (_, i) => [x0 + (i % 900) * 0.5, 0]);

test('lanes: LIMITS.lanes counts INPUT lanes - exactly 64 are read, 70 give lane_too_many once and the rest is ignored', () => {
  let r = clean({ lanes: Array.from({ length: 70 }, (_, i) => goodLane(3, i)) });
  assert.equal(r.msg.lanes.length, LIMITS.lanes);
  assert.deepEqual(r.msg.lanes.map((l) => l.pts[0][0]), Array.from({ length: LIMITS.lanes }, (_, i) => i), 'the first 64 win, in order');
  assert.deepEqual(kinds(r), { lane_too_many: 1 });
  r = clean({ lanes: Array.from({ length: LIMITS.lanes }, () => goodLane(3)) });   // exactly the limit
  assert.equal(r.msg.lanes.length, LIMITS.lanes); assert.equal(r.bad.total, 0);
  r = clean({ lanes: Array.from({ length: LIMITS.lanes + 1 }, () => goodLane(3)) });
  assert.equal(r.msg.lanes.length, LIMITS.lanes); assert.deepEqual(kinds(r), { lane_too_many: 1 });
  // lanes past the 64th are not even looked at: bad ones there are not counted
  r = clean({ lanes: [...Array.from({ length: LIMITS.lanes }, () => goodLane(2)), 'junk', null, { pts: 5 }, goodLane(5)] });
  assert.equal(r.msg.lanes.length, LIMITS.lanes); assert.deepEqual(kinds(r), { lane_too_many: 1 });
  // and bad lanes inside the first 64 use up the allowance
  r = clean({ lanes: [...Array.from({ length: LIMITS.lanes }, () => 'junk'), goodLane(5)] });
  assert.deepEqual(r.msg.lanes, []); assert.deepEqual(kinds(r), { lane: LIMITS.lanes, lane_too_many: 1 });
});

test('lanes: the limit is on lanes read, not on strips - 5 lanes of 16 strips (80 > 64) are all kept', () => {
  const r = clean({ lanes: Array.from({ length: 5 }, (_, i) => pairLane(LIMITS.stripsPerLane, i * 100)) });
  assert.equal(r.msg.lanes.length, 5 * LIMITS.stripsPerLane);
  assert.equal(kinds(r).lane_too_many, undefined); assert.equal(kinds(r).lane_fragmented, undefined);
  assert.deepEqual(kinds(r), { lane_point: 5 * (LIMITS.stripsPerLane - 1) });
});

test('lanes: the lane list is read at most LIMITS.lanes times (a Proxy counts the reads), even if it is huge', () => {
  const [p, c] = counted(Array.from({ length: 100000 }, () => goodLane(2)));
  clean({ lanes: p });
  assert.ok(c.reads <= LIMITS.lanes, `read ${c.reads} lanes`);
  const [q, d] = counted(new Array(5_000_000));
  clean({ lanes: q });
  assert.ok(d.reads <= LIMITS.lanes, `read ${d.reads} lanes of a sparse list`);
});

test('lane strips: a fragmented lane gives at most LIMITS.stripsPerLane strips and lane_fragmented once (the 667-fragment lane)', () => {
  const frag = Array.from({ length: 2000 }, (_, i) => (i % 3 === 2 ? [1e9, 0] : [i % 90, 0]));
  const r = clean({ lanes: [frag] });
  assert.equal(r.msg.lanes.length, LIMITS.stripsPerLane);
  assert.equal(kinds(r).lane_fragmented, 1);
  assert.equal(kinds(r).lane_point, 666, 'all bad points are counted, even after the strip cap');
  assert.deepEqual(Object.keys(kinds(r)).sort(), ['lane_fragmented', 'lane_point']);
  assert.deepEqual(r.msg.lanes.map((l) => l.pts[0][0]), Array.from({ length: LIMITS.stripsPerLane }, (_, k) => (3 * k) % 90), 'the FIRST strips are kept');
  for (const l of r.msg.lanes) assert.equal(l.pts.length, 2);
  assert.equal(frag.filter((_, i) => i % 3 === 2).length + 1, 667, 'the pattern really has 667 fragments');
});

test('lane strips: 16 strips in one lane are fine, 17 give lane_fragmented once and the first 16 are kept', () => {
  let r = clean({ lanes: [pairLane(LIMITS.stripsPerLane)] });
  assert.equal(r.msg.lanes.length, LIMITS.stripsPerLane); assert.equal(kinds(r).lane_fragmented, undefined);
  r = clean({ lanes: [pairLane(LIMITS.stripsPerLane + 1)] });
  assert.equal(r.msg.lanes.length, LIMITS.stripsPerLane); assert.equal(kinds(r).lane_fragmented, 1);
  assert.deepEqual(r.msg.lanes[LIMITS.stripsPerLane - 1].pts, [[150, 0], [151, 0]]);
  r = clean({ lanes: [{ type: 'dashed', pts: pairLane(40) }] });
  assert.ok(r.msg.lanes.every((l) => l.type === 'dashed'));
  // one fragmented lane does not stop the next lane
  r = clean({ lanes: [pairLane(30), goodLane(3, 500)] });
  assert.equal(r.msg.lanes.length, LIMITS.stripsPerLane + 1); assert.equal(r.msg.lanes[LIMITS.stripsPerLane].pts[0][0], 500);
});

test('lane strips: at most LIMITS.strips in total (16 lanes of 16 strips = 256 fit exactly, one more strip is lane_fragmented)', () => {
  const full = () => Array.from({ length: 16 }, () => pairLane(LIMITS.stripsPerLane));
  let r = clean({ lanes: full() });
  assert.equal(r.msg.lanes.length, LIMITS.strips); assert.equal(kinds(r).lane_fragmented, undefined);
  r = clean({ lanes: [...full(), goodLane(3)] });
  assert.equal(r.msg.lanes.length, LIMITS.strips); assert.equal(kinds(r).lane_fragmented, 1);
  r = clean({ lanes: Array.from({ length: LIMITS.lanes }, () => pairLane(LIMITS.stripsPerLane)) });   // 1024 strips offered
  assert.equal(r.msg.lanes.length, LIMITS.strips); assert.ok(kinds(r).lane_fragmented >= 1);
});

test('lanes: laneTotal budget - 10 lanes of exactly 2000 points are fine, an 11th lane gives lane_too_long once', () => {
  let r = clean({ lanes: Array.from({ length: 10 }, () => goodLane(LIMITS.lanePoints)) });
  assert.equal(r.msg.lanes.length, 10); assert.equal(r.bad.total, 0, JSON.stringify(r.bad));   // budget used up exactly: no false positive
  assert.equal(r.msg.lanes.reduce((n, l) => n + l.pts.length, 0), LIMITS.laneTotal);
  r = clean({ lanes: Array.from({ length: 11 }, () => goodLane(LIMITS.lanePoints)) });
  assert.equal(r.msg.lanes.length, 10); assert.deepEqual(kinds(r), { lane_too_long: 1 });
  r = clean({ lanes: Array.from({ length: 30 }, () => goodLane(LIMITS.lanePoints)) });
  assert.equal(r.msg.lanes.length, 10); assert.deepEqual(kinds(r), { lane_too_long: 1 }, 'tallied once, not per lane left over');
  // a lane that is cut by the remaining budget
  r = clean({ lanes: [...Array.from({ length: 9 }, () => goodLane(LIMITS.lanePoints)), goodLane(1500), goodLane(1000)] });
  assert.deepEqual(r.msg.lanes.map((l) => l.pts.length), [...Array(9).fill(LIMITS.lanePoints), 1500, 500]);
  assert.deepEqual(kinds(r), { lane_too_long: 1 });
  // budget used up exactly by the last lane that exists: nothing waiting, nothing tallied
  r = clean({ lanes: [...Array.from({ length: 9 }, () => goodLane(LIMITS.lanePoints)), goodLane(1500), goodLane(500)] });
  assert.equal(r.bad.total, 0);
  // budget used up and another (even empty) lane waits
  r = clean({ lanes: [...Array.from({ length: 10 }, () => goodLane(LIMITS.lanePoints)), []] });
  assert.deepEqual(kinds(r), { lane_too_long: 1 });
});

test('lane points: one lane list longer than lanePoints is read only up to the cap (Proxy counts) and gives lane_too_long once', () => {
  const [p, c] = counted(goodLane(1_000_000));
  const r = clean({ lanes: [p] });
  assert.equal(r.msg.lanes[0].pts.length, LIMITS.lanePoints); assert.deepEqual(kinds(r), { lane_too_long: 1 });
  assert.ok(c.reads <= LIMITS.lanePoints, `read ${c.reads} points of one lane`);
  // with the budget nearly gone the cap is the rest of the budget
  const [q, d] = counted(goodLane(5000));
  clean({ lanes: [...Array.from({ length: 9 }, () => goodLane(LIMITS.lanePoints)), q] });
  assert.ok(d.reads <= LIMITS.lanePoints, `read ${d.reads}`);
});

test('lists are read at most LIMITS.scan times their cap: objects 800, lights 256, with one tally', () => {
  const O = LIMITS.objects * LIMITS.scan, L = LIMITS.lights * LIMITS.scan;
  let r = clean({ objects: new Array(O).fill(null) });
  assert.deepEqual(kinds(r), { object: O });
  r = clean({ objects: new Array(O + 1).fill(null) });
  assert.deepEqual(kinds(r), { object: O, object_too_many: 1 });
  r = clean({ objects: new Array(50000).fill(5) });
  assert.deepEqual(kinds(r), { object: O, object_too_many: 1 });
  r = clean({ lights: new Array(L).fill(null) });
  assert.deepEqual(kinds(r), { light: L });
  r = clean({ lights: new Array(L + 1).fill(null) });
  assert.deepEqual(kinds(r), { light: L, light_too_many: 1 });
  r = clean({ lights: new Array(50000).fill(null) });
  assert.deepEqual(kinds(r), { light: L, light_too_many: 1 });
  // reads, counted element by element
  for (const [key, scan] of [['objects', O], ['lights', L]]) {
    const [p, c] = counted(new Array(2_000_000).fill(null));
    clean({ [key]: p });
    assert.ok(c.reads <= scan, `${key}: read ${c.reads}, limit ${scan}`);
  }
  // valid entries over the cap: exactly the cap is kept and the overflow is tallied
  r = clean({ objects: Array.from({ length: LIMITS.objects + 1 }, (_, i) => ({ id: i, x: i, y: 0 })) });
  assert.equal(r.msg.objects.length, LIMITS.objects); assert.deepEqual(kinds(r), { object_too_many: 1 });
  r = clean({ lights: Array.from({ length: LIMITS.lights + 1 }, (_, i) => ({ x: i, y: 0 })) });
  assert.equal(r.msg.lights.length, LIMITS.lights); assert.deepEqual(kinds(r), { light_too_many: 1 });
});

test('path and points: reads stay within the caps (Proxy counts)', () => {
  const [p, c] = counted(new Array(5_000_000).fill([1, 1]));
  clean({ path: p });
  assert.ok(c.reads <= LIMITS.pathPoints, `path read ${c.reads}`);
  const max = 1000;
  const [q, d] = counted(new Array(3_000_000).fill(1));
  clean({ points: q }, { maxPoints: max });
  assert.ok(d.reads <= max * LIMITS.scan * 3 + 3, `points read ${d.reads}`);
});

// ------------------------------------------------------------------------------------------------ the marker

test('NONFINITE_MARK is the NUL-led string and is what parseFeed leaves for NaN / Infinity', () => {
  assert.equal(NONFINITE_MARK, '\u0000nonfinite');
  assert.equal(parseFeed('[NaN]').value[0], NONFINITE_MARK);
  assert.equal(parseFeed('[Infinity, -Infinity]').value.join('|'), `${NONFINITE_MARK}|${NONFINITE_MARK}`);
});

test('object id: NaN / Infinity through parseFeed -> object dropped + object_id, never kept as "nonfinite"', () => {
  for (const lit of ['NaN', 'Infinity', '-Infinity']) {
    const p = parseFeed(`{"objects":[{"id":${lit},"cls":"car","x":1,"y":2},{"id":7,"cls":"car","x":3,"y":4}]}`);
    assert.equal(p.repaired, true);
    const { msg, bad } = clean(p.value);
    assert.deepEqual(msg.objects.map((o) => o.id), [7], lit);
    assert.deepEqual(bad.kinds, { object_id: 1 }, lit);
  }
  // two such objects: both dropped (not "duplicates" of each other)
  const { msg, bad } = clean(parseFeed('{"objects":[{"id":NaN,"x":1,"y":2},{"id":Infinity,"x":1,"y":2},{"id":"nonfinite","x":1,"y":2}]}').value);
  assert.deepEqual(msg.objects.map((o) => o.id), ['nonfinite']); assert.deepEqual(bad.kinds, { object_id: 2 });
  // the marker as a raw value (what a caller that skipped parseFeed could hand over) is refused too
  const raw = clean({ objects: [{ id: NONFINITE_MARK, x: 1, y: 1 }, { id: 1, x: 1, y: 1 }] });
  assert.deepEqual(raw.msg.objects.map((o) => o.id), [1]); assert.deepEqual(kinds(raw), { object_id: 1 });
});

test('object id: a sender\'s own id "nonfinite" is a normal id (also next to a real NaN)', () => {
  let r = clean({ objects: [{ id: 'nonfinite', cls: 'car', x: 1, y: 1 }] });
  assert.deepEqual(r.msg.objects.map((o) => o.id), ['nonfinite']); assert.equal(r.bad.total, 0);
  r = clean(parseFeed('{"objects":[{"id":"nonfinite","cls":"nonfinite","x":1,"y":2,"vx":NaN},{"id":NaN,"x":1,"y":1}]}').value);
  assert.deepEqual(r.msg.objects.map((o) => [o.id, o.cls]), [['nonfinite', 'nonfinite']]);
  assert.deepEqual(kinds(r), { object_field: 1, object_id: 1 });
  // and it can be a duplicate of itself like any id
  r = clean({ objects: [{ id: 'nonfinite', x: 1, y: 1 }, { id: 'nonfinite', x: 2, y: 2 }] });
  assert.equal(r.msg.objects.length, 1); assert.deepEqual(kinds(r), { object_duplicate: 1 });
});

test('object cls: NaN / Infinity through parseFeed -> "unknown" + object_field (object kept); the text "nonfinite" is a normal class', () => {
  for (const lit of ['NaN', 'Infinity', '-Infinity']) {
    const { msg, bad } = clean(parseFeed(`{"objects":[{"id":1,"cls":${lit},"x":1,"y":2}]}`).value);
    assert.equal(msg.objects.length, 1); assert.equal(msg.objects[0].cls, 'unknown', lit);
    assert.deepEqual(bad.kinds, { object_field: 1 }, lit);
  }
  const r = clean({ objects: [{ id: 1, cls: NONFINITE_MARK, x: 1, y: 1 }, { id: 2, cls: 'nonfinite', x: 1, y: 1 }, { id: 3, cls: 5, x: 1, y: 1 }] });
  assert.deepEqual(r.msg.objects.map((o) => o.cls), ['unknown', 'nonfinite', 'unknown']);
  assert.deepEqual(kinds(r), { object_field: 2 }, 'the marker and a non-string cls (5) are each one bad field; the text "nonfinite" is fine');
});

test('the marker never comes out anywhere: NaN in every string-ish place of a message', () => {
  const text = '{"ego":{"speed":NaN,"steer":NaN,"length":NaN,"width":NaN},"objects":[{"id":NaN,"cls":NaN,"x":NaN,"y":NaN,"yaw":NaN,"l":NaN,"w":NaN,"h":NaN,"vx":NaN,"vy":NaN},' +
    '{"id":2,"cls":NaN,"x":1,"y":1,"yaw":NaN,"l":NaN,"vx":NaN}],"lanes":[{"type":NaN,"pts":[[0,0],[1,1]]},NaN,[[NaN,NaN],[0,0],[1,1]]],"path":[[0,0],[NaN,0]],' +
    '"lights":[{"x":1,"y":1,"state":NaN},{"x":NaN,"y":1,"state":NaN}],"points":[NaN,NaN,NaN,1,2,3]}';
  const r = clean(parseFeed(text).value);   // clean() runs walkStrings on the output
  assert.deepEqual(r.msg.objects.map((o) => [o.id, o.cls]), [[2, 'unknown']]);
  assert.deepEqual(r.msg.lanes.map((l) => l.type), ['solid', 'solid']);
  assert.deepEqual(r.msg.lights, [{ x: 1, y: 1, state: 'off' }]);
});

// ------------------------------------------------------------------------------------------------ ranges: yaw, steer, minDim

test('object yaw: |yaw| <= LIMITS.yaw accepted, beyond it undefined + object_field (object kept)', () => {
  for (const v of [LIMITS.yaw, -LIMITS.yaw, 999.9999, 3.14159, 0, -0]) {
    const { msg, bad } = clean(objWith((o) => { o.yaw = v; }));
    assert.equal(msg.objects[0].yaw, v, String(v)); assert.equal(bad.total, 0);
  }
  for (const v of [1000.0001, -1000.0001, 1001, 1e5, 1e308, -1e308, Number.MAX_VALUE, -Number.MAX_VALUE, 1e9]) {
    const { msg, bad } = clean(objWith((o) => { o.yaw = v; }));
    assert.equal(msg.objects.length, 2, `yaw ${v} must not drop the object`);
    assert.equal(msg.objects[0].yaw, undefined, `yaw ${v}`); assert.deepEqual(bad.kinds, { object_field: 1 }, `yaw ${v}`);
  }
});

test('ego.steer: |steer| <= LIMITS.steer accepted, beyond it 0 + ego_field', () => {
  for (const v of [LIMITS.steer, -LIMITS.steer, 999.99, 0.5, -0.5]) {
    const { msg, bad } = clean(make((m) => { m.ego.steer = v; }));
    assert.equal(msg.ego.steer, v); assert.equal(bad.total, 0);
  }
  for (const v of [1000.0001, -1000.0001, 1001, 1e5, 1e308, -1e308, Number.MAX_VALUE]) {
    const { msg, bad } = clean(make((m) => { m.ego.steer = v; }));
    assert.equal(msg.ego.steer, 0, `steer ${v}`); assert.deepEqual(bad.kinds, { ego_field: 1 }, `steer ${v}`);
  }
});

test('ego.yaw_rate (optional): absent -> no key; |yaw_rate| <= LIMITS.yawRate accepted; unusable -> dropped + ego_field', () => {
  assert.ok(!('yaw_rate' in clean(make(() => {})).msg.ego));
  assert.equal(LIMITS.yawRate, 10);
  for (const v of [0, 0.3, -0.3, 9.99, -10, 10]) {
    const { msg, bad } = clean(make((m) => { m.ego.yaw_rate = v; }));
    assert.equal(msg.ego.yaw_rate, v, `yaw_rate ${v}`); assert.equal(bad.total, 0);
  }
  for (const v of [10.001, -11, 1e5, NaN, Infinity, -Infinity, '0.3', {}, [], true]) {
    const { msg, bad } = clean(make((m) => { m.ego.yaw_rate = v; }));
    assert.ok(!('yaw_rate' in msg.ego), `yaw_rate ${String(v)}`); assert.deepEqual(bad.kinds, { ego_field: 1 }, `yaw_rate ${String(v)}`);
  }
  for (const v of [null, undefined]) {
    const { msg, bad } = clean(make((m) => { m.ego.yaw_rate = v; }));
    assert.ok(!('yaw_rate' in msg.ego)); assert.equal(bad.total, 0);
  }
});

test('object l / w / h: 1e-300 and 0.0099 refused, LIMITS.minDim (0.01) accepted, exactly 0 silent "unknown"', () => {
  for (const key of ['l', 'w', 'h']) {
    for (const v of [1e-300, 1e-9, 0.0099, 0.00999999999, Number.MIN_VALUE]) {
      const { msg, bad } = clean(objWith((o) => { o[key] = v; }));
      assert.equal(msg.objects.length, 2); assert.equal(msg.objects[0][key], undefined, `${key}=${v}`);
      assert.deepEqual(bad.kinds, { object_field: 1 }, `${key}=${v}`);
    }
    for (const v of [0.01, LIMITS.minDim, 0.0100000001, 0.011]) {
      const { msg, bad } = clean(objWith((o) => { o[key] = v; }));
      assert.equal(msg.objects[0][key], v, `${key}=${v}`); assert.equal(bad.total, 0);
    }
    for (const v of [0, -0, 0.0]) {
      const { msg, bad } = clean(objWith((o) => { o[key] = v; }));
      assert.equal(msg.objects[0][key], undefined); assert.equal(bad.total, 0, `${key}=${v} is the silent "unknown"`);
    }
  }
});

// ------------------------------------------------------------------------------------------------ path

test('path: [[0,0],[10,0],[bad],[30,5]] gives exactly two points (it stops, it does not skip) and one path_point', () => {
  const r = clean({ path: [[0, 0], [10, 0], ['bad'], [30, 5]] });
  assert.deepEqual(r.msg.path, [[0, 0], [10, 0]]); assert.deepEqual(kinds(r), { path_point: 1 });
  for (const bp of [null, [NaN, 1], [1], 'x', [1e9, 0], [0, Infinity]]) {
    const q = clean({ path: [[0, 0], [10, 0], bp, [30, 5], [40, 5]] });
    assert.deepEqual(q.msg.path, [[0, 0], [10, 0]]); assert.deepEqual(kinds(q), { path_point: 1 });
  }
  assert.deepEqual(clean({ path: [null, [1, 1], [2, 2]] }).msg.path, []);
  assert.deepEqual(clean({ path: [[0, 0], [10, 0], [30, 5]] }).msg.path, [[0, 0], [10, 0], [30, 5]]);
});

test('path: a bad point before the cap and a list longer than the cap tally both, once each', () => {
  const long = Array.from({ length: LIMITS.pathPoints + 500 }, (_, i) => [i % 900, 0]);
  long[5] = null;
  const r = clean({ path: long });
  assert.equal(r.msg.path.length, 5); assert.deepEqual(kinds(r), { path_point: 1, path_too_long: 1 });
  const one = clean({ path: Array.from({ length: LIMITS.pathPoints + 1 }, () => [1, 1]) });
  assert.equal(one.msg.path.length, LIMITS.pathPoints); assert.deepEqual(kinds(one), { path_too_long: 1 });
  const ok = clean({ path: Array.from({ length: LIMITS.pathPoints }, () => [1, 1]) });
  assert.equal(ok.msg.path.length, LIMITS.pathPoints); assert.equal(ok.bad.total, 0);
});

// ------------------------------------------------------------------------------------------------ points

test('points: 36000 valid points -> 30000 kept and NO tally at all (the cap is silent)', () => {
  const flat = Array.from({ length: 36000 * 3 }, (_, i) => (i % 700) * 1.25);
  const r = clean({ points: flat });
  assert.equal(r.msg.points.length, MAXP * 3);
  assert.equal(r.bad.total, 0); assert.deepEqual(r.bad.kinds, {});
  assert.deepEqual(Array.from(r.msg.points.subarray(0, 9)), flat.slice(0, 9).map(Math.fround), 'the first points are the ones kept');
  assert.equal(r.msg.points[MAXP * 3 - 1], Math.fround(flat[MAXP * 3 - 1]));
  // not a multiple of 3 is still a complaint, also when the cloud is over the cap
  const r2 = clean({ points: [...flat, 5] });
  assert.deepEqual(kinds(r2), { points_length: 1 }); assert.equal(r2.msg.points.length, MAXP * 3);
});

test('points: the result owns an exactly-sized buffer (buffer.byteLength === 12 * count), however many were dropped', () => {
  const cases = [
    [{ points: [] }, undefined, 0],
    [{ points: [1, 2, 3] }, undefined, 1],
    [{ points: [NaN, 0, 0, 1, 1, 1, 0, INF, 0, 2, 2, 2] }, undefined, 2],            // 4 offered, 2 kept
    [{ points: Array.from({ length: 300 }, (_, i) => (i % 6 === 0 ? NaN : 1)) }, undefined, 50],   // every other triple is bad
    [{ points: Array.from({ length: 3000 }, () => 1) }, { maxPoints: 10 }, 10],        // capped: 1000 offered
    [{ points: Array.from({ length: 36000 * 3 }, () => 1) }, undefined, MAXP],
    [{ points: [1, 2, 3, 4] }, undefined, 1],                                          // stray element
    [{ points: new Array(300).fill(NaN) }, undefined, 0],                              // all invalid
  ];
  for (const [raw, opts, count] of cases) {
    const { msg } = clean(raw, opts);
    const n = msg.points.length / 3;
    assert.equal(n, count);
    assert.equal(msg.points.buffer.byteLength, 12 * n, `buffer of ${n} points`);
    assert.equal(msg.points.byteOffset, 0);
  }
});

test('points: invalid triples are counted up to the scan limit (maxPoints * LIMITS.scan triples), then the scan stops', () => {
  const bad = (n) => Array.from({ length: n * 3 }, () => NaN);
  const good = (n) => Array.from({ length: n * 3 }, () => 1);
  let r = clean({ points: bad(100) }, { maxPoints: 10 });
  assert.equal(r.msg.points.length, 0); assert.deepEqual(kinds(r), { points_point: 40 });
  r = clean({ points: [...bad(35), ...good(5)] }, { maxPoints: 10 });
  assert.equal(r.msg.points.length, 15); assert.deepEqual(kinds(r), { points_point: 35 });
  r = clean({ points: [...bad(41), ...good(5)] }, { maxPoints: 10 });
  assert.equal(r.msg.points.length, 0); assert.deepEqual(kinds(r), { points_point: 40 });
  r = clean({ points: [...bad(10), ...good(30)] }, { maxPoints: 10 });
  assert.equal(r.msg.points.length, 30); assert.deepEqual(kinds(r), { points_point: 10 });
});

test('opts.maxPoints that is not a positive finite number falls back to 30000 and never throws', () => {
  const flat = Array.from({ length: 31000 * 3 }, () => 1);
  for (const v of [-1, -1e9, NaN, 'x', '10', Infinity, -Infinity, 0, -0, null, undefined, {}, [], true, [5], () => 5]) {
    let r;
    assert.doesNotThrow(() => { r = clean({ points: flat }, { maxPoints: v }); }, String(v));
    assert.equal(r.msg.points.length, MAXP * 3, `maxPoints ${String(v)}`); assert.equal(r.bad.total, 0);
  }
  assert.equal(clean({ points: flat }).msg.points.length, MAXP * 3);
  assert.equal(clean({ points: flat }, {}).msg.points.length, MAXP * 3);
  // a positive fraction is a number: it is floored (1.5 -> 1 point)
  const frac = clean({ points: [1, 2, 3, 4, 5, 6, 7, 8, 9] }, { maxPoints: 1.5 });
  assert.deepEqual(Array.from(frac.msg.points), [1, 2, 3]); assert.equal(frac.bad.total, 0);
  assert.equal(clean({ points: flat }, { maxPoints: 0.5 }).msg.points.length, MAXP * 3);   // floors to 0 -> not a usable cap -> the default
  assert.doesNotThrow(() => clean({ points: [1, 2, 3] }, null));   // a null options argument is the same as none
  assert.equal(clean({ points: flat }, { maxPoints: 20000.9 }).msg.points.length, 60000);
});

// ------------------------------------------------------------------------------------------------ read once, never throw

/** Returns [plain, withGetter, state]: `plain` has `first` at `path`; `withGetter` answers `first` on the first read and `later` ever after. */
function flipPair(plain, path, first, later) {
  const build = (getter) => {
    const copy = structuredClone(plain);
    let node = copy;
    for (const k of path.slice(0, -1)) node = node[k];
    const last = path[path.length - 1];
    const state = { reads: 0 };
    if (getter) Object.defineProperty(node, last, { enumerable: true, configurable: true, get() { state.reads++; return state.reads === 1 ? first : later; } });
    else node[last] = first;
    return [copy, state];
  };
  return [build(false)[0], ...build(true)];
}

test('a getter that changes its answer on the second read cannot put NaN (or anything else) into the output - object fields', () => {
  const rawObj = () => ({ id: 1, cls: 'car', x: 10, y: 2, yaw: 0.1, l: 4.5, w: 1.9, h: 1.5, vx: 3, vy: -0.5 });
  const pairs = {
    id: [[1, NaN], [NaN, 1], [1, 'x'], [7, 1e9]], cls: [['car', NaN], [NaN, 'car'], ['car', 5]],
    x: [[10, NaN], [NaN, 10], [10, Infinity], [10, 1e9], [1e9, 10]], y: [[2, NaN], [NaN, 2], [2, 1e9]],
    yaw: [[0.1, NaN], [NaN, 0.1], [0.1, 1e9], [1e9, 0.1]],
    l: [[4.5, NaN], [NaN, 4.5], [4.5, 1e-300]], w: [[1.9, NaN], [NaN, 1.9], [1.9, 1e9]], h: [[1.5, NaN], [NaN, 1.5], [1e-300, 1.5]],
    vx: [[3, NaN], [NaN, 3], [3, 1e9]], vy: [[-0.5, NaN], [NaN, -0.5], [-0.5, Infinity]],
  };
  for (const [key, list] of Object.entries(pairs)) {
    for (const [first, later] of list) {
      const [plain, withGetter, state] = flipPair({ objects: [rawObj(), { id: 2, x: 5, y: 5 }] }, ['objects', 0, key], first, later);
      const got = cleanMessage(withGetter);
      checkOut(got);
      assert.deepEqual(got, cleanMessage(plain), `object.${key}: ${String(first)} then ${String(later)} must give the first-read answer`);
      assert.equal(state.reads, 1, `object.${key} read ${state.reads} times`);
    }
  }
  // the concrete case from the spec: x is 10 on the first read and NaN on the second
  const [, g] = flipPair({ objects: [rawObj()] }, ['objects', 0, 'x'], 10, NaN);
  assert.equal(cleanMessage(g).msg.objects[0].x, 10);
});

test('a flipping getter - the other places: lights, lanes, ego, and the top-level lists', () => {
  const full = () => ({ ego: { speed: 10, steer: 0.1, length: 4.7, width: 1.9 }, objects: [{ id: 1, x: 1, y: 1 }], lanes: [{ type: 'dashed', pts: [[0, 0], [1, 1]] }, [[0, 0], [2, 2]]],
    path: [[0, 0], [1, 1]], lights: [{ x: 1, y: 2, state: 'red' }], points: [1, 2, 3] });
  const places = [
    [['lights', 0, 'x'], 1, NaN], [['lights', 0, 'x'], NaN, 1], [['lights', 0, 'y'], 2, NaN], [['lights', 0, 'state'], 'red', NaN], [['lights', 0, 'state'], 'blue', 'red'],
    [['lanes', 0, 'type'], 'dashed', 5], [['lanes', 0, 'type'], 5, 'dashed'], [['lanes', 0, 'pts'], [[0, 0], [1, 1]], [[NaN, 0], [1, 1]]], [['lanes', 0, 'pts'], 5, [[0, 0], [1, 1]]],
    [['ego', 'speed'], 10, NaN], [['ego', 'speed'], NaN, 10], [['ego', 'steer'], 0.1, NaN], [['ego', 'steer'], NaN, 0.1], [['ego', 'length'], 4.7, NaN], [['ego', 'width'], 1.9, NaN], [['ego', 'width'], NaN, 1.9],
    [['objects'], [{ id: 1, x: 1, y: 1 }], [{ id: 1, x: NaN, y: 1 }]], [['lanes'], [[[0, 0], [1, 1]]], [[[NaN, 0], [1, 1]]]], [['path'], [[0, 0], [1, 1]], [[NaN, 0]]],
    [['lights'], [{ x: 1, y: 2 }], [{ x: NaN, y: 2 }]], [['points'], [1, 2, 3], [NaN, NaN, NaN]], [['ego'], { speed: 3 }, { speed: NaN }], [['objects'], 5, [{ id: 1, x: 1, y: 1 }]],
  ];
  for (const [path, first, later] of places) {
    const [plain, withGetter, state] = flipPair(full(), path, first, later);
    const got = cleanMessage(withGetter);
    checkOut(got);
    assert.deepEqual(got, cleanMessage(plain), `${path.join('.')}: ${JSON.stringify(first)} then ${JSON.stringify(later)}`);
    assert.equal(state.reads, 1, `${path.join('.')} read ${state.reads} times`);
  }
});

test('a getter that throws -> { msg: null, kinds: { message_unreadable: 1 } } and no throw, wherever it sits', () => {
  const boom = () => { throw new Error('boom'); };
  const withGetter = (obj, key) => Object.defineProperty(obj, key, { enumerable: true, configurable: true, get: boom });
  const raws = [
    withGetter({}, 'objects'), withGetter({}, 'lanes'), withGetter({}, 'path'), withGetter({}, 'lights'), withGetter({}, 'points'), withGetter({}, 'ego'),
    { ego: withGetter({}, 'speed') }, { ego: withGetter({}, 'steer') }, { ego: withGetter({}, 'length') },
    { objects: [withGetter({ id: 1, x: 1, y: 1 }, 'x')] }, { objects: [withGetter({ id: 1, x: 1, y: 1 }, 'id')] }, { objects: [withGetter({ id: 1, x: 1, y: 1 }, 'vx')] },
    { objects: [withGetter({ id: 1, x: 1, y: 1 }, 'l')] }, { objects: [withGetter({ id: 1, x: 1, y: 1 }, 'cls')] }, { objects: [withGetter({ id: 1, x: 1, y: 1 }, 'yaw')] },
    { lights: [withGetter({ x: 1, y: 1 }, 'state')] }, { lights: [withGetter({ x: 1, y: 1 }, 'x')] },
    { lanes: [withGetter({}, 'pts')] }, { lanes: [withGetter({ pts: [[0, 0], [1, 1]] }, 'type')] },
    { lanes: [[[0, 0], withGetter([0, 0], '1')]] }, { path: [withGetter([0, 0], '0')] }, { points: withGetter([1, 2, 3], '1') },
    { objects: new Proxy([], { get: boom }) }, { lanes: new Proxy([], { get: boom }) }, { points: new Proxy([1, 2, 3], { get: boom }) },
    { objects: [new Proxy({}, { get: boom })] },
  ];
  for (const [i, raw] of raws.entries()) {
    let r;
    assert.doesNotThrow(() => { r = cleanMessage(raw); }, `case ${i}`);
    assert.equal(r.msg, null, `case ${i}`);
    assert.deepEqual(r.bad.kinds, { message_unreadable: 1 }, `case ${i}`);
    assert.equal(r.bad.total, 1);
    checkOut(r);
  }
  // a revoked proxy is unreadable too (Array.isArray throws on it), as the whole message and as a list
  const { proxy, revoke } = Proxy.revocable({}, {}); revoke();
  const rev = Proxy.revocable([], {}); rev.revoke();
  for (const raw of [proxy, { objects: rev.proxy }, { lanes: [rev.proxy] }]) {
    const r = cleanMessage(raw);
    assert.equal(r.msg, null); assert.deepEqual(r.bad.kinds, { message_unreadable: 1 });
  }
  // nothing sticks: the next call is fine
  assert.equal(cleanMessage(base()).bad.total, 0);
});

test('a throwing getter in a LATER entry still gives message_unreadable (partial work is not returned)', () => {
  const o = { id: 2, x: 1, y: 1 }; Object.defineProperty(o, 'vx', { enumerable: true, get() { throw new Error('late'); } });
  const r = cleanMessage({ ego: { speed: 5 }, objects: [{ id: 1, x: 1, y: 1 }, o], path: [[0, 0]] });
  assert.equal(r.msg, null); assert.deepEqual(r.bad.kinds, { message_unreadable: 1 });
});

test('sparse arrays of length 4294967295 as path / objects / lanes / lights / points / a lane point list return in under 1500 ms', () => {
  // Non-JSON input. Each case runs in its own child process that is killed after 20 s, so an unbounded loop in
  // cleanMessage fails this test instead of hanging the runner.
  const url = new URL('../sanitize.js', import.meta.url).href;
  const code = `
    import { cleanMessage } from ${JSON.stringify(url)};
    const sparse = () => { const a = []; a.length = 4294967295; return a; };
    const which = process.argv[1];
    const raw = which === 'lanepoints' ? { lanes: [sparse()] } : { [which]: sparse() };
    const t0 = performance.now();
    const r = cleanMessage(raw);
    const ms = performance.now() - t0;
    console.log(JSON.stringify({ ms, kinds: r.bad.kinds, ok: r.msg !== null, points: r.msg && (r.msg.points === null ? null : r.msg.points.length) }));`;
  const expected = {
    path: { path_too_long: 1, path_point: 1 },
    objects: { object_too_many: 1, object: LIMITS.objects * LIMITS.scan },
    lanes: { lane_too_many: 1, lane: LIMITS.lanes },
    lights: { light_too_many: 1, light: LIMITS.lights * LIMITS.scan },
    points: { points_point: MAXP * LIMITS.scan },
    lanepoints: { lane_too_long: 1, lane_point: LIMITS.lanePoints },
  };
  for (const which of Object.keys(expected)) {
    const child = spawnSync(process.execPath, ['--disable-warning=MODULE_TYPELESS_PACKAGE_JSON', '--input-type=module', '-e', code, which], { timeout: 20000, killSignal: 'SIGKILL', encoding: 'utf8' });
    assert.equal(child.error, undefined, `${which}: child did not finish in 20 s (${child.error && child.error.message})`);
    assert.equal(child.status, 0, `${which}: ${child.stderr}`);
    const res = JSON.parse(child.stdout);
    assert.ok(res.ms < FAST, `${which}: cleanMessage took ${res.ms.toFixed(0)} ms`);
    assert.ok(res.ok, `${which}: message dropped`);
    assert.deepEqual(res.kinds, expected[which], which);
    if (which === 'points') assert.equal(res.points, 0);
  }
});

// ------------------------------------------------------------------------------------------------ 6. performance

const FAST = 1500;
function fast(name, build, run, expect) {
  test(`performance: ${name} finishes in under ${FAST} ms`, () => {
    const input = build();
    const t = ms(() => run(input));
    assert.ok(t.ms < FAST, `${name} took ${t.ms.toFixed(0)} ms`);
    if (expect) expect(t.r);
  });
}

fast('points array of 2 million elements', () => Array.from({ length: 2_000_000 }, (_, i) => (i % 1000) * 0.5), (pts) => clean({ points: pts }),
  (r) => { assert.equal(r.msg.points.length, MAXP * 3); assert.deepEqual(kinds(r), { points_length: 1 }); });   // 2e6 is not a multiple of 3; the cut itself is silent
fast('2 million points of which every one is invalid', () => new Array(2_000_000).fill(NaN), (pts) => clean({ points: pts }),
  (r) => { assert.equal(r.msg.points.length, 0); assert.equal(kinds(r).points_point, MAXP * LIMITS.scan); });   // the scan stops after maxPoints*4 triples
fast('2 million strings in points', () => new Array(2_000_000).fill('x'), (pts) => clean({ points: pts }), (r) => assert.equal(r.msg.points.length, 0));
fast('100000 lanes of two points', () => Array.from({ length: 100000 }, () => [[0, 0], [1, 1]]), (lanes) => clean({ lanes }),
  (r) => { assert.equal(r.msg.lanes.length, LIMITS.lanes); assert.ok(kinds(r).lane_too_many >= 1); });
fast('100000 empty lanes', () => Array.from({ length: 100000 }, () => []), (lanes) => clean({ lanes }), (r) => assert.deepEqual(r.msg.lanes, []));
fast('100000 junk lanes', () => Array.from({ length: 100000 }, (_, i) => (i % 2 ? null : 'x')), (lanes) => clean({ lanes }), (r) => assert.deepEqual(kinds(r), { lane: LIMITS.lanes, lane_too_many: 1 }));   // only the first 64 lanes are read
fast('one lane of 1e6 points', () => Array.from({ length: 1_000_000 }, (_, i) => [i * 0.001, 0]), (pts) => clean({ lanes: [pts] }),
  (r) => { assert.equal(r.msg.lanes[0].pts.length, LIMITS.lanePoints); assert.ok(kinds(r).lane_too_long >= 1); });
fast('one lane of 1e6 invalid points', () => new Array(1_000_000).fill(null), (pts) => clean({ lanes: [pts] }),
  (r) => { assert.deepEqual(r.msg.lanes, []); assert.ok(r.bad.total >= LIMITS.lanePoints); });
fast('one lane of 1e6 infinite points', () => Array.from({ length: 1_000_000 }, () => [Infinity, -Infinity]), (pts) => clean({ lanes: [pts] }),
  (r) => assert.deepEqual(r.msg.lanes, []));
fast('path of 1e6 points', () => Array.from({ length: 1_000_000 }, (_, i) => [i % 900, 0]), (path) => clean({ path }),
  (r) => { assert.equal(r.msg.path.length, LIMITS.pathPoints); assert.ok(kinds(r).path_too_long >= 1); });
fast('objects array of 1e6 distinct valid entries', () => Array.from({ length: 1_000_000 }, (_, i) => ({ id: i, cls: 'car', x: i % 900, y: 0 })), (objects) => clean({ objects }),
  (r) => { assert.equal(r.msg.objects.length, LIMITS.objects); assert.ok(kinds(r).object_too_many >= 1); });
fast('objects array of 1e6 junk entries', () => new Array(1_000_000).fill(null), (objects) => clean({ objects }), (r) => assert.deepEqual(kinds(r), { object: LIMITS.objects * LIMITS.scan, object_too_many: 1 }));
fast('objects array of 1e6 duplicates of one object', () => { const o = { id: 1, x: 1, y: 1 }; return new Array(1_000_000).fill(o); }, (objects) => clean({ objects }),
  (r) => { assert.equal(r.msg.objects.length, 1); assert.deepEqual(kinds(r), { object_duplicate: LIMITS.objects * LIMITS.scan - 1, object_too_many: 1 }); });
fast('lights array of 1e6', () => Array.from({ length: 1_000_000 }, () => ({ x: 1, y: 1, state: 'red' })), (lights) => clean({ lights }),
  (r) => { assert.equal(r.msg.lights.length, LIMITS.lights); assert.ok(kinds(r).light_too_many >= 1); });
fast('lanes nested 50000 levels deep (only two levels are read)', () => {
  let deep = [];
  for (let i = 0; i < 50000; i++) deep = [deep];
  return deep;
}, (deep) => clean({ lanes: [deep, [deep, deep], { pts: [deep, deep] }], path: [deep], objects: [deep, { id: deep, x: deep, y: deep }], lights: [deep], points: [deep, deep, deep], ego: deep }),
(r) => { assert.deepEqual(r.msg.lanes, []); assert.deepEqual(r.msg.objects, []); assert.equal(r.msg.points.length, 0); });
fast('objects nested 50000 levels deep inside fields', () => {
  let deep = {};
  for (let i = 0; i < 50000; i++) deep = { a: deep };
  return deep;
}, (deep) => clean({ objects: [{ id: 1, x: 1, y: 1, cls: deep, yaw: deep, l: deep, vx: deep }], ego: { speed: deep, steer: deep }, lanes: [{ pts: deep }], t: deep }),
(r) => { assert.equal(r.msg.objects.length, 1); assert.equal(r.msg.ego.speed, null); });
fast('50 MB-class sparse junk: 3 million-element sparse array as points', () => new Array(3_000_000), (pts) => clean({ points: pts }),
  (r) => { assert.equal(r.msg.points.length, 0); assert.equal(kinds(r).points_point, MAXP * LIMITS.scan); });

test(`performance: a 5 MB string for parseFeed finishes in under ${FAST} ms`, () => {
  const long = 'x'.repeat(5 * 1024 * 1024);
  const cases = [
    JSON.stringify({ objects: [{ id: long, x: 1, y: 1 }] }),                       // valid JSON, one huge string
    JSON.stringify({ objects: [{ id: 1, x: 1, y: 1, cls: long }] }) + ' ',
    long,                                                                         // 5 MB of garbage
    '{"a":"' + 'NaN '.repeat(1_300_000) + '"}',                                   // NaN only inside a string
    '[' + 'NaN,'.repeat(1_300_000) + 'NaN]',                                      // 1.3 M real NaN literals
    '{"a":"' + '\\"NaN\\" '.repeat(600_000) + '"}',                               // escapes before NaN
  ];
  for (const text of cases) {
    const t = ms(() => { try { return parseFeed(text); } catch (e) { return e; } });
    assert.ok(t.ms < FAST, `parseFeed of ${(text.length / 1e6).toFixed(1)} MB took ${t.ms.toFixed(0)} ms`);
  }
  assert.throws(() => parseFeed(long), SyntaxError);
  const rep = parseFeed(cases[4]);
  assert.equal(rep.repaired, true); assert.equal(rep.value.length, 1_300_001);
  const c = ms(() => clean({ objects: [{ id: long, x: 1, y: 1, cls: long }] }));
  assert.ok(c.ms < FAST);
  assert.equal(c.r.msg.objects.length, 0);                                          // id longer than 128 -> dropped
  assert.deepEqual(kinds(c.r), { object_id: 1 });
});

test('performance: a 5 MB cls string is accepted as a string (cls has no length limit) without cost', () => {
  const t = ms(() => clean({ objects: [{ id: 1, x: 1, y: 1, cls: 'y'.repeat(5 * 1024 * 1024) }] }));
  assert.ok(t.ms < FAST);
  assert.equal(t.r.msg.objects.length, 1);
});

// ------------------------------------------------------------------------------------------------ round-2 review follow-ups

test('too many objects / lights is tallied once, whether the list is just over the cap or far over the scan limit', () => {
  const objs = (n) => Array.from({ length: n }, (_, i) => ({ id: i, x: 1, y: 1 }));
  const lights = (n) => Array.from({ length: n }, () => ({ x: 1, y: 1, state: 'red' }));
  for (const n of [201, 1000, 100000]) {
    const r = cleanMessage({ objects: objs(n) });
    assert.equal(r.msg.objects.length, LIMITS.objects); assert.deepEqual(r.bad.kinds, { object_too_many: 1 }, `objects ${n}`);
  }
  for (const n of [65, 1000, 100000]) {
    const r = cleanMessage({ lights: lights(n) });
    assert.equal(r.msg.lights.length, LIMITS.lights); assert.deepEqual(r.bad.kinds, { light_too_many: 1 }, `lights ${n}`);
  }
});

test('lane and path points are read once: a getter that flips cannot put an out-of-range value in', () => {
  for (const make of [(pt) => ({ path: [pt, [5, 5]] }), (pt) => ({ lanes: [[pt, [5, 5]]] })]) {
    const pt = [];
    let reads = 0;
    Object.defineProperty(pt, 0, { get() { return reads++ % 2 ? 1e9 : 1; } });
    pt[1] = 2;
    const r = cleanMessage(make(pt));
    const first = r.msg.path.length ? r.msg.path[0] : r.msg.lanes[0].pts[0];
    assert.ok(Math.abs(first[0]) <= LIMITS.pos && Math.abs(first[1]) <= LIMITS.pos);
  }
});

test('object cls: longer than the id limit -> "unknown" + object_field', () => {
  const r = cleanMessage({ objects: [{ id: 1, x: 0, y: 0, cls: 'a'.repeat(LIMITS.idLength + 1) }, { id: 2, x: 0, y: 0, cls: 'a'.repeat(LIMITS.idLength) }] });
  assert.deepEqual(r.msg.objects.map((o) => o.cls.length), [7, LIMITS.idLength]);
  assert.deepEqual(r.bad.kinds, { object_field: 1 });
});

// ------------------------------------------------------------------------------------------------ 8. the optional ground grid

/** A valid ground grid (the contract's example size): nx*ny characters, `fill` everywhere unless a function gives each cell's char. */
const ground = (over = {}, fill = '1') => {
  const g = { seq: 7, x0: -20, y0: -12, cell: 0.5, nx: 80, ny: 48, ...over };
  if (!('rows' in over)) g.rows = typeof fill === 'function' ? Array.from({ length: g.nx * g.ny }, (_, k) => fill(k)).join('') : fill.repeat(g.nx * g.ny);
  return g;
};
const withGround = (g) => ({ ...base(), ground: g });

test('ground: a valid grid is returned as is, with a zero tally and the rest of the message untouched', () => {
  const g = ground({}, (k) => String.fromCharCode(48 + (k % 16)));          // every legal character occurs
  const plain = clean(base());
  const r = clean(withGround(g));
  assert.equal(r.bad.total, 0);
  assert.deepEqual(r.msg.ground, g);
  assert.notEqual(r.msg.ground, g, 'a new object, not the input');
  for (const k of ['ego', 'objects', 'lanes', 'path', 'lights']) assert.deepEqual(r.msg[k], plain.msg[k], k);
  assert.deepEqual(Array.from(r.msg.points), Array.from(plain.msg.points));
});

test('ground: absent, undefined or null means "no change": no key in the output and no tally', () => {
  for (const m of [base(), { ...base(), ground: undefined }, { ...base(), ground: null }]) {
    const r = clean(m);
    assert.ok(!('ground' in r.msg));
    assert.equal(r.bad.total, 0);
  }
});

test('ground: seq is optional (absent / null -> null), any integer is kept, a non-integer drops the grid', () => {
  const noSeq = ground(); delete noSeq.seq;
  assert.equal(clean(withGround(noSeq)).msg.ground.seq, null);
  assert.equal(clean(withGround(ground({ seq: null }))).msg.ground.seq, null);
  for (const seq of [0, 1, -3, 2 ** 31, 12345678]) assert.equal(clean(withGround(ground({ seq }))).msg.ground.seq, seq);
  for (const seq of [NaN, Infinity, -Infinity, 1.5, '3', '', true, {}, [], [1]]) {
    const r = clean(withGround(ground({ seq })));
    assert.ok(!('ground' in r.msg), `seq ${String(seq)}`);
    assert.deepEqual(kinds(r), { ground: 1 }, `seq ${String(seq)}`);
  }
});

test('ground: origin x0 / y0 within +-200 is kept (edges included), beyond it drops the grid', () => {
  for (const v of [200, -200, 0, 199.999, -12.5]) {
    const r = clean(withGround(ground({ x0: v, y0: -v })));
    assert.equal(r.msg.ground.x0, v); assert.equal(r.msg.ground.y0, -v); assert.equal(r.bad.total, 0);
  }
  for (const key of ['x0', 'y0']) {
    for (const v of [200.0001, -200.0001, 201, 1e9, Infinity, -Infinity, NaN, '5', null, undefined, true, [], {}]) {
      const r = clean(withGround({ ...ground(), [key]: v }));
      assert.ok(!('ground' in r.msg), `${key}=${String(v)}`);
      assert.deepEqual(kinds(r), { ground: 1 }, `${key}=${String(v)}`);
    }
  }
});

test('ground: cell 0.1 .. 5 is kept (edges included), 0.05 / 0.0999 / 5.1 / 0 / negative / non-numbers drop the grid', () => {
  for (const cell of [0.1, 0.5, 1, 5, 4.999]) assert.equal(clean(withGround(ground({ cell }))).msg.ground.cell, cell);
  for (const cell of [0.05, 0.0999, 5.1, 5.0001, 0, -0.5, -5, Infinity, NaN, '0.5', null, undefined, true, [0.5], {}]) {
    const r = clean(withGround(ground({ cell })));
    assert.ok(!('ground' in r.msg), `cell=${String(cell)}`);
    assert.deepEqual(kinds(r), { ground: 1 }, `cell=${String(cell)}`);
  }
});

test('ground: nx and ny are integers 1..400; 0, 401, 1.5, negative, non-numbers drop the grid (even with a matching rows string)', () => {
  for (const [nx, ny] of [[1, 1], [400, 100], [100, 400], [2, 3], [200, 200], [1, 400], [400, 1]]) {
    const r = clean(withGround(ground({ nx, ny })));
    assert.deepEqual([r.msg.ground.nx, r.msg.ground.ny], [nx, ny]);
    assert.equal(r.bad.total, 0);
  }
  for (const key of ['nx', 'ny']) {
    for (const v of [0, -1, 401, 1.5, 79.9999, 1e9, Infinity, NaN, '80', null, undefined, true, [80], {}]) {
      const other = key === 'nx' ? 'ny' : 'nx';
      const g = { ...ground({ [other]: 4 }, ''), [key]: v };
      g.rows = '1'.repeat(Number.isFinite(v) && v >= 0 && v < 5000 ? Math.round(v) * 4 : 4);   // a rows string that fits as well as it can
      const r = clean(withGround(g));
      assert.ok(!('ground' in r.msg), `${key}=${String(v)}`);
      assert.equal(r.bad.total, 1, `${key}=${String(v)} ${JSON.stringify(kinds(r))}`);
    }
  }
});

test('ground: nx*ny at most 40000: 200x200 and 400x100 pass, 400x101 / 201x200 / 400x400 do not (their rows are the right length)', () => {
  for (const [nx, ny] of [[200, 200], [400, 100], [100, 400]]) assert.equal(clean(withGround(ground({ nx, ny }))).bad.total, 0, `${nx}x${ny}`);
  for (const [nx, ny] of [[400, 101], [201, 200], [101, 400], [400, 400]]) {
    const g = ground({ nx, ny });
    assert.equal(g.rows.length, nx * ny);
    const r = clean(withGround(g));
    assert.ok(!('ground' in r.msg), `${nx}x${ny}`);
    assert.deepEqual(kinds(r), { ground: 1 }, `${nx}x${ny}`);
  }
});

test('ground: rows must be exactly nx*ny characters (one too few / one too many / empty drop the grid, kind ground_rows)', () => {
  const full = ground();
  for (const rows of [full.rows.slice(1), full.rows + '1', full.rows.slice(0, 1), '', full.rows + full.rows, full.rows.slice(0, -1) + '10']) {
    const r = clean(withGround({ ...full, rows }));
    assert.ok(!('ground' in r.msg), `length ${rows.length}`);
    assert.deepEqual(kinds(r), { ground_rows: 1 }, `length ${rows.length}`);
  }
});

test('ground: only characters 48..63 are legal; 47 ("/") and 64 ("@") anywhere (first, middle, last) drop the grid', () => {
  const full = ground();
  const put = (i, ch) => full.rows.slice(0, i) + ch + full.rows.slice(i + 1);
  for (const ch of ['/', '@', ' ', '\0', '\n', 'A', 'a', 'é', 'İ', 'あ', '😀'.slice(0, 1), String.fromCharCode(47), String.fromCharCode(64)]) {
    for (const i of [0, 1234, full.rows.length - 1]) {
      const r = clean(withGround({ ...full, rows: put(i, ch) }));
      assert.ok(!('ground' in r.msg), `char ${ch.charCodeAt(0)} at ${i}`);
      assert.deepEqual(kinds(r), { ground_rows: 1 }, `char ${ch.charCodeAt(0)} at ${i}`);
    }
  }
  for (const ch of ['0', '?', ':', ';', '<', '=', '>', '9']) {          // 48, 63 and the characters between '9' and '?'
    for (const i of [0, 1234, full.rows.length - 1]) assert.equal(clean(withGround({ ...full, rows: put(i, ch) })).bad.total, 0, `char ${ch} at ${i}`);
  }
});

test('ground: rows that is not a string drops the grid (kind ground_rows)', () => {
  for (const rows of [123, null, undefined, true, ['1'.repeat(3840)], Array.from('1'.repeat(3840)), { length: 3840 }, new String('1'.repeat(3840)), new Uint8Array(3840).fill(49)]) {
    const r = clean(withGround({ ...ground(), rows }));
    assert.ok(!('ground' in r.msg));
    assert.deepEqual(kinds(r), { ground_rows: 1 }, String(rows).slice(0, 20));
  }
  const noRows = ground(); delete noRows.rows;
  assert.deepEqual(kinds(clean(withGround(noRows))), { ground_rows: 1 });
});

test('ground: a field that is not an object (array, number, string, boolean) is tallied once and dropped', () => {
  for (const g of [[], [1, 2, 3], ['1'], 5, 0, 'rows', '', true, false, () => 1]) {
    const r = clean(withGround(g));
    assert.ok(!('ground' in r.msg));
    assert.deepEqual(kinds(r), { ground: 1 }, String(g));
  }
});

test('ground: a bad grid is dropped as a whole and the rest of the message is unaffected', () => {
  const plain = clean(base());
  for (const bad of [ground({ cell: 9 }), { ...ground(), nx: 81 }, { ...ground(), rows: 'x' }, 'nope', ground({ x0: NaN })]) {
    const r = clean(withGround(bad));
    assert.ok(!('ground' in r.msg));
    assert.equal(r.bad.total, 1);
    for (const k of ['ego', 'objects', 'lanes', 'path', 'lights']) assert.deepEqual(r.msg[k], plain.msg[k], k);
    assert.deepEqual(Array.from(r.msg.points), Array.from(plain.msg.points));
  }
});

test('ground: counted next to other drops: each kind separately, nothing else changes', () => {
  const m = withGround({ ...ground(), rows: 'short' });
  m.objects.push({ id: 'bad', x: NaN, y: 0 });
  const r = clean(m);
  assert.deepEqual(kinds(r), { object_pose: 1, ground_rows: 1 });
  assert.equal(r.bad.total, 2);
  const m2 = withGround(ground({ nx: 0 }));
  m2.objects.push({ id: 'bad', x: NaN, y: 0 });
  assert.deepEqual(kinds(clean(m2)), { object_pose: 1, ground: 1 });
});

test('ground: through parseFeed a NaN / Infinity in a ground number drops the grid ("ground"), the rest of the text is read', () => {
  const text = (over) => JSON.stringify({ ego: { speed: 3 }, objects: [{ id: 'a', x: 1, y: 1 }], ground: ground(over) });
  for (const key of ['x0', 'y0', 'cell', 'nx', 'ny', 'seq']) {
    for (const lit of ['NaN', 'Infinity', '-Infinity']) {
      const t = text({ [key]: 12345 }).replace('12345', lit);
      const parsed = parseFeed(t);
      assert.equal(parsed.repaired, true, `${key}=${lit}`);
      const r = clean(parsed.value);
      assert.ok(!('ground' in r.msg), `${key}=${lit}`);
      assert.equal(r.bad.kinds.ground, 1, `${key}=${lit} ${JSON.stringify(kinds(r))}`);
      assert.deepEqual(r.msg.objects.map((o) => o.id), ['a']);
    }
  }
  // the grid as such survives a text round trip
  const ok = clean(parseFeed(text({})).value);
  assert.deepEqual(ok.msg.ground, ground());
});

test('ground: a 10 MB rows string (or a 10 MB string in any other ground field) is refused quickly, by its length', () => {
  const huge = '1'.repeat(10 * 1024 * 1024);
  const cases = [
    [{ ...ground(), rows: huge }, { ground_rows: 1 }],
    [{ ...ground(), rows: '@'.repeat(10 * 1024 * 1024) }, { ground_rows: 1 }],
    [{ ...ground({ nx: 400, ny: 100 }), rows: huge }, { ground_rows: 1 }],
    [{ ...ground(), x0: huge }, { ground: 1 }],
    [{ ...ground(), seq: huge }, { ground: 1 }],
    [{ ...ground(), nx: huge }, { ground: 1 }],
  ];
  for (const [g, expect] of cases) {
    const t = ms(() => clean(withGround(g)));
    assert.ok(t.ms < 200, `took ${t.ms.toFixed(0)} ms`);
    assert.ok(!('ground' in t.r.msg));
    assert.deepEqual(kinds(t.r), expect);
  }
  // and a valid maximum grid (40000 characters, every one needing a look) is cheap too
  const t = ms(() => clean(withGround(ground({ nx: 200, ny: 200 }, (k) => String.fromCharCode(48 + (k % 16))))));
  assert.ok(t.ms < 100, `valid 200x200 grid took ${t.ms.toFixed(0)} ms`);
  assert.equal(t.r.bad.total, 0);
});

test('ground: every field is read once (a getter that changes its answer cannot give an inconsistent grid)', () => {
  let reads = 0;
  const g = ground({ nx: 2, ny: 3 }, '1');
  Object.defineProperty(g, 'nx', { enumerable: true, get() { return reads++ % 2 ? 3 : 2; } });
  const r = clean(withGround(g));              // checkGround inside: rows.length === nx*ny whichever answer was read
  assert.equal(reads, 1, 'nx read exactly once');
  for (const key of ['x0', 'y0', 'cell', 'ny', 'seq', 'rows']) {
    let n = 0;
    const h = ground({ nx: 2, ny: 3 }, '1');
    const v = h[key];
    Object.defineProperty(h, key, { enumerable: true, get() { n++; return v; } });
    clean(withGround(h));
    assert.equal(n, 1, `${key} read ${n} times`);
  }
  assert.ok(r);
});

test('ground: a getter that throws inside the grid gives message_unreadable and no exception, like anywhere else', () => {
  const g = ground();
  Object.defineProperty(g, 'rows', { enumerable: true, get() { throw new Error('boom'); } });
  const r = cleanMessage(withGround(g));
  assert.equal(r.msg, null);
  assert.deepEqual(r.bad.kinds, { message_unreadable: 1 });
});

test('ground: extra keys in the grid are not copied, and the input grid is never modified', () => {
  const g = deepFreeze(ground({ extra: 'x', cells: [1, 2, 3], palette: {} }));
  const r = clean(withGround(g));
  assert.deepEqual(Object.keys(r.msg.ground).sort(), ['cell', 'nx', 'ny', 'rows', 'seq', 'x0', 'y0']);
});

test('ground: junk of every shape in the ground slot never throws and never leaves a half-valid grid', () => {
  const junk = [...BAD_NUM, null, undefined, [[]], [{ x0: 1 }], { rows: '1' }, { nx: 1, ny: 1 }, { nx: 1, ny: 1, rows: '1' }, { nx: 1, ny: 1, rows: '1', x0: 0, y0: 0 },
    { nx: 1, ny: 1, rows: '1', x0: 0, y0: 0, cell: 1 }, Object.create(null), new Map(), new Date(0), /x/, new Float32Array(4)];
  for (const j of junk) {
    const r = cleanMessage({ ...base(), ground: j });
    checkOut(r, MAXP, { ...base(), ground: j });
  }
  // the smallest valid grid
  assert.deepEqual(clean(withGround({ nx: 1, ny: 1, rows: '?', x0: 0, y0: 0, cell: 0.1 })).msg.ground, { seq: null, nx: 1, ny: 1, rows: '?', x0: 0, y0: 0, cell: 0.1 });
});

test('ground: the limits are published in LIMITS (the contract, in one place)', () => {
  assert.equal(LIMITS.groundOrigin, 200);
  assert.deepEqual(LIMITS.groundCell, [0.1, 5]);
  assert.equal(LIMITS.groundDim, 400);
  assert.equal(LIMITS.groundCells, 40000);
});

test('ground: a grid together with every other field at its cap still comes out whole (no interference between the lists)', () => {
  const m = withGround(ground({ nx: 100, ny: 100 }, (k) => String.fromCharCode(48 + (k % 16))));
  m.lanes = Array.from({ length: 70 }, () => [[0, 0], [1, 1]]);
  m.objects = Array.from({ length: 300 }, (_, i) => ({ id: i, x: 1, y: 1 }));
  const r = clean(m);
  assert.equal(r.msg.ground.rows.length, 10000);
  assert.deepEqual(Object.keys(kinds(r)).sort(), ['lane_too_many', 'object_too_many']);
});

test('ground: a non-integer size is refused as "ground" even when rows happens to have nx*ny characters; arrays / functions carrying the fields are not grids', () => {
  for (const [nx, ny] of [[1.5, 4], [2.5, 2], [4, 1.5], [0.5, 2], [79.5, 2]]) {
    const r = clean(withGround({ ...ground(), nx, ny, rows: '1'.repeat(nx * ny) }));
    assert.ok(!('ground' in r.msg), `${nx}x${ny}`);
    assert.deepEqual(kinds(r), { ground: 1 }, `${nx}x${ny}`);
  }
  for (const wrap of [(g) => Object.assign([], g), (g) => Object.assign(() => 1, g), (g) => Object.assign([1, 2], g)]) {
    const r = clean(withGround(wrap(ground())));
    assert.ok(!('ground' in r.msg));
    assert.deepEqual(kinds(r), { ground: 1 });
  }
});

test('ground: the simulator never sends a grid, so the viewer\'s layer stays hidden for it (no "ground" key in what it emits or in the cleaned output)', () => {
  for (const noise of [true, false]) {
    const sim = new Sim(() => {}, { noise });
    for (let i = 0; i < 100; i++) {
      const input = sim.step(0.1);
      assert.ok(!('ground' in input), 'sim input');
      const r = clean(input);
      assert.ok(!('ground' in r.msg), 'cleaned');
    }
  }
});

// ------------------------------------------------------------------------------------------------ 8. structures (buildings and walls as one polygon)

const ring = (id = 1, extra = {}) => ({ id, h: 12, closed: true, pts: [[10, 5], [30, 5], [30, 9], [20, 9], [20, 15], [10, 15]], ...extra });   // an L-shaped footprint
const wall = (id = 2, extra = {}) => ({ id, h: 3, closed: false, t: 0.5, pts: [[5, -8], [15, -8], [22, -6]], ...extra });
const withStructures = (list) => make((m) => { m.structures = list; });

test('structures: a valid list comes out as it went in, with t defaulting to 0.4, and a zero tally', () => {
  const r = clean(withStructures([ring(), wall(), { id: 7, h: 6, closed: false, pts: [[0, 0], [1, 1]] }]));
  assert.equal(r.bad.total, 0);
  assert.deepEqual(r.msg.structures[0], { ...ring(), t: 0.4 });
  assert.deepEqual(r.msg.structures[1], wall());
  assert.deepEqual(r.msg.structures[2], { id: 7, h: 6, closed: false, pts: [[0, 0], [1, 1]], t: 0.4 });
});

test('structures: absent, undefined or null means "none": an empty list and no tally; a message without the field is the old message', () => {
  for (const v of [undefined, null, []]) {
    const r = clean(withStructures(v));
    assert.deepEqual(r.msg.structures, []); assert.equal(r.bad.total, 0);
  }
  const r = clean(base());
  assert.deepEqual(r.msg.structures, []); assert.equal(r.bad.total, 0);
});

test('structures: a field that is not a list is tallied once as "structures" and gives an empty list', () => {
  for (const v of [5, 'abc', true, {}, { length: 1, 0: ring() }, NaN, Infinity, () => 1]) {
    const r = clean(withStructures(v));
    assert.deepEqual(r.msg.structures, []);
    assert.deepEqual(kinds(r), { structures: 1 }, String(v));
  }
});

test('structures: an item that is not an object, or has a bad id, is dropped alone (structure_item) and the others survive', () => {
  const bad = [null, 5, 'x', [], [ring()], undefined, true,
    { ...ring(), id: -1 }, { ...ring(), id: 1.5 }, { ...ring(), id: '3' }, { ...ring(), id: NaN }, { ...ring(), id: INF }, { ...ring(), id: 2 ** 53 }, { ...ring(), id: null }, { ...ring(), id: undefined },
    { ...ring(), id: NONFINITE_MARK }, { ...ring(), id: [1] }, { ...ring(), id: {} }, (({ id, ...rest }) => rest)(ring())];
  for (const b of bad) {
    const r = clean(withStructures([b, wall(9)]));
    assert.deepEqual(r.msg.structures.map((x) => x.id), [9], JSON.stringify(b));
    assert.deepEqual(kinds(r), { structure_item: 1 }, JSON.stringify(b));
  }
  const r = clean(withStructures([{ ...ring(), id: 0 }, { ...wall(), id: 2 ** 53 - 1 }]));
  assert.deepEqual(r.msg.structures.map((x) => x.id), [0, 2 ** 53 - 1]);
  assert.equal(r.bad.total, 0);
});

test('structures: h must be a finite number in 0.5..60 (edges included); anything else drops the item (structure_item)', () => {
  for (const h of [0.5, 0.51, 59.99, 60, 12]) assert.equal(clean(withStructures([ring(1, { h })])).msg.structures.length, 1, `h ${h}`);
  for (const h of [0.49, 0, -1, 60.01, 1000, NaN, INF, NINF, '12', null, undefined, [], {}, true, NONFINITE_MARK]) {
    const r = clean(withStructures([ring(1, { h }), wall()]));
    assert.deepEqual(r.msg.structures.map((x) => x.id), [2], `h ${String(h)}`);
    assert.deepEqual(kinds(r), { structure_item: 1 }, `h ${String(h)}`);
  }
});

test('structures: closed must be a boolean; missing or null means an open polyline, any other type drops the item', () => {
  for (const c of [undefined, null]) { const r = clean(withStructures([ring(1, { closed: c })])); assert.equal(r.msg.structures[0].closed, false); assert.equal(r.bad.total, 0); }
  for (const c of [1, 0, 'true', 'false', [], {}, NaN, [true]]) {
    const r = clean(withStructures([ring(1, { closed: c }), wall()]));
    assert.deepEqual(r.msg.structures.map((x) => x.id), [2], `closed ${String(c)}`);
    assert.deepEqual(kinds(r), { structure_item: 1 });
  }
});

test('structures: vertex counts: open 2..64, closed 3..64; anything else is structure_pts and the item goes, and a long list costs nothing', () => {
  const line = (n) => Array.from({ length: n }, (_, i) => [i, i % 3]);
  for (const [closed, n, ok] of [[false, 1, false], [false, 2, true], [false, 64, true], [false, 65, false], [true, 2, false], [true, 3, true], [true, 64, true], [true, 65, false], [false, 0, false]]) {
    const r = clean(withStructures([{ id: 1, h: 5, closed, pts: line(n) }]));
    assert.equal(r.msg.structures.length, ok ? 1 : 0, `closed ${closed} n ${n}`);
    assert.deepEqual(kinds(r), ok ? {} : { structure_pts: 1 }, `closed ${closed} n ${n}`);
  }
  for (const pts of [undefined, null, 5, 'abc', {}, { length: 3, 0: [0, 0], 1: [1, 1], 2: [2, 2] }]) {
    const r = clean(withStructures([ring(1, { pts }), wall()]));
    assert.deepEqual(r.msg.structures.map((x) => x.id), [2]);
    assert.deepEqual(kinds(r), { structure_pts: 1 });
  }
  const huge = new Array(4294967295);             // a sparse array: reading it vertex by vertex would take for ever
  const t0 = performance.now();
  const r = clean(withStructures([ring(1, { pts: huge }), wall()]));
  assert.ok(performance.now() - t0 < 500, 'a huge pts list is refused by its length');
  assert.deepEqual(kinds(r), { structure_pts: 1 });
});

test('structures: one bad vertex drops the whole structure (never a shortcut across it): structure_pts once, the others untouched', () => {
  const badVertex = [null, [], [1], [1, NaN], [NaN, 1], [INF, 0], [0, NINF], [1001, 0], [0, -1001], ['1', 2], [{}, []], 5, 'ab', [NONFINITE_MARK, 0], [[1], [2]], undefined];
  for (const v of badVertex) for (const at of [0, 2, 5]) {
    const pts = ring().pts.slice(); pts[at] = v;
    const r = clean(withStructures([ring(1, { pts }), wall(), ring(3)]));
    assert.deepEqual(r.msg.structures.map((x) => x.id), [2, 3], `vertex ${JSON.stringify(v)} at ${at}`);
    assert.deepEqual(kinds(r), { structure_pts: 1 });
  }
  const r = clean(withStructures([ring(1, { pts: [[1000, -1000], [-1000, 1000], [0, 0]] })]));    // the box edges are valid
  assert.equal(r.msg.structures.length, 1);
});

test('structures: t in 0.05..5 is kept; a bad t is replaced by 0.4 and tallied structure_field, the structure stays', () => {
  for (const t of [0.05, 0.4, 5, 2.5]) assert.equal(clean(withStructures([wall(1, { t })])).msg.structures[0].t, t);
  for (const t of [0, 0.049, 5.01, -1, NaN, INF, '0.5', [], {}, true, NONFINITE_MARK]) {
    const r = clean(withStructures([wall(1, { t })]));
    assert.equal(r.msg.structures.length, 1, `t ${String(t)}`);
    assert.equal(r.msg.structures[0].t, 0.4);
    assert.deepEqual(kinds(r), { structure_field: 1 }, `t ${String(t)}`);
  }
  for (const t of [undefined, null]) { const r = clean(withStructures([wall(1, { t })])); assert.equal(r.msg.structures[0].t, 0.4); assert.equal(r.bad.total, 0); }
});

test('structures: a duplicate id in one message is dropped (structure_duplicate), the first one wins', () => {
  const r = clean(withStructures([ring(4), wall(4), wall(5), ring(5)]));
  assert.deepEqual(r.msg.structures.map((x) => [x.id, x.closed]), [[4, true], [5, false]]);
  assert.deepEqual(kinds(r), { structure_duplicate: 2 });
  // an invalid item does not reserve its id
  const r2 = clean(withStructures([ring(6, { h: -1 }), wall(6)]));
  assert.deepEqual(r2.msg.structures.map((x) => x.id), [6]);
  assert.deepEqual(kinds(r2), { structure_item: 1 });
});

test('structures: more than 64 valid ones: the first 64 are kept and structure_too_many is tallied once; 300 junk items are read at most 256', () => {
  const many = Array.from({ length: 100 }, (_, i) => wall(i));
  let r = clean(withStructures(many));
  assert.equal(r.msg.structures.length, 64);
  assert.deepEqual(r.msg.structures.map((x) => x.id), many.slice(0, 64).map((x) => x.id));
  assert.deepEqual(kinds(r), { structure_too_many: 1 });
  r = clean(withStructures(many.slice(0, 64)));
  assert.equal(r.bad.total, 0, 'exactly 64 is fine');
  let reads = 0;
  const junkList = Array.from({ length: 5000 }, () => ({ get id() { reads++; return -1; }, h: 5, closed: false, pts: [[0, 0], [1, 1]] }));
  r = clean(withStructures(junkList));
  assert.equal(r.msg.structures.length, 0);
  assert.ok(reads <= LIMITS.structures * LIMITS.scan, `read ${reads} items`);
  assert.equal(kinds(r).structure_item, LIMITS.structures * LIMITS.scan);
  assert.equal(kinds(r).structure_too_many, 1);
  const t0 = performance.now();
  clean(withStructures(new Array(4294967295)));
  assert.ok(performance.now() - t0 < 500, 'a sparse list of 4 billion entries returns at once');
});

test('structures: the output is new (nothing shared with the input), the input is not modified, extra keys are not copied', () => {
  const input = deepFreeze(withStructures([{ ...ring(), extra: { a: 1 }, color: 'red' }, wall()]));
  const refs = refsOf(input);
  const r = clean(input);
  for (const ref of refsOf(r.msg.structures)) assert.ok(!refs.has(ref), 'shared node');
  assert.deepEqual(Object.keys(r.msg.structures[0]).sort(), ['closed', 'h', 'id', 'pts', 't']);
});

test('structures: every field is read once (a getter that changes its answer cannot give an inconsistent structure)', () => {
  let n = 0;
  const flip = (a, b) => () => (n++ % 2 === 0 ? a : b);
  const st = { get id() { return flip(3, NaN)(); }, get h() { return flip(5, NaN)(); }, get closed() { return flip(true, 'x')(); }, get t() { return flip(0.6, NaN)(); },
    get pts() { return flip([[0, 0], [5, 0], [5, 5]], 'x')(); } };
  const r = clean(withStructures([st]));
  for (const x of r.msg.structures) { assert.ok(Number.isSafeInteger(x.id)); assert.ok(fin(x.h) && fin(x.t)); assert.equal(typeof x.closed, 'boolean'); assert.ok(x.pts.length >= 3 || !x.closed); }
  let vr = 0;
  const arr = [0, 1].map(() => Object.assign([], { 0: 4, 1: 2 }));
  Object.defineProperty(arr[0], 0, { get() { return vr++ % 2 ? NaN : 4; } });
  const r2 = clean(withStructures([{ id: 1, h: 5, closed: false, pts: arr }]));
  for (const x of r2.msg.structures) for (const p of x.pts) assert.ok(inBox(p[0]) && inBox(p[1]));
});

test('structures: a getter that throws gives message_unreadable and no exception, as anywhere else', () => {
  const st = { id: 1, h: 5, closed: false, get pts() { throw new Error('boom'); } };
  const r = cleanMessage(withStructures([st]));
  assert.equal(r.msg, null);
  assert.deepEqual(r.bad.kinds, { message_unreadable: 1 });
  const vertex = [0, 1]; Object.defineProperty(vertex, 0, { get() { throw new Error('x'); } });
  const r2 = cleanMessage(withStructures([ring(), { id: 3, h: 5, closed: false, pts: [[0, 0], vertex] }]));
  assert.equal(r2.msg, null);
});

test('structures: NaN / Infinity in the text (through parseFeed) drop the structure that holds them and nothing else', () => {
  const text = '{"ego":{"speed":5,"steer":0},"structures":[{"id":1,"h":5,"closed":false,"pts":[[0,0],[NaN,2]]},{"id":2,"h":Infinity,"closed":true,"pts":[[0,0],[5,0],[5,5]]},{"id":3,"h":5,"closed":true,"t":-Infinity,"pts":[[0,0],[5,0],[5,5]]},{"id":4,"h":5,"closed":false,"pts":[[0,0],[1,1]]}]}';
  const p = parseFeed(text);
  assert.equal(p.repaired, true);
  const r = clean(p.value);
  assert.deepEqual(r.msg.structures.map((x) => [x.id, x.t]), [[3, 0.4], [4, 0.4]]);
  assert.deepEqual(kinds(r), { structure_pts: 1, structure_item: 1, structure_field: 1 });
});

test('structures: limits are published in LIMITS (the contract, in one place)', () => {
  assert.equal(LIMITS.structures, 64); assert.equal(LIMITS.structPts, 64);
  assert.deepEqual(LIMITS.structH, [0.5, 60]); assert.deepEqual(LIMITS.structT, [0.05, 5]); assert.equal(LIMITS.structTDefault, 0.4);
});

test('structures: a list at its caps (64 structures of 64 vertices) comes out whole next to every other field at its cap', () => {
  const list = Array.from({ length: 64 }, (_, i) => ({ id: i, h: 10, closed: i % 2 === 0, pts: Array.from({ length: 64 }, (_, k) => [k, i]) }));
  const m = make((x) => { x.structures = list; x.objects = Array.from({ length: 200 }, (_, i) => ({ id: i, x: i, y: 0 })); x.lights = Array.from({ length: 64 }, () => ({ x: 1, y: 1, state: 'red' })); });
  const r = clean(m);
  assert.equal(r.msg.structures.length, 64);
  assert.equal(r.msg.structures.reduce((a, x) => a + x.pts.length, 0), 64 * 64);
  assert.equal(r.msg.objects.length, 200);
  assert.equal(r.bad.total, 0);
});

test('structures: the simulator sends buildings and walls that the sanitizer keeps whole (a closed ring, a closed ring, an open wall with t)', () => {
  for (const noise of [true, false]) {
    const sim = new Sim(() => {}, { noise });
    let seen = new Set(), maxN = 0;
    for (let i = 0; i < 1500; i++) {
      const input = sim.step(0.1);
      const r = clean(input);
      assert.equal(r.bad.total, 0, `step ${i}: ${JSON.stringify(r.bad)}`);
      assert.deepEqual(r.msg.structures.map((x) => x.pts), input.structures.map((x) => x.pts));
      for (const s of input.structures) { seen.add(`${s.id % 10}:${s.closed}`); maxN = Math.max(maxN, input.structures.length); }
    }
    assert.deepEqual([...seen].sort(), ['1:true', '2:true', '3:false']);
    assert.ok(maxN >= 2, 'the demo shows more than one structure at a time');
  }
});

test('structures: fuzz: 3000 seeded lists of mixed valid and hostile structures always satisfy the invariants and never throw (raw and as text)', () => {
  const rng = prng(424242);
  const junkStruct = () => {
    const k = rng.int(12);
    if (k === 0) return junk(rng);
    const n = rng.pick([0, 1, 2, 3, 5, 12, 63, 64, 65, 200]);
    const st = { id: rng.chance(0.15) ? junk(rng) : rng.int(80), h: rng.chance(0.15) ? junk(rng) : rng.num(0.3, 70),
      closed: rng.chance(0.1) ? junk(rng) : rng.chance(0.5),
      pts: Array.from({ length: n }, () => (rng.chance(0.03) ? junk(rng) : [rng.num(-1200, 1200), rng.num(-1200, 1200)])) };
    if (rng.chance(0.5)) st.t = rng.chance(0.3) ? junk(rng) : rng.num(0, 6);
    if (rng.chance(0.05)) st.pts = junk(rng);
    if (rng.chance(0.03)) delete st[rng.pick(['id', 'h', 'closed', 'pts'])];
    return st;
  };
  let kept = 0, tallied = 0;
  for (let i = 0; i < 3000; i++) {
    const list = rng.chance(0.05) ? junk(rng) : Array.from({ length: rng.pick([0, 1, 3, 10, 64, 70, 300]) }, junkStruct);
    const msg = withStructures(list);
    const r = clean(deepFreeze(msg));
    kept += r.msg.structures.length; if (r.bad.total) tallied++;
    try { const p = parseFeed(JSON.stringify(msg)); clean(p.value); } catch (err) { assert.ok(err instanceof SyntaxError); }
  }
  assert.ok(kept > 2000 && tallied > 1500, `fuzz too tame or too wild: kept ${kept}, tallied ${tallied}`);
});
