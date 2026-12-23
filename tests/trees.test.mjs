// Unit tests for how app.js draws trees and bushes (crowns of a bounded size, a row for a long box). Run from the project root:
//   node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/trees.test.mjs
// Like structures.test.mjs: app.js needs a browser, so the pure block between "// <viewer-trees>" and "// </viewer-trees>" (flat arrays, no three.js) is cut
// out of the file and run here, with the "// <viewer-filter>" block (how a drawn box follows the feed) and the tiny helpers. No ports, no browser.
// The drawing itself (InstancedMesh, materials, no plate under a tree, disposal) is looked at in a browser: tests/viewer_e2e.mjs, S20.
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { Sim } from '../sim.js';
import { cleanMessage } from '../sanitize.js';

const src = fs.readFileSync(new URL('../app.js', import.meta.url), 'utf8').replace(/\r\n/g, '\n');
const cut = (name) => {
  const a = src.indexOf(`// <${name}>`), b = src.indexOf(`// </${name}>`);
  assert.ok(a > 0 && b > a, `app.js has the // <${name}> block`);
  return src.slice(a, b);
};
const helpers = src.split('\n').filter((l) => /^const (fin|clamp|damp|wrapAng|dampAng) =/.test(l)).join('\n');
assert.equal(helpers.split('\n').length, 5, 'the five helpers are found in app.js');
const L = new Function(`${helpers}\n${cut('viewer-filter')}\n${cut('viewer-trees')}\nreturn {
  FOLLOW, CROWN, CROWN_SPEC, CROWN_SITES, crownPos, crownFit, crownReach, crownAxis, crownSites, newCrownState, crownLayout, composeCrown, crownUnit, fadeStep, followShape, followPosition, noteMessage, extrapolate };`)();

// the natural aspects (height / mean width) of the two Kenney models, from their files: tree_oak 1.226 / 0.69, plant_bushLarge 0.243 / 0.355
const A = { tree: 1.226 / 0.69, bush: 0.243 / 0.355 };
const FPS = 60, DT = 1 / FPS;
const layout = (cls, l, w, h, st = L.newCrownState(), s = 1, dt = DT) => { L.crownLayout(st, L.CROWN_SPEC[cls], A[cls], l, w, h, s, dt); return st; };
const crowns = (st) => Array.from({ length: st.n }, (_, i) => ({ x: st.x[i], y: st.y[i], yaw: st.yaw[i], sc: st.sc[i] }));
const near = (a, b, eps, msg) => assert.ok(Math.abs(a - b) <= eps, `${msg || ''} ${a} vs ${b} (eps ${eps})`);
function rng(seed) { let t = seed >>> 0; return () => { t = (t + 0x6D2B79F5) >>> 0; let r = Math.imul(t ^ (t >>> 15), 1 | t); r = (r + Math.imul(r ^ (r >>> 7), 61 | r)) ^ r; return ((r ^ (r >>> 14)) >>> 0) / 4294967296; }; }

test('a lone tree box (3 x 3 x 5) is ONE crown of about its size, in the model proportions (one uniform scale)', () => {
  const st = layout('tree', 3, 3, 5);
  assert.equal(st.n, 1);
  assert.ok(st.H >= 4.8 && st.H <= 5.4, `H ${st.H}`);
  near(st.D * A.tree, st.H, 1e-9, 'D = H / aspect: the crown keeps the proportions of the model');
  assert.deepEqual([st.x[0], st.y[0], st.yaw[0], st.sc[0]], [0, 0, 0, 1], 'centred, plain, full size');
});

test('crown size is clamped: a tree is 2.5 .. 10 m tall (1.4 .. 5.6 m across), a bush 0.5 .. 2.2 m, whatever the box says', () => {
  const out = new Float64Array(2), r = rng(7);
  for (let i = 0; i < 2000; i++) {
    for (const cls of ['tree', 'bush']) {
      const sp = L.CROWN_SPEC[cls];
      L.crownFit(sp, A[cls], r() * 40, r() * 40, r() * 30, out);
      assert.ok(out[0] >= sp.hMin - 1e-9 && out[0] <= sp.hMax + 1e-9, `${cls} H ${out[0]}`);
      near(out[1] * A[cls], out[0], 1e-9, 'uniform');
    }
  }
  L.crownFit(L.CROWN_SPEC.tree, A.tree, 50, 50, 50, out); near(out[0], 10, 1e-9); assert.ok(out[1] <= 5.7, `widest tree ${out[1]}`);
  L.crownFit(L.CROWN_SPEC.tree, A.tree, 0.3, 0.3, 0.3, out); near(out[0], 2.5, 1e-9); assert.ok(out[1] >= 1.3, `narrowest tree ${out[1]}`);
});

test('the box height is the main measure: a wide box (a merged cluster) cannot make the crown taller than 1.07 x h, nor much smaller than 0.79 x h', () => {
  const out = new Float64Array(2);
  for (const [l, w] of [[1, 1], [3, 3], [8, 8], [20, 14], [60, 40]]) {
    L.crownFit(L.CROWN_SPEC.tree, A.tree, l, w, 6, out);
    assert.ok(out[0] <= 6 * 1.075 && out[0] >= 6 * 0.78, `box ${l} x ${w} x 6 gives H ${out[0]}`);
  }
});

test('an unknown size (0, NaN, negative) is drawn at the nominal size and nothing is non-finite', () => {
  for (const bad of [0, NaN, -3, Infinity, null, undefined, 'x']) {
    const st = layout('tree', bad, bad, bad);
    assert.equal(st.n, 1);
    for (const v of [st.H, st.D, st.p, st.q, st.x[0], st.y[0], st.sc[0]]) assert.ok(Number.isFinite(v), `${bad}: ${v}`);
    near(st.H, 5.16, 0.05, 'nominal 3 x 3 x 5');
  }
});

test('the old detector\'s 7.5 m foliage cluster is a ROW of crowns along its long side, not one 7.5 m tree', () => {
  const st = layout('tree', 7.5, 2.2, 3.5);
  assert.ok(st.n >= 3 && st.n <= 5, `${st.n} crowns`);
  assert.ok(st.D < 3.2, `each crown is ${st.D} m across, not 7.5`);
  const xs = crowns(st).map((c) => c.x).sort((a, b) => a - b);
  for (let i = 1; i < xs.length; i++) near(xs[i] - xs[i - 1], st.p, 1e-9, 'evenly spaced');
  assert.ok(crowns(st).every((c) => c.y === 0), 'on the long axis of the box');
  for (const c of crowns(st)) assert.ok(Math.abs(c.x) + st.D / 2 <= 7.5 / 2 + 0.3 * st.D, 'every crown stays inside the box (an overhang of at most a third of a crown)');
  const t = layout('tree', 2.2, 7.5, 3.5);        // the same box turned: the row is along w
  assert.equal(t.axis, 1); assert.equal(t.n, st.n);
  assert.ok(crowns(t).every((c) => c.x === 0));
});

test('a stand: a box that is long AND wide gets staggered rows, at most 55 crowns whatever the size; a hedge (long and thin) stays one row', () => {
  const stand = layout('tree', 17.8, 13.7, 6);
  assert.ok(stand.n >= 6 && stand.n <= 14, `${stand.n} crowns in a 17.8 x 13.7 m stand`);
  assert.ok(new Set(crowns(stand).map((c) => c.y.toFixed(2))).size >= 3, 'in at least 3 rows');
  const hedge = layout('bush', 14, 1.2, 1.3);
  assert.ok(hedge.n >= 7 && hedge.n <= 11, `${hedge.n} bushes in a 14 m hedge`);
  assert.ok(crowns(hedge).every((c) => c.y === 0), 'one row');
  for (const box of [[40, 30, 4], [100, 100, 4], [1000, 1000, 20]]) {
    const st = layout('tree', ...box);
    assert.ok(st.n <= L.CROWN_SITES && L.CROWN_SITES === 55, `${box}: ${st.n}`);
  }
  assert.equal(layout('tree', 1000, 3, 4).n, 11, 'a 1 km hedge: the 11 crowns of the middle row, with a wider pitch');
});

test('growing the box adds crowns at its ends and moves none: a crown that exists keeps its place when l changes by 10 .. 20 cm (or by metres)', () => {
  const at = (l) => { const st = layout('tree', l, 2.2, 3.5); return new Map(crowns(st).map((c) => [c.x.toFixed(6), c])); };
  const base = at(6.8);
  for (const dl of [-0.2, -0.1, 0.1, 0.2, 1, 4]) {
    const m = at(6.8 + dl);
    for (const [k, c] of base) if (dl > 0 || m.has(k)) { if (dl > 0) assert.ok(m.has(k), `crown ${k} moved when l grew by ${dl}`); }
    for (const [k, c] of m) if (base.has(k)) near(c.yaw, base.get(k).yaw, 0, 'same turn'), near(c.sc, base.get(k).sc, 0, 'same size');
  }
  // across the whole range: the crowns of l are a subset of the crowns of l + 0.1 as l grows (nothing but additions)
  let prev = at(1.5);
  for (let l = 1.6; l <= 18; l += 0.1) {     // (up to 11 crowns at the normal pitch; beyond that the pitch widens, below)
    const cur = at(l);
    for (const k of prev.keys()) assert.ok(cur.has(k), `l = ${l.toFixed(1)}: crown ${k} vanished while the box grew`);
    prev = cur;
  }
});

test('a box so long that the 11 crowns do not fit at the normal pitch: the pitch widens with it, each crown moving by under half of the growth', () => {
  const xs = (l) => crowns(layout('tree', l, 2.2, 3.5)).map((c) => c.x).sort((a, b) => a - b);
  for (let l = 28; l <= 60; l += 0.1) {
    const a = xs(l), b = xs(l + 0.1);
    assert.equal(a.length, 11); assert.equal(b.length, 11);
    for (let i = 0; i < 11; i++) assert.ok(Math.abs(b[i] - a[i]) <= 0.1 / 2 + 1e-9, `l = ${l}: crown ${i} moved ${Math.abs(b[i] - a[i])} for 0.1 of growth`);
  }
});

test('one crown at a time: as l grows from 2 to 25 m the count only ever goes up by the pair at the two ends (+2); a new crown fades in (starts small, full within 0.6 s)', () => {
  const st = L.newCrownState();
  let prevOn = 1, jumps = [];
  for (let l = 2; l <= 25; l += 0.05) { layout('tree', l, 2.2, 3.5, st); const on = st.flags.reduce((a, b) => a + b, 0); if (on !== prevOn) jumps.push(on - prevOn); prevOn = on; }
  assert.ok(jumps.length >= 4 && jumps.every((d) => d === 2), `steps of the number of crowns: ${jumps}`);   // +/- k come in pairs: the row is symmetric about the centre
  // the fade of one crown: the box grows by 2 m in one message
  const f = layout('tree', 4, 2.2, 3.5);
  const a0 = f.n, seen = [];
  for (let i = 0; i < 36; i++) { layout('tree', 12, 2.2, 3.5, f, 1, DT); seen.push(Math.min(...f.sc.slice(0, f.n))); }      // 0.6 s
  assert.ok(f.n > a0, 'more crowns');
  assert.ok(seen.some((v) => v > 0.01 && v < 0.7), 'a crown is seen part-way (a fade, not a pop)');
  assert.ok(seen[0] < 0.3, `the new crown starts small (${seen[0]})`);
  assert.ok(f.sc.slice(0, f.n).every((v) => v >= 0.79), `after 0.6 s every crown is at full (0.8 .. 1) size: ${Array.from(f.sc.slice(0, f.n))}`);
  // and out again
  for (let i = 0; i < FPS; i++) layout('tree', 2.2, 2.2, 3.5, f);
  assert.equal(f.n, 1, 'a second after the box shrank, only the middle crown is left');
});

test('a box that breathes by +-15 cm around a threshold does not make a crown flicker (hysteresis)', () => {
  const st = L.newCrownState();
  // find the l at which the first pair of crowns switches on, growing from 2 m
  let lOn = 0;
  for (let l = 2; l < 12; l += 0.01) { const s1 = layout('tree', l, 2.2, 3.5, L.newCrownState()); if (s1.flags.reduce((a, b) => a + b, 0) >= 3) { lOn = l; break; } }
  assert.ok(lOn > 2, `threshold ${lOn}`);
  let flips = 0, prev = null;
  for (let i = 0; i < 400; i++) {
    const l = lOn + 0.12 * Math.sin(i * 0.9) + 0.06 * Math.sin(i * 2.3);
    layout('tree', l, 2.2, 3.5, st);
    const on = st.flags.reduce((a, b) => a + b, 0);
    if (prev !== null && on !== prev) flips++;
    prev = on;
  }
  assert.ok(flips <= 2, `${flips} switches in 400 messages of a box that breathes by 0.2 m`);
});

test('through the real viewer filter: a fixed tree row whose messages jitter (l +-0.15 m, w +-0.1, h +-0.1) never moves a crown by more than 2 cm per frame', () => {
  const r = rng(11), objs = new Map();
  const st = L.newCrownState(), o = { id: 1, cls: 'tree', x: 20, y: 5, yaw: 0, l: 7.5, w: 2.2, h: 3.5, a: 0, born: 0 };
  let k = 0, maxStep = 0, prevPos = null, flips = 0, prevN = null;
  for (let n = 0; n <= 20 * FPS; n++) {
    const now = n * DT;
    while (k * 0.1 <= now + 1e-9) {
      const before = k ? L.extrapolate(o, now) : null;
      Object.assign(o, { tx: 20 + (r() - 0.5) * 0.1, ty: 5 + (r() - 0.5) * 0.1, tyaw: 0, tl: 7.5 + (r() - 0.5) * 0.3, tw: 2.2 + (r() - 0.5) * 0.2, th: 3.5 + (r() - 0.5) * 0.2,
        vx: 0, vy: 0, recvT: now, lastSeen: now, egoV: 0, yr: 0 });
      L.noteMessage(o, before, now); k++;
    }
    L.followPosition(o, now, DT); L.followShape(o, DT);
    L.fadeStep(o, now, DT, [o]);
    layout('tree', o.l, o.w, o.h, st, 1, DT);
    if (n < 5 * FPS) { prevPos = null; continue; }      // the box settles for 5 s
    const pos = new Map(crowns(st).map((c, i) => [i, [c.x, c.y]]));
    if (prevN !== null && st.n !== prevN) flips++;
    prevN = st.n;
    if (prevPos && prevPos.size === pos.size) for (const [i, p] of pos) maxStep = Math.max(maxStep, Math.hypot(p[0] - prevPos.get(i)[0], p[1] - prevPos.get(i)[1]));
    prevPos = pos;
  }
  assert.ok(maxStep < 0.02, `largest step of a crown in one frame: ${maxStep} m`);
  assert.ok(flips <= 1, `the number of crowns changed ${flips} times in 15 s`);
});

test('the same box always gives the same picture, from a fresh state (no randomness)', () => {
  const a = layout('tree', 12, 4.1, 4.5), b = layout('tree', 12, 4.1, 4.5);
  assert.deepEqual(Array.from(a.x), Array.from(b.x)); assert.deepEqual(Array.from(a.yaw), Array.from(b.yaw)); assert.deepEqual(Array.from(a.sc), Array.from(b.sc));
  assert.ok(a.n > 1 && crowns(a).slice(1).some((c) => c.yaw !== 0) && crowns(a).slice(1).every((c) => c.sc >= 0.8 && c.sc <= 1), 'crowns other than the middle one are turned and 0.8 .. 1 of its size');
});

test('the long axis does not swap from frame to frame on a nearly square box', () => {
  const st = L.newCrownState(); const axes = new Set();
  for (let i = 0; i < 200; i++) { layout('tree', 6 + 0.25 * Math.sin(i), 6 - 0.25 * Math.sin(i * 1.3), 4, st); axes.add(st.axis); }
  assert.equal(axes.size, 1, 'axis kept');
  assert.equal(L.crownAxis(0, 5, 5.8), 1); assert.equal(L.crownAxis(0, 5, 5.7), 0); assert.equal(L.crownAxis(1, 5.7, 5), 1); assert.equal(L.crownAxis(1, 5.8, 5), 0);
});

test('composeCrown is T * Rz * S * M (checked against a plain 4 x 4 product)', () => {
  const mul = (a, b) => { const o = new Array(16).fill(0); for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) for (let k = 0; k < 4; k++) o[c * 4 + r] += a[k * 4 + r] * b[c * 4 + k]; return o; };
  const M = [0.7, 0.1, 0, 0, -0.2, 0.9, 0.3, 0, 0.05, 0, 1.1, 0, 0.1, -0.4, 0.2, 1];       // an affine matrix, column-major
  const x = 3, y = -2, yaw = 0.7, sx = 2, sy = 2.5, sz = 4;
  const T = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, 0, 1];
  const c = Math.cos(yaw), s = Math.sin(yaw), R = [c, s, 0, 0, -s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], S = [sx, 0, 0, 0, 0, sy, 0, 0, 0, 0, sz, 0, 0, 0, 0, 1];
  const want = mul(T, mul(R, mul(S, M))), got = new Float64Array(20);
  L.composeCrown(got, 2, x, y, yaw, sx, sy, sz, M);
  for (let i = 0; i < 16; i++) near(got[2 + i], want[i], 1e-12, `element ${i}`);
});

test('cost: 60 tree objects, every one changing every frame (worst case), two model parts each: layout + matrices well inside the 16 ms of a frame', () => {
  const M = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], bufs = [new Float32Array(55 * 16), new Float32Array(55 * 16)];
  const sts = Array.from({ length: 60 }, () => L.newCrownState()), r = rng(5);
  const boxes = sts.map(() => [3 + r() * 12, 1.5 + r() * 6, 2 + r() * 6]);
  const run = (frames) => {
    let crownsDrawn = 0;
    for (let f = 0; f < frames; f++) {
      const s = 0.5 + 0.5 * Math.sin(f * 0.1);
      for (let i = 0; i < 60; i++) {
        const st = sts[i], b = boxes[i];
        if (!L.crownLayout(st, L.CROWN_SPEC.tree, A.tree, b[0] + 0.3 * Math.sin(f * 0.07 + i), b[1], b[2], s, DT)) continue;
        for (const buf of bufs) for (let j = 0; j < st.n; j++) L.composeCrown(buf, j * 16, st.x[j], st.y[j], st.yaw[j], st.D * st.sc[j], st.D * st.sc[j], st.H * st.sc[j], M);
        crownsDrawn += st.n;
      }
    }
    return crownsDrawn;
  };
  run(200);                                       // warm up the JIT
  const t0 = performance.now(), n = run(600), ms = (performance.now() - t0) / 600;
  console.log(`# 60 trees, ${(n / 600).toFixed(0)} crowns a frame, ${ms.toFixed(3)} ms a frame (Node ${process.version})`);
  assert.ok(ms < 16, `${ms} ms a frame`);   // wall-clock: a generous bound (measured: about 0.1 ms) so that a slow or busy machine does not fail it; the number is printed above
});

test('the footprint plate (source check of the NO_PLATE list only; that no plate is DRAWN under a tree is looked at in the browser, S20): none under a tree, a bush or a pole', () => {
  const m = /const NO_PLATE = new Set\(\[([^\]]*)\]\)/.exec(src);
  assert.ok(m, 'NO_PLATE is in app.js');
  assert.deepEqual(m[1].split(',').map((s) => s.trim().replace(/'/g, '')).sort(), ['bush', 'pole', 'tree']);
});

test('a size from the sanitizer\'s smallest (0.01 m) up is a size, below it unknown: a 0.02 m high tree is not drawn as the nominal 5 m one', () => {
  assert.equal(L.crownPos(0.01, 5), 0.01);
  assert.equal(L.crownPos(0.02, 5), 0.02);
  assert.equal(L.crownPos(0.009, 5), 5);
  assert.equal(L.crownPos(0, 5), 5);
  const st = layout('tree', 3, 3, 0.02);
  near(st.H, L.CROWN_SPEC.tree.hMin, 1e-9, 'clamped to the class minimum, not the nominal 5 m');
});

test('crownReach: the lead search uses the drawn crowns (inscribed circles), not the detector box that holds them', () => {
  // a 7.5 x 4.4 x 3.85 box at (14, 2.9): the box edge is 0.7 m from the path centre (inside the 1.0 m half corridor), the crowns are further out
  const st = layout('tree', 7.5, 4.4, 3.85), out = new Float64Array(2), path = () => 0;
  assert.ok(st.n >= 2, `a row of crowns: ${st.n}`);
  let hits = 0;
  for (let k = 0; k < 20; k++) {
    const y = 2.0 + k * 0.1, r = L.crownReach(st, 14, y, 0, path, 1.0, out);
    const nearest = Math.min(...crowns(st).map((c, i) => Math.abs(y + c.y) - st.D * st.sc[i] / 2));   // yaw 0: world y = oy + crown y
    assert.equal(r, nearest < 1.0, `y ${y.toFixed(1)}: reach ${r}, nearest crown edge ${nearest.toFixed(2)} m from the path`);
    if (r) { hits++; assert.ok(out[0] > 14 - 4.5 && out[0] < 14 + 4.5, `edge x ${out[0]}`); assert.ok(out[1] > 0 && out[1] <= st.H + 1e-9, `height ${out[1]}`); }
  }
  assert.ok(hits > 0 && hits < 20, `some placements reach the corridor and some do not (${hits} of 20)`);
  assert.equal(L.crownReach(st, -20, 0, 0, path, 1.0, out), false, 'behind the car: never');
  assert.equal(L.crownReach(layout('tree', 3, 3, 5), 10, 6, 0, path, 1.0, out), false, 'a tree 6 m to the side is not in the corridor');
  assert.equal(L.crownReach(layout('tree', 3, 3, 5), 10, 0, 0, path, 1.0, out), true);
  near(out[0], 10 - layout('tree', 3, 3, 5).D / 2, 1e-9, 'the nearest edge of the crown');
  const fresh = L.newCrownState();
  assert.equal(L.crownReach(fresh, 10, 0, 0, path, 1.0, out), false, 'no crown drawn yet (n = 0)');
});

test('sim.js foliage: clean = one box per crown, messy = one box for the whole cluster with a new id every 8 s, off = none; all pass the sanitizer untouched', () => {
  const run = (mode) => {
    const sim = new Sim(() => {}, { noise: true, foliage: mode }), seen = { tree: [], bush: [] }, ids = new Set();
    let bad = 0;
    for (let i = 0; i < 1500; i++) {
      const raw = sim.step(0.1), { msg, bad: b } = cleanMessage(JSON.parse(JSON.stringify(raw)), {});
      bad += b.total || 0;
      assert.equal(msg.objects.length, raw.objects.length, 'the sanitizer kept every object');
      for (const o of raw.objects) if (o.cls === 'tree' || o.cls === 'bush') { seen[o.cls].push(Math.max(o.l, o.w)); ids.add(o.id); }
    }
    return { seen, ids: ids.size, bad };
  };
  const clean = run('clean'), messy = run('messy'), off = run('off');
  assert.equal(clean.bad + messy.bad + off.bad, 0, 'nothing dropped');
  assert.ok(clean.seen.tree.length > 500 && Math.max(...clean.seen.tree) < 6.5 && Math.max(...clean.seen.bush) < 2.5, 'clean: every box is one crown');
  assert.ok(Math.max(...messy.seen.bush) > 12 && Math.max(...messy.seen.tree) > 15, 'messy: a 14 m hedge and a 15 m stand are one box each');
  assert.ok(messy.ids > 6, `messy ids change: ${messy.ids}`);
  assert.equal(off.seen.tree.length + off.seen.bush.length, 0, 'off: none');
  assert.equal(new Sim(() => {}).foliage, 'clean', 'the default is clean');
});

test('?foliage= is not case sensitive, and a value that is none of clean / messy / off is named in the console and means clean', () => {
  const warned = [], was = console.warn;
  console.warn = (...a) => warned.push(a.join(' '));
  try {
    assert.equal(new Sim(() => {}, { foliage: 'MESSY' }).foliage, 'messy');
    assert.equal(new Sim(() => {}, { foliage: 'Off' }).foliage, 'off');
    assert.equal(new Sim(() => {}, { foliage: 'clean' }).foliage, 'clean');
    assert.equal(warned.length, 0, 'a valid value (any case) says nothing');
    assert.equal(new Sim(() => {}, { foliage: 'messi' }).foliage, 'clean');
    assert.equal(new Sim(() => {}, { foliage: '' }).foliage, 'clean');
    assert.equal(warned.length, 2);
    assert.match(warned[0], /messi/);
  } finally { console.warn = was; }
});
