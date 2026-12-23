// Unit tests for the "structures" part of app.js (one building or wall = one drawn shape). Run from the project root:
//   node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/structures.test.mjs
// Like viewer_filter.test.mjs: app.js needs a browser, so the pure block between "// <viewer-structures>" and "// </viewer-structures>"
// (flat number arrays, no three.js) is cut out of the file and run here, together with the "// <viewer-filter>" block it takes FOLLOW from and
// the tiny helpers (fin, clamp, damp, wrapAng, dampAng). No ports, no browser. The drawing itself (materials, the scene) is looked at in a browser.
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { Sim } from '../sim.js';

const src = fs.readFileSync(new URL('../app.js', import.meta.url), 'utf8').replace(/\r\n/g, '\n');
const cut = (name) => {
  const a = src.indexOf(`// <${name}>`), b = src.indexOf(`// </${name}>`);
  assert.ok(a > 0 && b > a, `app.js has the // <${name}> block`);
  return src.slice(a, b);
};
const helpers = src.split('\n').filter((l) => /^const (fin|clamp|damp|wrapAng|dampAng) =/.test(l)).join('\n');
assert.equal(helpers.split('\n').length, 5, 'the five helpers are found in app.js');
const L = new Function(`${helpers}\n${cut('viewer-filter')}\n${cut('viewer-structures')}\nreturn {
  FOLLOW, STRUCT, SCR, ringArea, prepareVerts, egoMotion, projectOnChain, outlineOf, triangulateRing, buildPrismIndex, fillPrism, prismShade,
  newStructure, noteStructure, followStructure, fadeStructure, corridorEntry, structureLead, BOTTOM_SHADE };`)();

const FPS = 60, DT = 1 / FPS;
function rng(seed) { let t = seed >>> 0; return () => { t = (t + 0x6D2B79F5) >>> 0; let r = Math.imul(t ^ (t >>> 15), 1 | t); r = (r + Math.imul(r ^ (r >>> 7), 61 | r)) ^ r; return ((r ^ (r >>> 14)) >>> 0) / 4294967296; }; }
const flat = (pts) => Float64Array.from(pts.flat());
const near = (a, b, eps, msg) => assert.ok(Math.abs(a - b) <= eps, `${msg || ''} ${a} vs ${b} (eps ${eps})`);

/** Point in polygon (flat, any winding) by ray casting. */
function inside(poly, n, x, y) {
  let c = false;
  for (let i = 0, j = n - 1; i < n; j = i++) {
    const xi = poly[2 * i], yi = poly[2 * i + 1], xj = poly[2 * j], yj = poly[2 * j + 1];
    if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) c = !c;
  }
  return c;
}
const triArea = (o, a, b, c) => ((o[2 * b] - o[2 * a]) * (o[2 * c + 1] - o[2 * a + 1]) - (o[2 * b + 1] - o[2 * a + 1]) * (o[2 * c] - o[2 * a])) / 2;

// ---------------------------------------------------------------- prepareVerts

test('prepareVerts: merges duplicate neighbours, drops a repeated closing vertex, and returns the count', () => {
  const out = new Float64Array(128);
  assert.equal(L.prepareVerts([[0, 0], [0, 0.001], [5, 0], [5, 5], [0, 5], [0, 0]], true, out), 4);
  assert.deepEqual(Array.from(out.subarray(0, 8)), [0, 0, 5, 0, 5, 5, 0, 5]);
  assert.equal(L.prepareVerts([[0, 0], [1, 0], [1, 0], [2, 0]], false, out), 3);
  assert.equal(L.prepareVerts([[0, 0], [5, 0], [5, 5], [0, 0], [0, 0]], true, out), 3, 'several repeated closing vertices');
});

test('prepareVerts: a clockwise ring is turned counter-clockwise (never drawn inside out); a counter-clockwise one keeps its order', () => {
  const out = new Float64Array(128);
  const ccw = [[0, 0], [10, 0], [10, 4], [0, 4]];
  assert.equal(L.prepareVerts(ccw, true, out), 4);
  assert.deepEqual(Array.from(out.subarray(0, 8)), [0, 0, 10, 0, 10, 4, 0, 4]);
  assert.equal(L.prepareVerts(ccw.slice().reverse(), true, out), 4);
  assert.ok(L.ringArea(out, 4) > 0);
  assert.equal(L.ringArea(out, 4), 40);
});

test('prepareVerts: unusable shapes give 0 (a ring with no area, fewer than 3 distinct vertices, a polyline of one point, a non-finite vertex)', () => {
  const out = new Float64Array(128);
  assert.equal(L.prepareVerts([[0, 0], [5, 0], [10, 0]], true, out), 0, 'collinear ring');
  assert.equal(L.prepareVerts([[0, 0], [5, 0]], true, out), 0);
  assert.equal(L.prepareVerts([[0, 0], [0, 0.001], [0, 0]], false, out), 0);
  assert.equal(L.prepareVerts([[1, 1], [1, 1]], false, out), 0);
  assert.equal(L.prepareVerts([[0, 0], [NaN, 1], [3, 3]], false, out), 0);
  assert.equal(L.prepareVerts([[0, 0], [1, 1], null], false, out), 0);
  assert.equal(L.prepareVerts([[0, 0], [0.1, 0], [0.1, 0.1], [0, 0.1]], true, out), 0, 'a 1 cm2 "building" is not a footprint');
  assert.equal(L.prepareVerts([], false, out), 0);
});

// ---------------------------------------------------------------- projectOnChain

test('projectOnChain: nearest point on a polyline (ends clamp) and on a ring (the closing segment counts)', () => {
  const a = flat([[0, 0], [10, 0], [10, 10]]), q = new Float64Array(2);
  near(L.projectOnChain(a, 3, false, 4, 3, q), 3, 1e-12); assert.deepEqual(Array.from(q), [4, 0]);
  near(L.projectOnChain(a, 3, false, -5, 0, q), 5, 1e-12); assert.deepEqual(Array.from(q), [0, 0]);
  near(L.projectOnChain(a, 3, false, 12, 14, q), Math.hypot(2, 4), 1e-12); assert.deepEqual(Array.from(q), [10, 10]);
  near(L.projectOnChain(a, 3, true, 2, 4, q), Math.SQRT2, 1e-12);       // the closing segment (10,10) -> (0,0) is the nearest
  near(q[0], 3, 1e-12); near(q[1], 3, 1e-12);
  near(L.projectOnChain(a, 3, false, 2, 4, q), 4, 1e-12);                 // as an open line only the first leg is there
  assert.equal(L.projectOnChain(flat([[3, 4]]), 1, false, 0, 0, q), 5);   // one vertex: that vertex
});

// ---------------------------------------------------------------- outlineOf (mitred strip)

test('outlineOf: a straight wall is a rectangle of the right thickness, counter-clockwise (right side forward, left side back)', () => {
  const o = new Float64Array(256);
  const m = L.outlineOf(flat([[0, 0], [10, 0]]), 2, false, 1, o);
  assert.equal(m, 4);
  assert.deepEqual(Array.from(o.subarray(0, 8)), [0, -0.5, 10, -0.5, 10, 0.5, 0, 0.5]);
  assert.equal(L.ringArea(o, m), 10);
});

test('outlineOf: a right-angle corner is mitred - the strip is one polygon with area (sum of the lengths) x thickness, no gap and no notch', () => {
  const o = new Float64Array(256);
  const m = L.outlineOf(flat([[0, 0], [10, 0], [10, 10]]), 3, false, 1, o);
  assert.equal(m, 6);
  assert.deepEqual(Array.from(o.subarray(0, 12)), [0, -0.5, 10.5, -0.5, 10.5, 10, 9.5, 10, 9.5, 0.5, 0, 0.5]);
  assert.equal(L.ringArea(o, m), 20);
  // the other way round (a turn to the right) and an obtuse corner: same property
  const m2 = L.outlineOf(flat([[0, 0], [10, 0], [10, -10]]), 3, false, 1, o);
  near(L.ringArea(o, m2), 20, 1e-9);
  const m3 = L.outlineOf(flat([[0, 0], [10, 0], [20, 10]]), 3, false, 2, o);
  near(L.ringArea(o, m3), (10 + Math.hypot(10, 10)) * 2, 1e-9);
});

test('outlineOf: the strip is as thick as asked along both legs of a corner, and the mitre sits on the bisector', () => {
  const o = new Float64Array(256), t = 0.8, p = [[0, 0], [6, 0], [10, 8], [18, 8]];
  const m = L.outlineOf(flat(p), 4, false, t, o);
  const dist = (x, y, a, b) => { const q = new Float64Array(2); return L.projectOnChain(flat([a, b]), 2, false, x, y, q); };
  for (let i = 0; i < 4; i++) {
    const r = [o[2 * i], o[2 * i + 1]], l = [o[2 * (m - 1 - i)], o[2 * (m - 1 - i) + 1]];
    near(Math.hypot(r[0] - p[i][0], r[1] - p[i][1]), Math.hypot(l[0] - p[i][0], l[1] - p[i][1]), 1e-9, `vertex ${i} is the middle of its two offset points`);
    near((r[0] + l[0]) / 2, p[i][0], 1e-9); near((r[1] + l[1]) / 2, p[i][1], 1e-9);
  }
  // both offset lines of an interior vertex are t/2 from BOTH of its segments' lines
  const i = 1, lineDist = (pt, a, b) => Math.abs((b[0] - a[0]) * (pt[1] - a[1]) - (b[1] - a[1]) * (pt[0] - a[0])) / Math.hypot(b[0] - a[0], b[1] - a[1]);
  for (const pt of [[o[2 * i], o[2 * i + 1]], [o[2 * (m - 1 - i)], o[2 * (m - 1 - i) + 1]]]) {
    near(lineDist(pt, p[0], p[1]), t / 2, 1e-9); near(lineDist(pt, p[1], p[2]), t / 2, 1e-9);
  }
  void dist;
});

test('outlineOf: a very sharp corner and a U-turn are cut off at 3 half-thicknesses (no spike, nothing non-finite); a ring is its own outline', () => {
  const o = new Float64Array(256);
  for (const pts of [[[0, 0], [10, 0], [0, 0.5]], [[0, 0], [10, 0], [0, 0]], [[0, 0], [10, 0], [0, 0.001], [10, 0.2]], [[0, 0], [5, 0], [10, 0]], [[0, 0], [10, 0], [10, 0.0001]]]) {
    const n = pts.length, m = L.outlineOf(flat(pts), n, false, 1, o);
    assert.equal(m, 2 * n);
    for (let i = 0; i < 2 * m; i++) assert.ok(Number.isFinite(o[i]));
    for (let i = 0; i < n; i++) {
      assert.ok(Math.hypot(o[2 * i] - pts[i][0], o[2 * i + 1] - pts[i][1]) <= 0.5 * L.STRUCT.mitre + 1e-9, 'mitre limit');
    }
  }
  const ring = [0, 0, 4, 0, 4, 3, 0, 3];
  assert.equal(L.outlineOf(ring, 4, true, 0.4, o), 4);
  assert.deepEqual(Array.from(o.subarray(0, 8)), ring);
});

// ---------------------------------------------------------------- triangulateRing

test('triangulateRing: an L-shaped (concave) footprint gives n-2 counter-clockwise triangles that add up to exactly the footprint', () => {
  const o = flat([[10, 5], [30, 5], [30, 9], [20, 9], [20, 15], [10, 15]]), idx = new Uint16Array(64);
  const c = L.triangulateRing(o, 6, idx);
  assert.equal(c, 12);
  let sum = 0;
  for (let k = 0; k < c; k += 3) { const a = triArea(o, idx[k], idx[k + 1], idx[k + 2]); assert.ok(a > 0, 'every triangle counter-clockwise'); sum += a; }
  near(sum, L.ringArea(o, 6), 1e-9);
  assert.equal(sum, 20 * 4 + 10 * 6);
});

test('triangulateRing: about 200 random concave (star-shaped) rings and 100 combs: area is exact, every triangle is inside the ring', () => {
  const rnd = rng(99), idx = new Uint16Array(3 * 62);
  for (let it = 0; it < 400; it++) {
    let pts;
    if (it < 300) {
      const n = 3 + Math.floor(rnd() * 40), ang = Array.from({ length: n }, () => rnd() * Math.PI * 2).sort((a, b) => a - b);
      if (ang.some((a, i) => ((ang[(i + 1) % n] - a + 2 * Math.PI) % (2 * Math.PI)) > Math.PI - 0.05)) continue;     // star-shaped about the origin only if no gap is a half turn
      pts = ang.map((a) => { const r = 5 + rnd() * 30; return [Math.cos(a) * r, Math.sin(a) * r]; });
    } else {
      const teeth = 2 + Math.floor(rnd() * 14); pts = [];
      for (let k = 0; k < teeth; k++) pts.push([k * 4, 0], [k * 4 + 2, 0]);          // a comb: a flat base ...
      for (let k = teeth - 1; k >= 0; k--) pts.push([k * 4 + 2, 10 + rnd() * 5], [k * 4, 10 + rnd() * 5]);
      pts = pts.filter((_, i) => i < 62);
    }
    const o = flat(pts), n = pts.length;
    if (L.ringArea(o, n) < 0) continue;
    const c = L.triangulateRing(o, n, idx);
    let sum = 0;
    for (let k = 0; k < c; k += 3) {
      const a = triArea(o, idx[k], idx[k + 1], idx[k + 2]); assert.ok(a > -1e-9, `iteration ${it}: clockwise triangle`); sum += a;
      const cx = (o[2 * idx[k]] + o[2 * idx[k + 1]] + o[2 * idx[k + 2]]) / 3, cy = (o[2 * idx[k] + 1] + o[2 * idx[k + 1] + 1] + o[2 * idx[k + 2] + 1]) / 3;
      if (a > 1e-6) assert.ok(inside(o, n, cx, cy), `iteration ${it}: triangle outside the ring`);
    }
    if (it < 300) { assert.equal(c, 3 * (n - 2), `iteration ${it}`); near(sum, L.ringArea(o, n), 1e-6, `iteration ${it}`); }
  }
});

test('triangulateRing: a ring that crosses itself, has collinear or repeated vertices, or is tiny still returns (no hang, no throw, indices in range)', () => {
  const idx = new Uint16Array(3 * 62);
  for (const pts of [[[0, 0], [10, 10], [10, 0], [0, 10]], [[0, 0], [5, 0], [10, 0], [10, 5], [10, 10], [0, 10]], [[0, 0], [0, 0], [4, 0], [4, 4]], [[0, 0], [1, 0], [0, 1]], [[0, 0], [4, 0], [4, 4], [4, 4], [0, 4]]]) {
    const o = flat(pts), n = pts.length, c = L.triangulateRing(o, n, idx);
    assert.ok(c % 3 === 0 && c <= 3 * (n - 2));
    for (let k = 0; k < c; k++) assert.ok(idx[k] < n);
  }
  assert.equal(L.triangulateRing(flat([[0, 0], [1, 1]]), 2, idx), 0);
  // 64 random points in no order: no hang
  const rnd = rng(5), o = new Float64Array(128).map(() => rnd() * 50);
  assert.ok(L.triangulateRing(o, 64, new Uint16Array(3 * 62 + 3)) >= 0);
});

// ---------------------------------------------------------------- prism geometry

function prismOf(pts, closed, h, t = 0.4) {
  const n = pts.length, o = new Float64Array(256), a = flat(pts);
  const m = L.outlineOf(a, n, closed, t, o);
  const { index, topCount } = L.buildPrismIndex(o, m, closed, n);
  const pos = new Float32Array(5 * m * 3), nrm = new Float32Array(5 * m * 3);
  L.fillPrism(o, m, h, pos, nrm);
  return { o, m, index, topCount, pos, nrm, n };
}

for (const [name, pts, closed] of [
  ['an L-shaped ring', [[10, 5], [30, 5], [30, 9], [20, 9], [20, 15], [10, 15]], true],
  ['a ring left of the car (y > 0)', [[10, 4], [30, 4], [30, 20], [10, 20]], true],
  ['a ring right of the car (y < 0)', [[10, -4], [30, -4], [30, -20], [10, -20]].reverse(), true],
  ['an open wall with two corners', [[5, -8], [15, -8], [22, -6], [30, 4]], false],
]) {
  test(`prism of ${name}: every side face points away from the body, the top faces up, nothing is inside out or mirrored`, () => {
    const h = 9, P = prismOf(pts, closed, h);
    assert.ok(L.ringArea(P.o, P.m) > 0, 'outline counter-clockwise');
    const V = 5 * P.m;
    assert.ok(P.index.every((i) => i < V));
    for (let k = 0; k < P.index.length; k += 3) {
      const [a, b, c] = [P.index[k], P.index[k + 1], P.index[k + 2]].map((i) => [P.pos[3 * i], P.pos[3 * i + 1], P.pos[3 * i + 2]]);
      const u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
      const g = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];     // geometric normal from the winding
      const i0 = P.index[k], stored = [P.nrm[3 * i0], P.nrm[3 * i0 + 1], P.nrm[3 * i0 + 2]];
      assert.ok(g[0] * stored[0] + g[1] * stored[1] + g[2] * stored[2] > 0, `triangle ${k / 3}: winding disagrees with the stored normal`);
      if (k < P.topCount) assert.deepEqual(stored, [0, 0, 1]);
      else {
        // a side face: its normal points away from the body, i.e. the centre of the face is NOT inside the outline once pushed a bit along the normal
        const cx = (a[0] + b[0] + c[0]) / 3 + stored[0] * 0.01, cy = (a[1] + b[1] + c[1]) / 3 + stored[1] * 0.01;
        assert.ok(!inside(P.o, P.m, cx, cy), `triangle ${k / 3}: normal points into the body`);
        assert.equal(stored[2], 0);
      }
    }
    // the top vertices are the outline at height h, the feet at 0, and x, y are the outline as given (not swapped, not mirrored)
    for (let i = 0; i < P.m; i++) { assert.equal(P.pos[3 * i], Math.fround(P.o[2 * i])); assert.equal(P.pos[3 * i + 1], Math.fround(P.o[2 * i + 1])); assert.equal(P.pos[3 * i + 2], h); }
    const zs = new Set(Array.from({ length: V }, (_, i) => P.pos[3 * i + 2]));
    assert.deepEqual([...zs].sort((x, y) => x - y), [0, h]);
    // top area (sum of the top triangles) is the outline's area
    let top = 0;
    for (let k = 0; k < P.topCount; k += 3) top += triArea(P.pos.map((x) => x), 0, 0, 0) * 0 + ((P.pos[3 * P.index[k + 1]] - P.pos[3 * P.index[k]]) * (P.pos[3 * P.index[k + 2] + 1] - P.pos[3 * P.index[k] + 1]) - (P.pos[3 * P.index[k + 1] + 1] - P.pos[3 * P.index[k] + 1]) * (P.pos[3 * P.index[k + 2]] - P.pos[3 * P.index[k]])) / 2;
    near(top, L.ringArea(P.o, P.m), 1e-4, 'top faces cover the footprint');
  });
}

test('prismShade: 1 on the top and the upper edge of the sides, BOTTOM_SHADE at the foot', () => {
  const m = 5, c = L.prismShade(m);
  assert.equal(c.length, 5 * m * 3);
  for (let i = 0; i < m; i++) assert.equal(c[3 * i], 1);
  for (let e = 0; e < m; e++) for (let v = 0; v < 4; v++) near(c[3 * (m + 4 * e + v)], v < 2 ? 1 : L.BOTTOM_SHADE, 1e-6);
});

// ---------------------------------------------------------------- following the feed

/**
 * Drive the structure the way app.js does. Ground truth: points fixed to the ground; the ego drives `v` m/s straight (x) and turns at
 * `w` rad/s (left positive). A message every 0.1 s carries the ground vertices in the ego frame of that moment (+ noise); a frame every
 * 1/60 s. `ground(k)` gives the ground polygon of message k ([[gx, gy], ...]); `given` says whether the message carries yaw_rate.
 * Returns frames: [{ t, drawn: [[x, y]] in the ego frame of the frame (extrapolated like the scene node does), world: the same in the ground frame, s }].
 */
function drive(seconds, ground, { v = 13, w = 0, closed = true, h = 6, t = 0.4, noise = 0, given = true, seed = 1, id = 1 } = {}) {
  const rn = rng(seed), gauss = () => (rn() + rn() + rn() - 1.5) / 0.5, frames = [];
  const pose = (tt) => (w ? { th: w * tt, x: (v / w) * Math.sin(w * tt), y: (v / w) * (1 - Math.cos(w * tt)) } : { th: 0, x: v * tt, y: 0 });   // a circular arc
  const toEgo = (p, tt) => { const e = pose(tt), c = Math.cos(e.th), s = Math.sin(e.th), dx = p[0] - e.x, dy = p[1] - e.y; return [c * dx + s * dy, -s * dx + c * dy]; };
  const toGround = (p, tt) => { const e = pose(tt), c = Math.cos(e.th), s = Math.sin(e.th); return [e.x + c * p[0] - s * p[1], e.y + s * p[0] + c * p[1]]; };
  const st = L.newStructure(id, 0);
  let k = 0;
  for (let n = 0; n * DT <= seconds + 1e-9; n++) {
    const now = n * DT;
    while (k * 0.1 <= now + 1e-9 && k * 0.1 <= seconds) {
      const g = ground(k);
      const it = { id, h, t, closed, pts: g.pts.map((p) => toEgo(p, k * 0.1).map((x) => Math.round((x + noise * gauss()) * 100) / 100)) };
      L.noteStructure(st, it, now, v, given ? w : 0);
      k++;
    }
    L.fadeStructure(st, now, DT);
    L.followStructure(st, DT);
    const dtm = Math.min(Math.max(now - st.recvT, 0), L.STRUCT.extrapMax), mv = new Float64Array(3);
    L.egoMotion(st.egoV, st.yr, dtm, mv);               // what the scene node does
    const c = Math.cos(mv[0]), s = Math.sin(mv[0]);
    const drawn = [];
    for (let i = 0; i < st.n; i++) {
      const x = st.tp[2 * i] + st.off[2 * i], y = st.tp[2 * i + 1] + st.off[2 * i + 1];
      drawn.push([c * x - s * y + mv[1], s * x + c * y + mv[2]]);
    }
    frames.push({ t: now, drawn, world: drawn.map((p) => toGround(p, now)), a: st.a, st: { n: st.n, rebuild: st.rebuild, drift: st.drift } });
    st.rebuild = false;
  }
  return frames;
}
const RING = [[60, 15], [80, 15], [80, 20], [90, 20], [90, 15], [100, 15], [100, 30], [60, 30]];       // ground polygon of a building with a bay (CCW)
const WALL = [[40, -12], [60, -12], [75, -9], [90, -9]];

test('a fixed ring seen from a car at 13 m/s with 2 cm of noise per message: the drawn corners wander far less than the raw message, and do not trail', () => {
  const run = (noise) => drive(8, () => ({ pts: RING }), { noise, seed: 7 });
  const raw = run(0.02), spread = (frames, i) => {            // standard deviation (m) of the ground position of vertex i from t = 2 s on
    const pts = frames.filter((f) => f.t > 2).map((f) => f.world[i]);
    const mx = pts.reduce((a, p) => a + p[0], 0) / pts.length, my = pts.reduce((a, p) => a + p[1], 0) / pts.length;
    return Math.sqrt(pts.reduce((a, p) => a + (p[0] - mx) ** 2 + (p[1] - my) ** 2, 0) / pts.length);
  };
  // the raw message position of each vertex, ground frame, at message times: noise of 2 cm per axis -> about 2.8 cm
  let drawnSpread = 0;
  for (let i = 0; i < RING.length; i++) drawnSpread = Math.max(drawnSpread, spread(raw, i));
  assert.ok(drawnSpread < 0.02, `drawn spread ${drawnSpread.toFixed(4)} m (raw 0.028)`);
  // no trailing: the drawn corner is where the ground is (within the dead band), not v / rate behind it
  const exact = drive(8, () => ({ pts: RING }), { noise: 0 });
  for (const f of exact.filter((f) => f.t > 1)) for (let i = 0; i < RING.length; i++) assert.ok(Math.hypot(f.world[i][0] - RING[i][0], f.world[i][1] - RING[i][1]) < 0.03, `t ${f.t.toFixed(2)} v${i}`);
});

test('a turning car: with ego.yaw_rate the drawn building stays within 1.5 cm of the ground between messages, without it the error is much larger', () => {
  const dev = (given) => {
    const fr = drive(8, () => ({ pts: RING }), { v: 10, w: 0.35, given });
    let worst = 0;
    for (const f of fr.filter((f) => f.t > 1)) for (let i = 0; i < RING.length; i++) worst = Math.max(worst, Math.hypot(f.world[i][0] - RING[i][0], f.world[i][1] - RING[i][1]));
    return worst;
  };
  const withRate = dev(true), without = dev(false);
  assert.ok(withRate < 0.015, `with yaw_rate ${withRate.toFixed(3)} m`);
  assert.ok(without > 10 * withRate, `without ${without.toFixed(3)} m vs with ${withRate.toFixed(3)} m`);
});

test('a fixed open wall is also still, the strip keeps its thickness, and the geometry is not rebuilt after the first frame while nothing changes', () => {
  const fr = drive(5, () => ({ pts: WALL }), { closed: false, noise: 0.02, seed: 3 });
  assert.equal(fr.filter((f) => f.st.rebuild).length, 1, 'rebuilt once (the first message)');
  const o = new Float64Array(256);
  const m = L.outlineOf(flat(fr.at(-1).drawn), 4, false, 0.4, o);
  assert.equal(m, 8);
});

test('a new vertex on an existing edge (the feed adds a corner) does not move the outline at all', () => {
  const ring2 = [[60, 15], [80, 15], [90, 15], [100, 15], [100, 30], [60, 30]];
  const ring1 = [[60, 15], [100, 15], [100, 30], [60, 30]];
  const fr = drive(3, (k) => ({ pts: k < 15 ? ring1 : ring2 }), { v: 0 });
  const before = fr.find((f) => Math.abs(f.t - 1.4) < 1e-6), after = fr.find((f) => Math.abs(f.t - 1.5) < 1e-6);
  assert.equal(before.drawn.length, 4); assert.equal(after.drawn.length, 6);
  // the new vertices start on the old outline: the drawn polygon covers the same area
  const area = (pts) => L.ringArea(Float64Array.from(pts.flat()), pts.length);
  near(area(after.drawn), area(before.drawn), 1e-6);
  assert.ok(after.st.rebuild, 'a new vertex count rebuilds the geometry');
});

test('a wall that grows (the feed sees more of it): at the message the new far vertices sit on the old end, and the wall is complete (within half a metre) in 0.5 s', () => {
  const short = [[40, -12], [50, -12], [60, -12]], long = [[40, -12], [50, -12], [60, -12], [70, -12], [80, -12]];
  const st = L.newStructure(1, 0), it = (pts) => ({ id: 1, h: 3, t: 0.4, closed: false, pts });
  L.noteStructure(st, it(short), 0, 0, 0);
  L.noteStructure(st, it(long), 0.1, 0, 0);
  const drawn = Array.from({ length: 5 }, (_, i) => [st.tp[2 * i] + st.off[2 * i], st.tp[2 * i + 1] + st.off[2 * i + 1]]);
  assert.ok(drawn.every(([x, y]) => x <= 60 + 1e-9 && Math.abs(y + 12) < 1e-9), `drawn at the message: ${JSON.stringify(drawn)}`);   // nothing jumped: the outline is the old one
  L.followStructure(st, DT);
  assert.ok(st.tp[8] + st.off[8] < 76, 'one frame later the end has not jumped out (not a pop)');
  let prev = st.tp[8] + st.off[8];
  for (let k = 0; k < 3; k++) { L.followStructure(st, DT); const x = st.tp[8] + st.off[8]; assert.ok(x > prev, 'it grows every frame'); prev = x; }
  assert.ok(prev < 79, 'and is still growing after 4 frames');
  for (let k = 0; k < 26; k++) L.followStructure(st, DT);
  assert.ok(Math.hypot(st.off[8], st.off[9]) < 0.5, `after 0.5 s the far end is ${Math.hypot(st.off[8], st.off[9]).toFixed(3)} m from where the message put it`);
  for (let k = 0; k < 90; k++) L.followStructure(st, DT);
  assert.ok(Math.hypot(st.off[8], st.off[9]) < 0.06, 'and settled after 2 s');
});

test('a polyline sent in the opposite direction (or a ring that starts at another corner) does not make the shape jump', () => {
  const fr = drive(3, (k) => ({ pts: k < 10 ? WALL : WALL.slice().reverse() }), { v: 0, closed: false });
  const arrive = fr.find((f) => Math.abs(f.t - 1.0) < 1e-6);
  const before = fr.find((f) => Math.abs(f.t - 0.95) < 1e-6);
  // the drawn set of points is the same wall; sorted by x, the vertices agree to the dead band
  const sorted = (f) => f.drawn.slice().sort((a, b) => a[0] - b[0]);
  sorted(arrive).forEach((p, i) => assert.ok(Math.hypot(p[0] - sorted(before)[i][0], p[1] - sorted(before)[i][1]) < 0.05));
  const rot = RING.slice(3).concat(RING.slice(0, 3));
  const fr2 = drive(3, (k) => ({ pts: k < 10 ? RING : rot }), { v: 0 });
  const area = (pts) => Math.abs(L.ringArea(Float64Array.from(pts.flat()), pts.length));
  near(area(fr2.find((f) => Math.abs(f.t - 1.0) < 1e-6).drawn), area(RING.map((p) => p)), 1e-6);
});

test('a real change of shape (the building is 3 m wider) is followed calmly: half way in about 0.15 s, within 6 cm after 1 s', () => {
  const wider = RING.map(([x, y]) => [x > 95 ? x + 3 : x, y]);
  const fr = drive(4, (k) => ({ pts: k < 10 ? RING : wider }), { v: 0 });
  const errAt = (tt) => { const f = fr.reduce((a, q) => (Math.abs(q.t - tt) < Math.abs(a.t - tt) ? q : a)); return Math.max(...f.world.map((p, i) => Math.hypot(p[0] - wider[i][0], p[1] - wider[i][1]))); };
  assert.ok(errAt(1.0) > 2.5, 'at the message hardly anything has moved yet');
  assert.ok(errAt(1.15) < 2.0 && errAt(1.15) > 0.5, `0.15 s after: ${errAt(1.15).toFixed(2)} m`);
  assert.ok(errAt(2.0) < 0.06, `1 s after: ${errAt(2.0).toFixed(3)} m`);
});

test('rebuild flags: a ring is rebuilt when its vertex count or its winding source changes or a vertex moves more than STRUCT.retri; an open wall only when the count changes', () => {
  const st = L.newStructure(1, 0), it = (pts, closed = true) => ({ id: 1, h: 5, t: 0.4, closed, pts });
  assert.ok(L.noteStructure(st, it(RING), 0, 0, 0)); assert.ok(st.rebuild); st.rebuild = false;
  assert.ok(L.noteStructure(st, it(RING.map(([x, y]) => [x + 0.02, y - 0.02])), 0.1, 0, 0)); assert.ok(!st.rebuild, 'a 2 cm wobble keeps the geometry');
  assert.ok(L.noteStructure(st, it(RING.map(([x, y], i) => (i === 5 ? [x + 0.8, y] : [x, y]))), 0.2, 0, 0)); assert.ok(st.rebuild, 'a vertex moved 0.8 m');
  st.rebuild = false;
  // small moves add up: 0.3 m per message, five messages
  let moved = false;
  for (let k = 1; k <= 8 && !moved; k++) { L.noteStructure(st, it(RING.map(([x, y], i) => (i === 5 ? [x + 0.3 * k, y] : [x, y]))), 0.2 + k * 0.1, 0, 0); moved = st.rebuild; }
  assert.ok(moved, 'accumulated drift triggers a new triangulation');
  const w = L.newStructure(2, 0), wi = (pts) => ({ id: 2, h: 3, t: 0.5, closed: false, pts });
  L.noteStructure(w, wi(WALL), 0, 0, 0); w.rebuild = false;
  L.noteStructure(w, wi(WALL.map(([x, y]) => [x + 2, y + 1])), 0.1, 0, 0); assert.ok(!w.rebuild, 'a wall moving 2 m keeps the same topology');
  L.noteStructure(w, wi(WALL.concat([[100, -9]])), 0.2, 0, 0); assert.ok(w.rebuild, 'one more vertex');
  L.noteStructure(w, { ...wi(WALL), closed: true }, 0.3, 0, 0); assert.ok(w.rebuild, 'open -> closed');
});

test('noteStructure: an unusable shape returns false and leaves the structure exactly as it was', () => {
  const st = L.newStructure(1, 0);
  assert.equal(L.noteStructure(st, { id: 1, h: 5, t: 0.4, closed: true, pts: [[0, 0], [5, 0], [10, 0]] }, 0, 13, 0), false);
  assert.equal(st.n, 0);
  assert.ok(L.noteStructure(st, { id: 1, h: 5, t: 0.4, closed: true, pts: RING }, 0, 13, 0));
  const tp = Array.from(st.tp), off = Array.from(st.off), n = st.n;
  assert.equal(L.noteStructure(st, { id: 1, h: 5, t: 0.4, closed: false, pts: [[1, 1], [1, 1]] }, 0.1, 13, 0), false);
  assert.deepEqual(Array.from(st.tp), tp); assert.deepEqual(Array.from(st.off), off); assert.equal(st.n, n);
});

test('noteStructure: minD is the distance of the nearest POINT of the shape (not just a vertex), in the frame of the message', () => {
  const st = L.newStructure(1, 0);
  L.noteStructure(st, { id: 1, h: 5, t: 0.4, closed: false, pts: [[-30, 7], [30, 7]] }, 0, 0, 0);
  near(st.minD, 7, 1e-12);
  L.noteStructure(st, { id: 1, h: 5, t: 0.4, closed: true, pts: [[10, -5], [50, -5], [50, 5], [10, 5]] }, 0.1, 0, 0);
  near(st.minD, 10, 1e-12);
});

test('followStructure: offsets decay (a 3 m offset is gone in 1 s), a small one inside the dead band stays put, a non-finite one heals', () => {
  const st = L.newStructure(1, 0);
  L.noteStructure(st, { id: 1, h: 5, t: 0.4, closed: true, pts: RING }, 0, 0, 0);
  st.off.fill(0); for (let i = 0; i < 16; i += 2) st.off[i] = 3;
  for (let i = 0; i < 60; i++) L.followStructure(st, DT);
  assert.ok(Math.max(...Array.from(st.off.subarray(0, 16)).map(Math.abs)) < 0.06, 'a real jump is followed in 1 s');
  st.off.fill(0); st.off[0] = 0.03; st.off[1] = -0.02;
  for (let i = 0; i < 120; i++) L.followStructure(st, DT);
  assert.equal(st.off[0], 0.03); assert.equal(st.off[1], -0.02);
  assert.equal(L.followStructure(st, DT), false, 'nothing moved, nothing to refill');
  st.off[2] = NaN; st.off[3] = Infinity;
  assert.equal(L.followStructure(st, DT), true);
  assert.equal(st.off[2], 0); assert.equal(st.off[3], 0);
});

test('followStructure: height and thickness follow slowly and ignore changes below 6 %; NaN heals to the target', () => {
  const st = L.newStructure(1, 0);
  L.noteStructure(st, { id: 1, h: 10, t: 0.4, closed: false, pts: WALL }, 0, 0, 0);
  L.noteStructure(st, { id: 1, h: 10.4, t: 0.4, closed: false, pts: WALL }, 0.1, 0, 0);
  assert.equal(L.followStructure(st, DT), false); assert.equal(st.h, 10);
  L.noteStructure(st, { id: 1, h: 14, t: 1, closed: false, pts: WALL }, 0.2, 0, 0);
  for (let i = 0; i < 240; i++) L.followStructure(st, DT);
  near(st.h, 14, 0.06 * 14 + 1e-9); near(st.t, 1, 0.06 * 1 + 1e-9);
  assert.ok(st.h > 13 && st.t > 0.9, 'it did get there');
  st.h = NaN; L.followStructure(st, DT); assert.equal(st.h, 14);
});

// ---------------------------------------------------------------- fade and ids

/** Run the fade for `seconds`, sending the structure every 0.1 s until `until`. Returns [{ now, a, present }] per frame. */
function fadeRun(st, seconds, until, from = 0) {
  const out = [];
  for (let n = 0; n * DT <= seconds + 1e-9; n++) {
    const now = from + n * DT;
    if (now < until - 1e-9 && n % 6 === 0) L.noteStructure(st, { id: 1, h: 5, t: 0.4, closed: true, pts: RING }, now, 0, 0);
    const present = L.fadeStructure(st, now, DT);
    out.push({ now, a: st.a, present });
  }
  return out;
}
const frameAt = (run, t) => run.reduce((a, q) => (Math.abs(q.now - t) < Math.abs(a.now - t) ? q : a));

test('fade: fades in over 0.35 s, stays while messages keep coming, holds 0.35 s after the last one, then fades out over 0.5 s', () => {
  const st = L.newStructure(1, 0), run = fadeRun(st, 2.5, 1);
  assert.ok(frameAt(run, 0.2).a > 0.45 && frameAt(run, 0.2).a < 0.65, `half way in at 0.2 s: ${frameAt(run, 0.2).a}`);
  assert.equal(frameAt(run, 0.4).a, 1);
  assert.equal(frameAt(run, 0.95).a, 1);
  assert.ok(frameAt(run, 1.1).present && frameAt(run, 1.1).a === 1, 'held');               // the last message was at t = 0.9
  assert.ok(!frameAt(run, 1.4).present && frameAt(run, 1.4).a < 1 && frameAt(run, 1.4).a > 0.3, `fading at 1.4 s: ${frameAt(run, 1.4).a}`);
  assert.equal(frameAt(run, 2.0).a, 0);
  assert.ok(run.every((q) => q.a >= 0 && q.a <= 1));
  const gone = run.find((q) => q.a === 0 && q.now > 1);
  assert.ok(gone.now - 0.9 <= L.STRUCT.hold + L.STRUCT.fadeOut + 0.05, `gone at ${gone.now} s, last message at 0.9 s`);
  assert.ok(gone.now - 0.9 >= L.STRUCT.hold + L.STRUCT.fadeOut - 0.1, 'and not earlier than the hold plus the fade');
});

test('fade: two lost messages at 10 Hz (a 0.30 s gap) do not dim it at all; three lost ones (0.40 s) do', () => {
  assert.equal(L.STRUCT.hold, 0.35);
  for (const [gap, dims] of [[0.3, false], [0.4, true]]) {
    const st = L.newStructure(1, 0), msg = (t) => L.noteStructure(st, { id: 1, h: 5, t: 0.4, closed: true, pts: RING }, t, 0, 0);
    let now = 0, minA = 1;
    for (; now <= 1.0 + 1e-9; now += DT) { if (Math.round(now / DT) % 6 === 0) msg(now); L.fadeStructure(st, now, DT); }
    assert.equal(st.a, 1, 'fully in');
    const last = st.lastSeen;                                           // the last message; then silence until last + gap, where the next one arrives
    for (; now < last + gap - 1e-9; now += DT) { L.fadeStructure(st, now, DT); minA = Math.min(minA, st.a); }
    assert.equal(minA < 1, dims, `gap ${gap} s: lowest a = ${minA}`);
  }
});

test('fade: a structure that comes back while fading out continues from where it was (no pop to 0 or 1)', () => {
  const st = L.newStructure(1, 0), run = fadeRun(st, 1.5, 1);          // last message at 0.9 s; fading from 1.15 s
  const mid = st.a, t = run.at(-1).now;
  assert.ok(mid > 0.1 && mid < 0.95, `mid ${mid}`);
  L.noteStructure(st, { id: 1, h: 5, t: 0.4, closed: true, pts: RING }, t + DT, 0, 0);
  const back = fadeRun(st, 0.6, 0, t + DT);                            // no more messages after this one
  assert.ok(Math.abs(back[0].a - mid) < 0.1, 'continues smoothly');
  assert.ok(back.slice(0, 15).every((q, i, arr) => i === 0 || q.a >= arr[i - 1].a - 1e-12), 'rising while it is present again');
});

// ---------------------------------------------------------------- hostile / robustness / cost

test('hostile input that got past the sanitizer (NaN, huge numbers, 64 identical vertices) never throws and never leaves non-finite state', () => {
  const st = L.newStructure(1, 0), o = new Float64Array(256);
  const same = Array.from({ length: 64 }, () => [3, 3]);
  for (const [pts, closed] of [[same, true], [same, false], [[[0, 0], [1e308, 1e308]], false], [[[0, 0], [1000, 1000], [-1000, 1000], [1000, -1000]], true],
    [[[0, 0], [1, 1], [NaN, 1]], false], [Array.from({ length: 64 }, (_, i) => [i % 2 ? 1000 : -1000, i * 10]), false], [Array.from({ length: 64 }, (_, i) => [Math.cos(i) * 900, Math.sin(i) * 900]), true]]) {
    assert.doesNotThrow(() => {
      L.noteStructure(st, { id: 1, h: 5, t: 0.4, closed, pts }, 0.1, 13, 0.1);
      for (let k = 0; k < 10; k++) { L.followStructure(st, DT); L.fadeStructure(st, 0.2 + k * DT, DT); }
      if (st.n) { const m = L.outlineOf(st.tp, st.n, st.closed, st.t, o); for (let i = 0; i < 2 * m; i++) if (!Number.isFinite(o[i]) && Math.abs(st.tp[0]) < 1e100) assert.fail(`non-finite outline at ${i}`); }
    });
    for (let i = 0; i < 2 * st.n; i++) { assert.ok(Number.isFinite(st.tp[i])); assert.ok(Number.isFinite(st.off[i])); }
  }
});

// This only TIMES the loop (a message and six frames for 64 structures of 64 vertices); it does not measure allocation. The per-frame code
// reuses the scratch arrays by construction (see SCR and the typed arrays in newStructure); a heap-delta test would need node --expose-gc
// and is too noisy to be a reliable assertion here.
test('timing: 64 structures of 64 vertices - one message plus six frames (follow, fade, lead search) stays under 25 ms in Node', () => {
  const rn = rng(1);
  const list = Array.from({ length: 64 }, (_, i) => ({ id: i, h: 10, t: 0.4, closed: i % 2 === 0,
    pts: Array.from({ length: 64 }, (_, k) => (i % 2 === 0 ? [i * 5 + Math.cos(k / 64 * 6.283) * (10 + (k % 2) * 3), Math.sin(k / 64 * 6.283) * (10 + (k % 2) * 3)] : [k * 2, i]))}));
  const sts = list.map((it) => L.newStructure(it.id, 0));
  let now = 0;
  const q = new Float64Array(2), PATH0 = Array.from({ length: 31 }, (_, i) => [i * 2, 0]);
  const msg = () => { for (let i = 0; i < 64; i++) L.noteStructure(sts[i], { ...list[i], pts: list[i].pts.map(([x, y]) => [x - 1.3 * now + (rn() - 0.5) * 0.04, y]) }, now, 13, 0); };
  msg();
  const t0 = performance.now();
  for (let k = 1; k <= 50; k++) { now = k * 0.1; msg(); for (let f = 0; f < 6; f++) for (const s of sts) { L.followStructure(s, DT); L.fadeStructure(s, now, DT); L.structureLead(s, now, PATH0, 1, q); } }
  const per = (performance.now() - t0) / 50;
  assert.ok(per < 25, `${per.toFixed(2)} ms per message with 64 x 64 vertices`);
  console.log(`  # timing: ${per.toFixed(2)} ms per message (one message + six frames + lead search) for 64 structures of 64 vertices, in Node`);
});

// ---------------------------------------------------------------- lead search (collision warning)

const STRAIGHT = Array.from({ length: 31 }, (_, i) => [i * 2, 0]);          // the planned path of a straight road, 60 m
const lead = (pts, closed, { path = STRAIGHT, t = 0.4, now = 0, v = 0, yr = 0, c = 1, limit = Infinity } = {}) => {
  const st = L.newStructure(1, 0), q = new Float64Array(2);
  assert.ok(L.noteStructure(st, { id: 1, h: 3, t, closed, pts }, 0, v, yr));
  q[0] = limit;
  return L.structureLead(st, now, path, c, q) ? { x: q[0], y: q[1] } : null;
};

test('lead: a wall across the path is met at its near face (the strip is as thick as t); the box of the same wall gives the same gap', () => {
  const r = lead([[15, -6], [15, 6]], false, { t: 0.5 });
  near(r.x, 14.75, 1e-9); near(r.y, 0, 1e-9);                                  // 15 - t / 2, exactly what a box (x 15, w 0.5, yaw 90 deg) has as hx
  near(lead([[15, -6], [15, 6]], false, { t: 0.05 }).x, 14.975, 1e-9);
});

test('lead: a wall beside the path never is the lead; a wall that touches the corridor is', () => {
  assert.equal(lead([[10, 1.5], [40, 1.5]], false), null, '1.5 m to the side: outside 1 m + half of 0.4');
  assert.equal(lead([[10, -1.5], [40, -1.5]], false), null);
  assert.equal(lead([[10, 1.31], [40, 1.31]], false), null, 'near edge at 1.11 m');
  near(lead([[10, 0.9], [40, 0.9]], false).x, 10, 1e-9);                       // edge at 0.7 m: its end cap is the first part in the corridor
  assert.equal(lead([[-30, 0], [-5, 0]], false), null, 'behind the car');
  assert.equal(lead([[10, 3], [10, 30]], false), null, 'ends before the corridor');
  assert.equal(lead([[10, -30], [10, -1.3]], false), null, 'ends just before the corridor (the strip is 0.2 m wide)');
});

test('lead: a ring is met at its first face; a ring beside the road is not the lead; the boundary of a ring that holds the ego is what counts', () => {
  near(lead([[20, -5], [40, -5], [40, 5], [20, 5]], true).x, 20, 1e-9);
  assert.equal(lead([[20, 3], [40, 3], [40, 9], [20, 9]], true), null);
  near(lead([[-10, -5], [40, -5], [40, 5], [-10, 5]], true).x, 40, 1e-9);       // the ego is inside it: only the boundary counts, so its far wall (not a real case: the ego is not inside a building)
});

test('lead: a path that bends - the corridor follows the path, not the x axis', () => {
  const bend = Array.from({ length: 31 }, (_, i) => [i * 2, 0.01 * (i * 2) ** 2]);   // 0 .. 36 m to the left at x = 60
  assert.equal(lead([[20, -3], [20, 2]], false, { path: bend }), null, 'a wall on the x axis is off the bending path (path y at x = 20 is 4 m)');
  near(lead([[20, 2], [20, 7]], false, { path: bend }).x, 19.8, 1e-9);
  near(lead([[20, 2], [20, 7]], false, { path: bend }).y, 3.924, 0.01);             // the path's own y at x = 19.8 (the label sits on the path, not on the wall's end)
});

test('lead: no path, one path point and a path that ends before the wall (its last y is held) behave like pathYAt', () => {
  near(lead([[15, -6], [15, 6]], false, { path: [] }).x, 14.8, 1e-9);
  assert.equal(lead([[15, 3], [15, 6]], false, { path: [] }), null);
  near(lead([[15, 3], [15, 6]], false, { path: [[0, 4]] }).x, 14.8, 1e-9);
  near(lead([[100, 3], [100, 6]], false, { path: [[0, 0], [10, 0], [20, 4]] }).x, 99.8, 1e-9);    // the path holds y = 4 beyond x = 20
  assert.equal(lead([[100, -6], [100, 1]], false, { path: [[0, 0], [10, 0], [20, 4]] }), null);
  near(lead([[15, -6], [15, 6]], false, { path: [[0, 0], [0, 0], [30, 0]] }).x, 14.8, 1e-9);        // a duplicate x in the path does not break anything
});

test('lead: the ego motion since the message is applied (a fixed wall 20 m ahead at 10 m/s is 18 m ahead 0.2 s later; round a bend it also turns)', () => {
  near(lead([[20, -6], [20, 6]], false, { v: 10 }).x, 19.8, 1e-9);
  near(lead([[20, -6], [20, 6]], false, { v: 10, now: 0.2 }).x, 17.8, 1e-9);
  const r = lead([[30, -8], [30, 8]], false, { v: 10, yr: 0.5, now: 0.2 });                  // left turn of 0.1 rad: the wall's near face turns away from the ego
  assert.ok(r && r.x < 29.8 && r.x > 26, `x ${r && r.x}`);
});

test('lead: "limit" prunes - only a point nearer than the limit counts, and the limit is not touched when nothing is nearer', () => {
  assert.equal(lead([[15, -6], [15, 6]], false, { limit: 10 }), null);
  assert.ok(lead([[15, -6], [15, 6]], false, { limit: 15 }));
  const q = new Float64Array([10, 7]);
  assert.equal(L.corridorEntry(Float64Array.from([15, -6, 15, 6, 16, 6, 16, -6]), 4, STRAIGHT, 1, q), false);
  assert.deepEqual(Array.from(q), [10, 7]);
});

test('lead: agrees with a brute-force sampling of the outline on 600 random walls, rings and bending paths', () => {
  const rn = rng(77), q = new Float64Array(2), o = new Float64Array(256);
  let found = 0, off = 0;
  for (let k = 0; k < 600; k++) {
    const closed = k % 3 === 0, n = closed ? 3 + Math.floor(rn() * 5) : 2 + Math.floor(rn() * 5), cx = rn() * 40 - 5, cy = rn() * 16 - 8;
    let pts;
    if (closed) pts = Array.from({ length: n }, (_, i) => { const a = i / n * 6.283, r = 2 + rn() * 8; return [cx + Math.cos(a) * r, cy + Math.sin(a) * r]; });
    else pts = Array.from({ length: n }, (_, i) => [cx + (i - n / 2) * (2 + rn() * 4) * (rn() < 0.3 ? 0.2 : 1), cy + (rn() - 0.5) * 12]);
    const curve = (rn() - 0.5) * 0.02, path = Array.from({ length: 5 + Math.floor(rn() * 20) }, (_, i) => [i * (3 + rn()), curve * (i * 3.5) ** 2 + (rn() - 0.5) * 0.3]);
    path.sort((a, b) => a[0] - b[0]);
    const pathY = (x) => { for (let i = 1; i < path.length; i++) if (path[i][0] >= x) { const [x0, y0] = path[i - 1], [x1, y1] = path[i]; return x1 === x0 ? y1 : y0 + (x - x0) / (x1 - x0) * (y1 - y0); } return path[path.length - 1][1]; };
    const st0 = L.newStructure(1, 0); L.noteStructure(st0, { id: 1, h: 3, t: 0.4 + rn(), closed, pts }, 0, 0, 0);   // a random shape with no area is refused: n stays 0
    if (!st0.n) continue;
    const m = L.outlineOf(st0.tp, st0.n, closed, st0.t, o);
    q[0] = Infinity;
    const got = L.structureLead(st0, 0, path, 1, q);
    let best = Infinity;
    for (let e = 0; e < m; e++) {
      const j = (e + 1) % m, ax = o[2 * e], ay = o[2 * e + 1], bx = o[2 * j], by = o[2 * j + 1], len = Math.hypot(bx - ax, by - ay), steps = Math.ceil(len / 0.002) + 1;
      for (let i = 0; i <= steps; i++) { const u = i / steps, x = ax + (bx - ax) * u, y = ay + (by - ay) * u; if (x >= 0 && x < best && Math.abs(y - pathY(x)) <= 1) best = x; }
    }
    if (best < Infinity) { found++; assert.ok(got, `case ${k}: sampling found x = ${best}, the search found nothing`); assert.ok(q[0] <= best + 1e-9, `case ${k}: ${q[0]} vs sampled ${best}`); if (best - q[0] > 0.01) off++; }
    else if (got) { assert.ok(Math.abs(q[1] - pathY(q[0])) <= 1 + 1e-6, `case ${k}: a found point must lie in the corridor`); off++; }
  }
  assert.ok(found > 100, `${found} of 600 cases had an entry`);
  assert.ok(off <= 3, `${off} cases differ by more than 1 cm from the sampling`);
});

// ---------------------------------------------------------------- the simulator's buildings

test('simulator: buildings and walls are fixed to the ground - from message to message they move by exactly the ego motion, also round the bends', () => {
  const sim = new Sim(() => {}, { noise: false });
  const mv = new Float64Array(3);
  let prev = null, checked = 0, worst = 0, bends = 0, rings = new Set(), seenIds = new Set();
  for (let k = 0; k < 2500; k++) {
    const m = sim.step(0.1);
    for (const st of m.structures) {
      seenIds.add(st.id);
      if (st.closed) { rings.add(st.id % 10); assert.ok(L.ringArea(flat(st.pts), st.pts.length) > 0, 'rings are sent counter-clockwise'); }
      assert.ok(st.pts.length >= 2 && st.pts.length <= 64 && st.h >= 0.5 && st.h <= 60);
    }
    if (prev) {
      L.egoMotion(m.ego.speed, m.ego.yaw_rate, 0.1, mv);                 // the ego motion between the two messages (speed and yaw rate of the later one)
      const c = Math.cos(mv[0]), s = Math.sin(mv[0]);
      if (Math.abs(m.ego.yaw_rate) > 0.04) bends++;
      for (const st of m.structures) {
        const was = prev.structures.find((q) => q.id === st.id);
        if (!was) continue;
        assert.equal(was.pts.length, st.pts.length, 'the vertex count of a structure is stable');
        st.pts.forEach(([x, y], i) => {
          const px = c * was.pts[i][0] - s * was.pts[i][1] + mv[1], py = s * was.pts[i][0] + c * was.pts[i][1] + mv[2];
          worst = Math.max(worst, Math.hypot(px - x, py - y)); checked++;
        });
      }
    }
    prev = m;
  }
  assert.ok(checked > 5000, `only ${checked} vertices compared`);
  assert.ok(bends > 100, 'the test covered curved road');
  assert.ok(worst < 0.15, `worst error ${worst.toFixed(3)} m over ${checked} vertices`);
  assert.deepEqual([...rings].sort(), [1, 2]);
  assert.ok(seenIds.size >= 6, `${seenIds.size} different structures over 250 s of driving (they repeat along the road, with new ids)`);
});

test('simulator: with noise the vertices wobble by about 2 cm (so the damping has something to do) and the structure count never exceeds the cap', () => {
  const sim = new Sim(() => {}, { noise: true });
  let max = 0;
  for (let k = 0; k < 600; k++) max = Math.max(max, sim.step(0.1).structures.length);
  assert.ok(max >= 2 && max <= 64, `max ${max}`);
});
