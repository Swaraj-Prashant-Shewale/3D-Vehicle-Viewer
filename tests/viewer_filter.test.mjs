// Unit tests for the object filter in app.js (how a drawn box follows the 10 Hz feed). Run from the project root:
//   node --test tests/viewer_filter.test.mjs
// app.js needs a browser, so the block between "// <viewer-filter>" and "// </viewer-filter>" (pure functions, no three.js) is cut out of
// the file and run here, with the five tiny helpers it uses (fin, clamp, damp, wrapAng, dampAng) copied from the same file.
// The numbers were measured with the harness (replay of a recorded run); see docs/01-viewer.md. No ports, no browser.
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';

const src = fs.readFileSync(new URL('../app.js', import.meta.url), 'utf8').replace(/\r\n/g, '\n');
const a = src.indexOf('// <viewer-filter>'), b = src.indexOf('// </viewer-filter>');
assert.ok(a > 0 && b > a, 'app.js has the // <viewer-filter> block');
const helpers = src.split('\n').filter((l) => /^const (fin|clamp|damp|wrapAng|dampAng) =/.test(l)).join('\n');
assert.equal(helpers.split('\n').length, 5, 'the five helpers are found in app.js');
const L = new Function(`${helpers}\n${src.slice(a, b)}\nreturn { FOLLOW, STATIC_CLASSES, extrapolate, noteMessage, followPosition, followShape, fadeStep, damp, clamp };`)();

const FPS = 60, DT = 1 / FPS;

/** A deterministic pseudo-random generator (mulberry32) so the tests do not flake. */
function rng(seed) { let t = seed >>> 0; return () => { t = (t + 0x6D2B79F5) >>> 0; let r = Math.imul(t ^ (t >>> 15), 1 | t); r = (r + Math.imul(r ^ (r >>> 7), 61 | r)) ^ r; return ((r ^ (r >>> 14)) >>> 0) / 4294967296; }; }

/**
 * Drive the filter the way app.js does: a message every 0.1 s (ingest), a frame every 1/60 s (updateObjects).
 * `msgAt(k)` returns the objects of message k: [{id, cls, x, y, yaw?, l?, w?, h?, vx?, vy?}] (ego frame), `ego(k)` = {speed, yaw_rate?}.
 * Returns the drawn state of every frame: [{t, objs: Map id -> {x, y, yaw, l, a, fix}}].
 */
function simulate(seconds, msgAt, ego = () => ({ speed: 0 })) {
  const objs = new Map(), frames = [];
  let k = 0;
  for (let n = 0; n * DT <= seconds; n++) {
    const now = n * DT;
    while (k * 0.1 <= now + 1e-9 && k * 0.1 <= seconds) {
      const e = ego(k), list = msgAt(k++);
      for (const m of list) {
        let o = objs.get(m.id);
        const before = o ? L.extrapolate(o, now) : null;
        if (!o) { o = { id: m.id, cls: m.cls, x: m.x, y: m.y, yaw: m.yaw ?? 0, l: m.l ?? 2, w: m.w ?? 2, h: m.h ?? 2, a: 0, born: now }; objs.set(m.id, o); }
        Object.assign(o, { tx: m.x, ty: m.y, tyaw: m.yaw ?? 0, tl: m.l ?? 2, tw: m.w ?? 2, th: m.h ?? 2, vx: m.vx ?? 0, vy: m.vy ?? 0,
          recvT: now, lastSeen: now, egoV: e.speed, yr: e.yaw_rate ?? 0 });
        L.noteMessage(o, before, now);
      }
    }
    for (const o of [...objs.values()]) {
      L.followPosition(o, now, DT); L.followShape(o, DT);
      const present = L.fadeStep(o, now, DT, objs.values());
      if (!present && o.a <= 0) objs.delete(o.id);
    }
    frames.push({ t: now, objs: new Map([...objs].map(([id, o]) => [id, { x: o.x, y: o.y, yaw: o.yaw, l: o.l, a: o.a, fix: o.fix }])) });
  }
  return frames;
}

/** the old viewer: x chases the extrapolated message with damp(12), no offset */
function simulateOld(seconds, msgAt, ego) {
  const objs = new Map(), out = [];
  let k = 0;
  for (let n = 0; n * DT <= seconds; n++) {
    const now = n * DT;
    while (k * 0.1 <= now + 1e-9 && k * 0.1 <= seconds) {
      const e = ego(k);
      for (const m of msgAt(k++)) {
        let o = objs.get(m.id) ?? (objs.set(m.id, { x: m.x, y: m.y }), objs.get(m.id));
        Object.assign(o, { tx: m.x, ty: m.y, vx: m.vx ?? 0, vy: m.vy ?? 0, recvT: now, egoV: e.speed });
      }
    }
    const row = new Map();
    for (const [id, o] of objs) {
      const dtm = L.clamp(now - o.recvT, 0, 0.3);
      o.x = L.damp(o.x, o.tx + (o.vx - o.egoV) * dtm, 12, DT); o.y = L.damp(o.y, o.ty + o.vy * dtm, 12, DT);
      row.set(id, { x: o.x, y: o.y });
    }
    out.push({ t: now, objs: row });
  }
  return out;
}

// ground-frame helpers: the car drives straight along x at `v`, so a ground point (gx, gy) is at (gx - v t, gy) in the ego frame
const pathLength = (frames, id, v, t0 = 1) => {
  let len = 0, prev = null;
  for (const f of frames) {
    const o = f.objs.get(id);
    if (!o || f.t < t0) continue;
    const g = [o.x + v * f.t, o.y];
    if (prev) len += Math.hypot(g[0] - prev[0], g[1] - prev[1]);
    prev = g;
  }
  return len;
};

test('a ground-fixed tree seen from a car at 20 m/s is drawn where its message says, not v/12 = 1.7 m ahead', () => {
  const v = 20;
  const msg = (k) => [{ id: 't', cls: 'tree', x: 80 - v * k * 0.1, y: 5, l: 3, w: 3, h: 5 }];
  const ego = () => ({ speed: v });
  const fr = simulate(2, msg, ego), old = simulateOld(2, msg, ego);
  const f = fr[fr.length - 1].objs.get('t'), t = fr[fr.length - 1].t;
  assert.ok(Math.abs(f.x - (80 - v * t)) < 0.005, `new filter off by ${f.x - (80 - v * t)}`);
  const o = old[old.length - 1].objs.get('t');
  assert.ok(Math.abs(o.x - (80 - v * t)) > 1.5, `the old filter was off by ${o.x - (80 - v * t)} (the premise of the test)`);
});

test('an object moving over ground at 1.3 m/s and one at 8 m/s: no steady lag (old filter: 1/12 s of travel)', () => {
  for (const speed of [1.3, 8]) {
    const egoV = 3;
    const msg = (k) => [{ id: 'm', cls: 'pedestrian', x: 30 + (speed - egoV) * k * 0.1, y: 0, vx: speed, vy: 0, l: 0.6, w: 0.6, h: 1.75 }];
    const fr = simulate(3, msg, () => ({ speed: egoV }));
    const last = fr[fr.length - 1], truth = 30 + (speed - egoV) * last.t;
    assert.ok(Math.abs(last.objs.get('m').x - truth) < 0.02, `${speed} m/s: drawn ${last.objs.get('m').x} truth ${truth}`);
    assert.equal(last.objs.get('m').fix, false);
  }
});

test('a fixed tree whose message wobbles by +-6 cm: the drawn path is less than half as long as with the old filter, and a 2 cm step is not drawn', () => {
  const r = rng(7), v = 3, noise = Array.from({ length: 60 }, () => [(r() - 0.5) * 0.12, (r() - 0.5) * 0.12]);
  const msg = (k) => [{ id: 't', cls: 'tree', x: 20 - v * k * 0.1 + noise[k][0], y: 4 + noise[k][1], l: 3, w: 3, h: 5 }];
  const ego = () => ({ speed: v });
  const nw = pathLength(simulate(5, msg, ego), 't', v), od = pathLength(simulateOld(5, msg, ego), 't', v);
  assert.ok(nw < 0.5 * od, `new path ${nw.toFixed(3)} m, old ${od.toFixed(3)} m`);
  // a step smaller than the deadband (4 cm) in the message of a fixed object: nothing moves in the ground frame
  const step = (k) => [{ id: 's', cls: 'tree', x: 20 - v * k * 0.1 + (k >= 20 ? 0.03 : 0), y: 4, l: 3, w: 3, h: 5 }];
  const fr = simulate(4, step, ego), p = (t) => { const f = fr[Math.round(t * FPS)]; return f.objs.get('s').x + v * f.t; };
  assert.ok(Math.abs(p(3.9) - p(1.5)) < 0.002, `the 3 cm step moved the box by ${p(3.9) - p(1.5)}`);
});

test('a velocity the message carries for a fixed object is not extrapolated (noise), a moving object uses it', () => {
  const v = 3;
  const noisy = (k) => [{ id: 't', cls: 'tree', x: 20 - v * k * 0.1, y: 4, vx: (k % 2 ? 1 : -1) * 0.25, vy: (k % 3 ? 0.2 : -0.2), l: 3, w: 3, h: 5 }];
  const fr = simulate(3, noisy, () => ({ speed: v }));
  for (const f of fr.slice(30)) assert.ok(Math.abs(f.objs.get('t').x - (20 - v * f.t)) < 0.01, `t=${f.t}`);
  assert.equal(fr[fr.length - 1].objs.get('t').fix, true);
});

test('a fixed object that starts to move is followed: within 0.5 s of its first moving message it is within 0.3 m (2 m/s)', () => {
  const msg = (k) => { const t = k * 0.1, s = Math.max(0, t - 2) * 2; return [{ id: 'c', cls: 'car', x: 25 + s, y: 2, vx: s > 0 ? 2 : 0, vy: 0, l: 4.6, w: 1.9, h: 1.5 }]; };
  const fr = simulate(4, msg, () => ({ speed: 0 }));
  const f = fr.find((q) => q.t >= 2.5), truth = 25 + (f.t - 2) * 2;
  assert.ok(Math.abs(f.objs.get('c').x - truth) < 0.3, `drawn ${f.objs.get('c').x} truth ${truth}`);
});

test('turning ego: with ego.yaw_rate in the message a fixed object stays on the ground, without it it slides sideways', () => {
  const v = 5, w = 0.15, T = 2;
  // ground point at (30, 0) at t = 0, in the frame of a car driving v and turning at w (rad/s)
  const pos = (t) => { const th = w * t, dx = (v / w) * Math.sin(th), dy = (v / w) * (1 - Math.cos(th)); const gx = 30 - dx, gy = 0 - dy; return [Math.cos(th) * gx + Math.sin(th) * gy, -Math.sin(th) * gx + Math.cos(th) * gy]; };
  const msg = (k) => { const [x, y] = pos(k * 0.1); return [{ id: 't', cls: 'wall', x, y, l: 6, w: 0.4, h: 2.5 }]; };
  const err = (yawRate) => {
    const fr = simulate(T, msg, () => ({ speed: v, yaw_rate: yawRate }));
    let worst = 0;
    for (const f of fr.slice(30)) { const [tx, ty] = pos(f.t), o = f.objs.get('t'); worst = Math.max(worst, Math.hypot(o.x - tx, o.y - ty)); }
    return worst;
  };
  assert.ok(err(w) < 0.08, `with yaw_rate: ${err(w)}`);
  assert.ok(err(0) > 0.15, `without: ${err(0)}`);
});

test('a missing object next to a live one fades out fast; a lone missing object keeps the old 0.35 s hold', () => {
  const gone = (twin) => (k) => {
    const out = [];
    if (k < 10) out.push({ id: 'old', cls: 'tree', x: 15, y: 0, l: 3, w: 3, h: 5 });
    if (twin && k >= 9) out.push({ id: 'new', cls: 'tree', x: 15.3, y: 0.2, l: 3, w: 3, h: 5 });   // the successor appears as the old id stops
    return out;
  };
  const at = (fr, t) => fr[Math.round(t * FPS)].objs.get('old');
  const withTwin = simulate(3, gone(true), () => ({ speed: 0 })), alone = simulate(3, gone(false), () => ({ speed: 0 }));
  // the last message of 'old' came at 0.9 s
  assert.ok(withTwin.some((f) => f.t >= 1.0 && f.t <= 1.3 && !f.objs.has('old')), 'handed-off id is gone within 0.4 s of its last message');
  assert.equal(at(alone, 1.15).a, 1, 'a lone missing object is still fully drawn 0.25 s after its last message');
  assert.ok(at(alone, 1.45) && at(alone, 1.45).a < 1, 'and is fading after 0.55 s');
});

test('an object that misses a message or two next to an OLD neighbour is not handed off (it keeps the 0.35 s hold)', () => {
  const msgs = (k) => {
    const out = [{ id: 'steady', cls: 'car', x: 15.5, y: 0.4, l: 4.5, w: 1.9, h: 1.5 }];
    if (k < 10 || k >= 12) out.push({ id: 'blink', cls: 'car', x: 15, y: 0, l: 4.5, w: 1.9, h: 1.5 });   // absent for messages 10 and 11 (0.2 s)
    return out;
  };
  const fr = simulate(2, msgs, () => ({ speed: 0 }));
  const min = Math.min(...fr.filter((f) => f.t >= 1.0 && f.t <= 1.5).map((f) => (f.objs.get('blink') ? f.objs.get('blink').a : 0)));
  assert.equal(min, 1, 'drawn at full strength through the dropout');
});

test('non-finite state heals: an offset that became NaN does not stick', () => {
  const o = { x: 1, y: 1, tx: 5, ty: 2, vx: 0, vy: 0, uvx: 0, uvy: 0, egoV: 0, yr: 0, recvT: 0, lastSeen: 0, ox: NaN, oy: Infinity, fix: true, cls: 'tree',
    yaw: NaN, tyaw: 0.3, l: NaN, tl: 3, w: 2, tw: 2, h: 2, th: 2, a: 0 };
  L.followPosition(o, 0.01, DT); L.followShape(o, DT);
  for (const k of ['x', 'y', 'ox', 'oy', 'yaw', 'l']) assert.ok(Number.isFinite(o[k]), `${k} = ${o[k]}`);
});

test('class and thresholds: a "tree" with a smoothed speed under 1.5 m/s counts as fixed, a pedestrian only under 0.3 m/s', () => {
  const mk = (cls, vx) => { const o = { id: 1, cls, x: 10, y: 0, tx: 10, ty: 0, vx, vy: 0, recvT: 0, egoV: 0, yr: 0, uvx: 0, uvy: 0 }; L.noteMessage(o, null, 0); return o; };
  assert.equal(mk('tree', 1.0).fix, true);
  assert.equal(mk('tree', 2.0).fix, false);
  assert.equal(mk('pedestrian', 0.2).fix, true);
  assert.equal(mk('pedestrian', 0.5).fix, false);
  assert.ok(L.STATIC_CLASSES.has('wall') && !L.STATIC_CLASSES.has('car') && !L.STATIC_CLASSES.has('unknown'));
});
