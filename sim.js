// sim.js — fake world-state generator (no DOM, runs in browser or Node).
// Emits the same JSON a real tracker would publish, in the ego frame:
//   x forward, y left, z up (metres), yaw in radians, velocities absolute but expressed in ego axes.

const rnd = (a, b) => a + Math.random() * (b - a);
const gauss = () => (Math.random() + Math.random() + Math.random() - 1.5) / 0.5;
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const r2 = (v) => Math.round(v * 100) / 100;

const LANE_W = 3.6;
const LANES = [-LANE_W, 0, LANE_W];

const DIMS = {
  car: [4.6, 1.9, 1.5],
  suv: [4.9, 2.0, 1.8],
  truck: [8.5, 2.5, 3.3],
  bus: [11.5, 2.55, 3.3],
  bicycle: [1.8, 0.6, 1.7],
  pedestrian: [0.6, 0.6, 1.75],
};

class Road {
  constructor() { this.X = [0]; this.Y = [0]; this.T = [0]; }
  kappa(s) { return 0.0045 * Math.sin(s / 170) + 0.003 * Math.sin(s / 61 + 1.3); }
  ensure(n) {
    while (this.X.length <= n) {
      const i = this.X.length - 1;
      const k = this.kappa(i), th = this.T[i];
      this.T.push(th + k);
      this.X.push(this.X[i] + Math.cos(th + k / 2));
      this.Y.push(this.Y[i] + Math.sin(th + k / 2));
    }
  }
  at(s) {
    s = Math.max(0, s);
    const i = Math.floor(s), f = s - i;
    this.ensure(i + 2);
    return {
      x: this.X[i] + (this.X[i + 1] - this.X[i]) * f,
      y: this.Y[i] + (this.Y[i + 1] - this.Y[i]) * f,
      th: this.T[i] + (this.T[i + 1] - this.T[i]) * f,
    };
  }
  // road coordinates (s along, d left) -> world
  world(s, d) {
    const c = this.at(s);
    return { x: c.x - Math.sin(c.th) * d, y: c.y + Math.cos(c.th) * d, th: c.th };
  }
}

// Buildings and walls beside the road, fixed to the ground (road coordinates: s along, d to the left). Every PERIOD metres the same three
// things repeat, so the demo never runs out of them: a long building on the left with a recessed bay in its front, a shorter separate building
// on the right, and one open wall with a dog-leg further on. Each is built rigidly (right angles stay right angles) around a point of the road
// in the road's heading there, and sent as ONE polygon (the long and the short building as closed footprints, the wall as an open polyline),
// in the ego frame like everything else. A real sensor would only see the facade facing it; the simulator knows the whole shape.
const PERIOD = 420;
const BLOCK = [
  { sc: 175, d0: 0, h: 14, closed: true,      // a 42 m building, front face 14 m left of the road centre, a 10 m bay set back 5 m
    pts: [[-21, 14], [-3, 14], [-3, 19], [7, 19], [7, 14], [21, 14], [21, 30], [-21, 30]] },
  { sc: 245, d0: 0, h: 7.5, closed: true,     // a small building 15 m right of the road, separate from the first
    pts: [[-7, -28], [7, -28], [7, -15], [-7, -15]] },
  { sc: 320, d0: 0, h: 3.2, closed: false, t: 0.5,   // a free-standing wall with a dog-leg, open (one side seen)
    pts: [[-25, 13], [-8, 13], [0, 15.5], [12, 15.5], [25, 19]] },
];

// Trees and hedges beside the road, fixed to the ground, in the same rigid frames as the buildings (u along the road, v to the left of the
// anchor point). Each is a list of crowns { u, v, D (width), H (height) }. The LiDAR sees foliage, and a detector either names ONE box per crown
// (foliage 'clean': what a detector that splits foliage sends) or ONE box for the whole cluster (foliage 'messy': what the bridge sent before,
// a hedge or a stand of trees as one long tree box, with a new id every few seconds). The world is the same, so the point cloud is the same;
// 'off' sends no foliage at all. Crowns, not boxes, are what the LiDAR points of foliage are drawn on.
const FOLIAGE = [
  { sc: 150, kind: 'bush', crowns: Array.from({ length: 10 }, (_, i) => ({ u: -7.2 + i * 1.6, v: -9.5 + 0.18 * Math.sin(i * 2.1), D: 1.5 + 0.2 * Math.sin(i * 1.7), H: 1.15 + 0.25 * Math.cos(i * 1.3) })) },   // a 14 m hedge
  { sc: 200, kind: 'tree', crowns: [{ u: 0, v: -11, D: 3.6, H: 6.5 }] },                                  // a lone tree on the right
  { sc: 230, kind: 'tree', crowns: [{ u: 0, v: 11.5, D: 2.8, H: 5.2 }] },                                 // a lone tree on the left
  { sc: 275, kind: 'tree', crowns: [{ u: -6, v: -13, D: 4.2, H: 7.5 }, { u: -2.5, v: -17, D: 3.4, H: 6 }, { u: 1, v: -12.5, D: 5, H: 9 },
    { u: 4.5, v: -18, D: 3.6, H: 6.6 }, { u: 7.5, v: -13.5, D: 4.4, H: 8 }, { u: -1, v: -22, D: 3.2, H: 5.6 }] },   // a dense stand of six trees, about 15 x 11 m
];
const MESSY_ID_SECONDS = 8;   // the old detector gave a cluster a new id this often

export class Sim {
  constructor(onMessage, { noise = true, foliage = 'clean' } = {}) {
    this.onMessage = onMessage;
    this.noise = noise;
    const f = String(foliage).toLowerCase();
    if (f !== 'clean' && f !== 'messy' && f !== 'off') console.warn(`foliage=${String(foliage).slice(0, 20)} is not clean, messy or off: using clean`);
    this.foliage = f === 'messy' || f === 'off' ? f : 'clean';
    this.crowns = new Map();       // period index -> the foliage of that period in world coordinates
    this.road = new Road();
    this.t = 0;
    this.nextId = 1;
    this.ents = [];
    this.ego = { s: 120, d: 0, v: 13, l: 1.65, w: 1.3 };   // the ego is the go-kart (models/gokart.glb is 1.653 x 1.295 m); the gaps below and ego.length / width use these
    this.nextPed = 8;
    this.nextCyc = 20;
    this.nextCut = 6;
    this.timer = null;
    this.blocks = new Map();       // period index -> the structures of that period in world coordinates (built on first use)
    for (let i = 0; i < 6; i++) this.spawnTraffic(this.ego.s + 25 + i * 22, true);
    this.spawnTraffic(this.ego.s - 30, false);
  }

  start(hz = 10) {
    this.dt = 1 / hz;
    this.timer = setInterval(() => this.onMessage(this.step(this.dt)), 1000 / hz);
    return this;
  }
  stop() { clearInterval(this.timer); }

  laneFree(lane, s, gap = 22, ignore = null) {
    return !this.ents.some((e) => e !== ignore && Math.abs(e.d - lane) < 2 && Math.abs(e.s - s) < gap) &&
      !(Math.abs(this.ego.d - lane) < 2 && Math.abs(this.ego.s - s) < gap);
  }

  spawnTraffic(s, ahead) {
    for (let tries = 0; tries < 8; tries++) {
      const lane = LANES[Math.floor(Math.random() * 3)];
      if (!this.laneFree(lane, s)) continue;
      const u = Math.random();
      const cls = u < 0.6 ? 'car' : u < 0.8 ? 'suv' : u < 0.92 ? 'truck' : 'bus';
      const big = cls === 'truck' || cls === 'bus';
      const vd = big ? rnd(8, 11) : ahead ? rnd(10, 16) : rnd(15, 19);
      const base = DIMS[cls];
      this.ents.push({
        id: this.nextId++, cls, l: base[0] * rnd(0.95, 1.05), w: base[1], h: base[2],
        s, d: lane, dT: lane, v: vd, vd, dd: 0,
      });
      return;
    }
  }

  leaderOf(e) {
    let best = null, bestGap = Infinity;
    const cands = [...this.ents, { ...this.ego, id: 0, d: this.ego.d, dd: 0 }];
    for (const o of cands) {
      if (o === e || o.id === e.id || o.s <= e.s) continue;
      if (Math.abs(o.d - e.d) > 0.6 + o.w / 2 + e.w / 2) continue;
      const gap = o.s - e.s - o.l / 2 - e.l / 2;
      if (gap < bestGap) { bestGap = gap; best = o; }
    }
    return best ? { o: best, gap: bestGap } : null;
  }

  idm(e, vd, dt) {
    const a = 1.6, b = 2.2, s0 = 3, T = 1.4;
    const lead = this.leaderOf(e);
    let acc = a * (1 - Math.pow(e.v / vd, 4));
    if (lead) {
      const gap = Math.max(0.5, lead.gap);
      const sStar = s0 + Math.max(0, e.v * T + (e.v * (e.v - lead.o.v)) / (2 * Math.sqrt(a * b)));
      acc -= a * Math.pow(sStar / gap, 2);
    }
    e.v = Math.max(0, e.v + Math.max(-7, acc) * dt);
  }

  step(dt) {
    this.t += dt;
    const ego = this.ego;
    this.idm(ego, 14, dt);
    ego.s += ego.v * dt;

    for (const e of this.ents) {
      if (e.cls === 'pedestrian') { e.d += e.dd * dt; continue; }
      if (e.cls !== 'bicycle') this.idm(e, e.vd, dt);
      e.s += e.v * dt;
      const move = Math.max(-1.2 * dt, Math.min(1.2 * dt, e.dT - e.d));
      e.d += move;
      e.dd = move / dt;
    }

    // lane changes: periodic cut-in ahead of ego, plus random changes
    this.nextCut -= dt;
    if (this.nextCut <= 0) {
      this.nextCut = rnd(9, 18);
      const cand = this.ents.filter((e) => (e.cls === 'car' || e.cls === 'suv') && e.s > ego.s + 10 && e.s < ego.s + 42 &&
        Math.abs(e.d) > 2 && Math.abs(e.d - e.dT) < 0.1);
      const e = cand[Math.floor(Math.random() * cand.length)];
      if (e && this.laneFree(0, e.s, 14, e)) e.dT = 0;
    }
    if (Math.random() < dt / 5) {
      const e = this.ents[Math.floor(Math.random() * this.ents.length)];
      if (e && e.cls !== 'pedestrian' && e.cls !== 'bicycle' && Math.abs(e.d - e.dT) < 0.1) {
        const tgt = e.dT + (Math.random() < 0.5 ? -LANE_W : LANE_W);
        if (Math.abs(tgt) < LANE_W + 0.1 && this.laneFree(tgt, e.s, 16, e)) e.dT = tgt;
      }
    }

    // vulnerable road users
    this.nextPed -= dt; this.nextCyc -= dt;
    if (this.nextPed <= 0) {
      this.nextPed = rnd(28, 45);
      const dir = Math.random() < 0.5 ? 1 : -1;
      this.ents.push({ id: this.nextId++, cls: 'pedestrian', l: 0.6, w: 0.6, h: rnd(1.6, 1.85),
        s: ego.s + 55, d: -dir * 8, dT: dir * 9, v: 0, vd: 0, dd: dir * 1.4, cross: true });
    }
    if (this.nextCyc <= 0) {
      this.nextCyc = rnd(35, 60);
      this.ents.push({ id: this.nextId++, cls: 'bicycle', l: 1.8, w: 0.6, h: 1.7,
        s: ego.s + 80, d: -6.8, dT: -6.8, v: 5, vd: 5, dd: 0 });
    }

    // cull + respawn
    this.ents = this.ents.filter((e) => e.s > ego.s - 45 && e.s < ego.s + 160 && !(e.cross && Math.abs(e.d) > 9.2));
    const ahead = this.ents.filter((e) => e.s > ego.s && (e.cls === 'car' || e.cls === 'suv' || e.cls === 'truck' || e.cls === 'bus'));
    if (ahead.length < 7) this.spawnTraffic(ego.s + rnd(110, 140), true);
    const behind = this.ents.filter((e) => e.s < ego.s && e.cls !== 'bicycle');
    if (behind.length < 2 && Math.random() < dt / 3) this.spawnTraffic(ego.s - 38, false);

    return this.buildMessage();
  }

  // The structures of period k, in world coordinates: [{ id, h, closed, t, pts: [[x, y], ...] }], counter-clockwise rings.
  structuresOf(k) {
    let list = this.blocks.get(k);
    if (list) return list;
    list = BLOCK.map((b, j) => {
      const c = this.road.world(k * PERIOD + b.sc, b.d0), cs = Math.cos(c.th), sn = Math.sin(c.th);
      return { id: k * 10 + j + 1, h: b.h, closed: b.closed, t: b.t, pts: b.pts.map(([u, v]) => [c.x + cs * u - sn * v, c.y + sn * u + cs * v]) };
    });
    this.blocks.set(k, list);
    for (const old of this.blocks.keys()) if (old < k - 3) this.blocks.delete(old);
    return list;
  }

  // The foliage of period k in world coordinates: [{ id, kind, th, crowns: [{ x, y, D, H }], box: { x, y, l, w, h } }]; box = the one box of the whole
  // cluster in the road's heading there (what a detector that does not split foliage sends), with the tallest crown's height.
  foliageOf(k) {
    let list = this.crowns.get(k);
    if (list) return list;
    list = FOLIAGE.map((f, j) => {
      const c = this.road.world(k * PERIOD + f.sc, 0), cs = Math.cos(c.th), sn = Math.sin(c.th);
      const at = (u, v) => [c.x + cs * u - sn * v, c.y + sn * u + cs * v];
      let u0 = Infinity, u1 = -Infinity, v0 = Infinity, v1 = -Infinity, h = 0;
      const crowns = f.crowns.map((q) => {
        u0 = Math.min(u0, q.u - q.D / 2); u1 = Math.max(u1, q.u + q.D / 2); v0 = Math.min(v0, q.v - q.D / 2); v1 = Math.max(v1, q.v + q.D / 2); h = Math.max(h, q.H);
        const [x, y] = at(q.u, q.v);
        return { x, y, D: q.D, H: q.H };
      });
      const [bx, by] = at((u0 + u1) / 2, (v0 + v1) / 2);
      return { id: 100000 + k * 100 + j * 20, kind: f.kind, th: c.th, crowns, box: { x: bx, y: by, l: u1 - u0, w: v1 - v0, h } };
    });
    this.crowns.set(k, list);
    for (const old of this.crowns.keys()) if (old < k - 3) this.crowns.delete(old);
    return list;
  }

  buildMessage() {
    const { road, ego, noise } = this;
    const he = road.at(ego.s).th;
    const pe = road.world(ego.s, ego.d);
    const c = Math.cos(he), s = Math.sin(he);
    const toEgo = (wx, wy) => {
      const dx = wx - pe.x, dy = wy - pe.y;
      return [c * dx + s * dy, -s * dx + c * dy];
    };

    const objects = [];
    for (const e of this.ents) {
      const w = road.world(e.s, e.d);
      const [x, y] = toEgo(w.x, w.y);
      if (Math.hypot(x, y) > 110) continue;
      const moving = Math.hypot(e.v, e.dd) > 0.1;
      const yawW = w.th + (moving ? Math.atan2(e.dd, Math.max(e.v, 0.01)) : 0);
      const speed = Math.hypot(e.v, e.dd);
      const vwx = e.v * Math.cos(w.th) - e.dd * Math.sin(w.th);
      const vwy = e.v * Math.sin(w.th) + e.dd * Math.cos(w.th);
      let cls = e.cls;
      if (noise && Math.random() < 0.01 && (cls === 'car' || cls === 'suv')) cls = cls === 'car' ? 'suv' : 'car'; // flicker to show hysteresis
      objects.push({
        id: e.id, cls,
        x: r2(x + (noise ? gauss() * 0.05 : 0)), y: r2(y + (noise ? gauss() * 0.05 : 0)),
        yaw: r2(wrap(yawW - he) + (noise ? gauss() * 0.02 : 0)),
        l: r2(e.l), w: r2(e.w), h: r2(e.h),
        vx: r2(c * vwx + s * vwy), vy: r2(-s * vwx + c * vwy), speed: r2(speed),
      });
    }

    const sample = (d, s0, s1, step) => {
      const pts = [];
      for (let q = s0; q <= s1; q += step) {
        const w = road.world(ego.s + q, d);
        const [x, y] = toEgo(w.x, w.y);
        pts.push([r2(x), r2(y)]);
      }
      return pts;
    };
    // foliage: crowns in the ego frame (for the points) and the boxes a detector would send for them
    const crowns = [];
    if (this.foliage !== 'off') {
      const k0f = Math.floor((ego.s - 60) / PERIOD), k1f = Math.floor((ego.s + 130) / PERIOD);
      const jit = (a) => (noise ? gauss() * a : 0);
      for (let k = Math.max(0, k0f); k <= k1f; k++) {
        for (const f of this.foliageOf(k)) {
          for (const q of f.crowns) { const [x, y] = toEgo(q.x, q.y); if (Math.hypot(x, y) <= 90 && x > -40) crowns.push({ x, y, D: q.D, H: q.H }); }
          const th = wrap(f.th - he), speed = 0;
          if (this.foliage === 'clean') {
            f.crowns.forEach((q, i) => {
              const [x, y] = toEgo(q.x, q.y);
              if (Math.hypot(x, y) > 110 || x < -50) return;
              objects.push({ id: f.id + i + 1, cls: f.kind, x: r2(x + jit(0.05)), y: r2(y + jit(0.05)), yaw: r2(th), l: r2(q.D + jit(0.05)), w: r2(q.D + jit(0.05)), h: r2(q.H + jit(0.05)), vx: 0, vy: 0, speed });
            });
          } else {
            const b = f.box, [x, y] = toEgo(b.x, b.y);
            if (Math.hypot(x, y) > 110 || x < -50) continue;
            // the old detector: one box, its size breathing by 0.2 m from message to message, a new id every MESSY_ID_SECONDS
            objects.push({ id: f.id + Math.floor(this.t / MESSY_ID_SECONDS) % 10 + 1, cls: f.kind, x: r2(x + jit(0.05)), y: r2(y + jit(0.05)), yaw: r2(th + jit(0.02)),
              l: r2(b.l + jit(0.15)), w: r2(b.w + jit(0.15)), h: r2(b.h + jit(0.1)), vx: 0, vy: 0, speed });
          }
        }
      }
    }

    const lanes = [-1.5, -0.5, 0.5, 1.5].map((k, i) => ({
      type: i === 0 || i === 3 ? 'solid' : 'dashed',
      pts: sample(k * LANE_W, -15, 110, 3),
    }));
    const path = sample(ego.d, 0, 35 + 3.5 * ego.v, 3);

    const lights = [];
    const nextLightS = Math.ceil((ego.s + 30) / 500) * 500;
    if (nextLightS - ego.s < 100) {
      const w = road.world(nextLightS, 4.5);
      const [x, y] = toEgo(w.x, w.y);
      lights.push({ x: r2(x), y: r2(y), state: 'green' });
    }

    // buildings and walls: every one with a vertex within 110 m and not more than 50 m behind, as objects are cut off
    const structures = [];
    const k0 = Math.floor((ego.s - 60) / PERIOD), k1 = Math.floor((ego.s + 130) / PERIOD);
    for (let k = Math.max(0, k0); k <= k1; k++) {
      for (const b of this.structuresOf(k)) {
        const pts = b.pts.map(([wx, wy]) => toEgo(wx, wy));
        if (!pts.some(([x, y]) => x > -50 && Math.hypot(x, y) <= 110)) continue;
        const s = { id: b.id, h: b.h, pts: pts.map(([x, y]) => [r2(x + (noise ? gauss() * 0.02 : 0)), r2(y + (noise ? gauss() * 0.02 : 0))]), closed: b.closed };
        if (b.t !== undefined) s.t = b.t;
        structures.push(s);
      }
    }

    const points = this.makePoints(objects, structures, crowns);
    const kappa = road.kappa(ego.s);
    return {
      t: r2(this.t),
      // yaw_rate (rad/s, left positive) lets the viewer carry fixed things (the buildings, walls, signs) round a bend between two messages
      // steer = atan(2.9 * kappa): 2.9 m is a car's wheelbase, kept as a sim-only constant (the go-kart's is 1.075 m); steer is not drawn
      ego: { speed: r2(ego.v), steer: r2(Math.atan(2.9 * kappa)), yaw_rate: r2(kappa * ego.v), length: ego.l, width: ego.w },
      objects, lanes, path, lights, points, structures,
    };
  }

  // Crude LiDAR look: ground rings from 8 beams + surface points on each object.
  makePoints(objects, structures = [], crowns = []) {
    const pts = [];
    const H = 1.9;
    for (const el of [-2, -3, -4.5, -6, -8, -10.5, -13, -16]) {
      const r = H / Math.tan((-el * Math.PI) / 180);
      for (let a = 0; a < 360; a += 2) {
        const th = (a * Math.PI) / 180 + Math.random() * 0.01;
        pts.push(r2(r * Math.cos(th)), r2(r * Math.sin(th)), 0);
      }
    }
    for (const o of objects) {
      if (o.cls === 'tree' || o.cls === 'bush') continue;       // foliage is sampled on its crowns below, not on the faces of whatever box a detector drew
      const n = Math.min(260, Math.floor(3200 / (Math.abs(o.x) + 8)));
      const cy = Math.cos(o.yaw), sy = Math.sin(o.yaw);
      for (let i = 0; i < n; i++) {
        let lx = rnd(-0.5, 0.5) * o.l, ly = rnd(-0.5, 0.5) * o.w;
        const face = Math.random();
        if (face < 0.4) lx = Math.sign(lx || 1) * 0.5 * o.l;
        else if (face < 0.8) ly = Math.sign(ly || 1) * 0.5 * o.w;
        pts.push(r2(o.x + cy * lx - sy * ly), r2(o.y + sy * lx + cy * ly), r2(rnd(0.2, o.h)));
      }
    }
    // foliage: points on the crowns (an ellipsoid shell from 0.3 H to H), about one per 0.1 m2 of the side that faces the sensor, at most 90 a crown
    for (const q of crowns) {
      const n = Math.min(90, Math.floor(1800 / (Math.hypot(q.x, q.y) + 8)));
      const zc = 0.62 * q.H, rz = 0.38 * q.H;
      for (let i = 0; i < n; i++) {
        const a = rnd(0, Math.PI * 2), e = rnd(-0.9, 1), c = Math.sqrt(1 - e * e);
        const px = q.x + (q.D / 2) * c * Math.cos(a), py = q.y + (q.D / 2) * c * Math.sin(a);
        if (px * (px - q.x) + py * (py - q.y) > 0) continue;      // the far side (outward normal pointing away from the sensor at the origin) is not seen
        pts.push(r2(px), r2(py), r2(zc + rz * e));
      }
    }
    // the sides of buildings and walls that face the sensor (a ring: only its outward-facing edges), within 70 m, about one point per metre
    for (const b of structures) {
      const n = b.pts.length, edges = b.closed ? n : n - 1;
      for (let i = 0; i < edges; i++) {
        const [ax, ay] = b.pts[i], [bx, by] = b.pts[(i + 1) % n], dx = bx - ax, dy = by - ay, len = Math.hypot(dx, dy);
        if (len < 0.1) continue;
        if (b.closed && dy * (0 - ax) - dx * (0 - ay) <= 0) continue;           // outward normal (dy, -dx) must point at the origin (the sensor)
        const near = Math.hypot((ax + bx) / 2, (ay + by) / 2);
        if (near > 70) continue;
        const cnt = Math.min(60, Math.ceil(len * 1.2));
        for (let j = 0; j < cnt; j++) {
          const f = Math.random();
          const x = ax + dx * f, y = ay + dy * f;
          if (Math.hypot(x, y) > 70) continue;
          pts.push(r2(x), r2(y), r2(rnd(0.2, b.h)));
        }
      }
    }
    return pts;
  }
}
