// sanitize.js — makes one world-state message safe to draw. No DOM and no three.js, so it runs in Node for tests.
//
// Why it exists: the viewer keeps state between messages (positions are smoothed, the odometer adds up). One NaN or
// Infinity that got into that state stayed there until the page was reloaded, and an infinite lane coordinate made the
// resampling loop run for ever. JSON.parse also refuses the whole message if a sender writes NaN or Infinity
// (Python's json.dumps does that by default), so one bad velocity blanked the picture.
//
// Rules (see docs/01-viewer.md):
//   * Every number that reaches the scene is a finite number inside a sane range. Anything else is dropped or replaced
//     by the default, never passed on.
//   * Drop the smallest thing that is wrong: one object, one lane point, one point-cloud point, one field. Not the frame.
//   * Count what was dropped, by kind, so the viewer can say so ("DATA ERRORS") instead of failing silently.
//   * The output is a new plain object; nothing from the input is kept by reference.

export const LIMITS = {
  pos: 1000,          // |x|, |y|, |z| in metres; farther than this cannot be drawn usefully and only costs time
  speed: 150,         // |ego speed| in m/s (540 km/h)
  vel: 200,           // |object velocity| in m/s
  length: 60, width: 30, height: 15,   // object dimensions, metres (exactly 0 means "unknown": class default)
  minDim: 0.01,       // an object dimension smaller than this (but not 0) is treated as a mistake
  yaw: 1000, steer: 1000,   // radians; anything larger is a unit mistake and would only lose precision
  yawRate: 10,        // |ego.yaw_rate| in rad/s (optional field; 10 rad/s is a car spinning on ice)
  egoLength: [0.5, 30], egoWidth: [0.3, 10],
  objects: 200, lanes: 64, lanePoints: 2000, laneTotal: 20000, pathPoints: 2000, lights: 64, idLength: 128,
  stripsPerLane: 16, strips: 256,   // a lane with many bad points splits into strips; bound that too
  scan: 4,                          // a list is read at most this many times its cap, so junk cannot keep us busy
  // the optional ground grid (see docs): origin within +-groundOrigin m, cell edge in [groundCell], nx and ny integers in
  // 1..groundDim, nx*ny at most groundCells, one character per cell, char codes 48..63 ('0'..'?', see GROUND_BAD_CHAR)
  groundOrigin: 200, groundCell: [0.1, 5], groundDim: 400, groundCells: 40000,
  // the optional "structures" list (buildings and walls as ONE shape each, see docs): at most `structures` of them per message,
  // each with `structPts` vertices at most (2 at least for an open polyline, 3 for a closed ring), a height in structH metres and an
  // optional wall thickness in structT metres (default structTDefault). An id is a non-negative safe integer.
  structures: 64, structPts: 64, structH: [0.5, 60], structT: [0.05, 5], structTDefault: 0.4,
};

const LIGHT_STATES = ['red', 'yellow', 'green'];
// What parseFeed leaves where a sender wrote NaN or Infinity: a string starting with a NUL character, which no real id,
// class or number can be. It is never accepted as an id and counts as a bad value anywhere else.
export const NONFINITE_MARK = '\u0000nonfinite';
const NONFINITE_TOKEN = '"\\u0000nonfinite"';   // the same string as JSON text

const isObj = (v) => v !== null && typeof v === 'object' && !Array.isArray(v);
const fin = (v) => typeof v === 'number' && Number.isFinite(v);
const inBox = (v) => fin(v) && Math.abs(v) <= LIMITS.pos;
const present = (v) => v !== undefined && v !== null;

/** Counts what was dropped, by kind: { total, kinds: { object_pose: 2, ... } } */
class Tally {
  constructor() { this.total = 0; this.kinds = {}; }
  add(kind, n = 1) { if (n > 0) { this.total += n; this.kinds[kind] = (this.kinds[kind] || 0) + n; } }
}

// ------------------------------------------------------------------------------------------------ text -> value

/** Replace bare NaN / Infinity / -Infinity (outside strings) with a marker string, so the rest of the message parses. */
function markNonFinite(text) {
  const names = ['-Infinity', 'Infinity', 'NaN'];
  let out = '', last = 0, inString = false;
  for (let i = 0; i < text.length; i++) {
    const c = text.charCodeAt(i);
    if (inString) {
      if (c === 92) i++;                  // backslash: skip the escaped character
      else if (c === 34) inString = false;
    } else if (c === 34) inString = true;
    else if (c === 78 || c === 73 || c === 45) {      // N, I, -
      for (const name of names) {
        if (!text.startsWith(name, i)) continue;
        const next = text.charCodeAt(i + name.length);
        if ((next >= 48 && next <= 57) || (next >= 65 && next <= 90) || (next >= 97 && next <= 122) || next === 95 || next === 46) continue;
        out += text.slice(last, i) + NONFINITE_TOKEN;
        i += name.length - 1;
        last = i + 1;
        break;
      }
    }
  }
  return last === 0 ? text : out + text.slice(last);
}

/**
 * JSON.parse that survives NaN / Infinity. Returns { value, repaired }. `repaired` is true when the text was not valid
 * JSON only because of those literals; they are then replaced by a marker that cleanMessage counts and drops.
 * Throws the original SyntaxError for any other bad text.
 */
export function parseFeed(text) {
  try { return { value: JSON.parse(text), repaired: false }; }
  catch (err) {
    if (typeof text !== 'string' || !/NaN|Infinity/.test(text)) throw err;
    const fixed = markNonFinite(text);
    if (fixed === text) throw err;
    return { value: JSON.parse(fixed), repaired: true };
  }
}

// ------------------------------------------------------------------------------------------------ pieces

function cleanPoint(p) {
  if (!Array.isArray(p)) return null;
  const x = p[0], y = p[1];                       // each element is read once
  return inBox(x) && inBox(y) ? [x, y] : null;
}

/** A polyline -> list of strips (arrays of [x, y]); bad points split the line, so no straight shortcut is drawn. */
function cleanStrips(list, cap, tally, kind) {
  const strips = [];
  let cur = [];
  const flush = () => { if (cur.length >= 2) strips.push(cur); cur = []; };
  const len = list.length;
  if (len > cap) tally.add(kind + '_too_long');
  for (let i = 0, n = Math.min(len, cap); i < n; i++) {
    const q = cleanPoint(list[i]);
    if (q) cur.push(q); else { tally.add(kind + '_point'); flush(); }
  }
  flush();
  return strips;
}

function cleanDim(v, max, tally) {
  if (!present(v)) return undefined;
  if (v === 0) return undefined;                           // 0 = unknown (the bridge sends it): use the class default
  if (fin(v) && v >= LIMITS.minDim && v <= max) return v;
  tally.add('object_field');
  return undefined;
}

function cleanVel(v, tally) {
  if (!present(v)) return 0;
  if (fin(v) && Math.abs(v) <= LIMITS.vel) return v;
  tally.add('object_field');
  return 0;
}

function cleanObjects(list, tally) {
  const out = [], seen = new Set();
  if (!Array.isArray(list)) { if (present(list)) tally.add('objects'); return out; }
  const len = list.length, scan = Math.min(len, LIMITS.objects * LIMITS.scan);
  let over = len > scan;                           // too many entries: tallied once, after the loop
  for (let i = 0; i < scan; i++) {
    const m = list[i];
    if (out.length >= LIMITS.objects) { over = true; break; }
    if (!isObj(m)) { tally.add('object'); continue; }
    const id = m.id, x = m.x, y = m.y, yaw = m.yaw, cls = m.cls;      // each field is read once
    const idOk = id !== NONFINITE_MARK &&
      ((typeof id === 'string' && id.length > 0 && id.length <= LIMITS.idLength) || fin(id));
    if (!idOk) { tally.add('object_id'); continue; }
    if (seen.has(id)) { tally.add('object_duplicate'); continue; }
    if (!inBox(x) || !inBox(y)) { tally.add('object_pose'); continue; }
    seen.add(id);
    let yawOk;
    if (present(yaw)) { if (fin(yaw) && Math.abs(yaw) <= LIMITS.yaw) yawOk = yaw; else tally.add('object_field'); }
    const clsOk = typeof cls === 'string' && cls !== NONFINITE_MARK && cls.length <= LIMITS.idLength;
    if (present(cls) && !clsOk) tally.add('object_field');
    out.push({
      id, cls: clsOk ? cls : 'unknown', x, y, yaw: yawOk,
      l: cleanDim(m.l, LIMITS.length, tally), w: cleanDim(m.w, LIMITS.width, tally), h: cleanDim(m.h, LIMITS.height, tally),
      vx: cleanVel(m.vx, tally), vy: cleanVel(m.vy, tally),
    });
  }
  if (over) tally.add('object_too_many');
  return out;
}

function cleanLanes(list, tally) {
  const out = [];
  if (!Array.isArray(list)) { if (present(list)) tally.add('lanes'); return out; }
  const len = list.length, scan = Math.min(len, LIMITS.lanes);   // LIMITS.lanes counts lanes in the message, not strips
  if (len > scan) tally.add('lane_too_many');
  let budget = LIMITS.laneTotal;
  for (let i = 0; i < scan; i++) {
    if (budget <= 0) { tally.add('lane_too_long'); break; }       // only when another lane is still waiting
    const lane = list[i];
    let pts, type = 'solid';
    if (Array.isArray(lane)) pts = lane;
    else if (isObj(lane)) { const a = lane.pts, b = lane.points; pts = Array.isArray(a) ? a : b; type = lane.type === 'dashed' ? 'dashed' : 'solid'; }
    if (!Array.isArray(pts)) { tally.add('lane'); continue; }
    const strips = cleanStrips(pts, Math.min(LIMITS.lanePoints, budget), tally, 'lane');
    if (strips.length > LIMITS.stripsPerLane) tally.add('lane_fragmented');
    for (const strip of strips.slice(0, LIMITS.stripsPerLane)) {
      if (out.length >= LIMITS.strips) { tally.add('lane_fragmented'); return out; }
      budget -= strip.length;
      out.push({ type, pts: strip });
    }
  }
  return out;
}

// The path stops at the first bad point: joining the points on either side would draw a line the sender never sent.
function cleanPath(list, tally) {
  if (!Array.isArray(list)) { if (present(list)) tally.add('path'); return []; }
  const out = [], len = list.length, n = Math.min(len, LIMITS.pathPoints);
  if (len > n) tally.add('path_too_long');
  for (let i = 0; i < n; i++) {
    const q = cleanPoint(list[i]);
    if (!q) { tally.add('path_point'); break; }
    out.push(q);
  }
  return out;
}

function cleanLights(list, tally) {
  const out = [];
  if (!Array.isArray(list)) { if (present(list)) tally.add('lights'); return out; }
  const len = list.length, scan = Math.min(len, LIMITS.lights * LIMITS.scan);
  let over = len > scan;
  for (let i = 0; i < scan; i++) {
    const l = list[i];
    if (out.length >= LIMITS.lights) { over = true; break; }
    if (!isObj(l)) { tally.add('light'); continue; }
    const x = l.x, y = l.y, state = l.state;
    if (!inBox(x) || !inBox(y)) { tally.add('light'); continue; }
    out.push({ x, y, state: LIGHT_STATES.includes(state) ? state : 'off' });
  }
  if (over) tally.add('light_too_many');
  return out;
}

/**
 * The optional "structures" list: [{ id, h, pts: [[x, y], ...], closed, t? }]. A building or a wall is ONE shape, so a vertex that is
 * wrong cannot be skipped (the line would run straight from its neighbour to the next one and draw a wall the sender never sent):
 * the whole structure is dropped instead, and only that one. Kinds: 'structures' (the field is not a list), 'structure_item' (not an
 * object, bad id, bad height, `closed` not a boolean), 'structure_duplicate' (an id seen before in this message), 'structure_pts' (pts
 * is not a list, has too few or too many vertices (checked by length BEFORE any vertex is read), or one vertex is bad),
 * 'structure_field' (a bad `t`: the default thickness is used), 'structure_too_many' (more than LIMITS.structures valid ones).
 * `closed` missing means an open polyline (the honest shape: LiDAR sees one side). Each field is read once.
 *
 * A vertex beyond LIMITS.pos (or not a number) drops its whole structure: that is a deliberate decision, not an oversight. The bridge cuts
 * every outline to a window of about 1.5 x max_range (60 m by default) around the car, so honest data is nowhere near 1000 m; a vertex out
 * there is a data error, and the two ways to "rescue" the structure both draw something the sender never sent (clamping moves a corner, skipping
 * one joins its neighbours with a straight wall). The cost of being strict is one structure for one message (it is counted, and the viewer keeps
 * drawing it for STRUCT.hold from the last good message), never the whole picture.
 */
function cleanStructures(list, tally) {
  const out = [];
  if (!Array.isArray(list)) { if (present(list)) tally.add('structures'); return out; }
  const len = list.length, scan = Math.min(len, LIMITS.structures * LIMITS.scan);
  let over = len > scan;
  const seen = new Set();
  const [hLo, hHi] = LIMITS.structH, [tLo, tHi] = LIMITS.structT;
  for (let i = 0; i < scan; i++) {
    const m = list[i];
    if (out.length >= LIMITS.structures) { over = true; break; }
    if (!isObj(m)) { tally.add('structure_item'); continue; }
    const id = m.id, h = m.h, pts = m.pts, closed = m.closed, t = m.t;      // each field is read once
    if (!Number.isSafeInteger(id) || id < 0) { tally.add('structure_item'); continue; }
    if (seen.has(id)) { tally.add('structure_duplicate'); continue; }
    if (!fin(h) || h < hLo || h > hHi) { tally.add('structure_item'); continue; }
    if (present(closed) && typeof closed !== 'boolean') { tally.add('structure_item'); continue; }
    const ring = closed === true;
    if (!Array.isArray(pts)) { tally.add('structure_pts'); continue; }
    const n = pts.length;
    if (n < (ring ? 3 : 2) || n > LIMITS.structPts) { tally.add('structure_pts'); continue; }   // by length: a huge array costs nothing
    const clean = [];
    for (let k = 0; k < n; k++) {
      const q = cleanPoint(pts[k]);
      if (!q) break;
      clean.push(q);
    }
    if (clean.length !== n) { tally.add('structure_pts'); continue; }
    let tOk = LIMITS.structTDefault;
    if (present(t)) { if (fin(t) && t >= tLo && t <= tHi) tOk = t; else tally.add('structure_field'); }
    seen.add(id);
    out.push({ id, h, pts: clean, closed: ring, t: tOk });
  }
  if (over) tally.add('structure_too_many');
  return out;
}

/**
 * Flat [x, y, z, ...] -> Float32Array of the valid triples, at most `max` of them (more are dropped silently: the cap is
 * documented, a long cloud is not a mistake). null when the field is absent. The result owns a right-sized buffer.
 */
function cleanPoints(flat, max, tally) {
  if (!present(flat)) return null;
  if (!Array.isArray(flat)) { tally.add('points'); return null; }
  if (flat.length % 3) tally.add('points_length');
  const n = Math.min(Math.floor(flat.length / 3), max * LIMITS.scan);   // junk after the cap is not worth reading
  const out = new Float32Array(Math.min(n, max) * 3);
  let k = 0, bad = 0;
  for (let i = 0; i < n && k < max; i++) {
    const x = flat[i * 3], y = flat[i * 3 + 1], z = flat[i * 3 + 2];
    if (!inBox(x) || !inBox(y) || !inBox(z)) { bad++; continue; }
    out[k * 3] = x; out[k * 3 + 1] = y; out[k * 3 + 2] = z;
    k++;
  }
  tally.add('points_point', bad);
  return out.slice(0, k * 3);
}

/**
 * The optional ground grid: { seq, x0, y0, cell, nx, ny, rows } or undefined (absent, or dropped as a whole because one
 * field is wrong: a half-valid grid would paint the wrong place). Each field is read once. The length of `rows` is compared
 * BEFORE any character is looked at, so a huge string costs nothing. Kinds: 'ground' (the field or one of its numbers),
 * 'ground_rows' (rows is not a string of exactly nx*ny characters, or holds a character outside 48..63).
 */
const GROUND_BAD_CHAR = /[^0-?]/;       // '0'..'?' are char codes 48..63
function cleanGround(g, tally) {
  if (!present(g)) return undefined;
  if (!isObj(g)) { tally.add('ground'); return undefined; }
  const seq = g.seq, x0 = g.x0, y0 = g.y0, cell = g.cell, nx = g.nx, ny = g.ny, rows = g.rows;
  const [cLo, cHi] = LIMITS.groundCell, D = LIMITS.groundDim, O = LIMITS.groundOrigin;
  const seqOk = !present(seq) || Number.isInteger(seq);
  const dimOk = Number.isInteger(nx) && Number.isInteger(ny) && nx >= 1 && nx <= D && ny >= 1 && ny <= D && nx * ny <= LIMITS.groundCells;
  if (!seqOk || !dimOk || !fin(x0) || !fin(y0) || Math.abs(x0) > O || Math.abs(y0) > O || !fin(cell) || cell < cLo || cell > cHi) {
    tally.add('ground'); return undefined;
  }
  if (typeof rows !== 'string' || rows.length !== nx * ny || GROUND_BAD_CHAR.test(rows)) { tally.add('ground_rows'); return undefined; }
  return { seq: present(seq) ? seq : null, x0, y0, cell, nx, ny, rows };
}

function cleanEgo(e, tally) {
  const src = isObj(e) ? e : {};
  if (present(e) && !isObj(e)) tally.add('ego');
  const out = {};
  // speed: missing -> 0; present but unusable -> null, and the HUD shows "--" instead of a made-up number
  const speed = src.speed;
  if (!present(speed)) out.speed = 0;
  else if (fin(speed) && Math.abs(speed) <= LIMITS.speed) out.speed = speed;
  else { out.speed = null; tally.add('ego_speed'); }
  const steer = src.steer;
  out.steer = fin(steer) && Math.abs(steer) <= LIMITS.steer ? steer : 0;
  if (present(steer) && out.steer !== steer) tally.add('ego_field');
  for (const [key, [lo, hi]] of [['length', LIMITS.egoLength], ['width', LIMITS.egoWidth]]) {
    const v = src[key];
    if (!present(v)) continue;
    if (fin(v) && v >= lo && v <= hi) out[key] = v; else tally.add('ego_field');
  }
  // optional: the ego's turn rate (rad/s, left positive). With it the viewer moves fixed objects correctly through a bend.
  const yr = src.yaw_rate;
  if (present(yr)) { if (fin(yr) && Math.abs(yr) <= LIMITS.yawRate) out.yaw_rate = yr; else tally.add('ego_field'); }
  return out;
}

// ------------------------------------------------------------------------------------------------ the entry point

/**
 * @param {*} raw  whatever JSON.parse gave (or the simulator produced)
 * @param {{maxPoints?: number}} [opts]
 * @returns {{msg: null | {ego, objects, lanes, path, lights, points, structures, ground?}, bad: {total: number, kinds: Object}}}
 *   msg.ego.speed is a number, or null when the sender's value was unusable. msg.lanes is a list of
 *   { type: 'solid' | 'dashed', pts: [[x, y], ...] } (a lane with a bad point comes out as several strips).
 *   msg.structures is a list (possibly empty) of { id: integer >= 0, h: 0.5..60, pts: [[x, y], ...] (2..64, 3..64 when closed),
 *   closed: boolean, t: 0.05..5 (default 0.4) } (ego frame, metres; an open polyline is a wall seen from one side, a closed ring a footprint).
 *   msg.points is a Float32Array (possibly empty) or null when the message carried none.
 *   msg.ground exists only when the message carried a valid ground grid: { seq: integer | null, x0, y0, cell, nx, ny, rows }
 *   (rows: nx*ny characters '0'..'?', cell k = ix*ny + iy; a bad grid is dropped whole and tallied 'ground' / 'ground_rows').
 *   msg is null when `raw` is not a JSON object at all.
 */
export function cleanMessage(raw, opts) {
  const tally = new Tally();
  const want = opts && typeof opts.maxPoints === 'number' ? Math.floor(opts.maxPoints) : NaN;
  const maxPoints = Number.isFinite(want) && want > 0 ? want : 30000;
  try {
    if (!isObj(raw)) { tally.add('message'); return { msg: null, bad: tally }; }
    const ego = raw.ego, objects = raw.objects, lanes = raw.lanes, path = raw.path, lights = raw.lights, points = raw.points, ground = raw.ground, structures = raw.structures;
    const msg = {
      ego: cleanEgo(ego, tally),
      objects: cleanObjects(objects, tally),
      lanes: cleanLanes(lanes, tally),
      path: cleanPath(path, tally),
      lights: cleanLights(lights, tally),
      points: cleanPoints(points, maxPoints, tally),
      structures: cleanStructures(structures, tally),
    };
    const gr = cleanGround(ground, tally);
    if (gr) msg.ground = gr;
    return { msg, bad: tally };
  } catch (err) {   // only reachable with non-JSON input (a getter that throws); the viewer must still not stop
    const t = new Tally();
    t.add('message_unreadable');
    return { msg: null, bad: t };
  }
}
