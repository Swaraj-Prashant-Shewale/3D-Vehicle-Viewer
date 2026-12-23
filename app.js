// app.js — surround-view renderer for a world-state feed (see README for the schema).
// Ego frame: x forward, y left, z up (metres). The scene is drawn in the ego frame, so the ego car sits at the origin.
//
// Third-party code: three.js (MIT) incl. OrbitControls and GLTFLoader; car models by Kenney (CC0). See CREDITS.md.
// The ego vehicle is the project owner's own go-kart (models/gokart.glb, converted from the owner's CAD, see CREDITS.md), drawn at its true size.

import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { GLTFLoader } from './vendor/loaders/GLTFLoader.js';
import { Sim } from './sim.js';
import { parseFeed, cleanMessage } from './sanitize.js';

const params = new URLSearchParams(location.search);
// ?ws=ws://host:port connects to a live feed; ?ws=auto uses the host that served this page (port 8765, or &wsport=N)
const WS_URL = params.get('ws') === 'auto'
  ? `ws://${location.hostname || 'localhost'}:${params.get('wsport') || 8765}`  // hostname keeps IPv6 brackets
  : params.get('ws');
const $ = (id) => document.getElementById(id);
// NaN-safe on purpose: a NaN that got into smoothed state used to stay there for ever (damp(NaN, x) is NaN).
// Here a non-finite current value snaps to the target, and a non-finite target leaves the value alone.
const fin = Number.isFinite;
const clamp = (x, a, b) => (x !== x ? a : Math.min(b, Math.max(a, x)));   // NaN -> a; the infinities clamp normally
const damp = (a, b, k, dt) => (!fin(b) ? (fin(a) ? a : 0) : !fin(a) ? b : a + (b - a) * (1 - Math.exp(-k * dt)));
const wrapAng = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const dampAng = (a, b, k, dt) => (!fin(b) ? (fin(a) ? a : 0) : !fin(a) ? b : a + wrapAng(b - a) * (1 - Math.exp(-k * dt)));

// ---------------------------------------------------------------- renderer / scene
const canvas = $('c');
const view = $('view');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
const BG = 0x0a0c10;
const scene = new THREE.Scene();
scene.background = new THREE.Color(BG);
scene.fog = new THREE.Fog(BG, 45, 150);

const camera = new THREE.PerspectiveCamera(48, 1, 0.3, 400);
camera.up.set(0, 0, 1);

scene.add(new THREE.HemisphereLight(0xe8eeff, 0x15171d, 0.9).translateZ(1));
const sun = new THREE.DirectionalLight(0xffffff, 1.0);
sun.position.set(-10, -8, 20);
scene.add(sun);

const ground = new THREE.Mesh(new THREE.PlaneGeometry(800, 800), new THREE.MeshBasicMaterial({ color: 0x0e1116 }));
ground.position.z = -0.02;
scene.add(ground);

(function addGlow() {
  const c = document.createElement('canvas'); c.width = c.height = 256;
  const g = c.getContext('2d');
  const grad = g.createRadialGradient(128, 128, 0, 128, 128, 128);
  grad.addColorStop(0, 'rgba(90,105,135,0.3)'); grad.addColorStop(1, 'rgba(90,105,135,0)');
  g.fillStyle = grad; g.fillRect(0, 0, 256, 256);
  const m = new THREE.Mesh(new THREE.PlaneGeometry(90, 90),
    new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(c), transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, fog: false }));
  m.position.set(8, 0, -0.01);
  scene.add(m);
})();

const worldGroup = new THREE.Group();   // lanes, path, lights: shifted back by ego motion between messages
const objectsGroup = new THREE.Group();
scene.add(worldGroup, objectsGroup);

// ---------------------------------------------------------------- models
const NOMINAL = {
  car: [4.6, 1.9, 1.5], suv: [4.9, 2.0, 1.8], van: [5.2, 2.0, 2.0], truck: [8.5, 2.5, 3.3], bus: [11.5, 2.55, 3.3],
  motorcycle: [2.1, 0.8, 1.5], bicycle: [1.8, 0.6, 1.7], pedestrian: [0.6, 0.6, 1.75], cone: [0.4, 0.4, 0.7], unknown: [1.5, 1.5, 1.5],
  // things that stand still: what the LiDAR detector names when it can tell (see bridge/lidar_objects.py)
  tree: [3.0, 3.0, 5.0], bush: [1.6, 1.6, 1.0], pole: [0.3, 0.3, 4.0], bench: [1.6, 0.6, 0.9], wall: [4.0, 0.5, 2.5], building: [8.0, 6.0, 8.0],
  fence: [3.0, 0.2, 1.2], barrier: [1.8, 0.5, 0.9], bin: [0.6, 0.6, 1.0], planter: [1.0, 1.0, 0.7], sign: [0.5, 0.2, 2.2], bollard: [0.25, 0.25, 0.9],
};
const ALIAS = {
  sedan: 'car', vehicle: 'car', hatchback: 'car', taxi: 'car', pickup: 'suv', van: 'van', minivan: 'van',
  lorry: 'truck', trailer: 'truck', motorbike: 'motorcycle', cyclist: 'bicycle', bike: 'bicycle',
  person: 'pedestrian', ped: 'pedestrian', traffic_cone: 'cone',
  lamp: 'pole', lamp_post: 'pole', lamppost: 'pole', streetlight: 'pole', street_light: 'pole', column: 'pole', post: 'pole',
  hedge: 'bush', shrub: 'bush', vegetation: 'bush', structure: 'wall', trash_can: 'bin', dumpster: 'bin', traffic_sign: 'sign',
};
const has = (o, k) => Object.prototype.hasOwnProperty.call(o, k);
const normCls = (c) => { c = String(c || 'unknown').toLowerCase(); if (has(ALIAS, c)) c = ALIAS[c]; return has(NOMINAL, c) ? c : 'unknown'; };
// A GLB entry is a file name, or { file, turn: true } for a model whose long horizontal axis is raw X (see normalise()).
// Raw extents (X x Z, glTF Y-up) of the Kenney street models, measured from the files:
//   tree_oak 0.64 x 0.74, plant_bushLarge 0.37 x 0.34 (round: no turn), construction-barrier 0.14 x 0.23 (long along Z: no turn),
//   road-sign-street 0.20 x 0.20 (square: no turn); detail-bench 0.60 x 0.32, detail-dumpster-closed 0.60 x 0.45, planter 0.40 x 0.30,
//   wall-fence 1.00 x 0.07 (long along X: turn).
const GLB = {
  car: 'sedan', suv: 'suv', van: 'van', truck: 'delivery', cone: 'cone',
  // Kenney CC0 kits (models/street/<kit>/); anything missing falls back to buildProcedural()
  tree: 'street/nature/tree_oak', bush: 'street/nature/plant_bushLarge', bench: { file: 'street/retro/detail-bench', turn: true },
  barrier: 'street/roads/construction-barrier', bin: { file: 'street/retro/detail-dumpster-closed', turn: true },
  planter: { file: 'street/suburban/planter', turn: true }, fence: { file: 'street/retro/wall-fence', turn: true }, sign: 'street/roads/road-sign-street',
};
// Quaternius CC0 models have flat per-material colours (no texture); map them to greys by material name (linear values)
const GREY_BY_MATERIAL = {
  Skin: 0.55, Shirt: 0.5, Pants: 0.09, Shoes: 0.04,                     // people
  Bike: 0.55, Handle: 0.3, Wheel: 0.05, 'Material.003': 0.12,           // bicycle
};

const templates = {};
const greyTex = new Map();
function greyify(tex) {
  if (!tex || !tex.image) return tex;
  if (greyTex.has(tex)) return greyTex.get(tex);
  const w = tex.image.width, h = tex.image.height;
  const c = document.createElement('canvas'); c.width = w; c.height = h;
  const g = c.getContext('2d');
  g.drawImage(tex.image, 0, 0);
  const d = g.getImageData(0, 0, w, h);
  for (let i = 0; i < d.data.length; i += 4) {
    const lum = 0.299 * d.data[i] + 0.587 * d.data[i + 1] + 0.114 * d.data[i + 2];
    const v = lum < 90 ? lum * 0.55 : Math.min(235, 150 + (lum - 90) * 0.4); // dark glass/tyres stay dark, body goes light grey
    d.data[i] = d.data[i + 1] = d.data[i + 2] = v;
  }
  g.putImageData(d, 0, 0);
  const t = new THREE.CanvasTexture(c);
  t.flipY = false; t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 4;
  greyTex.set(tex, t);
  return t;
}

// normalise any loaded model to the unit box: x,y in [-.5,.5], z in [0,1], nose toward +x
// opts.flip: the model's nose points to -Z instead of +Z.
// opts.turn: the model's long horizontal axis is raw X, not raw Z (Kenney bench, fence, planter, dumpster): raw X -> the box length,
//            raw Z -> the box width (mirrored: raw +Z maps to -Y), so the long side of the object is drawn along l.
// opts.uniform: 'h' | 'l' keeps the model's proportions and normalises height (people) or length (bicycles) to 1,
//               so a detector's box depth/width can't squash it; the instance is then scaled uniformly.
function normalise(model, { flip = false, uniform = null, turn = false } = {}) {
  const wrap = new THREE.Group();
  wrap.add(model);
  if (turn) wrap.rotation.set(Math.PI / 2, 0, flip ? Math.PI : 0, 'ZYX');       // Y-up/+X-long -> Z-up/+X-long (X = raw X, Y = -raw Z, Z = raw Y)
  else wrap.rotation.set(Math.PI / 2, 0, Math.PI / 2 + (flip ? Math.PI : 0), 'ZYX'); // Y-up/+Z-forward -> Z-up/+X-forward
  wrap.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(wrap);
  const size = box.getSize(new THREE.Vector3()), ctr = box.getCenter(new THREE.Vector3());
  const holder = new THREE.Group();
  holder.add(wrap);
  wrap.position.set(-ctr.x, -ctr.y, -box.min.z);
  if (uniform) { const k = 1 / (uniform === 'h' ? size.z : size.x); holder.scale.set(k, k, k); }
  else holder.scale.set(1 / size.x, 1 / size.y, 1 / size.z);
  const root = new THREE.Group();
  root.add(holder);
  if (uniform) root.userData.uniform = uniform;
  root.userData.natural = [size.x, size.y, size.z];     // the model's own extents (m, box frame): a tree or bush is drawn in these proportions (crownFit)
  return root;
}

// untextured GLB materials: remember the base colour (for lead-vehicle tinting) and grey it by material name
function greyByName(scene) {
  scene.traverse((o) => {
    if (!o.isMesh) return;
    (Array.isArray(o.material) ? o.material : [o.material]).forEach((m) => {
      const v = GREY_BY_MATERIAL[m.name];
      if (v !== undefined) m.color.setScalar(v);
      m.metalness = 0; m.roughness = 0.85; m.needsUpdate = true;
    });
  });
}

const stdMat = (color, extra = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.7, metalness: 0.05, ...extra });
const GREY = 0xc9ced6, DARK = 0x1a1d23;

function buildProcedural(cls) {
  const g = new THREE.Group();
  const add = (geo, mat, x, y, z, sx = 1, sy = 1, sz = 1) => {
    const m = new THREE.Mesh(geo, mat); m.position.set(x, y, z); m.scale.set(sx, sy, sz); g.add(m); return m;
  };
  const box = new THREE.BoxGeometry(1, 1, 1);
  if (cls === 'bus') {
    add(box, stdMat(GREY), 0, 0, 0.275, 1, 1, 0.55);                                   // body, window band, roof: stacked, no overlap, so it
    add(box, stdMat(DARK, { roughness: 0.3 }), 0, 0, 0.7, 1, 1, 0.3);                  // fills the unit box exactly and nothing pokes out of it
    add(box, stdMat(GREY), 0, 0, 0.925, 1, 1, 0.15);
  } else if (cls === 'bicycle' || cls === 'motorcycle') {
    const wheel = new THREE.CylinderGeometry(0.2, 0.2, 0.1, 20);
    add(wheel, stdMat(DARK), 0.33, 0, 0.2); add(wheel, stdMat(DARK), -0.33, 0, 0.2);
    add(box, stdMat(GREY), 0, 0, 0.32, 0.7, 0.1, 0.08);
    add(new THREE.CapsuleGeometry(0.22, 0.3, 4, 12), stdMat(GREY), -0.02, 0, 0.66, 1.2, 1.3, 1);
    add(new THREE.SphereGeometry(0.11, 12, 10), stdMat(GREY), 0.02, 0, 0.95, 1, 1.5, 1);
  } else if (cls === 'pedestrian') {
    add(new THREE.CapsuleGeometry(0.3, 0.38, 4, 12), stdMat(GREY), 0, 0, 0.45);
    add(new THREE.SphereGeometry(0.17, 14, 12), stdMat(GREY), 0, 0, 0.88);
  } else if (cls === 'cone') {
    add(new THREE.ConeGeometry(0.45, 1, 16).rotateX(Math.PI / 2), stdMat(0xe0742b), 0, 0, 0.5);
  } else if (cls === 'pole' || cls === 'bollard') {
    // a pole is a thin shaft with a flattened lamp head, both inside the unit box (the head spans the full width, 0.7..1.0 of the height)
    if (cls === 'pole') {
      add(new THREE.CylinderGeometry(0.5, 0.5, 1, 16).rotateX(Math.PI / 2), stdMat(GREY), 0, 0, 0.5, 0.5, 0.5, 1);
      add(new THREE.SphereGeometry(0.5, 16, 8), stdMat(0xe9edf2), 0, 0, 0.85, 1, 1, 0.3);
    } else add(new THREE.CylinderGeometry(0.5, 0.5, 1, 16).rotateX(Math.PI / 2), stdMat(GREY), 0, 0, 0.5);
  } else if (cls === 'tree') {
    add(new THREE.CylinderGeometry(0.5, 0.5, 1, 10).rotateX(Math.PI / 2), stdMat(0x8a8f99), 0, 0, 0.25, 0.12, 0.12, 0.5);
    add(new THREE.SphereGeometry(0.5, 14, 10), stdMat(0xa7b0a8), 0, 0, 0.68, 1, 1, 0.6);
  } else if (cls === 'bush') {
    add(new THREE.SphereGeometry(0.5, 12, 8), stdMat(0xa7b0a8), 0, 0, 0.35, 1, 1, 0.7);
  } else if (cls === 'wall' || cls === 'building' || cls === 'fence') {
    add(box, stdMat(0xb4bac4, { transparent: cls === 'fence', opacity: cls === 'fence' ? 0.6 : 1 }), 0, 0, 0.5);
  } else if (cls === 'bench') {
    add(box, stdMat(GREY), 0, 0, 0.42, 1, 1, 0.12); add(box, stdMat(GREY), -0.4, 0, 0.7, 0.12, 1, 0.5);
    add(box, stdMat(GREY), 0, 0.4, 0.2, 0.9, 0.12, 0.4); add(box, stdMat(GREY), 0, -0.4, 0.2, 0.9, 0.12, 0.4);
  } else if (cls === 'barrier' || cls === 'bin' || cls === 'planter' || cls === 'sign') {
    add(box, stdMat(GREY), 0, 0, 0.5);
  } else if (cls === 'truck' || cls === 'car' || cls === 'suv' || cls === 'van') {
    add(box, stdMat(GREY), 0, 0, 0.5);     // only used when a GLB is missing
  } else {
    add(box, stdMat(GREY, { transparent: true, opacity: 0.55 }), 0, 0, 0.5);
  }
  return fitUnitBox(g);
}
// Every procedural model ends up exactly in the unit box (x,y in [-.5,.5], z in [0,1]), like a normalised GLB, so the instance's
// bounding box equals the detection's l x w x h. (Parts that stick out - wheels, a head - are squeezed in, never allowed to grow the box.)
function fitUnitBox(g) {
  g.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(g, true);
  const size = box.getSize(new THREE.Vector3()), ctr = box.getCenter(new THREE.Vector3());
  const k = (v) => (v > 1e-6 ? 1 / v : 1);
  const wrap = new THREE.Group();
  g.position.set(-ctr.x, -ctr.y, -box.min.z);
  const holder = new THREE.Group();
  holder.add(g);
  holder.scale.set(k(size.x), k(size.y), k(size.z));
  wrap.add(holder);
  wrap.userData.natural = [size.x, size.y, size.z];
  return wrap;
}

// ---------------------------------------------------------------- trees and bushes: crowns of a bounded size
// <viewer-trees>
// The LiDAR detector sends a foliage cluster as ONE "tree" (or "bush") box: a lone tree, a hedge and a stand of trees all arrive as a box
// of the whole cluster, 7 m long on a bad day. Scaling a tree model to that box makes a 7 m mushroom, and a box is no evidence of the shape
// inside it. So the viewer draws what a box MAY hold, not its outline: the crown of a plausible tree, in the model's own proportions
// (one uniform scale, no stretched oval), of a size taken from the box but clamped (a tree is 2.5 .. 10 m tall, a bush 0.5 .. 2.2 m), and
// when the box is much longer than one crown, a ROW of crowns along its long side (and, when it is also wide, up to 5 rows: a stand). A box
// that already holds one crown (what a detector that splits foliage sends) is drawn as that one crown. Everything between the markers is
// plain arithmetic (no three.js), so a Node test can cut it out of this file, like the filter and the structures.
//
// The crown: the box height h is the better measure (the top of a crown is seen, its width is not: a cluster is cut by the field of
// view and by other crowns), the short side min(l, w) corrects it. With the model's natural aspect A = height / width (tree_oak 1.8,
// plant_bushLarge 0.68, read from the template) the width this height would have is Dn = h / A; the short side counts as the crown width
// only within Dn / trustLo .. Dn * trustHi, and the height follows by H = h * sqrt(d / Dn) (the geometric mean of what the height and the
// width say), then H is clamped, and the crown width is D = H / A. A wide box (a merged cluster) can make the crown a little smaller but
// hardly taller than the box height: the top of the box is seen, its width is a sum of crowns. A box with unknown size (0) is drawn at the
// class' nominal size.
//
// The sites: crowns stand at the sites (k, j) of a lattice anchored at the CENTRE of the box: along the long axis at x = (k + j odd / 2) p,
// k = -5..5, p = max(pitch * D, R_L / 5.1), across it at y = j q, j = -2..2 (staggered rows), q = max(0.9 p, R_W / 2.1). A site is on while
// it lies inside the box less an inset (|x| <= R_L = L / 2 - inset * D and, for rows other than the middle one, |y| <= R_W = W / 2 - inset *
// D), with a hysteresis of a few percent of p so that a box that breathes by 10 .. 20 cm does not switch a crown on and off. Because a
// site's place depends on the centre, p and q only, a longer box ADDS crowns at its ends and moves none: the row grows one crown at a time,
// and each crown fades (scale 0 -> 1, CROWN.fade /s) when its site switches. At most 11 crowns in the middle row and 55 in all, whatever
// the box size (a larger box gets a wider pitch). The middle site (the only crown of a lone tree) is plain and as tall as the box; every other crown is
// 0.8 .. 1.0 of that size and turned, from a hash of its site (and, off the middle row, shifted by up to 0.1 p), so a stand is not a grid
// of copies and nothing flickers: the same box always gives the same picture. The long axis is the one of l or w that is clearly longer
// (hysteresis axisHyst), so a nearly square box does not swap its axis from frame to frame.
const CROWN_SPEC = {
  // nominal box (an unknown size), the height range of ONE drawn tree (m: 1.4 .. 5.6 m across with the oak's aspect), and the pitch of a row in crown widths
  // (trees stand a little apart, a hedge's bushes overlap)
  tree: { l: 3.0, w: 3.0, h: 5.0, hMin: 2.5, hMax: 10, pitch: 1.1 },
  bush: { l: 1.6, w: 1.6, h: 1.0, hMin: 0.5, hMax: 2.2, pitch: 0.9 },
};
const CROWN = {
  trustLo: 1.6, trustHi: 1.15,   // the short side of the box moves the crown height h by at most x sqrt(1.15) = 1.07 and x 1 / sqrt(1.6) = 0.79
  lateral: 0.9,               // rows of a stand stand this many pitches apart
  inset: 0.3,                 // a crown's centre stays this many crown widths inside the end of the box
  half: 5, rows: 2,           // sites k = -5 .. 5 along the box, j = -2 .. 2 across it: at most 11 crowns in the middle row, 55 in all
  onBy: 0.05, offBy: 0.15,    // hysteresis of a site, in pitches: on when its slack is >= onBy p, off again when it is below -offBy p
  fade: 8,                    // 1/s, how fast a crown appears or disappears when its site switches
  shrink: 0.2,                // a crown other than the middle one is 1 - shrink * hash of its height (the box height is the tallest one)
  scatter: 0.1,               // sites off the middle row move by +- scatter * p (hash)
  axisHyst: 1.15,             // the other side must be this much longer before the row turns
  aspectMin: 0.3, aspectMax: 3,
};
const CROWN_SITES = (2 * CROWN.half + 1) * (2 * CROWN.rows + 1);
const crownUnit = (k, salt) => { const x = Math.sin(k * 12.9898 + salt * 78.233) * 43758.5453; return x - Math.floor(x); };   // deterministic value in [0, 1)
const crownPos = (v, nominal) => (fin(v) && v >= 0.01 ? v : nominal);   // 0.01 m: the smallest size sanitize.js lets through (LIMITS.minDim); 0 and smaller = unknown

/** Crown height H and width D (m) for a box l x w x h of a tree or bush (spec: CROWN_SPEC[cls], aspect: height / width of the model). out = [H, D]. */
function crownFit(spec, aspect, l, w, h, out) {
  const A = clamp(aspect, CROWN.aspectMin, CROWN.aspectMax);
  const hh = crownPos(h, spec.h), lw = Math.min(crownPos(l, spec.l), crownPos(w, spec.w));
  const dn = hh / A;
  const d = clamp(lw, dn / CROWN.trustLo, dn * CROWN.trustHi);
  const H = clamp(hh * Math.sqrt(d / dn), spec.hMin, spec.hMax);
  out[0] = H; out[1] = H / A;
  return out;
}

/** The axis of the row, 0 = along the box length l, 1 = along its width w; changes only when the other side is axisHyst times longer. */
const crownAxis = (prev, l, w) => (prev === 0 ? (w > l * CROWN.axisHyst ? 1 : 0) : (l > w * CROWN.axisHyst ? 0 : 1));

/**
 * Switches the sites on and off (flags[(j + rows) * 11 + k + half], 1 = on) for crown width D in a box L (long) x W (short), at a row pitch of `pitch` D; out = [p, q],
 * the steps along and across the box. The middle site is always on. Odd rows are shifted by half a step, and have 10 sites (k = 5 is never on).
 */
function crownSites(D, L, W, pitch, flags, out) {
  const half = CROWN.half, rows = CROWN.rows, nk = 2 * half + 1;
  const RL = L / 2 - CROWN.inset * D, RW = W / 2 - CROWN.inset * D;
  const p = Math.max(pitch * D, RL / (half + 2 * CROWN.onBy)), q = Math.max(CROWN.lateral * p, RW / (rows + 2 * CROWN.onBy));   // (the outermost site must be ON, with its margin)
  for (let j = -rows; j <= rows; j++) {
    const odd = (j & 1) !== 0;
    for (let k = -half; k <= half; k++) {
      const i = (j + rows) * nk + k + half;
      if (odd && k === half) { flags[i] = 0; continue; }
      const sl = RL - Math.abs((k + (odd ? 0.5 : 0)) * p), slack = j === 0 ? sl : Math.min(sl, RW - Math.abs(j) * q);
      flags[i] = j === 0 && k === 0 ? 1 : slack >= CROWN.onBy * p ? 1 : slack < -CROWN.offBy * p ? 0 : flags[i];
    }
  }
  out[0] = p; out[1] = q;
  return out;
}

const CROWN_FIT = new Float64Array(2), CROWN_STEP = new Float64Array(2);
function newCrownState() {
  const n = CROWN_SITES;
  return { axis: 0, flags: new Uint8Array(n), alpha: new Float64Array(n), ready: false, sig: NaN, n: 0, D: 0, H: 0, p: 0, q: 0,
    x: new Float64Array(n), y: new Float64Array(n), yaw: new Float64Array(n), sc: new Float64Array(n) };
}

/**
 * One frame of one tree or bush: where its crowns are. s = the object's fade (0 .. 1), dt = seconds since the last frame. Fills st.n crowns:
 * crown i stands at (st.x[i], st.y[i]) in the box frame, turned by st.yaw[i], and is st.D x st.D x st.H (m) times st.sc[i] (the fade and
 * the size variation). Returns false when nothing moved since the last call (the caller may keep what it drew).
 */
function crownLayout(st, spec, aspect, l, w, h, s, dt) {
  const L0 = crownPos(l, spec.l), W0 = crownPos(w, spec.w);
  st.axis = crownAxis(st.axis, L0, W0);
  crownFit(spec, aspect, L0, W0, h, CROWN_FIT);
  const H = CROWN_FIT[0], D = CROWN_FIT[1];
  crownSites(D, st.axis === 0 ? L0 : W0, st.axis === 0 ? W0 : L0, spec.pitch, st.flags, CROWN_STEP);
  const p = CROWN_STEP[0], q = CROWN_STEP[1];
  const nk = 2 * CROWN.half + 1, kk = 1 - Math.exp(-CROWN.fade * dt), N = st.flags.length;
  let sig = H * 131.1 + D * 71.7 + p * 37.3 + q * 11.9 + s * 19.9 + st.axis * 3.1;
  for (let i = 0; i < N; i++) {
    const target = st.flags[i];
    let a = st.ready ? st.alpha[i] + (target - st.alpha[i]) * kk : target;
    if (Math.abs(a - target) < 0.004) a = target;
    st.alpha[i] = a;
    sig += a * (i + 1) * 0.37;
  }
  st.ready = true;
  if (sig === st.sig) return false;
  st.sig = sig;
  let n = 0;
  for (let i = 0; i < N; i++) {
    const a = st.alpha[i];
    if (a < 0.01) continue;
    const j = Math.floor(i / nk) - CROWN.rows, k = i % nk - CROWN.half, key = k + 11 * j, mid = j === 0 && k === 0;
    const along = (k + ((j & 1) !== 0 ? 0.5 : 0)) * p + (j === 0 ? 0 : (crownUnit(key, 3) - 0.5) * 2 * CROWN.scatter * p), across = j * q + (j === 0 ? 0 : (crownUnit(key, 4) - 0.5) * 2 * CROWN.scatter * p);
    st.x[n] = st.axis === 0 ? along : across; st.y[n] = st.axis === 0 ? across : along;
    st.yaw[n] = mid ? 0 : 6.283185 * crownUnit(key, 2);
    st.sc[n] = s * a * (mid ? 1 : 1 - CROWN.shrink * crownUnit(key, 1));
    n++;
  }
  st.n = n; st.D = D; st.H = H; st.p = p; st.q = q;
  return true;
}

/**
 * The crowns drawn for st (an object at (ox, oy) turned by yaw) that reach into the path corridor |y - pathY(x)| < half, as the lead search sees them: the corridor
 * test uses what is DRAWN (a circle of radius D / 2 x the crown's scale around each crown, ahead of the car), not the box the detector sent (a box is
 * wider than the crowns it holds, and a tree has no plate that would show it). out = [x of the nearest edge of the nearest such crown, its height];
 * returns false when none does.
 */
function crownReach(st, ox, oy, yaw, pathY, half, out) {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  let best = Infinity, bh = 0;
  for (let i = 0; i < st.n; i++) {
    const m = st.sc[i];
    if (!(m > 0.05)) continue;
    const r = st.D * m / 2, x = ox + c * st.x[i] - s * st.y[i], y = oy + s * st.x[i] + c * st.y[i];
    if (x > 0 && Math.abs(y - pathY(x)) < half + r && x - r < best) { best = x - r; bh = st.H * m; }
  }
  out[0] = best; out[1] = bh;
  return best < Infinity;
}

/** out[o .. o + 16) = T(x, y, 0) * Rz(yaw) * S(sx, sy, sz) * M, column-major like three.js (M: the part's own matrix inside the model's unit box, 16 numbers). */
function composeCrown(out, o, x, y, yaw, sx, sy, sz, M) {
  const c = Math.cos(yaw), s = Math.sin(yaw), a00 = c * sx, a01 = -s * sy, a10 = s * sx, a11 = c * sy;
  for (let col = 0; col < 16; col += 4) {
    const m0 = M[col], m1 = M[col + 1], m2 = M[col + 2];
    out[o + col] = a00 * m0 + a01 * m1; out[o + col + 1] = a10 * m0 + a11 * m1; out[o + col + 2] = sz * m2; out[o + col + 3] = M[col + 3];
  }
  out[o + 12] += x; out[o + 13] += y;
}
// </viewer-trees>

const footMat = new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.05, depthWrite: false });
const footGeo = new THREE.PlaneGeometry(1, 1);
const lineGeo = new THREE.BufferGeometry().setFromPoints([[-.5, -.5], [.5, -.5], [.5, .5], [-.5, .5]].map(([x, y]) => new THREE.Vector3(x, y, 0)));

async function loadTemplates() {
  const loader = new GLTFLoader();
  const needed = Object.keys(NOMINAL);
  await Promise.all(needed.map(async (cls) => {
    const entry = GLB[cls], file = typeof entry === 'string' ? entry : entry?.file, turn = !!(entry && entry.turn);
    if (file) {
      try {
        const gltf = await loader.loadAsync(`./models/${file}.glb`);
        gltf.scene.traverse((o) => {
          if (!o.isMesh) return;
          const mats = Array.isArray(o.material) ? o.material : [o.material];
          mats.forEach((m) => {
            if (m.map) m.map = greyify(m.map);
            else if (m.color) { const l = 0.299 * m.color.r + 0.587 * m.color.g + 0.114 * m.color.b; m.color.setScalar(Math.min(0.85, 0.12 + l * 0.9)); }  // flat-colour kits (Kenney Nature)
            m.metalness = 0; m.roughness = 0.8; m.needsUpdate = true;
          });
        });
        templates[cls] = normalise(gltf.scene, { turn });
        return;
      } catch (e) { console.warn(`model ${file}.glb failed, using fallback`, e); }
    }
    if (cls === 'pedestrian') {
      try {
        const gltf = await loader.loadAsync('./models/pedestrian.glb');
        greyByName(gltf.scene);
        templates[cls] = normalise(gltf.scene, { uniform: 'h' });
        return;
      } catch (e) { console.warn('pedestrian.glb failed, using fallback', e); }
    }
    if (cls === 'bicycle') {
      try {
        const [bike, rider] = await Promise.all([loader.loadAsync('./models/bicycle.glb'), loader.loadAsync('./models/rider.glb')]);
        greyByName(bike.scene); greyByName(rider.scene);
        // bike units: wheel centres at y=0, nose toward -Z; the seated-rider model faces +Z, so turn it round and sit it on the saddle
        const r = rider.scene;
        r.scale.setScalar(RIDER_SCALE); r.rotation.y = Math.PI; r.position.set(0, RIDER_Y, RIDER_Z);
        const combo = new THREE.Group(); combo.add(bike.scene, r);
        templates[cls] = normalise(combo, { flip: true, uniform: 'l' });
        return;
      } catch (e) { console.warn('bicycle.glb failed, using fallback', e); }
    }
    templates[cls] = buildProcedural(cls);
  }));
}
const RIDER_SCALE = 1.285, RIDER_Y = 0.95, RIDER_Z = 0.09; // fitted by eye against the Quaternius bicycle

// The ego vehicle: the project owner's go-kart, models/gokart.glb (converted from the owner's chassis CAD by tools/stl_to_glb.py, see CREDITS.md).
// Only the ego uses it: the other traffic keeps the Kenney models above. File contract (also for a replacement vehicle): a plain glTF 2.0 GLB in
// metres, glTF Y up, the nose toward raw +X (the long axis is raw X, so normalise() runs with turn: the vehicle's left is raw -Z), one material
// with a neutral grey base colour and no emissive. normalise() centres it on its bounding box and puts the lowest point on the ground, so the
// file's own origin does not matter. The template is the unit box like every other one; userData.natural holds the true size in metres, which
// is what the ego is drawn at (see main). null = the file is missing or no good: the ego is then the sedan, drawn as before. ?ego=sedan asks for
// the sedan on purpose (no request for the file, no warning): the kart is 233k triangles, which a software renderer draws at about half the frame rate.
async function loadEgoKart() {
  if (params.get('ego') === 'sedan') return null;
  try {
    const gltf = await new GLTFLoader().loadAsync('./models/gokart.glb');
    const tpl = normalise(gltf.scene, { turn: true });
    if (!tpl.userData.natural.every((v) => fin(v) && v > 0.05 && v < 20)) throw new Error('the model has no sensible size');
    return tpl;
  } catch (e) { console.warn('model gokart.glb failed, the ego car is drawn as the sedan', e); return null; }
}

// The translucent footprint plate and outline under an object show the detected box, which is the thing to look at for a vehicle, a person, a
// wall or a bench. Under a tree, a bush or a pole they only make a clean tree look like a box (and the box of a foliage cluster is not the
// shape of anything), so those three classes have none: the crowns and the tint of a collision warning are all there is.
const NO_PLATE = new Set(['tree', 'bush', 'pole']);

// A tree or bush is drawn as 1 .. 55 crowns (see the viewer-trees block), one InstancedMesh per part of the model (leaves, bark), all of them
// sharing the model's geometry and ONE cloned material per source material (so the tint of a warning reaches every crown, and nothing but
// the instance buffers is allocated per object). Template meshes keep their own matrix inside the unit box (M), applied to every crown.
const crownParts = new WeakMap();
function partsOf(tpl) {
  if (crownParts.has(tpl)) return crownParts.get(tpl);
  tpl.updateWorldMatrix(true, true);
  let parts = [], ok = true;
  tpl.traverse((o) => {
    if (!o.isMesh) return;
    if (Array.isArray(o.material)) ok = false;
    else parts.push({ geometry: o.geometry, material: o.material, M: Array.from(o.matrixWorld.elements) });
  });
  if (!ok || !parts.length) parts = null;
  crownParts.set(tpl, parts);
  return parts;
}
function makeCrownInstance(cls, spec) {
  const tpl = templates[cls] || buildProcedural(cls);
  const parts = partsOf(tpl);
  if (!parts) return null;
  const nat = tpl.userData.natural || [1, 1, 1];
  const holder = new THREE.Group(), model = new THREE.Group(), mats = [], clones = new Map(), meshes = [];
  for (const part of parts) {
    let m = clones.get(part.material);
    if (!m) { m = part.material.clone(); m.userData.base = m.color.clone(); clones.set(part.material, m); mats.push(m); }
    const im = new THREE.InstancedMesh(part.geometry, m, CROWN_SITES);
    im.instanceMatrix.setUsage(THREE.DynamicDrawUsage); im.frustumCulled = false; im.count = 0;   // the crowns move every frame; the box is near the object anyway
    model.add(im); meshes.push(im);
  }
  holder.add(model);
  return { holder, model, foot: null, mats, lineMat: null, uniform: null,
    crowns: { spec, aspect: nat[2] / Math.max(1e-6, (nat[0] + nat[1]) / 2), st: newCrownState(), meshes, parts } };
}
function drawCrowns(cr, o, s, dt) {
  const st = cr.st;
  if (!crownLayout(st, cr.spec, cr.aspect, o.l, o.w, o.h, s, dt)) return;      // nothing moved: the buffers keep what they hold
  for (let j = 0; j < cr.meshes.length; j++) {
    const im = cr.meshes[j], arr = im.instanceMatrix.array, M = cr.parts[j].M;
    for (let i = 0; i < st.n; i++) { const m = st.sc[i]; composeCrown(arr, i * 16, st.x[i], st.y[i], st.yaw[i], st.D * m, st.D * m, st.H * m, M); }
    im.count = st.n; im.instanceMatrix.needsUpdate = true;
  }
}

// one visual instance: holder (pose) -> model (scaled to l,w,h) + footprint
function makeInstance(cls) {
  if (has(CROWN_SPEC, cls)) { const inst = makeCrownInstance(cls, CROWN_SPEC[cls]); if (inst) return inst; }
  const holder = new THREE.Group();
  const model = (templates[cls] || buildProcedural(cls)).clone(true);
  const mats = [];
  model.traverse((o) => {
    if (!o.isMesh) return;
    o.material = Array.isArray(o.material) ? o.material.map((m) => m.clone()) : o.material.clone();
    (Array.isArray(o.material) ? o.material : [o.material]).forEach((m) => { m.userData.base = m.color.clone(); mats.push(m); });
  });
  holder.add(model);
  let foot = null, lineMat = null;
  if (!NO_PLATE.has(cls)) {
    foot = new THREE.Group();
    const plane = new THREE.Mesh(footGeo, footMat); plane.position.z = 0.03;
    lineMat = new THREE.LineBasicMaterial({ color: 0x8b93a3, transparent: true, opacity: 0.45 });
    const line = new THREE.LineLoop(lineGeo, lineMat); line.position.z = 0.04;
    foot.add(plane, line);
    holder.add(foot);
  }
  return { holder, model, foot, mats, lineMat, uniform: model.userData.uniform || null };
}
function disposeInstance(inst) {
  inst.mats.forEach((m) => m.dispose()); if (inst.lineMat) inst.lineMat.dispose();
  if (inst.crowns) inst.crowns.meshes.forEach((m) => m.dispose());       // frees the instance buffers (the geometry is the template's, shared)
  inst.holder.removeFromParent();
}

// ---------------------------------------------------------------- ribbons (lanes, path)
function ribbon(strips, width, rgbaAt, z) {
  const pos = [], col = [], idx = [];
  let v = 0;
  for (const s of strips) {
    const n = s.length;
    if (n < 2) continue;
    for (let i = 0; i < n; i++) {
      const p = s[i], a = s[Math.max(0, i - 1)], b = s[Math.min(n - 1, i + 1)];
      let tx = b[0] - a[0], ty = b[1] - a[1];
      const len = Math.hypot(tx, ty) || 1;
      const nx = (-ty / len) * width / 2, ny = (tx / len) * width / 2;
      pos.push(p[0] + nx, p[1] + ny, z, p[0] - nx, p[1] - ny, z);
      const c = rgbaAt(p[0], p[1]);
      col.push(...c, ...c);
      if (i > 0) { const k = v + i * 2; idx.push(k - 2, k - 1, k, k - 1, k + 1, k); }
    }
    v += n * 2;
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('color', new THREE.Float32BufferAttribute(col, 4));
  g.setIndex(idx);
  return g;
}
// maxOut stops a very long line (or a bug upstream) from making this loop run for ever
function resample(pts, step, maxOut = 4000) {
  const out = [];
  if (pts.length < 2) return pts.slice(0, maxOut);
  let carry = 0;
  out.push(pts[0]);
  for (let i = 1; i < pts.length && out.length < maxOut; i++) {
    const [x0, y0] = pts[i - 1], [x1, y1] = pts[i];
    const L = Math.hypot(x1 - x0, y1 - y0);
    if (!fin(L)) continue;
    let d = step - carry;
    while (d <= L && out.length < maxOut) { const f = d / L; out.push([x0 + (x1 - x0) * f, y0 + (y1 - y0) * f]); d += step; }
    carry = L - (d - step);
  }
  return out;
}
const fadeAt = (x, y) => {
  const d = Math.hypot(x, y);
  return clamp(1 - (d - 15) / 85, 0, 1) * clamp(1 + (x + 4) / 10, 0, 1);
};

const laneMat = new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false, side: THREE.DoubleSide });
const pathMat = new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false, side: THREE.DoubleSide, blending: THREE.AdditiveBlending });
const laneMesh = new THREE.Mesh(new THREE.BufferGeometry(), laneMat); laneMesh.frustumCulled = false;
const pathMesh = new THREE.Mesh(new THREE.BufferGeometry(), pathMat); pathMesh.frustumCulled = false;
const lightsGroup = new THREE.Group();
worldGroup.add(laneMesh, pathMesh, lightsGroup);

// ---------------------------------------------------------------- ground layer (experimental, off unless the feed sends "ground")
// One textured plane, one texel per grid cell, drawn just above the dark ground and under the lanes and the path. The grid
// is in the ego frame at the time of its message; between grids it is moved back by the distance driven since (straight
// back along x: the feed has no yaw rate), then hidden GROUND_TTL seconds after the last grid.
const GROUND_TTL = 3;
const GROUND_PAVED = [165, 172, 186], GROUND_GRASS = [80, 114, 78];       // dull on purpose: the layer is a hint, not a map
const GROUND_ALPHA = { paved: 0.13, grass: 0.26, low: 0.4, isolated: 1 / 3 };   // low = uncertain cell; isolated = grass with < 3 grass neighbours of 8
const groundLayer = {
  mesh: null, tex: null, mat: null, nx: 0, ny: 0, codes: null,
  seq: null, cells: 0, lastAt: 0, odomAt: 0, baseX: 0, baseY: 0, active: false, enabled: true, updates: 0, errors: 0,
  counts: { unknown: 0, paved: 0, grass: 0, obstacle: 0 },
};
groundLayer.mat = new THREE.MeshBasicMaterial({ transparent: true, depthWrite: false, color: 0xffffff });
groundLayer.mesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), groundLayer.mat);
groundLayer.mesh.position.z = 0.01; groundLayer.mesh.renderOrder = -1; groundLayer.mesh.frustumCulled = false; groundLayer.mesh.visible = false;
worldGroup.add(groundLayer.mesh);

function applyGround(g, now) {
  const { nx, ny, rows } = g;
  if (!groundLayer.tex || nx !== groundLayer.nx || ny !== groundLayer.ny) {            // new size: a new texture; the same size reuses its data
    if (groundLayer.tex) groundLayer.tex.dispose();
    const tex = new THREE.DataTexture(new Uint8Array(nx * ny * 4), nx, ny, THREE.RGBAFormat, THREE.UnsignedByteType);
    tex.magFilter = tex.minFilter = THREE.NearestFilter;                  // Linear would smear the colour of "unknown" cells into the edges
    tex.generateMipmaps = false; tex.flipY = false; tex.colorSpace = THREE.SRGBColorSpace;
    groundLayer.tex = tex; groundLayer.mat.map = tex; groundLayer.mat.needsUpdate = true;
    groundLayer.nx = nx; groundLayer.ny = ny; groundLayer.codes = new Uint8Array(nx * ny);
  }
  const codes = groundLayer.codes, data = groundLayer.tex.image.data;
  // cell (ix, iy) is character ix*ny + iy; the texture wants row iy, column ix. Codes: 0 unknown, 1 paved, 2 grass (3 is not defined: unknown)
  for (let ix = 0; ix < nx; ix++) for (let iy = 0; iy < ny; iy++) codes[iy * nx + ix] = rows.charCodeAt(ix * ny + iy) - 48;
  const counts = groundLayer.counts; counts.unknown = counts.paved = counts.grass = counts.obstacle = 0;
  for (let iy = 0; iy < ny; iy++) {
    for (let ix = 0; ix < nx; ix++) {
      const b = codes[iy * nx + ix], code = b & 3, o = ((iy * nx) + ix) * 4;
      let a = 0, col = GROUND_PAVED;
      if (b & 4) counts.obstacle++;
      else if (code === 1 || code === 2) {
        if (code === 1) { a = GROUND_ALPHA.paved; counts.paved++; }
        else {
          a = GROUND_ALPHA.grass; col = GROUND_GRASS; counts.grass++;
          let n = 0;                                                    // grass cells among the 8 neighbours (off the grid counts as none)
          for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
            const jx = ix + dx, jy = iy + dy;
            if ((dx || dy) && jx >= 0 && jx < nx && jy >= 0 && jy < ny && (codes[jy * nx + jx] & 3) === 2) n++;
          }
          if (n < 3) a *= GROUND_ALPHA.isolated;
        }
        if (b & 8) a *= GROUND_ALPHA.low;
      } else counts.unknown++;
      data[o] = col[0]; data[o + 1] = col[1]; data[o + 2] = col[2]; data[o + 3] = Math.round(a * 255);
    }
  }
  groundLayer.tex.needsUpdate = true;
  groundLayer.seq = g.seq; groundLayer.cells = nx * ny; groundLayer.lastAt = now; groundLayer.odomAt = world.odomAtMsg; groundLayer.active = true; groundLayer.updates++;
  groundLayer.baseX = g.x0 + (nx * g.cell) / 2; groundLayer.baseY = g.y0 + (ny * g.cell) / 2;
  groundLayer.mesh.scale.set(nx * g.cell, ny * g.cell, 1);
  groundLayer.mesh.position.y = groundLayer.baseY;
}
// Every message (with a grid or without): follow the ego motion since the grid's own message. worldGroup adds the part since
// the latest message, exactly as for the lanes.
function placeGround(now) {
  if (groundLayer.active && now - groundLayer.lastAt > GROUND_TTL) groundLayer.active = false;
  groundLayer.mesh.visible = groundLayer.active && groundLayer.enabled;
  if (groundLayer.active) groundLayer.mesh.position.x = groundLayer.baseX - (world.odomAtMsg - groundLayer.odomAt);
}
function hideGround() { groundLayer.active = false; groundLayer.mesh.visible = false; }
// What the tests look at (window.__viz.ground): state plus the colour of one texel, read from the texture's own data
const groundDebug = {
  get visible() { return groundLayer.mesh.visible; }, get active() { return groundLayer.active; }, get enabled() { return groundLayer.enabled; },
  get seq() { return groundLayer.seq; }, get cells() { return groundLayer.cells; }, get lastAt() { return groundLayer.lastAt; },
  get nx() { return groundLayer.nx; }, get ny() { return groundLayer.ny; }, get updates() { return groundLayer.updates; }, get counts() { return { ...groundLayer.counts }; },
  get texture() { return groundLayer.tex; }, get mesh() { return groundLayer.mesh; },
  sample(ix, iy) { const d = groundLayer.tex && groundLayer.tex.image.data; if (!d || ix < 0 || iy < 0 || ix >= groundLayer.nx || iy >= groundLayer.ny) return null; const o = (iy * groundLayer.nx + ix) * 4; return [d[o], d[o + 1], d[o + 2], d[o + 3]]; },
  // where the centre of cell (ix, iy) is drawn, in the ego frame right now (worldGroup's own shift included)
  cellCentre(ix, iy) { const m = groundLayer.mesh; return [worldGroup.position.x + m.position.x - m.scale.x / 2 + (ix + 0.5) * m.scale.x / groundLayer.nx, m.position.y - m.scale.y / 2 + (iy + 0.5) * m.scale.y / groundLayer.ny]; },
};

// traffic lights (shared geometry/materials)
const LIGHT_COL = { red: 0xff3b30, yellow: 0xffc400, green: 0x34d17a };
const lightDim = new THREE.MeshBasicMaterial({ color: 0x2a2e35 });
const lightLit = Object.fromEntries(Object.entries(LIGHT_COL).map(([k, c]) => [k, new THREE.MeshBasicMaterial({ color: c })]));
const lightBodyGeo = new THREE.BoxGeometry(0.35, 0.35, 1.0), lightBulbGeo = new THREE.SphereGeometry(0.12, 12, 10), poleGeo = new THREE.CylinderGeometry(0.05, 0.05, 4.5, 8).rotateX(Math.PI / 2);
const poleMat = new THREE.MeshStandardMaterial({ color: 0x555b66 }), lightBodyMat = new THREE.MeshStandardMaterial({ color: 0x15181d });
function addLight(l) {
  const g = new THREE.Group(); g.position.set(l.x, l.y, 0);
  const pole = new THREE.Mesh(poleGeo, poleMat); pole.position.z = 2.25;
  const body = new THREE.Mesh(lightBodyGeo, lightBodyMat); body.position.z = 5.0;
  g.add(pole, body);
  ['red', 'yellow', 'green'].forEach((k, i) => {
    const b = new THREE.Mesh(lightBulbGeo, l.state === k ? lightLit[k] : lightDim);
    b.position.set(-0.19, 0, 5.3 - i * 0.3); g.add(b);
  });
  lightsGroup.add(g);
}

// ---------------------------------------------------------------- LiDAR point cloud
const MAX_PTS = 30000;
const ptsGeo = new THREE.BufferGeometry();
const ptsPos = new Float32Array(MAX_PTS * 3), ptsCol = new Float32Array(MAX_PTS * 3);
ptsGeo.setAttribute('position', new THREE.BufferAttribute(ptsPos, 3).setUsage(THREE.DynamicDrawUsage));
ptsGeo.setAttribute('color', new THREE.BufferAttribute(ptsCol, 3).setUsage(THREE.DynamicDrawUsage));
ptsGeo.setDrawRange(0, 0);
const pointCloud = new THREE.Points(ptsGeo, new THREE.PointsMaterial({
  size: 2.2, sizeAttenuation: false, vertexColors: true, transparent: true, opacity: 0.55, depthWrite: false,
}));
pointCloud.frustumCulled = false;
scene.add(pointCloud);
let showPoints = true;
function setPoints(flat) {   // flat: Float32Array of finite x, y, z from cleanMessage
  const n = Math.min(Math.floor(flat.length / 3), MAX_PTS);
  for (let i = 0; i < n; i++) {
    const z = flat[i * 3 + 2];
    const t = clamp(z / 2.2, 0, 1);
    ptsPos[i * 3] = flat[i * 3]; ptsPos[i * 3 + 1] = flat[i * 3 + 1]; ptsPos[i * 3 + 2] = z;
    ptsCol[i * 3] = 0.28 + 0.5 * t; ptsCol[i * 3 + 1] = 0.36 + 0.5 * t; ptsCol[i * 3 + 2] = 0.5 + 0.45 * t;
  }
  ptsGeo.setDrawRange(0, n);
  ptsGeo.attributes.position.needsUpdate = true; ptsGeo.attributes.color.needsUpdate = true;
}

// ---------------------------------------------------------------- world state
const world = {
  recv: 0, odom: 0, odomAtMsg: 0, egoSpeed: 0, steer: 0, yawRate: 0, shownSpeed: 0,
  path: [], msgTimes: [], hz: 0, hasData: false,
  speedOk: true, speedBadSince: 0,                                   // false while the sender's ego.speed is unusable (HUD shows "--")
  badTimes: [], badTotal: 0, badKinds: {}, frameErrors: 0, ingestErrors: 0, lastFrameError: '',
};
const objs = new Map();
const CLASS_SWITCH_FRAMES = 5;
const MAX_OBJECTS = 400;   // live objects, including ones fading out; a feed that invents new ids every message cannot grow this
let ego = null;
const EGO_NAT = { l: 4.7, w: 1.95, h: 1.45 };   // the Kenney sedan, the ego when the go-kart model is missing
const EGO_MIN = { l: 2.5, w: 1.2 };             // a feed's ego.length / width below these is not a car (sedan fallback only)

// ---------------------------------------------------------------- how a drawn object follows the feed
// <viewer-filter>
// The feed is 10 Hz and from one message to the next an object's box moves a little even when the thing is fixed to the ground (a few cm
// nearly always, now and then half a metre when a long wall's centre shifts). Chasing the message with a first-order lag (12 /s) passed
// most of that on, and trailed every object by v/12 metres: a tree seen from a car at 20 m/s was drawn 1.7 m ahead of its message.
// Now an object keeps an OFFSET (ox, oy) from where its message says it is. The message position is extrapolated with the object's
// velocity and the ego motion, so the offset only holds what a new message moved the object by, and it decays at FOLLOW.kMove, or at the
// slower FOLLOW.kFix when the message says the object is fixed to the ground. A moving object is no longer trailing (measured delay 0-5 ms
// against 75-80 ms before, so the lower kMove still follows faster than the old filter).
const FOLLOW = {
  kMove: 8,                               // position: rate (1/s) at which the offset to the message decays, moving object (the old filter: 12)
  kFix: 3,                                // ... an object fixed to the ground (smoothed |v| below vEnter, see noteMessage)
  dbFix: 0.04,                            // ... a fixed object ignores an offset smaller than this (m)
  catchUp: 1.0,                           // the rate grows with the offset beyond the deadband: x (1 + (offset / catchUp)^2), so a real move is not trailed for long
  vEnter: 0.3, vLeave: 0.6,               // smoothed over-ground speed (m/s) below which an object counts as fixed, above which it moves again
  vEnterStatic: 1.5, vLeaveStatic: 2.5,   // the same for a class that cannot move (a "tree" with a noisy velocity is still a tree)
  vAlpha: 0.5,                            // per message: smoothing of the speed test and of the velocity used to extrapolate
  yawFix: 2, yawDb: 0.08,                 // heading of a fixed object of a static class: rate (1/s), deadband (rad); others follow at yawMove
  sizeFix: 1.5, sizeDb: 0.06,             // size: rate (1/s), deadband (share of the size); others follow at sizeMove
  yawMove: 7, sizeMove: 3.5,
  handoffAge: 0.15, handoffReach: 0.3, handoffRate: 14,   // a missing object next to a live one fades out this fast (fade-out otherwise 4 /s)
};
const STATIC_CLASSES = new Set(['tree', 'bush', 'pole', 'wall', 'building', 'fence', 'barrier', 'bin', 'bench', 'planter', 'sign', 'bollard', 'cone']);

// where the object's last message puts it at time `now`: its velocity (over ground, ego axes) minus the ego motion, which has a
// speed and, when the feed gives it, a yaw rate (a ground-fixed point moves by (-v + w y, -w x) in the ego frame)
const extrapolate = (o, now) => {
  const dtm = clamp(now - o.recvT, 0, 0.3);
  return [o.tx + (o.uvx - o.egoV + o.yr * o.ty) * dtm, o.ty + (o.uvy - o.yr * o.tx) * dtm];
};

// A message for the object arrived (its tx..vy, recvT, egoV and yr are already the new ones). `before` is where the previous message
// put it at this moment (extrapolate() before the update), or null for a new object. The drawn box does not move: the difference
// goes into the offset.
function noteMessage(o, before, now) {
  const sp = Math.hypot(o.vx, o.vy), st = STATIC_CLASSES.has(o.cls);
  const enter = st ? FOLLOW.vEnterStatic : FOLLOW.vEnter, leave = st ? FOLLOW.vLeaveStatic : FOLLOW.vLeave;
  if (before === null) { o.sp = sp; o.fix = sp < enter; o.uvx = o.vx; o.uvy = o.vy; o.ox = 0; o.oy = 0; }
  else {
    o.sp += FOLLOW.vAlpha * (sp - o.sp);
    if (o.fix ? o.sp > leave : o.sp < enter) o.fix = !o.fix;
    o.uvx += FOLLOW.vAlpha * (o.vx - o.uvx); o.uvy += FOLLOW.vAlpha * (o.vy - o.uvy);
  }
  if (o.fix) { o.uvx = 0; o.uvy = 0; }     // fixed to the ground: whatever velocity the message carries is noise
  if (before !== null) {
    const [nx, ny] = extrapolate(o, now);
    o.ox = (fin(o.ox) ? o.ox : 0) + before[0] - nx; o.oy = (fin(o.oy) ? o.oy : 0) + before[1] - ny;
  }
}

function followPosition(o, now, dt) {
  const [ex, ey] = extrapolate(o, now);
  if (!fin(ex) || !fin(ey)) return;            // not expected after cleanMessage; the box stays where it is
  let ox = fin(o.ox) ? o.ox : 0, oy = fin(o.oy) ? o.oy : 0;
  const db = o.fix ? FOLLOW.dbFix : 0, mag = Math.hypot(ox, oy);
  if (mag > db) {                               // the part beyond the deadband decays; inside it nothing moves
    const rate = (o.fix ? FOLLOW.kFix : FOLLOW.kMove) * (1 + ((mag - db) / FOLLOW.catchUp) ** 2);
    const k = (db + (mag - db) * Math.exp(-rate * dt)) / mag;
    ox *= k; oy *= k;
  }
  o.ox = ox; o.oy = oy; o.x = ex + ox; o.y = ey + oy;
}

// heading and size: a fixed object of a static class changes slowly and ignores small changes; everything else as before
function followShape(o, dt) {
  const calm = o.fix && STATIC_CLASSES.has(o.cls);
  if (calm && fin(o.yaw) && fin(o.tyaw)) {
    const d = wrapAng(o.tyaw - o.yaw);
    if (Math.abs(d) > FOLLOW.yawDb) o.yaw += (d - Math.sign(d) * FOLLOW.yawDb) * (1 - Math.exp(-FOLLOW.yawFix * dt));
  } else o.yaw = dampAng(o.yaw, o.tyaw, FOLLOW.yawMove, dt);
  for (const [a, b] of [['l', 'tl'], ['w', 'tw'], ['h', 'th']]) {
    if (calm && fin(o[a]) && fin(o[b])) {
      const e = o[b] - o[a], db = FOLLOW.sizeDb * Math.max(o[a], 0.2);
      if (Math.abs(e) > db) o[a] += (e - Math.sign(e) * db) * (1 - Math.exp(-FOLLOW.sizeFix * dt));
    } else o[a] = damp(o[a], o[b], FOLLOW.sizeMove, dt);
  }
}

// Presence and fade of one object. An object that is missing from the feed and has a live one next to it that APPEARED when it vanished
// (its id was replaced by another id for the same thing) fades out quickly instead of standing beside its successor for 0.6 s. A neighbour that
// was already there does not count: an object that only misses a message or two next to an old neighbour keeps the 0.35 s hold. Returns `present`.
function fadeStep(o, now, dt, all) {
  let present = now - o.lastSeen < 0.35, rate = 4;
  if (now - o.lastSeen > FOLLOW.handoffAge) {
    const reach = Math.max(o.l, o.w);
    for (const q of all) {
      if (q !== o && now - q.lastSeen < FOLLOW.handoffAge && !(q.born < o.lastSeen - 0.05) && Math.hypot(q.x - o.x, q.y - o.y) < FOLLOW.handoffReach * (reach + Math.max(q.l, q.w)) + 0.3) {
        present = false; rate = FOLLOW.handoffRate; break;
      }
    }
  }
  o.a = clamp(o.a + (present ? dt * 5 : -dt * rate), 0, 1);
  return present;
}
// </viewer-filter>

// ---------------------------------------------------------------- structures: one building or wall = one shape
// <viewer-structures>
// The feed's "structures" list (see docs) sends each building or facade as ONE polygon in the ego frame of its message: a closed ring (a
// footprint) or an open polyline (a wall seen from one side), with a height. Everything between the markers is plain arithmetic on flat
// number arrays (no three.js), so a Node test can cut it out of the file, like the viewer filter above. It uses FOLLOW, fin and clamp.
//
// How a drawn structure follows the feed: its vertices (tp, a frame of its own message) keep an OFFSET each (off), exactly like an object
// keeps (ox, oy): the drawn vertex is tp + off, the offset decays beyond a dead band of FOLLOW.dbFix, so the few centimetres
// by which a fixed wall's vertices wander from message to message are not drawn. A building is fixed to the ground, so a change of its shape is
// a better view of the same thing, never motion: it is followed more calmly than an object (kFollow, catchUp below): a wall that grows by
// 10 m takes about 0.4 s to be complete, a 0.5 m correction about 0.5 s, and nothing trails. Between messages the whole shape is moved with the ego motion
// (a fixed object seen from a car that drives a circle arc of yaw rate w and speed v: see egoMotion), which is done by the scene node.
// When a message arrives the previous drawn shape is moved into the new frame and every NEW vertex starts on the nearest point of that old
// outline (projectOnChain), so a vertex that was added, removed or re-ordered does not make the shape jump: the wall grows from its old end,
// a ring that gets one more corner keeps its outline.
//
// Algorithms: the top face of a ring is triangulated by ear clipping (G. H. Meisters, "Polygons have ears", 1975; as described by
// D. Eberly, "Triangulation by Ear Clipping", Geometric Tools, 2002, https://www.geometrictools.com/Documentation/TriangulationByEarClipping.pdf),
// written here from that description for flat arrays of at most 64 vertices; the strip around a polyline uses the standard mitred offset
// (the two offset lines of neighbouring segments meet at hw * (n0 + n1) / (1 + n0 . n1), cut off at STRUCT.mitre half-thicknesses).
const STRUCT = {
  kFollow: 6, catchUp: 6,   // offset decay (1/s), growing with the offset beyond the dead band as x (1 + (offset / catchUp)^2); the objects use FOLLOW.kFix and catchUp 1
  hold: 0.35,               // s a structure missing from the feed stays fully drawn: two lost messages at 10 Hz leave a 0.30 s gap (the same hold as the objects)
  fadeIn: 0.35, fadeOut: 0.5,   // s from 0 to 1, and from 1 to 0 once the feed has stopped sending it
  dedupe: 0.005,            // m: consecutive vertices closer than this are one vertex (the feed rounds to 0.01 m; a zero-length segment has no direction)
  minArea: 0.05,            // m2: a "ring" with less area than this is not a footprint
  mitre: 3,                 // longest mitre in half-thicknesses: a very sharp corner is cut off instead of growing a spike
  retri: 0.5, retriDrift: 1.5,   // m: a ring is triangulated again when a vertex moved by more than retri in one message, or the moves added up to retriDrift
  extrapMax: 0.3,           // s: the ego motion is extrapolated for at most this long after the message (as for the lanes and objects)
  near: 160,                // m: a structure whose nearest point is farther than this is not drawn (the fog, 45..150 m, has long made it the background)
  maxLive: 128,             // structures alive at once, including the fading ones; the feed itself carries at most 64
  maxVerts: 64,
};
const BOTTOM_SHADE = 0.6;  // brightness of the foot of a wall relative to its top: a soft vertical gradient, no per-face noise

// scratch shared by everything below: a message is handled in one go, and no function here calls another one that uses the same slot
const SCR = { old: new Float64Array(STRUCT.maxVerts * 2), nw: new Float64Array(STRUCT.maxVerts * 2), q: new Float64Array(2), ring: new Int32Array(STRUCT.maxVerts * 2), mv: new Float64Array(3),
  ld: new Float64Array(STRUCT.maxVerts * 2), lo: new Float64Array(STRUCT.maxVerts * 4), lmv: new Float64Array(3) };   // ld, lo, lmv: the lead search (structureLead)

const ringArea = (a, n) => {            // signed shoelace area of the flat polygon a[0..2n): positive when counter-clockwise (x forward, y left, seen from above)
  let s = 0;
  for (let i = 0; i < n; i++) { const j = i + 1 === n ? 0 : i + 1; s += a[2 * i] * a[2 * j + 1] - a[2 * j] * a[2 * i + 1]; }
  return s / 2;
};

/**
 * Where a point fixed to the ground goes in the ego frame when the ego has driven `dt` seconds at speed v and yaw rate w (left positive) on a
 * circle arc: p' = R(th) p + (tx, ty), written to out = [th, tx, ty]. Exact for a constant v and w (the first-order version the objects use is
 * off by about v * w * dt^2 * 1.5, 5 cm at 10 m/s, 0.35 rad/s and 0.1 s, which a long wall shows as a step at every message).
 */
function egoMotion(v, w, dt, out) {
  const th = w * dt;
  out[0] = -th;
  if (Math.abs(th) < 1e-6) { out[1] = -v * dt; out[2] = v * w * dt * dt / 2; }
  else { out[1] = -(v / w) * Math.sin(th); out[2] = (v / w) * (1 - Math.cos(th)); }
}

/**
 * [[x, y], ...] (from cleanMessage) -> flat vertices in out (>= 2 * maxVerts numbers). Returns the vertex count, or 0 when the shape is
 * unusable (fewer than 2 distinct vertices, a ring with fewer than 3 or with no area). Consecutive duplicates are merged; a closing vertex that
 * repeats the first one is dropped; a ring is turned counter-clockwise (the feed promises that, but a wrong winding would draw it inside out).
 */
function prepareVerts(pts, closed, out) {
  const d2 = STRUCT.dedupe * STRUCT.dedupe;
  let n = 0;
  for (let i = 0; i < pts.length && n < STRUCT.maxVerts; i++) {
    const p = pts[i], x = p && p[0], y = p && p[1];
    if (!fin(x) || !fin(y)) return 0;
    if (n && (x - out[2 * n - 2]) ** 2 + (y - out[2 * n - 1]) ** 2 < d2) continue;
    out[2 * n] = x; out[2 * n + 1] = y; n++;
  }
  if (closed) {
    while (n > 1 && (out[2 * n - 2] - out[0]) ** 2 + (out[2 * n - 1] - out[1]) ** 2 < d2) n--;
    if (n < 3) return 0;
    const area = ringArea(out, n);
    if (!(Math.abs(area) >= STRUCT.minArea)) return 0;
    if (area < 0) for (let i = 0, j = n - 1; i < j; i++, j--) {
      const x = out[2 * i], y = out[2 * i + 1]; out[2 * i] = out[2 * j]; out[2 * i + 1] = out[2 * j + 1]; out[2 * j] = x; out[2 * j + 1] = y;
    }
    return n;
  }
  return n >= 2 ? n : 0;
}

/** Nearest point of the chain a[0..n) (closed: with the segment from the last vertex back to the first) to (px, py): written to q, returns the distance. */
function projectOnChain(a, n, closed, px, py, q) {
  const segs = closed ? n : n - 1;
  let best = Infinity;
  if (segs < 1) { q[0] = a[0]; q[1] = a[1]; return Math.hypot(px - a[0], py - a[1]); }
  for (let i = 0; i < segs; i++) {
    const j = i + 1 === n ? 0 : i + 1;
    const ax = a[2 * i], ay = a[2 * i + 1], dx = a[2 * j] - ax, dy = a[2 * j + 1] - ay, l2 = dx * dx + dy * dy;
    let u = l2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0;
    u = u < 0 ? 0 : u > 1 ? 1 : u;
    const cx = ax + dx * u, cy = ay + dy * u, d2 = (px - cx) * (px - cx) + (py - cy) * (py - cy);
    if (d2 < best) { best = d2; q[0] = cx; q[1] = cy; }
  }
  return Math.sqrt(best);
}

/**
 * The outline polygon (counter-clockwise, flat, in out) of what is drawn, and its vertex count m. A ring is its own outline (m = n). An open
 * polyline becomes a strip of thickness t centred on it, with mitred joins (the two offset lines of the neighbouring segments meet, so there
 * is no gap or notch at a corner): the right-hand side forward (slots 0..n-1), then the left-hand side backward (slots n..2n-1), m = 2n.
 */
function outlineOf(a, n, closed, t, out) {
  if (closed) { for (let i = 0; i < 2 * n; i++) out[i] = a[i]; return n; }
  const hw = t / 2, m = 2 * n, lim = hw * STRUCT.mitre;
  let pdx = 0, pdy = 0;                          // unit direction of the segment before this vertex
  for (let i = 0; i < n; i++) {
    let ndx = 0, ndy = 0, has = false;           // ... and of the one after it
    if (i + 1 < n) {
      const dx = a[2 * i + 2] - a[2 * i], dy = a[2 * i + 3] - a[2 * i + 1], l = Math.hypot(dx, dy);
      if (l > 0) { ndx = dx / l; ndy = dy / l; has = true; }
    }
    let vx, vy;                                  // offset to the left of the polyline at this vertex
    if (i === 0) { if (!has) { ndx = 1; ndy = 0; } vx = -ndy * hw; vy = ndx * hw; }
    else if (!has) { vx = -pdy * hw; vy = pdx * hw; }
    else {
      const n0x = -pdy, n0y = pdx, n1x = -ndy, n1y = ndx, s = 1 + n0x * n1x + n0y * n1y;   // mitre = hw * (n0 + n1) / (1 + n0 . n1)
      if (s < 1e-6) { vx = n0x * hw; vy = n0y * hw; }                                          // a U-turn: no mitre, the square end
      else {
        vx = (n0x + n1x) * hw / s; vy = (n0y + n1y) * hw / s;
        const l = Math.hypot(vx, vy);
        if (l > lim) { vx *= lim / l; vy *= lim / l; }
      }
    }
    out[2 * i] = a[2 * i] - vx; out[2 * i + 1] = a[2 * i + 1] - vy;                              // right
    const k = 2 * (m - 1 - i);
    out[k] = a[2 * i] + vx; out[k + 1] = a[2 * i + 1] + vy;                                       // left
    if (has) { pdx = ndx; pdy = ndy; }
  }
  return m;
}

/**
 * Ear clipping of a simple counter-clockwise polygon o[0..2n) (works for concave rings). Writes triangle corner indices to idx and returns
 * how many (a multiple of 3, at most 3 * (n - 2)). A polygon that is not simple (crossing itself) still terminates: a lap without an ear
 * clips the current corner anyway, so some triangles may be missing, but nothing loops and nothing throws.
 */
function triangulateRing(o, n, idx) {
  if (n < 3) return 0;
  const nx = SCR.ring.subarray(0, n), pv = SCR.ring.subarray(n, 2 * n);
  for (let i = 0; i < n; i++) { nx[i] = i + 1 === n ? 0 : i + 1; pv[i] = i === 0 ? n - 1 : i - 1; }
  const cross = (a, b, c) => (o[2 * b] - o[2 * a]) * (o[2 * c + 1] - o[2 * a + 1]) - (o[2 * b + 1] - o[2 * a + 1]) * (o[2 * c] - o[2 * a]);
  const isEar = (a, b, c) => {
    if (cross(a, b, c) <= 1e-12) return false;                     // reflex or flat corner
    for (let p = nx[c]; p !== a; p = nx[p]) {
      const px = o[2 * p], py = o[2 * p + 1];
      if ((px === o[2 * a] && py === o[2 * a + 1]) || (px === o[2 * b] && py === o[2 * b + 1]) || (px === o[2 * c] && py === o[2 * c + 1])) continue;
      if (cross(a, b, p) >= -1e-12 && cross(b, c, p) >= -1e-12 && cross(c, a, p) >= -1e-12) return false;
    }
    return true;
  };
  let count = 0, remaining = n, cur = 0, lap = 0;
  while (remaining > 3) {
    const a = pv[cur], c = nx[cur];
    const ear = isEar(a, cur, c);
    if (ear || lap >= remaining) {
      if (ear || cross(a, cur, c) > 1e-12) { idx[count++] = a; idx[count++] = cur; idx[count++] = c; }
      nx[a] = c; pv[c] = a; remaining--; cur = c; lap = 0;
    } else { cur = c; lap++; }
  }
  const a = pv[cur], c = nx[cur];
  if (cross(a, cur, c) > 1e-12) { idx[count++] = a; idx[count++] = cur; idx[count++] = c; }
  return count;
}

/**
 * Triangle indices of the prism over the outline o (m vertices; for an open polyline n is the polyline's vertex count, m = 2n; for a ring
 * m = n): the top face first (ring: ear clipping, strip: two triangles per segment), then two triangles per side. Vertex layout is
 * fillPrism's: top vertices 0..m-1, then four per side edge. Returns { index: Uint16Array, topCount }.
 */
function buildPrismIndex(o, m, closed, n) {
  const top = new Uint16Array(closed ? 3 * Math.max(m - 2, 0) : 6 * Math.max(n - 1, 0));
  let topCount = 0;
  if (closed) topCount = triangulateRing(o, m, top);
  else for (let i = 0; i + 1 < n; i++) {
    const r0 = i, r1 = i + 1, l1 = m - 2 - i, l0 = m - 1 - i;          // right and left vertex at both ends of segment i
    top[topCount++] = r0; top[topCount++] = r1; top[topCount++] = l1;
    top[topCount++] = r0; top[topCount++] = l1; top[topCount++] = l0;
  }
  const index = new Uint16Array(topCount + 6 * m);
  index.set(top.subarray(0, topCount), 0);
  for (let e = 0, k = topCount; e < m; e++) {
    const b = m + 4 * e;                                                 // A_top, B_top, B_bottom, A_bottom of edge A -> B
    index[k++] = b + 3; index[k++] = b + 2; index[k++] = b + 1;
    index[k++] = b + 3; index[k++] = b + 1; index[k++] = b;
  }
  return { index, topCount };
}

/** Positions and normals (Float32Array, 5 * m vertices) of the prism of height h over the counter-clockwise outline o: flat tops, flat sides. */
function fillPrism(o, m, h, pos, nrm) {
  for (let i = 0; i < m; i++) {
    const k = i * 3;
    pos[k] = o[2 * i]; pos[k + 1] = o[2 * i + 1]; pos[k + 2] = h;
    nrm[k] = 0; nrm[k + 1] = 0; nrm[k + 2] = 1;
  }
  for (let e = 0; e < m; e++) {
    const j = e + 1 === m ? 0 : e + 1;
    const ax = o[2 * e], ay = o[2 * e + 1], bx = o[2 * j], by = o[2 * j + 1], dx = bx - ax, dy = by - ay, l = Math.hypot(dx, dy);
    const nx = l > 1e-9 ? dy / l : 0, ny = l > 1e-9 ? -dx / l : 0;     // outward: to the right of the direction of travel of a counter-clockwise polygon
    let k = (m + 4 * e) * 3;
    pos[k] = ax; pos[k + 1] = ay; pos[k + 2] = h;       // A_top
    pos[k + 3] = bx; pos[k + 4] = by; pos[k + 5] = h;   // B_top
    pos[k + 6] = bx; pos[k + 7] = by; pos[k + 8] = 0;   // B_bottom
    pos[k + 9] = ax; pos[k + 10] = ay; pos[k + 11] = 0; // A_bottom
    for (let v = 0; v < 4; v++, k += 3) { nrm[k] = nx; nrm[k + 1] = ny; nrm[k + 2] = 0; }
  }
}

/** Vertex brightness (Float32Array, 3 per vertex) for fillPrism's layout: 1 on the top and the top of a side, BOTTOM_SHADE at the foot. */
function prismShade(m) {
  const col = new Float32Array(5 * m * 3).fill(1);
  for (let e = 0; e < m; e++) for (let v = 2; v < 4; v++) { const k = (m + 4 * e + v) * 3; col[k] = col[k + 1] = col[k + 2] = BOTTOM_SHADE; }
  return col;
}

/** A new, empty structure state (all buffers allocated once, at their cap). */
function newStructure(id, now) {
  return {
    id, n: 0, closed: false, h: 1, th: 1, t: 0.4, tt: 0.4,
    tp: new Float64Array(STRUCT.maxVerts * 2), off: new Float64Array(STRUCT.maxVerts * 2),   // target vertices (frame of the last message) and offsets
    drift: 0, rebuild: true, dirty: true, minD: 0,
    a: 0, born: now, lastSeen: now, recvT: now, egoV: 0, yr: 0, gfx: null,
    targetWarn: 0, w1: 0, w2: 0, tinted: false,   // collision warning: the level it is the lead of (0..2) and the smoothed amber / red weights
  };
}

/**
 * One structure of a message (it = { id, h, pts, closed, t } from cleanMessage) arrived at `now`, with the ego's speed and yaw rate of
 * that message. Moves the previous drawn shape into the new frame, takes the new vertices as the target, and gives each new vertex the offset
 * that keeps the drawn shape where it was. Returns false (and changes nothing) when the shape is unusable.
 */
function noteStructure(s, it, now, egoV, yr) {
  const nw = SCR.nw, old = SCR.old, q = SCR.q;
  const n = prepareVerts(it.pts, it.closed, nw);
  if (!n) return false;
  const fresh = s.n === 0, on = s.n, oldClosed = s.closed;
  if (!fresh) {
    const mv = SCR.mv;
    egoMotion(s.egoV, s.yr, clamp(now - s.recvT, 0, STRUCT.extrapMax), mv);
    const c = Math.cos(mv[0]), sn = Math.sin(mv[0]);
    for (let i = 0; i < on; i++) {
      const x = s.tp[2 * i] + s.off[2 * i], y = s.tp[2 * i + 1] + s.off[2 * i + 1];
      old[2 * i] = fin(x) ? c * x - sn * y + mv[1] : 0; old[2 * i + 1] = fin(y) ? sn * x + c * y + mv[2] : 0;
    }
  }
  let maxOff = 0;
  for (let i = 0; i < n; i++) {
    const x = nw[2 * i], y = nw[2 * i + 1];
    s.tp[2 * i] = x; s.tp[2 * i + 1] = y;
    if (fresh) { s.off[2 * i] = 0; s.off[2 * i + 1] = 0; continue; }
    projectOnChain(old, on, oldClosed, x, y, q);
    s.off[2 * i] = q[0] - x; s.off[2 * i + 1] = q[1] - y;
    const mag = Math.hypot(s.off[2 * i], s.off[2 * i + 1]);
    if (mag > maxOff) maxOff = mag;
  }
  s.drift = fresh ? 0 : s.drift + maxOff;
  if (fresh || n !== on || it.closed !== oldClosed || (it.closed && (maxOff > STRUCT.retri || s.drift > STRUCT.retriDrift))) { s.rebuild = true; s.drift = 0; }
  s.n = n; s.closed = it.closed; s.th = it.h; s.tt = it.t;
  if (fresh) { s.h = it.h; s.t = it.t; }
  projectOnChain(nw, n, it.closed, 0, 0, q);
  s.minD = Math.hypot(q[0], q[1]);                   // how far the nearest point of the shape is from the ego (message frame)
  s.recvT = now; s.lastSeen = now; s.egoV = egoV; s.yr = yr;
  s.dirty = true;
  return true;
}

/**
 * Every frame: decay the offsets (dead band FOLLOW.dbFix, the rate of a fixed object) and let the height and thickness follow their targets
 * (rate FOLLOW.sizeFix, dead band FOLLOW.sizeDb of the size). Returns true when a drawn vertex or size changed, so the geometry needs a refill.
 */
function followStructure(s, dt) {
  let changed = false;
  const off = s.off, db = FOLLOW.dbFix, n2 = s.n * 2;
  for (let i = 0; i < n2; i += 2) {
    let ox = off[i], oy = off[i + 1];
    if (!fin(ox) || !fin(oy)) { off[i] = off[i + 1] = 0; changed = true; continue; }       // not expected; heals instead of staying for ever
    const mag = Math.hypot(ox, oy);
    if (mag > db) {
      const rate = STRUCT.kFollow * (1 + ((mag - db) / STRUCT.catchUp) ** 2), k = (db + (mag - db) * Math.exp(-rate * dt)) / mag;
      off[i] = ox * k; off[i + 1] = oy * k; changed = true;
    }
  }
  const kk = 1 - Math.exp(-FOLLOW.sizeFix * dt);
  const h = followSize(s.h, s.th, kk), t = followSize(s.t, s.tt, kk);
  if (h !== s.h || t !== s.t) { s.h = h; s.t = t; changed = true; }
  return changed;
}
// a size follows its target at FOLLOW.sizeFix and ignores a difference below FOLLOW.sizeDb of itself (kk = 1 - exp(-rate * dt)); non-finite -> the target
const followSize = (a, b, kk) => {
  if (!fin(a)) return fin(b) ? b : 1;
  const e = b - a, d = FOLLOW.sizeDb * Math.max(a, 0.2);
  return Math.abs(e) > d ? a + (e - Math.sign(e) * d) * kk : a;
};

/** Presence and fade of one structure: fully drawn while the feed keeps sending it (and for STRUCT.hold after), then out in STRUCT.fadeOut. Returns `present`. */
function fadeStructure(s, now, dt) {
  const present = now - s.lastSeen < STRUCT.hold;
  s.a = clamp(s.a + (present ? dt / STRUCT.fadeIn : -dt / STRUCT.fadeOut), 0, 1);
  return present;
}

/**
 * The first point of the polygon o[0..2m) (the outline of a structure, in the ego frame of NOW, any winding) that lies in the corridor of
 * half-width c around the planned path, at x >= 0: the structure's place in the lead search (a wall in the way counts as much as a car).
 * Only the BOUNDARY is tested, which is enough: the ego is not inside a building, so a path that runs into one crosses its boundary first.
 * The corridor is |y - pathY(x)| <= c with pathY exactly as the lead search of the objects reads it (the polyline `path`, its first piece
 * extended backwards, its last y held), so a wall that is a box and the same wall as a structure see the same corridor. Each outline edge is
 * clipped against each path piece: inside a piece both lines are straight, so d(x) = y_edge(x) - pathY(x) is linear and |d| <= c is an interval
 * of x. Nothing is allocated. out[0] goes in as the largest x that still matters (Infinity: any; points farther than it are ignored, which
 * also prunes the search) and comes out as the x found; out[1] is its y. Returns whether a nearer point was found.
 */
function corridorEntry(o, m, path, c, out) {
  const np = path.length;
  let found = false;
  for (let e = 0; e < m; e++) {
    const j = e + 1 === m ? 0 : e + 1;
    let xa = o[2 * e], ya = o[2 * e + 1], xb = o[2 * j], yb = o[2 * j + 1];
    if (xa > xb) { let t = xa; xa = xb; xb = t; t = ya; ya = yb; yb = t; }
    if (xb < 0 || xa >= out[0]) continue;                          // behind the ego, or not nearer than what is known
    const vertical = xb - xa < 1e-9, sl = vertical ? 0 : (yb - ya) / (xb - xa);
    for (let k = np < 2 ? 0 : 1; k <= (np < 2 ? 0 : np); k++) {    // the path pieces; for np >= 2 piece k runs from path[k-1] to path[k], k = np is the held tail
      let plo = -Infinity, phi = Infinity, px0 = 0, py0 = 0, ps = 0;
      if (np < 2) py0 = np ? path[0][1] : 0;
      else if (k === np) { px0 = plo = path[np - 1][0]; py0 = path[np - 1][1]; }
      else {
        px0 = path[k - 1][0]; py0 = path[k - 1][1]; phi = path[k][0];
        if (k > 1) plo = px0;
        if (phi > px0) ps = (path[k][1] - py0) / (phi - px0); else py0 = path[k][1];   // a duplicate x: pathYAt returns the later y
      }
      let lo = xa > plo ? xa : plo, hi = xb < phi ? xb : phi;
      if (lo < 0) lo = 0;
      if (hi > out[0]) hi = out[0];
      if (lo > hi) continue;
      const dLo = ya + sl * (lo - xa) - (py0 + ps * (lo - px0));     // edge minus path at lo
      if (vertical) {                                                 // the edge is a stretch of y at x = xa: does the corridor at xa reach into it?
        const yl = ya < yb ? ya : yb, yh = ya < yb ? yb : ya, py = py0 + ps * (lo - px0);
        if (yh < py - c || yl > py + c) continue;
        if (lo < out[0]) { out[0] = lo; out[1] = py < yl ? yl : py > yh ? yh : py; found = true; }
        continue;
      }
      const dsl = sl - ps;
      let x;
      if (Math.abs(dsl) < 1e-12) { if (Math.abs(dLo) > c) continue; x = lo; }
      else {
        let x1 = lo + (-c - dLo) / dsl, x2 = lo + (c - dLo) / dsl;
        if (x1 > x2) { const t = x1; x1 = x2; x2 = t; }
        if (x1 < lo) x1 = lo;
        if (x1 > x2 || x1 > hi) continue;
        x = x1;
      }
      if (x < out[0]) { out[0] = x; out[1] = ya + sl * (x - xa); found = true; }
    }
  }
  return found;
}

/**
 * The lead search for one structure at `now`: its drawn outline (the damped vertices, the thickness of a wall as a strip, a ring as it is)
 * moved by the ego motion since its message, exactly as the scene node draws it, then corridorEntry. Same contract as corridorEntry for out.
 */
function structureLead(s, now, path, c, out) {
  const n = s.n, d = SCR.ld, o = SCR.lo, mv = SCR.lmv;
  for (let i = 0; i < 2 * n; i++) d[i] = s.tp[i] + s.off[i];
  const m = outlineOf(d, n, s.closed, s.t, o);
  egoMotion(s.egoV, s.yr, clamp(now - s.recvT, 0, STRUCT.extrapMax), mv);
  const cs = Math.cos(mv[0]), sn = Math.sin(mv[0]);
  for (let i = 0; i < m; i++) {
    const x = o[2 * i], y = o[2 * i + 1];
    o[2 * i] = cs * x - sn * y + mv[1]; o[2 * i + 1] = sn * x + cs * y + mv[2];
  }
  return corridorEntry(o, m, path, c, out);
}
// </viewer-structures>

// What each structure looks like: a calm, slightly translucent dark-grey body that is a little darker at its foot, and a thin lighter line
// along its top edge. One mesh per structure (two groups: the top face, drawn from both sides so a face that flips for a moment while a
// shape changes is never a hole, and the sides, front faces only so the far wall does not show through the near one), one line, three
// materials. The geometry is built again only when the number of vertices (or ring / polyline) changes or a ring needs a new triangulation
// (see noteStructure); otherwise only the position buffer is refilled, and only when something moved.
const STRUCT_BODY = 0x7a8493, STRUCT_GLOW = 0x161a21, STRUCT_EDGE = 0xc3ccda;   // the glow keeps a face turned away from both lights from going black
const STRUCT_OPACITY = { top: 0.9, side: 0.82, edge: 0.7 };
const structuresGroup = new THREE.Group();
scene.add(structuresGroup);
const structs = new Map();         // id -> structure state (see newStructure)
const structList = [];             // the same objects in an array, so the per-frame loop allocates nothing
const OUTLINE = new Float64Array(STRUCT.maxVerts * 4), DRAWN = new Float64Array(STRUCT.maxVerts * 2);   // scratch: an outline has up to 2 * 64 vertices

function bodyMaterial(side) {
  return new THREE.MeshStandardMaterial({
    color: STRUCT_BODY, emissive: STRUCT_GLOW, roughness: 0.9, metalness: 0, vertexColors: true, transparent: true, opacity: 0, side,
    polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1,   // the top edge line is drawn on the edge of the faces: the faces give way a little
  });
}
function makeStructureGfx() {
  const group = new THREE.Group();
  const matTop = bodyMaterial(THREE.DoubleSide), matSide = bodyMaterial(THREE.FrontSide);
  const lineMat = new THREE.LineBasicMaterial({ color: STRUCT_EDGE, transparent: true, opacity: 0, depthWrite: false });
  const mesh = new THREE.Mesh(new THREE.BufferGeometry(), [matTop, matSide]);
  const edge = new THREE.LineLoop(new THREE.BufferGeometry(), lineMat);
  mesh.frustumCulled = false; edge.frustumCulled = false;         // the geometry moves inside its node and is at most 64 x 640 vertices in all
  group.add(mesh, edge);
  group.visible = false;
  structuresGroup.add(group);
  return { group, mesh, edge, matTop, matSide, lineMat, m: 0, pos: null, nrm: null, warn: 0 };
}
function disposeStructureGfx(g) {
  g.mesh.geometry.dispose(); g.edge.geometry.dispose();
  g.matTop.dispose(); g.matSide.dispose(); g.lineMat.dispose();
  g.group.removeFromParent();
}

// New index buffer, attribute buffers and groups for the shape the structure has now (its target outline decides the triangulation).
function rebuildStructureGeometry(s, g) {
  const m = outlineOf(s.tp, s.n, s.closed, s.tt, OUTLINE);
  const { index, topCount } = buildPrismIndex(OUTLINE, m, s.closed, s.n);
  g.mesh.geometry.dispose(); g.edge.geometry.dispose();
  const geo = new THREE.BufferGeometry();
  g.pos = new Float32Array(5 * m * 3); g.nrm = new Float32Array(5 * m * 3); g.m = m;
  const pos = new THREE.BufferAttribute(g.pos, 3).setUsage(THREE.DynamicDrawUsage);
  geo.setAttribute('position', pos);
  geo.setAttribute('normal', new THREE.BufferAttribute(g.nrm, 3).setUsage(THREE.DynamicDrawUsage));
  geo.setAttribute('color', new THREE.BufferAttribute(prismShade(m), 3));
  geo.setIndex(new THREE.BufferAttribute(index, 1));
  geo.addGroup(0, topCount, 0); geo.addGroup(topCount, index.length - topCount, 1);
  const line = new THREE.BufferGeometry();
  line.setAttribute('position', pos);          // the first m vertices are the top outline: the edge line reads them from the same buffer
  line.setDrawRange(0, m);
  g.mesh.geometry = geo; g.edge.geometry = line;
  s.rebuild = false;
}
// Refill the position buffer from the drawn vertices (target + offset); builds the geometry first when it is missing or stale.
function refreshStructure(s) {
  if (!s.gfx) s.gfx = makeStructureGfx();
  const g = s.gfx;
  if (s.rebuild || !g.pos) rebuildStructureGeometry(s, g);
  const n2 = s.n * 2;
  for (let i = 0; i < n2; i++) DRAWN[i] = s.tp[i] + s.off[i];
  const m = outlineOf(DRAWN, s.n, s.closed, s.t, OUTLINE);
  fillPrism(OUTLINE, m, s.h, g.pos, g.nrm);
  g.mesh.geometry.attributes.position.needsUpdate = true; g.mesh.geometry.attributes.normal.needsUpdate = true;
}
function removeStructure(i) {
  const s = structList[i];
  if (s.gfx) disposeStructureGfx(s.gfx);
  structs.delete(s.id);
  const last = structList.pop();
  if (last !== s) structList[i] = last;
}

// One message's structures (cleaned by cleanMessage). A structure that is not in the message is not touched: it stops being "seen" and fades.
function ingestStructures(list, now) {
  for (let i = 0; i < list.length; i++) {
    const it = list[i];
    let s = structs.get(it.id);
    const isNew = !s;
    if (isNew) {
      if (structList.length >= STRUCT.maxLive) { noteBad({ total: 1, kinds: { structure_too_many: 1 } }, now); continue; }
      s = newStructure(it.id, now);
    }
    if (!noteStructure(s, it, now, world.egoSpeed, world.yawRate)) { noteBad({ total: 1, kinds: { structure_degenerate: 1 } }, now); continue; }
    if (isNew) { structs.set(it.id, s); structList.push(s); }
  }
}

function updateStructures(dt, now) {
  for (let i = structList.length - 1; i >= 0; i--) {
    const s = structList[i];
    const present = fadeStructure(s, now, dt);
    if (!present && s.a <= 0) { removeStructure(i); continue; }
    if (followStructure(s, dt) || s.dirty) { refreshStructure(s); s.dirty = false; }
    const g = s.gfx, dtm = clamp(now - s.recvT, 0, STRUCT.extrapMax), k = s.a * s.a * (3 - 2 * s.a);
    tintStructure(s, dt);
    egoMotion(s.egoV, s.yr, dtm, SCR.mv);     // the ego motion since the message: the whole shape turns and moves back, like a fixed object
    g.group.rotation.z = SCR.mv[0]; g.group.position.set(SCR.mv[1], SCR.mv[2], 0);
    g.matTop.opacity = STRUCT_OPACITY.top * k; g.matSide.opacity = STRUCT_OPACITY.side * k; g.lineMat.opacity = Math.min(1, STRUCT_OPACITY.edge * (1 + 0.3 * g.warn) * k);
    g.group.visible = k > 0.003 && s.minD < STRUCT.near;
  }
}
// A structure that throws is a bug, not input (cleanMessage has checked the feed): all of them are dropped so it cannot throw every frame, and it is counted.
let structuresErrors = 0;
function structuresFailed(where, err, now) {
  while (structList.length) removeStructure(structList.length - 1);
  noteBad({ total: 1, kinds: { [`structure_${where}`]: 1 } }, now);
  if (++structuresErrors <= 3) console.warn(`structures: ${where} failed, structures dropped`, err);
}
// What the tests look at (window.__viz.structures): the live structures with their drawn (damped) vertices
const structuresDebug = {
  get count() { return structList.length; },
  get ids() { return structList.map((s) => s.id); },
  get(id) {
    const s = structs.get(id);
    if (!s) return null;
    const v = []; for (let i = 0; i < s.n; i++) v.push([s.tp[2 * i] + s.off[2 * i], s.tp[2 * i + 1] + s.off[2 * i + 1]]);
    return { id: s.id, n: s.n, closed: s.closed, h: s.h, t: s.t, a: s.a, visible: s.gfx ? s.gfx.group.visible : false, minD: s.minD, drawn: v,
      warn: { level: s.targetWarn, amber: s.w1, red: s.w2, tint: s.gfx ? [s.gfx.matSide.color.r / BODY_C.r, s.gfx.matSide.color.g / BODY_C.g, s.gfx.matSide.color.b / BODY_C.b] : null },
      node: s.gfx ? { x: s.gfx.group.position.x, y: s.gfx.group.position.y, rot: s.gfx.group.rotation.z, opacity: s.gfx.matSide.opacity, vertices: s.gfx.pos ? s.gfx.pos.length / 3 : 0 } : null };
  },
  get group() { return structuresGroup; },
};

// Remember what the checks dropped, and say so once per kind in the console (not 10 times a second).
const warnedKinds = new Set();
function noteBad(bad, now) {
  if (!bad || !bad.total) return;
  world.badTimes.push(now);
  if (world.badTimes.length > 500) world.badTimes.splice(0, world.badTimes.length - 500);   // trimmed per frame too; this covers a hidden tab
  world.badTotal += bad.total;
  for (const [kind, n] of Object.entries(bad.kinds)) {
    world.badKinds[kind] = (world.badKinds[kind] || 0) + n;
    if (!warnedKinds.has(kind)) {
      warnedKinds.add(kind);
      console.warn(`feed: dropped bad data (${kind}); further drops of this kind are only counted in __viz.world.badKinds`);
    }
  }
}

// One WebSocket text message. Bare NaN / Infinity are not JSON; they are repaired so one bad value cannot blank the frame.
function onFeedText(text) {
  const now = performance.now() / 1000;
  if (typeof text !== 'string') { noteBad({ total: 1, kinds: { message_not_text: 1 } }, now); return; }
  let parsed;
  try { parsed = parseFeed(text); }
  catch (err) { noteBad({ total: 1, kinds: { message_not_json: 1 } }, now); return; }
  if (parsed.repaired) noteBad({ total: 1, kinds: { nonfinite_literal: 1 } }, now);
  ingest(parsed.value);
}

function ingest(raw) {
  const now = performance.now() / 1000;
  const { msg, bad } = cleanMessage(raw, { maxPoints: MAX_PTS });
  noteBad(bad, now);
  if (!msg) return;                 // not a JSON object: nothing to draw, and it does not count as data
  world.hasData = true;
  world.recv = now;
  world.msgTimes.push(now);
  if (world.msgTimes.length > 500) world.msgTimes.splice(0, world.msgTimes.length - 500);
  // An unusable speed: the HUD shows "--", but the scene keeps the last good speed for a second (lanes, the odometer and the
  // time-to-collision tint need some number) and then assumes 0.
  if (msg.ego.speed === null) {
    if (world.speedOk) world.speedBadSince = now;
    world.speedOk = false;
    if (now - world.speedBadSince > 1) world.egoSpeed = 0;
  } else { world.speedOk = true; world.egoSpeed = msg.ego.speed; }
  world.steer = msg.ego.steer;
  world.yawRate = msg.ego.yaw_rate ?? 0;     // optional: without it a turning car makes fixed objects slide sideways between messages
  world.odomAtMsg = world.odom;
  if (ego && !ego.drawn) {
    // Sedan fallback only: the feed's ego.length / width size the drawn sedan and the lead gap. A size too small for a car (the sim sends the 1.65 x 1.3 m
    // go-kart) is not a car: a length under EGO_MIN.l drops the width with it, a width under EGO_MIN.w is dropped alone, and the sedan keeps its natural
    // size. With the go-kart drawn, ego.l / ego.w are the kart's own and the feed's are ignored.
    const { length: fl, width: fw } = msg.ego;
    const notCar = fl != null && fl < EGO_MIN.l;
    if (fl != null) ego.l = notCar ? EGO_NAT.l : fl;
    if (fw != null) ego.w = notCar || fw < EGO_MIN.w ? EGO_NAT.w : fw;
  }

  for (const m of msg.objects) {
    const cls = normCls(m.cls), nom = NOMINAL[cls];
    let o = objs.get(m.id);
    const before = o ? extrapolate(o, now) : null;     // where the previous message put it right now (noteMessage)
    if (!o && objs.size >= MAX_OBJECTS) { noteBad({ total: 1, kinds: { object_too_many: 1 } }, now); continue; }
    if (!o) {
      const inst = makeInstance(cls);
      objectsGroup.add(inst.holder);
      o = { id: m.id, cls, inst, x: m.x, y: m.y, yaw: m.yaw ?? 0, l: m.l ?? nom[0], w: m.w ?? nom[1], h: m.h ?? nom[2],
        cand: cls, candN: 0, a: 0, born: now, warn: 0, tint: new THREE.Color(1, 1, 1), emi: new THREE.Color(0, 0, 0) };
      objs.set(m.id, o);
    }
    o.tx = m.x; o.ty = m.y; o.tyaw = m.yaw ?? o.tyaw ?? 0;
    o.tl = m.l ?? nom[0]; o.tw = m.w ?? nom[1]; o.th = m.h ?? nom[2];
    o.vx = m.vx ?? 0; o.vy = m.vy ?? 0;
    o.recvT = now; o.lastSeen = now; o.egoV = world.egoSpeed; o.yr = world.yawRate;
    noteMessage(o, before, now);
    // class hysteresis: only switch after several consistent frames
    if (cls === o.cls) { o.candN = 0; o.cand = cls; }
    else if (cls === o.cand) { if (++o.candN >= CLASS_SWITCH_FRAMES) { swapClass(o, cls); } }
    else { o.cand = cls; o.candN = 1; }
  }

  // structures: one polygon per building or wall, in every message (see the viewer-structures block)
  try { ingestStructures(msg.structures, now); }
  catch (err) { structuresFailed('ingest', err, now); }     // not expected after cleanMessage; the rest of the message is still drawn

  // lanes
  const strips = [];
  let laneBudget = 60000;           // total resampled points per message, whatever the input
  for (const { type, pts } of msg.lanes) {
    if (laneBudget <= 0) break;
    if (type === 'dashed') {
      const dense = resample(pts, 0.5, Math.min(4000, laneBudget));
      laneBudget -= dense.length;
      let cur = [];
      for (const p of dense) {
        const on = (((p[0] + world.odomAtMsg) % 9) + 9) % 9 < 3;
        if (on) cur.push(p); else if (cur.length) { strips.push(cur); cur = []; }
      }
      if (cur.length) strips.push(cur);
    } else {
      const line = resample(pts, 1, Math.min(4000, laneBudget));
      laneBudget -= line.length;
      strips.push(line);
    }
  }
  laneMesh.geometry.dispose();
  laneMesh.geometry = ribbon(strips, 0.13, (x, y) => [0.85, 0.9, 1, 0.55 * fadeAt(x, y)], 0.02);

  // planned path
  let path = msg.path;
  if (path.length) path = [[path[0][0] - 8, path[0][1]], ...path];
  world.path = path;
  pathMesh.geometry.dispose();
  pathMesh.geometry = ribbon([resample(path, 1)], ego?.drawn ? ego.drawn.w : 1.7,   // at least as wide as the kart (1.3 m)
    (x, y) => [0.2, 0.5, 1, 0.5 * fadeAt(x, y)], 0.03);

  lightsGroup.clear();
  msg.lights.forEach(addLight);

  if (msg.points && showPoints) setPoints(msg.points);
  else if (!msg.points) ptsGeo.setDrawRange(0, 0);

  try {
    if (msg.ground) applyGround(msg.ground, now);
    placeGround(now);
  } catch (err) {   // not expected after cleanMessage; the layer goes away, the rest of the message is already drawn
    hideGround();
    noteBad({ total: 1, kinds: { ground_apply: 1 } }, now);
    if (++groundLayer.errors <= 3) console.warn('ground grid could not be applied', err);
  }
}

function swapClass(o, cls) {
  const inst = makeInstance(cls);
  objectsGroup.add(inst.holder);
  disposeInstance(o.inst);
  o.inst = inst; o.cls = cls; o.candN = 0;
}

function pathYAt(x) {
  const p = world.path;
  if (!p.length) return 0;
  for (let i = 1; i < p.length; i++) {
    if (p[i][0] >= x) {
      const [x0, y0] = p[i - 1], [x1, y1] = p[i];
      return x1 === x0 ? y1 : y0 + ((x - x0) / (x1 - x0)) * (y1 - y0);
    }
  }
  return p[p.length - 1][1];
}

// ---------------------------------------------------------------- per-frame update
const WARN = {
  0: { tint: [1, 1, 1], emi: [0, 0, 0], line: 0x8b93a3 },
  1: { tint: [1, 0.8, 0.45], emi: [0.22, 0.13, 0], line: 0xffb020 },
  2: { tint: [1, 0.5, 0.45], emi: [0.3, 0.03, 0.02], line: 0xff3b30 },
};
const REACH = new Float64Array(2);   // crownReach's result: x of the nearest crown edge, crown height
const LEAD_HALF_WIDTH = 1.0;   // m: half the width of the path corridor in which a thing ahead is the lead (objects and structures)
const leadEl = $('lead');
const tmpV = new THREE.Vector3();
let leadId = null;

// Collision warning: a structure in the planned path is the lead like any object (WARN, the corridor and the time to collision are the objects' own, see
// updateObjects). Its tint is smoothed like theirs (1 - exp(-8 dt)), as an amber and a red weight so that nothing is allocated: the body colour is the
// base times the tint, the glow gets the emissive, the top line goes to the warning line colour. Only touched while a weight is not 0.
const BODY_C = new THREE.Color(STRUCT_BODY), GLOW_C = new THREE.Color(STRUCT_GLOW), EDGE_C = new THREE.Color(STRUCT_EDGE);
const LINE_AMBER = new THREE.Color(WARN[1].line), LINE_RED = new THREE.Color(WARN[2].line);
function tintStructure(s, dt) {
  const kk = 1 - Math.exp(-8 * dt), lv = s.targetWarn;
  s.w1 += ((lv === 1 ? 1 : 0) - s.w1) * kk; s.w2 += ((lv === 2 ? 1 : 0) - s.w2) * kk;
  const on = s.w1 > 0.002 || s.w2 > 0.002;
  if (!on && !s.tinted) return;
  if (!on) s.w1 = s.w2 = 0;
  s.tinted = on;
  const g = s.gfx, a = WARN[1], b = WARN[2], w1 = s.w1, w2 = s.w2;
  const tr = 1 + w1 * (a.tint[0] - 1) + w2 * (b.tint[0] - 1), tg = 1 + w1 * (a.tint[1] - 1) + w2 * (b.tint[1] - 1), tb = 1 + w1 * (a.tint[2] - 1) + w2 * (b.tint[2] - 1);
  const er = w1 * a.emi[0] + w2 * b.emi[0], eg = w1 * a.emi[1] + w2 * b.emi[1], eb = w1 * a.emi[2] + w2 * b.emi[2];
  g.matTop.color.setRGB(BODY_C.r * tr, BODY_C.g * tg, BODY_C.b * tb); g.matTop.emissive.setRGB(GLOW_C.r + er, GLOW_C.g + eg, GLOW_C.b + eb);   // (no array of the two: this runs per frame)
  g.matSide.color.copy(g.matTop.color); g.matSide.emissive.copy(g.matTop.emissive);
  g.lineMat.color.copy(EDGE_C).lerp(LINE_AMBER, w1).lerp(LINE_RED, w2);
  g.warn = Math.min(1, w1 + w2);                    // the top line is a little stronger while warning (objects: 0.45 -> 0.9)
}

// Lead search over the structures (see structureLead / corridorEntry in the viewer-structures block): the nearest crossing of the path
// corridor that is nearer than the object lead found so far. Result: the structure (or null), LEADS.gap (m, the same convention as an
// object's: the nearest x minus half the ego length) and the point (x, y) where the corridor meets it, for the label.
const LEADS = { gap: Infinity, x: 0, y: 0, q: new Float64Array(2) };
function leadStructure(now, egoL, gapSoFar) {
  const q = LEADS.q;
  q[0] = gapSoFar + egoL / 2;
  let best = null;
  for (let i = 0; i < structList.length; i++) {
    const s = structList[i];
    if (!(now - s.lastSeen < STRUCT.hold) || !s.n || s.minD >= STRUCT.near) continue;      // gone from the feed, or too far to be drawn
    if (structureLead(s, now, world.path, LEAD_HALF_WIDTH, q)) best = s;
  }
  if (best) { LEADS.gap = q[0] - egoL / 2; LEADS.x = q[0]; LEADS.y = q[1]; }
  return best;
}
function updateObjects(dt, now) {
  const egoL = ego?.l ?? 4.7;
  let lead = null, leadGap = Infinity, leadH = 0;
  for (const o of objs.values()) {
    followPosition(o, now, dt);   // a 10 Hz feed: a stiffer follow turns every small step of the feed into a visible twitch
    followShape(o, dt);
    const present = fadeStep(o, now, dt, objs.values());
    if (!present && o.a <= 0) { disposeInstance(o.inst); objs.delete(o.id); continue; }

    const s = o.a * o.a * (3 - 2 * o.a);
    const { holder, model, foot } = o.inst;
    holder.position.set(o.x, o.y, 0);
    holder.rotation.z = o.yaw;
    const u = o.inst.uniform;   // people/bicycles keep their proportions and scale uniformly
    if (o.inst.crowns) drawCrowns(o.inst.crowns, o, s, dt);   // trees and bushes: crowns of a bounded size, not the box
    else if (u) { const k = (u === 'h' ? o.h : o.l) * s; model.scale.set(k, k, k); }
    else model.scale.set(o.l * s, o.w * s, o.h * s);
    if (foot) foot.scale.set(o.l * 1.06 * s, o.w * 1.06 * s, 1);

    // lead object: the nearest thing ahead inside the planned-path corridor. Any class can be the lead on purpose (a parked car, a
    // wall or a bench in the way matters as much as a car), so there is no class filter. The extents follow the heading
    // (axis-aligned half extents of the yawed box), so a wall across the road (yaw 90 deg) counts by its width on the road,
    // not by its thin side; at yaw 0 they are l/2 and w/2 as before. A tree or bush is judged by the crowns that are drawn (crownReach), and its
    // label sits on the crown's height: the box of a foliage cluster is wider than its crowns, and there is no plate to show where it ends.
    if (present && o.inst.crowns) {
      if (o.inst.crowns.st.n && crownReach(o.inst.crowns.st, o.x, o.y, o.yaw, pathYAt, LEAD_HALF_WIDTH, REACH)) {
        const gap = REACH[0] - egoL / 2;
        if (gap < leadGap) { lead = o; leadGap = gap; leadH = REACH[1]; }
      }
      continue;
    }
    const cy = Math.abs(Math.cos(o.yaw)), sy = Math.abs(Math.sin(o.yaw));
    const hx = (cy * o.l + sy * o.w) / 2, hy = (sy * o.l + cy * o.w) / 2;
    const gap = o.x - hx - egoL / 2;
    if (present && o.x > 0 && Math.abs(o.y - pathYAt(o.x)) < LEAD_HALF_WIDTH + hy && gap < leadGap) { lead = o; leadGap = gap; leadH = o.h; }
  }

  // structures (a building or a wall that is ONE shape, not a box): the same search, the nearest crossing of the corridor, a fixed thing (vx = 0).
  // Only one thing is the lead: a structure nearer than the object lead takes over.
  let leadS = null;
  if (structList.length) {
    try { leadS = leadStructure(now, egoL, leadGap); }
    catch (err) { structuresFailed('lead', err, now); }     // a bug, not input: the structures are dropped, the objects go on
    if (leadS) { lead = null; leadGap = LEADS.gap; }
  }

  // warning level from time-to-collision on the lead (object or structure)
  for (const o of objs.values()) o.targetWarn = 0;
  for (let i = 0; i < structList.length; i++) structList[i].targetWarn = 0;
  let level = 0;
  if (lead || leadS) {
    const closing = world.egoSpeed - (lead ? lead.vx : 0);
    const ttc = closing > 0.5 ? leadGap / closing : Infinity;
    level = ttc < 1.8 || leadGap < 3 ? 2 : ttc < 3.5 ? 1 : 0;
    if (lead) lead.targetWarn = level; else leadS.targetWarn = level;
  }
  for (const o of objs.values()) {
    const w = WARN[o.targetWarn || 0];
    o.tint.lerp(new THREE.Color(...w.tint), 1 - Math.exp(-8 * dt));
    o.emi.lerp(new THREE.Color(...w.emi), 1 - Math.exp(-8 * dt));
    o.inst.mats.forEach((m) => { if (m.color) m.color.copy(m.userData.base).multiply(o.tint); if (m.emissive) m.emissive.copy(o.emi); });
    if (o.inst.lineMat) { o.inst.lineMat.color.setHex(w.line); o.inst.lineMat.opacity = o.targetWarn ? 0.9 : 0.45; }
  }

  if (lead && lead.a > 0.5) {
    tmpV.set(lead.x, lead.y, leadH + 0.4).project(camera);
    leadEl.style.display = tmpV.z < 1 ? 'block' : 'none';
    leadEl.style.left = `${(tmpV.x * 0.5 + 0.5) * view.clientWidth}px`;
    leadEl.style.top = `${(-tmpV.y * 0.5 + 0.5) * view.clientHeight}px`;
    leadEl.textContent = `${Math.max(0, leadGap).toFixed(0)} m`;
    leadEl.className = level === 2 ? 'red' : level === 1 ? 'amber' : '';
  } else if (leadS && leadS.a > 0.5) {
    tmpV.set(LEADS.x, LEADS.y, leadS.h + 0.4).project(camera);
    leadEl.style.display = tmpV.z < 1 ? 'block' : 'none';
    leadEl.style.left = `${(tmpV.x * 0.5 + 0.5) * view.clientWidth}px`;
    leadEl.style.top = `${(-tmpV.y * 0.5 + 0.5) * view.clientHeight}px`;
    leadEl.textContent = `${Math.max(0, leadGap).toFixed(0)} m`;
    leadEl.className = level === 2 ? 'red' : level === 1 ? 'amber' : '';
  } else leadEl.style.display = 'none';
}

// ---------------------------------------------------------------- camera
function makeControls() {
  const c = new OrbitControls(camera, canvas);
  c.enablePan = false; c.enableDamping = true; c.dampingFactor = 0.08;
  c.minDistance = 3; c.maxDistance = 90;   // (6 when the ego was a 4.7 m car; the 1.65 m go-kart can be looked at from closer)
  c.minPolarAngle = 0.05; c.maxPolarAngle = Math.PI / 2 - 0.04;
  return c;
}
let controls = makeControls();
// Set for the 1.65 m go-kart at the origin (they were 19 / 34 / 55 / 12 m away, looking 9 / 12 / 14 / 6 m ahead, for a 4.7 m car): each one keeps the whole kart
// in the lower part of the picture and the road ahead above it.
const VIEWS = [
  { name: 'chase', dist: 12, pitch: 0.4, look: 4.5 },
  { name: 'wide', dist: 22, pitch: 0.62, look: 8 },
  { name: 'top', dist: 32, pitch: 1.5, look: 10 },
  { name: 'close', dist: 8, pitch: 0.3, look: 2.5 },   // a longer look-ahead moves the kart DOWN the picture: 3 put its rear at 96% of the height (under the hint line)
];
let viewIdx = 0, lookX = VIEWS[0].look, lookY = 0;
function setView(i) {
  viewIdx = i % VIEWS.length;
  const v = VIEWS[viewIdx];
  lookX = v.look;
  const target = new THREE.Vector3(lookX, lookY, 0.8);
  controls.target.copy(target);
  camera.position.set(target.x - v.dist * Math.cos(v.pitch), target.y, target.z + v.dist * Math.sin(v.pitch));
  controls.update();
}
function followCamera(dt) {
  const ly = damp(lookY, clamp(pathYAt(20) * 0.7, -6, 6), 3, dt);
  const nt = new THREE.Vector3(lookX, ly, 0.8);
  const delta = nt.clone().sub(controls.target);
  camera.position.add(delta);
  controls.target.copy(nt);
  lookY = ly;
  controls.update();
  // last line of defence: a NaN in the camera never repairs itself (everything is derived from the previous frame)
  const p = camera.position, t = controls.target;
  if (![p.x, p.y, p.z, t.x, t.y, t.z, lookY].every(fin)) {
    lookY = 0; world.frameErrors++; world.lastFrameError = 'camera was not finite; view reset';
    setView(viewIdx);
    // OrbitControls keeps a private drag/zoom accumulator; if that holds NaN, resetting position and target is not enough
    if (![camera.position.x, camera.position.y, camera.position.z].every(fin)) {
      controls.dispose(); controls = makeControls(); window.__viz && (window.__viz.controls = controls);
      lookY = 0; setView(viewIdx);
    }
  }
}

// ---------------------------------------------------------------- HUD / status
let mph = false;
const statusEl = $('status');
function setStatus(text, cls) { statusEl.textContent = text; statusEl.className = cls || ''; }
let wsState = 'sim';
function updateStatus(now) {
  world.msgTimes = world.msgTimes.filter((t) => now - t < 1);
  world.badTimes = world.badTimes.filter((t) => now - t < 1);
  world.hz = world.msgTimes.length;
  const stale = world.hasData && now - world.recv > 1;
  const flag = world.badTimes.length ? 'DATA ERRORS · ' : '';   // the feed sent something the viewer had to drop; first, so a narrow pill never cuts it off
  if (!world.hasData) setStatus(`${flag}${WS_URL ? `WAITING ${WS_URL}` : 'STARTING'}`, 'bad');
  else if (stale) setStatus(`${flag}NO DATA`, 'bad');
  else if (WS_URL && wsState === 'open') setStatus(`${flag}LIVE · ${world.hz} Hz`, 'live');
  else if (!WS_URL) setStatus(`${flag}SIM · ${world.hz} Hz`, '');
  else setStatus(`${flag}RECONNECTING`, 'bad');
}

addEventListener('keydown', (e) => {
  const k = e.key.toLowerCase();
  if (k === 'v') setView(viewIdx + 1);
  else if (k === 'p') { showPoints = !showPoints; pointCloud.visible = showPoints; }
  else if (k === 'g') { groundLayer.enabled = !groundLayer.enabled; groundLayer.mesh.visible = groundLayer.active && groundLayer.enabled; }
  else if (k === 'b') setVideoShown(!videoShown);
  else if (k === ',') nudgeVideoLag(-VIDEO_LAG_STEP);
  else if (k === '.') nudgeVideoLag(VIDEO_LAG_STEP);
  else if (k === 'u') { mph = !mph; $('unit').textContent = mph ? 'MPH' : 'KM/H'; }
});
canvas.addEventListener('dblclick', () => setView(0));

function resize() {
  const w = Math.max(1, view.clientWidth), h = Math.max(1, view.clientHeight);   // the 3D view is the page, or its right half beside the video
  renderer.setSize(w, h, false);
  camera.aspect = w / h; camera.updateProjectionMatrix();
}
addEventListener('resize', resize);

// ---------------------------------------------------------------- side-by-side camera video (optional)
// ?video=http://host:port/path.jpg : a URL that returns the CURRENT camera picture (204 = none right now). The page asks for it about
// every 100 ms (one request at a time), draws each picture into a canvas the moment it has loaded, and shows it left of the 3D view.
// B hides it; , and . ask the picture source for an earlier or later moment (sent as &lag=seconds, 20 ms per press) to line the picture up
// with the 3D view. Only http(s) addresses are used. The replay tool (bridge/tests/replay_recording.py --video) serves the recording's own
// pictures that way; any other source works too. The canvas keeps the last picture through short gaps (a missed request is not a black
// frame) and goes black only after 1 s without a picture.
const VIDEO_URL = (() => {
  const v = params.get('video');
  if (!v) return null;
  try { const u = new URL(v, location.href); if (u.protocol === 'http:' || u.protocol === 'https:') return u.href; } catch { /* fall through */ }
  console.warn('video: ignored, not an http(s) address');
  return null;
})();
const VIDEO_LAG_DEFAULT = -0.04, VIDEO_LAG_STEP = 0.02;   // the replay's own default (measured), and the size of one , or . press (s)
let videoShown = false, videoTimer = 0, videoSeq = 0, videoFails = 0, videoOk = 0, videoLag = params.get('lag') ? (fin(+params.get('lag')) ? Math.round(clamp(+params.get('lag'), -2, 3) * 100) / 100 : null) : null;
const videoEl = $('vid'), videoNote = $('vidnote'), videoCtx = videoEl.getContext('2d');
const videoText = () => `camera video${videoLag === null ? '' : ` · lag ${videoLag.toFixed(2)} s`} (B: hide, , . = lag)`;
function videoPoll() {
  clearTimeout(videoTimer);
  if (!videoShown) return;
  // a plain image request (not fetch): it needs no CORS permission from the picture server, so the server need not allow other pages to read it.
  // The loaded picture is drawn straight from this Image; setting it as the src of a visible <img> would fetch it a second time (the source sends no-store) and flash black
  const img = new Image(), t0 = performance.now(), kill = setTimeout(() => { img.onload = img.onerror = null; img.src = ''; fail(); }, 3000);
  const next = (ms) => { clearTimeout(kill); videoTimer = setTimeout(videoPoll, ms); };
  const fail = () => {
    if (performance.now() - videoOk > 1000) { videoCtx.clearRect(0, 0, videoEl.width, videoEl.height); videoNote.textContent = 'no camera picture now (none for this moment, or not reachable) (B: hide)'; }
    next(Math.min(2000, 300 * ++videoFails));   // backs off while there is nothing to show
  };
  img.onload = () => {
    videoFails = 0; videoOk = performance.now();
    if (videoEl.width !== img.naturalWidth || videoEl.height !== img.naturalHeight) { videoEl.width = img.naturalWidth; videoEl.height = img.naturalHeight; }
    videoCtx.drawImage(img, 0, 0);
    videoNote.textContent = videoText();
    next(Math.max(0, 100 - (performance.now() - t0)));   // about 10 requests a second whatever the transfer time
  };
  img.onerror = fail;
  img.src = `${VIDEO_URL}${VIDEO_URL.includes('?') ? '&' : '?'}n=${++videoSeq}${videoLag === null ? '' : `&lag=${videoLag.toFixed(3)}`}`;
}
function setVideoShown(on) {
  if (!VIDEO_URL) return;
  videoShown = !!on;
  document.body.classList.toggle('video', videoShown);
  resize();
  videoPoll();
}
function nudgeVideoLag(d) {   // the first press starts from the source's own default, which the page does not know: -0.04 s (replay_recording.py's)
  if (!VIDEO_URL) return;
  videoLag = Math.round(clamp((videoLag === null ? VIDEO_LAG_DEFAULT : videoLag) + d, -2, 3) * 100) / 100;
  videoNote.textContent = videoText();
}
if (VIDEO_URL) setVideoShown(params.get('video_on') !== '0');
else $('help').textContent = $('help').textContent.replace(' · B: video', '');

// ---------------------------------------------------------------- data sources
function connectWS(url) {
  const open = () => {
    const ws = new WebSocket(url);
    ws.onopen = () => { wsState = 'open'; };
    ws.onmessage = (e) => {
      try { onFeedText(e.data); }
      catch (err) {   // not expected after cleanMessage; counted and shown instead of only logged
        noteBad({ total: 1, kinds: { ingest_exception: 1 } }, performance.now() / 1000);
        if (++world.ingestErrors <= 3) console.warn('feed message could not be applied', err);
      }
    };
    ws.onclose = () => { wsState = 'closed'; setTimeout(open, 1000); };
    ws.onerror = () => ws.close();
  };
  open();
}

// ---------------------------------------------------------------- main
async function main() {
  const [, kart] = await Promise.all([loadTemplates(), loadEgoKart()]);
  // ego.l, ego.w, ego.h are what the lead gap is MEASURED with. With the go-kart drawn they ARE its own true size (ego.drawn, the same numbers): the
  // feed's ego.length / width (the bridge always sends 4.7 x 1.95) change neither the picture nor the gap, so the label is measured from the kart's
  // nose. Without the model the sedan is the ego as before: 4.7 x 1.95 x 1.45 stretched to a car-sized ego.length / width of the feed (no ego.drawn).
  if (kart) templates.ego = kart;
  const nat = kart ? kart.userData.natural : null;
  ego = nat ? { l: nat[0], w: nat[1], h: nat[2], drawn: { l: nat[0], w: nat[1], h: nat[2] }, inst: makeInstance('ego') }
    : { l: EGO_NAT.l, w: EGO_NAT.w, h: EGO_NAT.h, drawn: null, inst: makeInstance('car') };
  ego.inst.model.traverse((o) => { if (o.isMesh) o.material.emissive?.setRGB(0.0, 0.0, 0.0); });
  ego.inst.holder.position.set(0, 0, 0);
  placeEgo();
  scene.add(ego.inst.holder);

  resize();
  setView(0);
  if (WS_URL) connectWS(WS_URL);
  else new Sim(ingest, { noise: params.get('noise') !== '0', foliage: params.get('foliage') || 'clean' }).start(10);   // foliage=messy|off: see sim.js

  let last = performance.now() / 1000;
  // three.js stops asking for frames if this callback throws, which would freeze the picture for good.
  // So each frame is caught, counted, and the next one still runs.
  renderer.setAnimationLoop(() => {
    try { frame(); }
    catch (err) {
      world.frameErrors++; world.lastFrameError = String(err && err.message || err);
      if (world.frameErrors <= 3) console.error('frame error (the viewer keeps running)', err);
      setStatus('VIEWER ERROR · see console', 'bad');   // a frame that throws every time would otherwise freeze the picture silently
    }
  });
  function placeEgo() {   // the size the ego is drawn at: ego.l / w / h (the go-kart's own, or the sedan's natural / stretched size)
    ego.inst.model.scale.set(ego.l, ego.w, ego.h);
    ego.inst.foot.scale.set(ego.l * 1.06, ego.w * 1.06, 1);
  }
  function frame() {
    const now = performance.now() / 1000;
    const dt = clamp(now - last, 0.001, 0.1);
    last = now;
    const fresh = world.hasData && now - world.recv < 1;
    const sinceMsg = fresh ? clamp(now - world.recv, 0, 0.3) : 0;
    if (!fin(world.odom)) world.odom = 0;
    if (!fin(world.odomAtMsg)) world.odomAtMsg = 0;
    world.odom += (fresh ? world.egoSpeed : 0) * dt;
    worldGroup.position.x = -world.egoSpeed * sinceMsg;
    placeEgo();

    placeGround(now);                                  // hides the grid 3 s after the last one, whatever the feed does
    updateObjects(dt, now);
    try { updateStructures(dt, now); }
    catch (err) { structuresFailed('frame', err, now); }     // one bad structure must not freeze the camera and the render
    followCamera(dt);
    world.shownSpeed = damp(world.shownSpeed, world.egoSpeed, 8, dt);
    $('speed').textContent = world.speedOk ? Math.round(world.shownSpeed * (mph ? 2.23694 : 3.6)) : '--';
    updateStatus(now);
    renderer.render(scene, camera);
  }
  window.__viz = { objs, world, ego, templates, renderer, structures: structuresDebug, video: () => ({ url: VIDEO_URL, shown: videoShown, fetched: videoSeq, lag: videoLag }), ground: groundDebug, ingest, onFeedText, setView, scene, camera, controls, setLookX: (x) => { lookX = x; } };
  window.__ready = true;
}
main().catch((e) => { console.error(e); setStatus('ERROR: ' + e.message, 'bad'); });
