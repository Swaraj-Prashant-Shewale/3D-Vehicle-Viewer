// viewer_e2e.mjs - end-to-end test of the viewer in a real (headless) Chrome. No npm packages.
//
//   node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON tests/viewer_e2e.mjs [options]
//
// Options: --root <dir>         folder to serve (default: the project root, one level above this file)
//          --port <n>           HTTP port for the static server              (default 38901)
//          --debug-port <n>     Chrome DevTools port                         (default 38902)
//          --ws-port <n>        port of the idle WebSocket the page is pointed at (default 38909)
//          --chrome <path>      browser executable (default: Chrome, else Edge)
//          --shot <file.png>    write a screenshot taken after scenario S2
//          --timeout <sec>      hard limit for the whole run (default 420)
//          --only S8,S12        run only these scenarios (they do not all stand alone: S0..S7 leave state behind)
//
// What it does: serves the folder over HTTP, starts headless Chrome with software WebGL and a throw-away profile,
// opens index.html?ws=ws://127.0.0.1:<ws-port> and drives window.__viz through the DevTools protocol. The WebSocket
// port is answered by a tiny server that completes the handshake and then sends NOTHING (except in S13, where it sends
// a few real frames): the built-in simulator does not start (a ?ws= URL turns it off) and the page sees only what the
// test injects. The handshake is kept on purpose: with a listener the page reaches the LIVE state (wsState 'open'), which
// is the state S1..S14 want to look at (pill "LIVE · n Hz", with or without a leading "DATA ERRORS · "). Without a listener the
// pill would say RECONNECTING all the time. S15 then leaves the LIVE state on purpose (the server refuses upgrades, then
// accepts them again) to check that the DATA ERRORS suffix also shows in the RECONNECTING and NO DATA states.
//
// Scenarios: S0 garbage text, S1 clean message, S2 poison, S3 recovery, S4 NaN/Infinity text, S5 frame throws (loop lives),
// S6 camera NaN, S7 state NaN, S8 bad speed is held for 1 s, S9 object cap, S10 absurd yaw, S11 "VIEWER ERROR" pill,
// S12 NaN inside OrbitControls (real mouse drag), S13 ingest exception on a real WebSocket message, S14 sanitizer limits
// seen through the viewer, S15 DATA ERRORS suffix in RECONNECTING / NO DATA, S16 the experimental ground layer (grid texture,
// colours, ego motion, 3 s expiry, G key, bad grid, real pixels from a screenshot).
// S17 one object of every class (22): created, no fallback warning, instance bounding box = l x w x h on z = 0, no GLB drawn
// transposed, lead gap follows the yaw (a wall across the road), tree -> structure class hysteresis (5 frames).
// S18 the side-by-side camera video (?video=): panel and half-width 3D view, polling, B toggle, no picture, non-http addresses refused.
// S19 the structures layer (one building or wall = one extruded shape): a closed ring and an open polyline become meshes, the pill and the bad
// counters stay clean, they fade out after the feed drops them, a hostile "structures" field is counted and costs no frame, the GPU geometry
// count returns to its baseline after 300 messages with changing ids, and a wall across the path is the lead (label and tint) like the same wall as a box.
// S20 trees and bushes are crowns of a bounded size, not the box: one crown for a box of about one crown, a row (rows, 55 at most) for a long one, instanced
// (2 draw calls an object), no footprint plate under a tree, bush or pole, fade / dead band / disposal / lead and tint as before, 60 trees in view.
// S21 the ego is the go-kart (models/gokart.glb): drawn at its own true size whatever ego.length / width say, plate matching, on the ground, nose to +x,
// lead gap measured from the DRAWN kart's own length (nose 0.827 m), never from the feed's ego.length (the bridge always sends 4.7), the path ribbon as
// wide as the kart, no tint on the ego, the four camera presets frame it with a margin, and with the GLB missing (the test server answers 404) the
// ego is the sedan as before (a feed ego.length / width of a car stretches it; the sim's 1.65 x 1.3 m is not a car and leaves it 4.7 x 1.95), with one console warning.
// S22 the shipped default, end to end: the page WITHOUT &ego=sedan (the go-kart), fed through the real pipeline (a WebSocket frame, then the parse + sanitize
// path of the socket handler): the lead gap label is measured from the kart's nose whatever the message's ego.length says, lanes, path, structures and points
// are drawn, a tree, a pedestrian and a cone are drawn, the ribbon is as wide as the kart, no frame errors and no console errors.
//
// Exit code 0 only if every assertion passes. Only the Chrome process tree started here is killed (by PID).

import http from 'node:http';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import crypto from 'node:crypto';
import zlib from 'node:zlib';
import { spawn, spawnSync } from 'node:child_process';

// ------------------------------------------------------------------------------------------------ options
const argv = process.argv.slice(2);
const opt = (name, dflt) => { const i = argv.indexOf('--' + name); return i >= 0 && i + 1 < argv.length ? argv[i + 1] : dflt; };
const ROOT = path.resolve(opt('root', path.resolve(import.meta.dirname, '..')));
const HTTP_PORT = Number(opt('port', 38901));
const DEBUG_PORT = Number(opt('debug-port', 38902));
const WS_PORT = Number(opt('ws-port', 38909));
const SHOT = opt('shot', null);
const HARD_TIMEOUT_S = Number(opt('timeout', 420));
const ONLY = opt('only', null) ? new Set(opt('only', '').split(',').map((s) => s.trim().toUpperCase())) : null;
const CALL_TIMEOUT_MS = 20000;
// The ego is the go-kart (233k triangles). A software WebGL renderer (swiftshader, used here) draws it at about 6 frames/s against about 11 with the sedan,
// and S16, S19 and S20 count frames and seconds, so S0..S20 load the page with &ego=sedan (the 2k-triangle sedan as the ego, the pre-kart situation) and only S21
// and S22 look at the kart itself (page address without it; S22 has only cheap assertions that do not depend on timing).
const SEDAN_EGO = '&ego=sedan';

function findBrowser() {
  const given = opt('chrome', null);
  if (given) return given;
  const candidates = [
    'C:\\Program Files\\Google\\Chrome\\Application\\chrome.exe',
    'C:\\Program Files (x86)\\Google\\Chrome\\Application\\chrome.exe',
    'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe',
    'C:\\Program Files\\Microsoft\\Edge\\Application\\msedge.exe',
  ];
  return candidates.find((p) => fs.existsSync(p)) || null;
}

// ------------------------------------------------------------------------------------------------ results
let passed = 0, failed = 0, scenario = 'S?';
function check(name, ok, detail = '') {
  if (ok) { passed++; console.log(`PASS ${scenario} ${name}`); }
  else { failed++; console.log(`FAIL ${scenario} ${name}${detail ? ' -- ' + detail : ''}`); }
  return ok;
}
const info = (msg) => console.log(`INFO ${scenario} ${msg}`);
const j = (v) => { try { return JSON.stringify(v); } catch { return String(v); } };

// ------------------------------------------------------------------------------------------------ cleanup
let chromeProc = null, chromePid = null, profileDir = null, httpServer = null, wsServer = null, cdp = null;
const wsSockets = new Set();
let cleaned = false;

function killChrome() {
  if (chromePid == null) return;
  const pid = chromePid;
  chromePid = null;
  try {
    if (process.platform === 'win32') spawnSync('taskkill', ['/PID', String(pid), '/T', '/F'], { stdio: 'ignore', windowsHide: true });
    else process.kill(pid, 'SIGKILL');
  } catch { /* already gone */ }
}

async function cleanup() {
  if (cleaned) return;
  cleaned = true;
  try { cdp && cdp.close(); } catch { /* ignore */ }
  killChrome();
  if (chromeProc && chromeProc.exitCode === null) {
    await new Promise((res) => { chromeProc.once('exit', res); setTimeout(res, 3000); });
  }
  for (const s of wsSockets) { try { s.destroy(); } catch { /* ignore */ } }
  await new Promise((res) => { try { wsServer ? wsServer.close(() => res()) : res(); } catch { res(); } setTimeout(res, 1000); });
  await new Promise((res) => {
    try { httpServer ? (httpServer.closeAllConnections?.(), httpServer.close(() => res())) : res(); } catch { res(); }
    setTimeout(res, 1000);
  });
  if (profileDir) {
    for (let i = 0; i < 10; i++) {
      try { fs.rmSync(profileDir, { recursive: true, force: true, maxRetries: 3, retryDelay: 200 }); break; }
      catch { await new Promise((r) => setTimeout(r, 300)); }
    }
    if (fs.existsSync(profileDir)) console.log(`WARN could not remove the temporary profile ${profileDir}`);
  }
}
process.on('exit', () => { killChrome(); });                    // last resort, synchronous
for (const sig of ['SIGINT', 'SIGTERM', 'SIGBREAK']) {
  process.on(sig, async () => { console.log(`\n${sig}: cleaning up`); await cleanup(); process.exit(130); });
}

// ------------------------------------------------------------------------------------------------ static HTTP server
const MIME = {
  '.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8', '.mjs': 'text/javascript; charset=utf-8',
  '.json': 'application/json; charset=utf-8', '.glb': 'model/gltf-binary', '.gltf': 'model/gltf+json', '.png': 'image/png',
  '.jpg': 'image/jpeg', '.svg': 'image/svg+xml', '.css': 'text/css; charset=utf-8', '.txt': 'text/plain; charset=utf-8',
  '.map': 'application/json', '.ico': 'image/x-icon', '.bin': 'application/octet-stream',
};
const HTTP_BLOCK = new Set();         // paths (e.g. '/models/gokart.glb') the static server answers with 404 for a while (S21: the ego model is missing)
function startHttp() {
  httpServer = http.createServer((req, res) => {
    const deny = (code, msg) => { res.writeHead(code, { 'Content-Type': 'text/plain' }); res.end(msg); };
    let rel;
    try { rel = decodeURIComponent(new URL(req.url, 'http://x').pathname); } catch { return deny(400, 'bad url'); }
    if (rel.includes('\0')) return deny(400, 'bad path');
    if (HTTP_BLOCK.has(rel)) return deny(404, 'not found');
    const full = path.resolve(ROOT, '.' + path.sep + rel.replace(/^[/\\]+/, ''));
    const back = path.relative(ROOT, full);
    if (back.startsWith('..') || path.isAbsolute(back)) return deny(403, 'outside root');
    let target = full;
    try { if (fs.statSync(target).isDirectory()) target = path.join(target, 'index.html'); } catch { /* handled below */ }
    fs.readFile(target, (err, data) => {
      if (err) {
        if (rel === '/favicon.ico') { res.writeHead(204); return res.end(); }   // keeps the console free of a 404 line
        return deny(404, 'not found');
      }
      res.writeHead(200, { 'Content-Type': MIME[path.extname(target).toLowerCase()] || 'application/octet-stream', 'Cache-Control': 'no-store' });
      res.end(data);
    });
  });
  return new Promise((resolve, reject) => {
    httpServer.once('error', reject);
    httpServer.listen(HTTP_PORT, '127.0.0.1', resolve);
  });
}

// Idle WebSocket endpoint: completes the handshake, sends nothing unless a scenario calls wsSend().
let wsRefuse = false;                 // S15: while true every upgrade is cut, so the page sees a closed socket (RECONNECTING)
function wsSend(text) {               // one unmasked text frame to every connected page socket (server -> client)
  const body = Buffer.from(text, 'utf8'), n = body.length;
  const head = n < 126 ? Buffer.from([0x81, n]) : n < 65536 ? Buffer.from([0x81, 126, n >> 8, n & 255])
    : (() => { const b = Buffer.alloc(10); b[0] = 0x81; b[1] = 127; b.writeBigUInt64BE(BigInt(n), 2); return b; })();
  for (const s of wsSockets) s.write(Buffer.concat([head, body]));
  return wsSockets.size;
}
function wsDropAll() { for (const s of wsSockets) s.destroy(); }
function startIdleWs() {
  wsServer = http.createServer((req, res) => { res.writeHead(426); res.end('websocket only'); });
  wsServer.on('upgrade', (req, socket) => {
    const key = req.headers['sec-websocket-key'];
    if (!key || wsRefuse) return socket.destroy();
    const accept = crypto.createHash('sha1').update(key + '258EAFA5-E914-47DA-95CA-C5AB0DC85B11').digest('base64');
    socket.write(`HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: ${accept}\r\n\r\n`);
    wsSockets.add(socket);
    socket.on('close', () => wsSockets.delete(socket));
    socket.on('error', () => {});
    socket.on('data', () => {});
  });
  return new Promise((resolve, reject) => {
    wsServer.once('error', reject);
    wsServer.listen(WS_PORT, '127.0.0.1', resolve);
  });
}

// ------------------------------------------------------------------------------------------------ DevTools protocol
class Hung extends Error {}
class Cdp {
  constructor(url) { this.url = url; this.id = 0; this.pending = new Map(); this.handlers = new Map(); }
  open() {
    return new Promise((resolve, reject) => {
      this.ws = new WebSocket(this.url);
      this.ws.addEventListener('open', () => resolve());
      this.ws.addEventListener('error', () => reject(new Error('DevTools socket error')));
      this.ws.addEventListener('close', () => { for (const [, p] of this.pending) p.reject(new Error('DevTools socket closed')); this.pending.clear(); });
      this.ws.addEventListener('message', (e) => {
        const m = JSON.parse(typeof e.data === 'string' ? e.data : String(e.data));
        if (m.id !== undefined) {
          const p = this.pending.get(m.id);
          if (!p) return;
          this.pending.delete(m.id);
          clearTimeout(p.timer);
          if (m.error) p.reject(new Error(`${p.method}: ${m.error.message}`)); else p.resolve(m.result);
        } else for (const h of this.handlers.get(m.method) || []) h(m.params);
      });
    });
  }
  on(method, fn) { if (!this.handlers.has(method)) this.handlers.set(method, []); this.handlers.get(method).push(fn); }
  send(method, params = {}, timeoutMs = CALL_TIMEOUT_MS) {
    const id = ++this.id;
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => { this.pending.delete(id); reject(new Hung(`${method} did not answer within ${timeoutMs} ms (page hung?)`)); }, timeoutMs);
      this.pending.set(id, { resolve, reject, timer, method });
      this.ws.send(JSON.stringify({ id, method, params }));
    });
  }
  close() { try { this.ws && this.ws.close(); } catch { /* ignore */ } }
}

/** Run an async function body in the page; the body must `return` something JSON-serialisable. */
async function page(body, timeoutMs = CALL_TIMEOUT_MS) {
  const r = await cdp.send('Runtime.evaluate', {
    expression: `(async () => { ${body} })()`, awaitPromise: true, returnByValue: true, userGesture: true,
  }, timeoutMs);
  if (r.exceptionDetails) {
    const d = r.exceptionDetails;
    throw new Error(`page threw: ${(d.exception && (d.exception.description || d.exception.value)) || d.text}`);
  }
  return r.result.value;
}

// ------------------------------------------------------------------------------------------------ console collection
const consoleLog = [];            // { kind, text, scenario }
function argText(a) { return a.value !== undefined ? String(a.value) : (a.description || a.unserializableValue || a.type); }
function wireConsole() {
  cdp.on('Runtime.consoleAPICalled', (p) => {
    if (p.type === 'error' || p.type === 'warning' || p.type === 'assert') consoleLog.push({ kind: `console.${p.type}`, text: p.args.map(argText).join(' '), scenario });
  });
  cdp.on('Runtime.exceptionThrown', (p) => {
    const d = p.exceptionDetails;
    consoleLog.push({ kind: 'exception', text: (d.exception && d.exception.description) || d.text, scenario });
  });
  cdp.on('Log.entryAdded', (p) => {
    const e = p.entry;
    if (e.level === 'error' || e.level === 'warning') consoleLog.push({ kind: `log.${e.level}`, text: `${e.text}${e.url ? ' [' + e.url + ']' : ''}`, scenario });
  });
}
// Messages the product prints on purpose, per scenario
const FRAME_ERROR_RE = /^frame error \(the viewer keeps running\)/;
const INGEST_WARN_RE = /^feed message could not be applied/;
function deliberate(m) {
  if (m.kind === 'console.warning' && /^feed: dropped bad data/.test(m.text) && /^S\d+$/.test(m.scenario)) return 'feed drop warning';
  if (m.kind === 'console.error' && FRAME_ERROR_RE.test(m.text) && ['S5', 'S6', 'S11', 'S12'].includes(m.scenario)) return 'frame error';
  if (m.kind === 'console.warning' && INGEST_WARN_RE.test(m.text) && m.scenario === 'S13') return 'ingest exception warning';
  if (m.kind === 'log.error' && /404.*no-such-picture\.jpg/.test(m.text) && m.scenario === 'S18') return 'missing picture';   // the browser logs a failed image request
  if (m.kind === 'console.warning' && /^video: ignored/.test(m.text) && m.scenario === 'S18') return 'video address refused';
  if (m.kind === 'console.warning' && /^model gokart\.glb failed, the ego car is drawn as the sedan/.test(m.text) && m.scenario === 'S21') return 'go-kart model missing';   // S21 blocks the file on purpose
  if (m.kind === 'log.error' && /404.*gokart\.glb/.test(m.text) && m.scenario === 'S21') return 'missing go-kart model';
  // S15 cuts the page's WebSocket on purpose; Chrome logs every refused reconnect (one per second)
  if (m.kind === 'log.error' && /WebSocket connection to .* failed|ERR_CONNECTION|net::ERR/i.test(m.text) && ['S15', 'console'].includes(m.scenario)) return 'refused reconnect';
  return null;
}
const consoleLines = (re, kind, scen) => consoleLog.filter((m) => m.kind === kind && re.test(m.text) && (!scen || m.scenario === scen)).length;
// Browser/WebGL-software chatter that is not about the viewer
function environmental(m) {
  if (m.kind.startsWith('log.') && /GL Driver Message|GPU stall|swiftshader|software WebGL|WebGL.*(fallback|deprecated)|GroupMarker|ReadPixels/i.test(m.text)) return true;
  if (m.kind === 'console.warning' && /GL Driver Message|GPU stall|swiftshader|software WebGL|ReadPixels/i.test(m.text)) return true;
  return false;
}

// ------------------------------------------------------------------------------------------------ page-side helpers
const HELPERS = `
  window.__t = { frames: 0, renders: 0, errs: [], live: null };
  __viz.scene.onAfterRender = () => { __t.renders++; };            // counts real draw calls of the viewer
  (function loop() {
    __t.frames++;
    if (__t.live) { try { __t.live(); } catch (e) { __t.errs.push(String(e && e.stack || e)); } }
    requestAnimationFrame(loop);
  })();
  __t.waitFrames = (n, minMs = 0) => new Promise((res) => {
    const f0 = __t.frames, t0 = performance.now();
    const tick = () => { if (__t.frames - f0 >= n && performance.now() - t0 >= minMs) res({ frames: __t.frames - f0, ms: performance.now() - t0 }); else requestAnimationFrame(tick); };
    requestAnimationFrame(tick);
  });
  __t.snap = () => {
    const v = __viz, w = v.world, c = v.camera.position, t = v.controls.target, F = Number.isFinite;
    const badFields = [];
    for (const [id, o] of v.objs) for (const k of ['x', 'y', 'yaw', 'l', 'w', 'h', 'a']) if (!F(o[k])) badFields.push(id + '.' + k);
    const pts = v.scene.children.find((o) => o.isPoints);
    return {
      camFinite: [c.x, c.y, c.z, t.x, t.y, t.z].every(F),
      camDist: Math.hypot(c.x - t.x, c.y - t.y, c.z - t.z),
      badFields, ids: [...v.objs.keys()],
      odomFin: F(w.odom), egoSpeedFin: F(w.egoSpeed), shownFin: F(w.shownSpeed), steerFin: F(w.steer),
      speedOk: w.speedOk, hasData: w.hasData, badTotal: w.badTotal, badKinds: Object.assign({}, w.badKinds),
      frameErrors: w.frameErrors, lastFrameError: w.lastFrameError,
      hud: document.getElementById('speed').textContent, pill: document.getElementById('status').textContent,
      frames: __t.frames, renders: __t.renders, errs: __t.errs.slice(), ptsCount: pts ? pts.geometry.drawRange.count : null,
    };
  };
  // lane / path ribbons and the traffic-light group live in one Group (worldGroup): [laneMesh, pathMesh, lightsGroup]
  __t.world3d = () => __viz.scene.children.find((o) => o.type === 'Group' && o.children.length >= 3 && o.children[0].isMesh && o.children[1].isMesh);
  __t.laneVerts = () => __t.world3d().children[0].geometry.getAttribute('position').count;
  __t.until = (fn, ms) => new Promise((res) => {
    const t0 = performance.now();
    const tick = () => { let v = false; try { v = fn(); } catch { /* not yet */ } if (v) res(true); else if (performance.now() - t0 > ms) res(false); else requestAnimationFrame(tick); };
    tick();
  });
  // poll the pill (once per frame) until it matches, or give up after ms; returns { ok, ms, pill }
  __t.pillUntil = (re, ms) => new Promise((res) => {
    const t0 = performance.now();
    const tick = () => {
      const pill = document.getElementById('status').textContent;
      if (re.test(pill)) res({ ok: true, ms: performance.now() - t0, pill });
      else if (performance.now() - t0 > ms) res({ ok: false, ms: performance.now() - t0, pill });
      else requestAnimationFrame(tick);
    };
    tick();
  });
  return true;
`;

// ------------------------------------------------------------------------------------------------ messages
const CLEAN = {
  ego: { speed: 15, steer: 0.05, length: 4.7, width: 1.95 },
  objects: [
    { id: 'c1', cls: 'car', x: 25, y: 0, yaw: 0, l: 4.6, w: 1.9, h: 1.5, vx: 10, vy: 0 },
    { id: 'p1', cls: 'pedestrian', x: 12, y: 4, yaw: 1.5, l: 0, w: 0, h: 0, vx: 0, vy: 0.4 },   // 0 = unknown size, legitimate
  ],
  lanes: [{ type: 'dashed', pts: [[-10, 1.8], [0, 1.8], [40, 1.8], [80, 1.8]] }, { type: 'solid', pts: [[-10, -1.8], [80, -1.8]] }],
  path: [[0, 0], [20, 0.5], [40, 1], [60, 1.5]],
  lights: [],
  points: [1, 2, 0.1, 3, -2, 0.5, 5, 1, 1, -2, 3, 0.2, 8, 0, 2],
};

// Numbers that survive JSON: 1e999 is what JSON.parse turns into Infinity.
const POISON_TEXT = `{
  "ego": { "speed": 1e999, "steer": -1e999, "length": "long", "width": null },
  "objects": [
    { "id": "good1", "cls": "car", "x": 20, "y": 0, "yaw": 0, "l": 4.5, "w": 1.9, "h": 1.5, "vx": 5 },
    { "id": "ped1", "cls": "pedestrian", "x": 10, "y": 3 },
    { "id": "inf-x", "cls": "car", "x": 1e999, "y": 0 },
    { "id": "ninf-x", "cls": "car", "x": -1e999, "y": 0 },
    { "id": "str-xy", "cls": "car", "x": "5", "y": {} },
    { "id": "null-xy", "cls": "car", "x": null, "y": null },
    { "x": 5, "y": 5, "cls": "car" },
    { "id": "good1", "cls": "car", "x": 30, "y": 0 },
    { "id": "badfields", "cls": "truck", "x": 30, "y": 5, "yaw": "a", "l": 1e999, "w": "wide", "h": -3, "vx": 1e999, "vy": [] },
    { "id": "zero-dims", "cls": "car", "x": 15, "y": -4, "l": 0, "w": 0, "h": 0 },
    5, null, "x", []
  ],
  "lanes": [
    [[0, 1], [10, 1e999], [20, 1], [30, 1], [-1e999, 0], [40, 1], [50, 1]],
    "not a lane",
    { "type": "dashed", "pts": [[0, -3], [1e999, 1e999], [60, -3], [70, -3]] }
  ],
  "path": [[0, 0], [1e999, 0], [10, 0.5], ["a", 1], null, [30, 1], [40, 1.5]],
  "lights": [ { "x": 1e999, "y": 0, "state": "red" }, { "x": 20, "y": 5, "state": "green" }, "x" ],
  "points": [1, 2, 3, 1e999, 0, 0, 4, 5, 6, "a", 1, 2]
}`;

// Text with literal NaN / Infinity, as Python's json.dumps writes them
const NONFINITE_TEXT = `{"ego":{"speed":10,"steer":NaN},
 "objects":[
  {"id":"NaN-7","cls":"car","x":20,"y":1,"vx":Infinity,"vy":-Infinity,"l":4,"w":2,"h":1.5},
  {"id":"o2","cls":"truck","x":-15,"y":3,"yaw":NaN},
  {"id":"q\\"NaN\\"-Infinity","cls":"car","x":35,"y":-3}
 ],
 "lanes":[[[0,1],[10,NaN],[20,1],[30,1],[40,1]]],
 "path":[[0,0],[10,Infinity],[20,0],[30,0]],
 "lights":[],
 "points":[1,1,1,NaN,0,0,2,2,2]}`;

const setLive = (expr) => page(`__t.live = ${expr}; return true;`);

// ------------------------------------------------------------------------------------------------ scenarios
async function s0FreshPage() {
  scenario = 'S0';
  const r = await page(`
    const out = { threw: [] };
    const t = (v) => { try { __viz.onFeedText(v); } catch (e) { out.threw.push(String(e)); } };
    t('{'); t('not json');                                   // message_not_json x2
    t(42); t(null); t(undefined); t(new Blob(['{}']));       // message_not_text x4
    t('null'); t('[]'); t('5'); t('"x"');                    // valid JSON, not an object: 'message' x4
    out.kinds = Object.assign({}, __viz.world.badKinds);
    out.total = __viz.world.badTotal;
    out.hasData = __viz.world.hasData;
    out.objs = __viz.objs.size;
    await __t.waitFrames(5);
    out.pill = document.getElementById('status').textContent;
    return out;`);
  check('garbage input does not throw', r.threw.length === 0, j(r.threw));
  check('"{" and "not json" count as message_not_json (2)', r.kinds.message_not_json === 2, j(r.kinds));
  check('42 / null / undefined / Blob count as message_not_text (4)', r.kinds.message_not_text === 4, j(r.kinds));
  check('null / [] / 5 / "x" count as message (4)', r.kinds.message === 4, j(r.kinds));
  check('nothing else was counted (total 10)', r.total === 10, `total=${r.total} ${j(r.kinds)}`);
  check('non-object messages do not make world.hasData true', r.hasData === false);
  check('no objects were created', r.objs === 0);
  check('pill says WAITING and shows DATA ERRORS', /WAITING/.test(r.pill) && /DATA ERRORS/.test(r.pill), r.pill);
  // reset the counters so S1 can assert "0 dropped" for its own message
  await page(`const w = __viz.world; w.badTotal = 0; w.badKinds = {}; w.badTimes.length = 0; return true;`);
}

async function s1Clean() {
  scenario = 'S1';
  await page(`__viz.ingest(${j(CLEAN)}); __t.live = () => __viz.ingest(${j(CLEAN)}); return true;`);
  const w = await page(`return await __t.waitFrames(20, 1500);`);
  const s = await page(`return __t.snap();`);
  check('20 frames passed', w.frames >= 20, j(w));
  check('both objects appear (c1, p1)', s.ids.includes('c1') && s.ids.includes('p1') && s.ids.length === 2, j(s.ids));
  check('HUD speed is "54" (15 m/s)', s.hud === '54', `hud=${s.hud}`);
  check('world.speedOk is true', s.speedOk === true);
  check('world.badTotal is 0 (zero dimensions are not errors)', s.badTotal === 0, `${s.badTotal} ${j(s.badKinds)}`);
  check('world.frameErrors is 0', s.frameErrors === 0, `${s.frameErrors} ${s.lastFrameError}`);
  check('5 points in the point cloud', s.ptsCount === 5, `drawRange=${s.ptsCount}`);
  check('camera and target finite, all object fields finite', s.camFinite && s.badFields.length === 0, j(s.badFields));
  check('pill is LIVE without DATA ERRORS', /LIVE/.test(s.pill) && !/DATA ERRORS/.test(s.pill), s.pill);
  check('renderer is drawing (renders advanced)', s.renders >= 10, `renders=${s.renders}`);
  check('no errors in the page-side live loop', s.errs.length === 0, j(s.errs));
}

async function s2Poison() {
  scenario = 'S2';
  await setLive('null');
  const before = await page(`return __t.snap();`);
  const t0 = Date.now();
  let r;
  try {
    r = await page(`
      const m = JSON.parse(${j(POISON_TEXT)});
      // lanes whose points are all valid but up to 900 m apart (zig-zag across the whole allowed box), 1e5 points each
      const zig = [];
      for (let i = 0; i < 100000; i++) zig.push([i % 2 ? 900 : -900, ((i * 37) % 1801) - 900]);
      m.lanes.push({ type: 'dashed', pts: zig });
      m.lanes.push({ type: 'solid', pts: zig });
      window.__poison = m;
      const out = { threw: null };
      const p0 = performance.now();
      try { __viz.ingest(m); } catch (e) { out.threw = String(e && e.stack || e); }
      out.ingestMs = performance.now() - p0;
      __t.live = () => __viz.ingest(window.__poison);       // keep feeding it, like a live sender would
      out.wait = await __t.waitFrames(20, 1500);
      return out;`, 30000);
  } catch (e) {
    check('poisoned message is handled without hanging the page', false, e.message);
    throw e;
  }
  const wall = Date.now() - t0;
  const s = await page(`return __t.snap();`, 10000);
  check('ingest of the poisoned message did not throw', r.threw === null, r.threw);
  check('the page did not hang (ingest < 3 s, whole step < 8 s)', r.ingestMs < 3000 && wall < 8000, `ingest=${Math.round(r.ingestMs)} ms, step=${wall} ms`);
  check('frames and draws advanced afterwards', s.frames - before.frames >= 20 && s.renders - before.renders >= 10, `frames +${s.frames - before.frames}, renders +${s.renders - before.renders}`);
  check('camera.position and controls.target are finite', s.camFinite);
  check('every object field is finite (x y yaw l w h a)', s.badFields.length === 0, j(s.badFields));
  check('world.odom / egoSpeed / shownSpeed are finite', s.odomFin && s.egoSpeedFin && s.shownFin, j({ odom: s.odomFin, egoSpeed: s.egoSpeedFin, shown: s.shownFin }));
  check('frameErrors stayed 0', s.frameErrors === 0, `${s.frameErrors} ${s.lastFrameError}`);
  check('HUD speed is "--" (ego.speed was unusable)', s.hud === '--', `hud=${s.hud}`);
  check('world.speedOk is false', s.speedOk === false);
  for (const id of ['good1', 'ped1', 'badfields', 'zero-dims']) check(`good object "${id}" is still shown`, s.ids.includes(id), j(s.ids));
  for (const id of ['inf-x', 'ninf-x', 'str-xy', 'null-xy']) check(`bad object "${id}" was dropped`, !s.ids.includes(id), j(s.ids));
  const dup = await page(`const o = __viz.objs.get('good1'); return o ? { tx: o.tx, tl: o.tl } : null;`);
  check('duplicate id: the first "good1" (x=20) wins', dup && dup.tx === 20, j(dup));
  check('the unusable-field object kept its default size, was not dropped', s.ids.includes('badfields'));
  for (const k of ['ego_speed', 'object_pose', 'object_id', 'object_duplicate', 'object_field', 'object', 'lane', 'lane_point', 'lane_too_long', 'path_point', 'light', 'points_point']) {
    check(`world.badKinds has ${k}`, (s.badKinds[k] || 0) >= 1, j(s.badKinds));
  }
  check('2 of the 4 points survived in the point cloud', s.ptsCount === 2, `drawRange=${s.ptsCount}`);
  check('no errors in the page-side live loop', s.errs.length === 0, j(s.errs));
  if (SHOT) {
    try {
      const shot = await cdp.send('Page.captureScreenshot', { format: 'png' });
      fs.mkdirSync(path.dirname(path.resolve(SHOT)), { recursive: true });
      fs.writeFileSync(path.resolve(SHOT), Buffer.from(shot.data, 'base64'));
      info(`screenshot written to ${path.resolve(SHOT)}`);
    } catch (e) { info(`screenshot failed: ${e.message}`); }
  }
  await setLive('null');
}

async function s3Recovery() {
  scenario = 'S3';
  await setLive(`() => __viz.ingest(${j(CLEAN)})`);
  await page(`return await __t.waitFrames(20, 1500);`);
  const s = await page(`return __t.snap();`);
  check('HUD speed is numeric again ("54")', s.hud === '54', `hud=${s.hud}`);
  check('world.speedOk is true again', s.speedOk === true);
  check('c1 and p1 shown again', s.ids.includes('c1') && s.ids.includes('p1'), j(s.ids));
  check('frameErrors still 0', s.frameErrors === 0, `${s.frameErrors} ${s.lastFrameError}`);
  check('everything finite', s.camFinite && s.badFields.length === 0 && s.odomFin && s.shownFin);
}

async function s4TextPath() {
  scenario = 'S4';
  await setLive('null');
  await page(`const w = __viz.world; w.badTotal = 0; w.badKinds = {}; w.badTimes.length = 0; return true;`);
  const r = await page(`
    const out = { threw: null };
    try { __viz.onFeedText(${j(NONFINITE_TEXT)}); } catch (e) { out.threw = String(e && e.stack || e); }
    out.ids = [...__viz.objs.keys()];
    const t0 = performance.now();
    out.pillMs = null;
    while (performance.now() - t0 < 1000) {                       // within one second the pill must say so
      if (/DATA ERRORS/.test(document.getElementById('status').textContent)) { out.pillMs = performance.now() - t0; break; }
      await new Promise((res) => requestAnimationFrame(res));
    }
    out.pill = document.getElementById('status').textContent;
    return out;`);
  check('onFeedText with NaN / Infinity literals did not throw', r.threw === null, r.threw);
  check('the rest of the frame is shown (NaN-7, o2, id with quotes)', ['NaN-7', 'o2', 'q"NaN"-Infinity'].every((id) => r.ids.includes(id)), j(r.ids));
  check('pill contains DATA ERRORS within 1 s', r.pillMs !== null, `pill="${r.pill}"`);
  await setLive(`() => __viz.onFeedText(${j(NONFINITE_TEXT)})`);
  await page(`return await __t.waitFrames(20, 1500);`);
  const s = await page(`return __t.snap();`);
  check('world.badKinds has nonfinite_literal', (s.badKinds.nonfinite_literal || 0) >= 1, j(s.badKinds));
  for (const k of ['ego_field', 'object_field', 'lane_point', 'path_point', 'points_point']) {
    check(`world.badKinds has ${k}`, (s.badKinds[k] || 0) >= 1, j(s.badKinds));
  }
  check('id "NaN-7" kept', s.ids.includes('NaN-7'));
  const v = await page(`const o = __viz.objs.get('NaN-7'); return o ? { vx: o.vx, vy: o.vy } : null;`);
  check('NaN-7: Infinity velocities replaced by 0', v && v.vx === 0 && v.vy === 0, j(v));
  check('2 of 3 points kept (the NaN point is dropped)', s.ptsCount === 2, `drawRange=${s.ptsCount}`);
  check('ego.steer NaN replaced (world.steer finite)', s.steerFin);
  check('everything finite, frameErrors 0', s.camFinite && s.badFields.length === 0 && s.odomFin && s.shownFin && s.frameErrors === 0, `${j(s.badFields)} fe=${s.frameErrors}`);
  check('speed shown normally (36)', s.hud === '36', `hud=${s.hud}`);
  check('no errors in the page-side live loop', s.errs.length === 0, j(s.errs));
  // the DATA ERRORS mark must go away again once nothing is dropped any more
  await setLive('null');
  await page(`return await __t.waitFrames(5, 1800);`);
  const e = await page(`return document.getElementById('status').textContent;`);
  check('DATA ERRORS mark disappears about 1 s after the last drop', !/DATA ERRORS/.test(e), `pill="${e}"`);
}

async function s5RenderLoopSurvives() {
  scenario = 'S5';
  await setLive(`() => __viz.ingest(${j(CLEAN)})`);
  await page(`return await __t.waitFrames(5);`);
  const a = await page(`return __t.snap();`);
  await page(`
    const w = __viz.world;
    Object.defineProperty(w, 'hz', { configurable: true, get() { return 0; }, set() { throw new Error('deliberate S5 failure'); } });
    return true;`);
  await page(`return await __t.waitFrames(10);`);
  const b = await page(`return __t.snap();`);
  await page(`const w = __viz.world; delete w.hz; w.hz = 0; return true;`);
  const c = await page(`return __t.snap();`);
  await page(`return await __t.waitFrames(10);`);
  const d = await page(`return __t.snap();`);
  check('frameErrors increased while frames threw', b.frameErrors > a.frameErrors, `${a.frameErrors} -> ${b.frameErrors}`);
  check('lastFrameError names the failure', /deliberate S5/.test(b.lastFrameError), b.lastFrameError);
  check('frames keep advancing after the state is restored (rAF)', d.frames - c.frames >= 10, `frames +${d.frames - c.frames}`);
  check('the renderer draws again after the failure', d.renders - c.renders >= 5, `renders +${d.renders - c.renders} (before restore ${b.renders - a.renders} during failure)`);
  check('no further frame errors after restoring', d.frameErrors === c.frameErrors, `${c.frameErrors} -> ${d.frameErrors}`);
  check('the page-side live loop had no errors (ingest works throughout)', d.errs.length === 0, j(d.errs));
  await sleep(150);
  const logged = consoleLines(FRAME_ERROR_RE, 'console.error', 'S5');
  check('only the first 3 failing frames were logged to the console', logged === 3, `${logged} lines for ${b.frameErrors} errors`);
}

async function s6CameraHeals() {
  scenario = 'S6';
  await setLive(`() => __viz.ingest(${j(CLEAN)})`);
  await page(`return await __t.waitFrames(3);`);
  const a = await page(`return __t.snap();`);
  await page(`__viz.camera.position.x = NaN; __viz.controls.target.y = NaN; return true;`);
  await page(`return await __t.waitFrames(10);`);
  const b = await page(`return __t.snap();`);
  check('camera.position and controls.target are finite again', b.camFinite);
  check('frameErrors increased by at least 1', b.frameErrors - a.frameErrors >= 1, `${a.frameErrors} -> ${b.frameErrors}`);
  check('camera is a sane distance from its target after the reset', b.camDist >= 5 && b.camDist <= 100, `dist=${b.camDist}`);
  check('the renderer still draws', b.renders - a.renders >= 5, `renders +${b.renders - a.renders}`);
}

async function s7StateHeals() {
  scenario = 'S7';
  await setLive(`() => __viz.ingest(${j(CLEAN)})`);
  await page(`return await __t.waitFrames(5);`);
  const id = await page(`
    const o = __viz.objs.values().next().value;
    o.x = NaN; o.l = NaN; o.yaw = NaN; o.a = NaN;
    __viz.world.shownSpeed = NaN; __viz.world.odom = NaN;
    return o.id;`);
  await page(`return await __t.waitFrames(10);`);
  const s = await page(`
    const o = __viz.objs.get(${j(id)}); const F = Number.isFinite;
    return { present: !!o, x: o && F(o.x), l: o && F(o.l), yaw: o && F(o.yaw), a: o && F(o.a), snap: __t.snap() };`);
  check(`object "${id}" survived and x healed`, s.present && s.x === true);
  check('object l healed', s.l === true);
  check('object yaw healed', s.yaw === true);
  check('object a (fade) healed', s.a === true);
  check('world.shownSpeed healed', s.snap.shownFin);
  check('HUD shows a number again, not NaN', /^\d+$/.test(s.snap.hud), `hud=${s.snap.hud}`);
  check('all object fields finite', s.snap.badFields.length === 0, j(s.snap.badFields));
  if (s.snap.odomFin) info('world.odom = NaN healed by itself');
  else info('world.odom = NaN does NOT heal (stays NaN; not required, and the dashed lanes then lose their phase)');
}

// ------------------------------------------------------------------------------------------------ scenarios S8 .. S15
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
// S5 and S6 leave world.frameErrors > 0 on purpose; each later scenario that asserts "no frame errors" starts from zero
const resetFrameErrors = () => page(`const w = __viz.world; w.frameErrors = 0; w.lastFrameError = ''; return true;`);
const withSpeed = (v) => ({ ...CLEAN, ego: { ...CLEAN.ego, speed: v } });

async function mouse(type, x, y, buttons) {   // real input through DevTools: the page sees genuine pointer events
  await cdp.send('Input.dispatchMouseEvent', { type, x, y, button: 'left', buttons, clickCount: type === 'mouseMoved' ? 0 : 1 });
}
async function dragMouse(x, y, dx, dy, steps = 6) {
  await mouse('mousePressed', x, y, 1);
  for (let i = 1; i <= steps; i++) await mouse('mouseMoved', x + (dx * i) / steps, y + (dy * i) / steps, 1);
  await mouse('mouseReleased', x + dx, y + dy, 0);
}

async function s8SpeedHold() {
  scenario = 'S8';
  await resetFrameErrors();
  await setLive('null');
  await page(`__viz.ingest(${j(withSpeed(20))}); __t.live = () => __viz.ingest(${j(withSpeed(20))}); return true;`);
  await page(`return await __t.waitFrames(10, 800);`);
  const a = await page(`return __t.snap();`);
  check('a good speed of 20 m/s: world.egoSpeed is 20', await page(`return __viz.world.egoSpeed;`) === 20);
  check('HUD shows "72" for 20 m/s', a.hud === '72', `hud=${a.hud}`);
  check('speedOk is true before the bad speed', a.speedOk === true);
  // From now on every frame carries the unusable speed "x". t0 is read BEFORE the first bad ingest, so every sample
  // taken at el < 0.95 s is provably inside the 1 s hold (speedBadSince >= t0).
  const r = await page(`
    const bad = ${j(withSpeed('x'))};
    const samples = []; let i = 0;
    const t0 = performance.now();
    __viz.ingest(bad);
    const first = { v: __viz.world.egoSpeed, ok: __viz.world.speedOk, since: __viz.world.speedBadSince };
    __t.live = () => {
      __viz.ingest(bad);
      samples.push({ i: i++, el: (performance.now() - t0) / 1000, v: __viz.world.egoSpeed, ok: __viz.world.speedOk, hud: document.getElementById('speed').textContent });
    };
    await __t.waitFrames(5, 1450);
    __t.live = null;
    return { first, samples };`);
  check('right after the first bad ingest: speedOk false, egoSpeed still 20', r.first.ok === false && r.first.v === 20, j(r.first));
  const early = r.samples.filter((s) => s.el < 0.95), late = r.samples.filter((s) => s.el > 1.1);
  check('there are samples inside and after the hold', early.length >= 3 && late.length >= 1, `early=${early.length} late=${late.length}`);
  check('HUD is "--" from the second frame on', r.samples.filter((s) => s.i >= 2).every((s) => s.hud === '--'), j(r.samples.filter((s) => s.hud !== '--' && s.i >= 2).slice(0, 3)));
  check('speedOk stays false for the whole bad run', r.samples.every((s) => s.ok === false));
  check('egoSpeed stays 20 during the first 0.95 s (scene keeps the last good speed)', early.every((s) => s.v === 20), j(early.filter((s) => s.v !== 20).slice(0, 3)));
  check('egoSpeed becomes 0 once the bad speed has lasted more than 1 s', late.length > 0 && late.every((s) => s.v === 0), j(late.slice(0, 3)));
  const mid = await page(`return __t.snap();`);
  check('objects are still shown while the speed is bad', mid.ids.includes('c1') && mid.ids.includes('p1'), j(mid.ids));
  check('frameErrors is 0 and everything finite during the bad speed', mid.frameErrors === 0 && mid.camFinite && mid.badFields.length === 0 && mid.shownFin && mid.odomFin, `${mid.frameErrors} ${j(mid.badFields)}`);
  // a good speed restores the numbers
  await page(`__viz.ingest(${j(withSpeed(20))}); __t.live = () => __viz.ingest(${j(withSpeed(20))}); return true;`);
  await page(`return await __t.waitFrames(10, 900);`);
  const b = await page(`const w = __viz.world; return { snap: __t.snap(), v: w.egoSpeed };`);
  check('a good speed restores the HUD number ("72")', b.snap.hud === '72', `hud=${b.snap.hud}`);
  check('speedOk is true again and egoSpeed is 20', b.snap.speedOk === true && b.v === 20, `ok=${b.snap.speedOk} v=${b.v}`);
  check('no errors in the page-side live loop', b.snap.errs.length === 0, j(b.snap.errs));
}

async function s9ObjectCap() {
  scenario = 'S9';
  await resetFrameErrors();
  await setLive('null');
  await page(`return await __t.waitFrames(5, 1300);`);      // let c1 / p1 fade out so the count starts at 0
  const before = await page(`return { n: __viz.objs.size, tooMany: __viz.world.badKinds.object_too_many || 0 };`);
  check('the scene starts empty', before.n === 0, `objs=${before.n}`);
  // 600 distinct ids, 200 per message (the sanitizer's own per-message cap is 200, so it tallies nothing here). A and B
  // fill the viewer to 400 and are re-sent every frame to keep them alive; C holds 200 new ids and must be refused each time.
  const r = await page(`
    const mk = (a) => ({ ego: { speed: 5 }, objects: Array.from({ length: 200 }, (_, i) => ({ id: 'cap-' + (a * 200 + i), cls: 'car', x: 10 + (i % 50), y: -20 + a * 4 + (i % 7) })) });
    const A = mk(0), B = mk(1), C = mk(2);
    const w = __viz.world, out = { sizes: [], injections: 0 };
    const k0 = w.badKinds.object_too_many || 0, t0 = performance.now();
    const inject = () => { __viz.ingest(A); __viz.ingest(B); __viz.ingest(C); out.injections++; out.sizes.push(__viz.objs.size); };
    inject();                                    // three injections in one tick
    out.afterFirst = { size: __viz.objs.size, tooMany: (w.badKinds.object_too_many || 0) - k0 };
    __t.live = () => { inject(); };
    await __t.waitFrames(10);
    __t.live = null;
    out.tooMany = (w.badKinds.object_too_many || 0) - k0;
    out.ms = performance.now() - t0;
    out.hasC = [...__viz.objs.keys()].some((id) => { const n = Number(id.slice(4)); return n >= 400; });
    return out;`, 40000);
  check('after the 3 injections the viewer holds exactly 400 objects', r.afterFirst.size === 400, j(r.afterFirst));
  check('the 200 ids of the third message were refused and counted as object_too_many', r.afterFirst.tooMany === 200, j(r.afterFirst));
  check('objs.size never exceeded 400 in any sample', Math.max(...r.sizes) === 400 && r.sizes.every((n) => n <= 400), j(r.sizes));
  check('badKinds.object_too_many grew by 200 per injection of the refused message', r.tooMany === 200 * r.injections, `grew ${r.tooMany}, injections ${r.injections}`);
  check('no object of the refused message was created', r.hasC === false);
  const s = await page(`return __t.snap();`);
  check('no frame errors, everything finite with 400 objects', s.frameErrors === 0 && s.camFinite && s.badFields.length === 0, `${s.frameErrors} ${j(s.badFields.slice(0, 3))}`);
  // after the objects have faded out the cap is free again
  await page(`return await __t.waitFrames(5, 1500);`);
  const gone = await page(`return __viz.objs.size;`);
  check('the 400 objects fade out when the feed stops', gone === 0, `objs=${gone}`);
  const again = await page(`__viz.ingest({ ego: { speed: 5 }, objects: Array.from({ length: 50 }, (_, i) => ({ id: 'again-' + i, cls: 'car', x: 10 + i, y: 0 })) }); return __viz.objs.size;`);
  check('new ids are accepted again once there is room', again === 50, `objs=${again}`);
  await setLive('null');
}

async function s10Yaw() {
  scenario = 'S10';
  await resetFrameErrors();
  await setLive('null');
  await page(`return await __t.waitFrames(5, 1300);`);
  const r = await page(`
    const w = __viz.world, F = Number.isFinite, k0 = w.badKinds.object_field || 0;
    const rec = { frames: 0, bad: [], yaw1: [], tyaw: [] };
    const msg = (k) => ({ ego: { speed: 5 }, objects: [
      { id: 'yaw1', cls: 'car', x: 20, y: 0, yaw: k % 2 === 0 ? 1e308 : -1e308 },     // absurd, alternating sign
      { id: 'yaw2', cls: 'car', x: 30, y: 4, yaw: k % 2 === 0 ? 1000 : -1000 },       // the limit itself is legal
      { id: 'yaw3', cls: 'car', x: 40, y: -4, yaw: k % 2 === 0 ? 1e999 : -1e999 },    // JSON.parse gave Infinity
    ] });
    let k = 0;
    __viz.ingest(msg(k++));
    __t.live = () => {
      __viz.ingest(msg(k++));
      rec.frames++;
      for (const [id, o] of __viz.objs) {
        if (!F(o.yaw) || !F(o.tyaw) || !F(o.inst.holder.rotation.z)) rec.bad.push({ id, yaw: String(o.yaw), tyaw: String(o.tyaw), rot: String(o.inst.holder.rotation.z), frame: rec.frames });
      }
      const o = __viz.objs.get('yaw1'); if (o) { rec.yaw1.push(o.yaw); rec.tyaw.push(o.tyaw); }
    };
    await __t.waitFrames(20);
    __t.live = null;
    rec.fieldGrew = (w.badKinds.object_field || 0) - k0;
    rec.ids = [...__viz.objs.keys()];
    return rec;`);
  check('sampled at least 20 frames', r.frames >= 20, `frames=${r.frames}`);
  check('o.yaw, o.tyaw and holder.rotation.z are finite in every frame', r.bad.length === 0, j(r.bad.slice(0, 3)));
  check('the absurd yaw was counted (object_field grew)', r.fieldGrew >= 20, `grew ${r.fieldGrew}`);
  check('all three objects are drawn', ['yaw1', 'yaw2', 'yaw3'].every((id) => r.ids.includes(id)), j(r.ids));
  check('an out-of-range yaw is ignored: yaw1 stays at 0', r.yaw1.length > 0 && r.yaw1.every((y) => y === 0), j(r.yaw1.slice(0, 3)));
  const s = await page(`return __t.snap();`);
  check('frameErrors is 0, camera finite', s.frameErrors === 0 && s.camFinite, `${s.frameErrors} ${s.lastFrameError}`);
  check('no errors in the page-side live loop', s.errs.length === 0, j(s.errs));
}

async function s11ViewerError() {
  scenario = 'S11';
  await setLive(`() => __viz.ingest(${j(CLEAN)})`);
  await page(`return await __t.waitFrames(5);`);
  const a = await page(`return __t.snap();`);
  check('before the failure the pill is LIVE', /^(DATA ERRORS · )?LIVE/.test(a.pill), a.pill);
  // frameErrors starts again at 0 so the "first 3 are logged" rule can be seen once more (S5 used it up)
  await page(`
    const w = __viz.world; w.frameErrors = 0; w.lastFrameError = '';
    const boom = () => { throw new Error('deliberate S11 failure'); };
    Object.defineProperty(w, 'hz', { configurable: true, get: boom, set: boom });   // updateStatus reads and writes hz
    return true;`);
  await page(`return await __t.waitFrames(10);`);
  await sleep(200);
  const b = await page(`return Object.assign(__t.snap(), { cls: document.getElementById('status').className });`);
  check('pill text starts with "VIEWER ERROR"', /^VIEWER ERROR/.test(b.pill), `pill="${b.pill}"`);
  check('pill has the red "bad" class', b.cls === 'bad', `class="${b.cls}"`);
  check('frameErrors grew with the failing frames (>= 8 of 10)', b.frameErrors >= 8, `frameErrors=${b.frameErrors}`);
  check('lastFrameError names the failure', /deliberate S11/.test(b.lastFrameError), b.lastFrameError);
  const logged = consoleLines(FRAME_ERROR_RE, 'console.error', 'S11');
  check('the console showed exactly the first 3 "frame error" lines, not one per frame', logged === 3, `${logged} lines for ${b.frameErrors} errors`);
  await page(`const w = __viz.world; delete w.hz; w.hz = 0; return true;`);
  await page(`return await __t.waitFrames(5);`);
  const c = await page(`return Object.assign(__t.snap(), { cls: document.getElementById('status').className });`);
  await page(`return await __t.waitFrames(10);`);
  const d = await page(`return Object.assign(__t.snap(), { cls: document.getElementById('status').className });`);
  check('after the failure stops the pill recovers (LIVE, class "live")', /^(DATA ERRORS · )?LIVE/.test(d.pill) && d.cls === 'live', `pill="${d.pill}" class="${d.cls}"`);
  check('frameErrors stops growing after the restore', d.frameErrors === c.frameErrors, `${c.frameErrors} -> ${d.frameErrors}`);
  check('the renderer draws again', d.renders - c.renders >= 5, `renders +${d.renders - c.renders}`);
}

async function s12OrbitNaN() {
  scenario = 'S12';
  await setLive(`() => __viz.ingest(${j(CLEAN)})`);
  await page(`return await __t.waitFrames(5);`);
  const geo = await page(`const r = document.getElementById('c').getBoundingClientRect(); return { cx: Math.round(r.left + r.width / 2), cy: Math.round(r.top + r.height / 2), h: r.height };`);
  const az = `const c = __viz.camera.position, t = __viz.controls.target; return Math.atan2(c.y - t.y, c.x - t.x);`;
  const turn = (a, b) => Math.abs(Math.atan2(Math.sin(b - a), Math.cos(b - a)));
  // baseline: the real drag path works at all (otherwise "the next drag moves the camera" would prove nothing)
  const a0 = await page(az);
  await dragMouse(geo.cx, geo.cy, 140, 0);
  await page(`return await __t.waitFrames(8);`);
  const a1 = await page(az);
  check('baseline: a real mouse drag orbits the camera', turn(a0, a1) > 0.05, `turned ${turn(a0, a1).toFixed(3)} rad`);

  // Reproduce NaN in OrbitControls' private accumulator with the REAL handlers: press on the canvas, collapse the canvas
  // (clientHeight 0), drag sideways. rotateLeft(2*PI*dx/0) = Infinity and rotateUp(2*PI*0/0) = NaN. Pointer capture
  // keeps the events coming although the canvas no longer takes up any space.
  const pre = await page(`
    window.__oldControls = __viz.controls; window.__cam = [];
    const w = __viz.world, F = Number.isFinite;
    __t.live = () => { __viz.ingest(${j(CLEAN)}); const c = __viz.camera.position, t = __viz.controls.target; window.__cam.push([c.x, c.y, c.z, t.x, t.y, t.z].every(F)); };
    return w.frameErrors;`);
  await mouse('mousePressed', geo.cx, geo.cy, 1);
  const ch = await page(`const c = document.getElementById('c'); c.style.height = '0px'; return c.clientHeight;`);
  check('the canvas really has clientHeight 0 during the drag', ch === 0, `clientHeight=${ch}`);
  await mouse('mouseMoved', geo.cx + 30, geo.cy, 1);
  const mid = await page(`const c = __viz.camera.position, F = Number.isFinite; return { fin: [c.x, c.y, c.z].every(F), fe: __viz.world.frameErrors };`);
  await mouse('mouseMoved', geo.cx + 60, geo.cy, 1);
  await mouse('mouseReleased', geo.cx + 60, geo.cy, 0);
  await page(`document.getElementById('c').style.height = ''; window.__cam.length = 0; return true;`);
  await page(`return await __t.waitFrames(20);`);
  const after = await page(`
    const F = Number.isFinite, c = __viz.camera.position, t = __viz.controls.target;
    return { cam: window.__cam.slice(), fe: __viz.world.frameErrors, last: __viz.world.lastFrameError, replaced: __viz.controls !== window.__oldControls,
      fin: [c.x, c.y, c.z, t.x, t.y, t.z].every(F), h: document.getElementById('c').clientHeight, snap: __t.snap() };`);
  const reproduced = !mid.fin || after.fe > pre || after.cam.includes(false) || !after.fin;
  info(`camera right after the pointer moves: ${mid.fin ? 'finite (a frame may have healed it first)' : 'NOT finite'}; frameErrors ${pre} -> ${after.fe}; last="${after.last}"`);
  check('NaN reached the camera through the real pointer handlers (seen directly, or healed and counted)', reproduced, 'no sign of NaN: the drag did not poison the controls');
  check('the canvas height is restored', Math.abs(after.h - geo.h) < 1, `h=${after.h} expected ${geo.h}`);
  check('camera and target are finite again within 15 frames (and stay so)', after.cam.length >= 15 && after.cam.slice(14).every(Boolean), `finite per frame: ${j(after.cam)}`);
  check('the self-heal was counted (frameErrors grew)', after.fe > pre, `${pre} -> ${after.fe}`);
  check('the OrbitControls instance was replaced (__viz.controls is a new object)', after.replaced === true);
  check('a sane camera distance after the reset', after.snap.camDist >= 5 && after.snap.camDist <= 100, `dist=${after.snap.camDist}`);
  // the new controls must listen to the real canvas: the next drag moves the camera normally
  await page(`__t.live = () => __viz.ingest(${j(CLEAN)}); return true;`);
  const b0 = await page(az);
  await dragMouse(geo.cx, geo.cy, 140, 0);
  await page(`return await __t.waitFrames(8);`);
  const b1 = await page(az);
  const fin = await page(`return __t.snap();`);
  check('the next real drag orbits the camera normally', turn(b0, b1) > 0.05 && fin.camFinite, `turned ${turn(b0, b1).toFixed(3)} rad, finite=${fin.camFinite}`);
  check('no errors in the page-side live loop', fin.errs.length === 0, j(fin.errs));
}

async function s13IngestException() {
  scenario = 'S13';
  await resetFrameErrors();
  await setLive('null');
  await page(`__viz.world.ingestErrors = 0; return true;`);
  const until = (cond, ms = 2500) => page(`return await __t.until(() => ${cond}, ${ms});`);
  // a real WebSocket frame first, to prove the path works before it is broken
  const r0 = await page(`return __viz.world.recv;`);
  const n = wsSend(JSON.stringify(CLEAN));
  check('the page has an open socket to the test server', n >= 1, `sockets=${n}`);
  check('a message sent by the server reaches ingest (world.recv moves)', await until(`__viz.world.recv !== ${r0}`), '');
  // Make ingest throw AFTER cleanMessage: ingest's last act before the scene work is `world.recv = now`.
  await page(`
    const w = __viz.world; const stored = w.recv; window.__stored = stored;
    window.__bk0 = w.badKinds.ingest_exception || 0;
    Object.defineProperty(w, 'recv', { configurable: true, enumerable: true, get() { return stored; }, set() { throw new Error('deliberate S13 failure'); } });
    return true;`);
  for (let i = 0; i < 5; i++) wsSend(JSON.stringify(CLEAN));
  check('5 failing messages are all counted in world.ingestErrors', await until(`__viz.world.ingestErrors >= 5`), '');
  await sleep(200);
  const p = await page(`return await __t.pillUntil(/DATA ERRORS/, 1000);`);
  const b = await page(`const w = __viz.world; return { ie: w.ingestErrors, kinds: (w.badKinds.ingest_exception || 0) - window.__bk0, recv: w.recv, stored: window.__stored, hasData: w.hasData };`);
  check('world.ingestErrors is exactly 5', b.ie === 5, `ingestErrors=${b.ie}`);
  check('badKinds.ingest_exception grew by exactly 5', b.kinds === 5, `grew ${b.kinds}`);
  check('the pill shows DATA ERRORS within a second', p.ok, `pill="${p.pill}"`);
  const warned = consoleLines(INGEST_WARN_RE, 'console.warning', 'S13');
  check('the console got the exception warning only 3 times, not 5', warned === 3, `${warned} warnings`);
  check('the viewer keeps running (no frame errors, camera finite)', await page(`const s = __t.snap(); return s.frameErrors === 0 && s.camFinite;`));
  // restore a plain data property; the next message must go through
  await page(`const w = __viz.world; Object.defineProperty(w, 'recv', { value: window.__stored, writable: true, configurable: true, enumerable: true }); return true;`);
  wsSend(JSON.stringify(CLEAN));
  check('after the cause is gone the next server message is applied', await until(`__viz.world.recv !== window.__stored`), '');
  const c = await page(`return __viz.world.ingestErrors;`);
  check('and it did not count as another exception', c === 5, `ingestErrors=${c}`);
}

async function s14SanitizerEndToEnd() {
  scenario = 'S14';
  await resetFrameErrors();
  await setLive('null');
  await page(`return await __t.waitFrames(3);`);
  const K = (body) => page(`
    const w = __viz.world; const k0 = Object.assign({}, w.badKinds), t0 = w.badTotal;
    const d = (k) => (w.badKinds[k] || 0) - (k0[k] || 0);
    const out = {}; ${body}
    out.dTotal = w.badTotal - t0; out.dk = Object.fromEntries(Object.keys(w.badKinds).map((k) => [k, d(k)]).filter(([, v]) => v));
    return out;`, 30000);
  // lanes: the cap counts INPUT lanes (64); extra lanes are ignored and tallied once
  const lanes = await K(`
    const mk = (n) => ({ ego: { speed: 5 }, lanes: Array.from({ length: n }, (_, i) => ({ type: 'solid', pts: [[0, i * 0.1], [10, i * 0.1]] })) });
    __viz.ingest(mk(1)); out.v1 = __t.laneVerts();
    __viz.ingest(mk(64)); out.v64 = __t.laneVerts(); out.k64 = d('lane_too_many');
    __viz.ingest(mk(70)); out.v70 = __t.laneVerts(); out.k70 = d('lane_too_many');`);
  check('one lane draws a ribbon', lanes.v1 > 0, `verts=${lanes.v1}`);
  check('64 lanes: all drawn, nothing tallied', lanes.v64 === 64 * lanes.v1 && lanes.k64 === 0, `v1=${lanes.v1} v64=${lanes.v64} lane_too_many=${lanes.k64}`);
  check('70 lanes: only 64 drawn, lane_too_many tallied once', lanes.v70 === 64 * lanes.v1 && lanes.k70 === 1, `v70=${lanes.v70} lane_too_many=${lanes.k70}`);
  const frag = await K(`
    const pts = []; for (let k = 0; k < 20; k++) pts.push([k * 5, 0], [k * 5 + 1, 0], null);   // 20 two-point strips split by bad points
    __viz.ingest({ ego: { speed: 5 }, lanes: [{ type: 'solid', pts }] }); out.v = __t.laneVerts();`);
  check('a lane with 20 fragments keeps 16 strips (4 vertices each) and tallies lane_fragmented once', frag.v === 64 && frag.dk.lane_fragmented === 1 && frag.dk.lane_point === 20, `verts=${frag.v} ${j(frag.dk)}`);
  // path: stops at the first bad point
  const path = await K(`
    __viz.ingest({ ego: { speed: 5 }, path: [[0, 0], [10, 0], [20, 'x'], [30, 0], [40, 0]] });
    out.path = w.path.map((p) => p.slice());`);
  check('a path with a bad point stops there (the viewer prepends one point: 3 entries, last is [10,0])', path.path.length === 3 && path.path[2][0] === 10 && path.path[2][1] === 0, j(path.path));
  check('no shortcut to the points after the bad one', !path.path.some((p) => p[0] >= 30), j(path.path));
  check('path_point tallied once', path.dk.path_point === 1, j(path.dk));
  const longPath = await K(`
    __viz.ingest({ ego: { speed: 5 }, path: Array.from({ length: 2500 }, (_, i) => [i * 0.1, 0]) });
    out.n = w.path.length;`);
  check('a 2500-point path is cut to 2000 (+1 prepended) and tallied path_too_long', longPath.n === 2001 && longPath.dk.path_too_long === 1, `n=${longPath.n} ${j(longPath.dk)}`);
  // points: 36000 valid triples -> draw range 30000, cut silently
  const pts = await K(`
    const flat = []; for (let i = 0; i < 36000; i++) flat.push((i % 500) - 250, ((i * 7) % 300) - 150, (i % 20) / 10);
    __viz.ingest({ ego: { speed: 5 }, points: flat });
    out.count = __t.snap().ptsCount;`);
  check('36000 valid points: draw range is 30000', pts.count === 30000, `drawRange=${pts.count}`);
  check('the cut is silent (nothing tallied)', pts.dTotal === 0 && !('points_too_many' in pts.dk), `${pts.dTotal} ${j(pts.dk)}`);
  const odd = await K(`__viz.ingest({ ego: { speed: 5 }, points: [1, 2, 3, 4] }); out.count = __t.snap().ptsCount;`);
  check('a flat length that is not a multiple of 3 is tallied points_length (1 point kept)', odd.count === 1 && odd.dk.points_length === 1, `${odd.count} ${j(odd.dk)}`);
  // text with NaN as an id / class, tiny dimension, absurd steer
  const txt = await K(`
    __viz.onFeedText('{"ego":{"speed":5,"steer":1e5},"objects":[{"id":NaN,"cls":"car","x":1,"y":1},{"id":"nonfinite","cls":"car","x":2,"y":2},{"id":"k1","cls":NaN,"x":3,"y":3},{"id":"tiny","cls":"car","x":4,"y":4,"l":0.005}]}');
    out.ids = [...__viz.objs.keys()]; out.k1cls = __viz.objs.get('k1') && __viz.objs.get('k1').cls;
    out.tinyTl = __viz.objs.get('tiny') && __viz.objs.get('tiny').tl; out.steer = w.steer;`);
  check('an id of NaN is dropped (object_id), the sender\'s own id "nonfinite" is a normal id', !txt.ids.some((id) => String(id).startsWith('\u0000')) && txt.ids.includes('nonfinite') && txt.dk.object_id === 1, `${j(txt.ids)} ${j(txt.dk)}`);
  check('a class of NaN becomes "unknown" (object_field)', txt.k1cls === 'unknown' && txt.dk.object_field >= 2, `cls=${txt.k1cls} ${j(txt.dk)}`);
  check('a dimension of 0.005 is invalid: the class default length (4.6) is used', txt.tinyTl === 4.6, `tl=${txt.tinyTl}`);
  check('ego.steer 1e5 -> 0 with ego_field tallied', txt.steer === 0 && txt.dk.ego_field === 1, `steer=${txt.steer} ${j(txt.dk)}`);
  const s = await page(`return __t.snap();`);
  check('frameErrors 0, everything finite', s.frameErrors === 0 && s.camFinite && s.badFields.length === 0, `${s.frameErrors} ${j(s.badFields.slice(0, 3))}`);
  check('no errors in the page-side live loop', s.errs.length === 0, j(s.errs));
}

async function s15PillStates() {
  scenario = 'S15';
  await resetFrameErrors();
  const pill = async (re, ms) => page(`return await __t.pillUntil(${re}, ${ms});`);
  const injectBad = () => setLive(`() => { __viz.onFeedText('{'); }`);   // '{' is not JSON: counted as a drop, no data
  // A: NO DATA with the socket still open. Data goes stale 1 s after the last message; an unparsable text then adds a drop
  // without making the data fresh again, so the pill must say NO DATA plus the suffix.
  await setLive('null');
  let r = await pill('/^NO DATA$/', 5000);
  check('A: pill is exactly "NO DATA" once the data is stale and no drop is recent', r.ok, `pill="${r.pill}"`);
  await injectBad();
  r = await pill('/^DATA ERRORS · NO DATA$/', 1000);
  check('A: pill shows "DATA ERRORS · NO DATA" within 1 s of a drop (socket open)', r.ok, `pill="${r.pill}"`);
  await setLive('null');
  r = await pill('/^NO DATA$/', 3000);
  check('A: the suffix goes away again once nothing more is dropped', r.ok, `pill="${r.pill}"`);

  // B: close the socket for good (refuse every upgrade) -> the page is in the 'closed' state and retries every second
  wsRefuse = true; wsDropAll();
  await setLive(`() => __viz.ingest(${j(CLEAN)})`);          // keeps the data fresh, so "stale" does not win over "reconnecting"
  r = await pill('/^RECONNECTING$/', 5000);
  check('B: with the socket closed and fresh data the pill is "RECONNECTING"', r.ok, `pill="${r.pill}"`);
  await setLive(`() => { __viz.ingest(${j(CLEAN)}); __viz.onFeedText('{'); }`);
  r = await pill('/^DATA ERRORS · RECONNECTING$/', 1000);
  check('B: pill shows "DATA ERRORS · RECONNECTING" within 1 s of a drop', r.ok, `pill="${r.pill}"`);
  await setLive('null');
  r = await pill('/^NO DATA$/', 5000);
  check('B: stale data wins over RECONNECTING: "NO DATA" (socket still closed)', r.ok, `pill="${r.pill}"`);
  await injectBad();
  r = await pill('/^DATA ERRORS · NO DATA$/', 1000);
  check('B: pill shows "DATA ERRORS · NO DATA" with the socket closed', r.ok, `pill="${r.pill}"`);

  // C: let the page back in; it reconnects by itself within about a second
  wsRefuse = false;
  await setLive(`() => __viz.ingest(${j(CLEAN)})`);
  r = await pill('/^LIVE · \\d+ Hz$/', 8000);
  check('C: the page reconnects and the pill is "LIVE · n Hz" without the suffix', r.ok, `pill="${r.pill}"`);
  const s = await page(`return __t.snap();`);
  check('C: no frame errors, no page-side loop errors', s.frameErrors === 0 && s.errs.length === 0, `${s.frameErrors} ${j(s.errs)}`);
  await setLive('null');
}

// ------------------------------------------------------------------------------------------------ S16: the ground layer
// A 20 x 12 grid of 1 m cells whose origin is (4, -3) (not centred on y = 0, so a plane left at y = 0 is noticed): cell (ix, iy) is character ix*12 + iy of `rows`. Characters:
// '0' unknown, '1' paved, '2' grass, '5' paved + obstacle, '6' grass + obstacle, '9' paved + low score, ':' grass + low score.
const G16 = (() => {
  const nx = 20, ny = 12, cell = 1, x0 = 4, y0 = -3;
  const cols = Array.from({ length: nx }, () => Array(ny).fill('0'));
  const rng = (a, b) => Array.from({ length: b - a + 1 }, (_, i) => a + i);
  const put = (ixs, iys, ch) => { for (const ix of ixs) for (const iy of iys) cols[ix][iy] = ch; };
  put(rng(1, 4), rng(1, 4), '1'); cols[4][2] = '5'; cols[4][4] = '9';          // a paved patch with an obstacle cell and a low-score cell
  put(rng(7, 12), rng(1, 6), '2'); cols[7][2] = '6'; cols[12][5] = ':';        // a grass block with an obstacle cell and a low-score cell
  cols[15][2] = '2';                                                           // one grass cell on its own
  put([14, 15, 16], [8], '2');                                                 // three in a row: the middle one has only 2 grass neighbours
  cols[19][11] = '2';                                                          // a lone grass cell in the grid's corner
  return { seq: 41, x0, y0, cell, nx, ny, rows: cols.map((c) => c.join('')).join('') };
})();
const G16_CLEAN = (g, extra = {}) => ({ ego: { speed: 0, steer: 0 }, ground: g, ...extra });

// A minimal PNG reader (8-bit RGB / RGBA, no interlace): enough to look at the pixels of a DevTools screenshot.
function decodePng(buf) {
  let o = 8, w = 0, h = 0, ct = 0; const idat = [];
  while (o < buf.length) {
    const len = buf.readUInt32BE(o), type = buf.toString('latin1', o + 4, o + 8);
    if (type === 'IHDR') { w = buf.readUInt32BE(o + 8); h = buf.readUInt32BE(o + 12); ct = buf[o + 17]; if (buf[o + 16] !== 8 || buf[o + 20] !== 0) throw new Error('unsupported PNG'); }
    else if (type === 'IDAT') idat.push(buf.subarray(o + 8, o + 8 + len));
    o += 12 + len;
  }
  const bpp = ct === 6 ? 4 : ct === 2 ? 3 : 0;
  if (!bpp) throw new Error(`unsupported PNG colour type ${ct}`);
  const raw = zlib.inflateSync(Buffer.concat(idat)), stride = w * bpp, px = Buffer.alloc(h * stride);
  for (let y = 0; y < h; y++) {
    const f = raw[y * (stride + 1)], src = y * (stride + 1) + 1, dst = y * stride;
    for (let i = 0; i < stride; i++) {
      const a = i >= bpp ? px[dst + i - bpp] : 0, b = y ? px[dst - stride + i] : 0, c = y && i >= bpp ? px[dst - stride + i - bpp] : 0;
      const x = raw[src + i];
      const p = a + b - c, pa = Math.abs(p - a), pb = Math.abs(p - b), pc = Math.abs(p - c);
      px[dst + i] = (x + (f === 0 ? 0 : f === 1 ? a : f === 2 ? b : f === 3 ? ((a + b) >> 1) : (pa <= pb && pa <= pc ? a : pb <= pc ? b : c))) & 255;
    }
  }
  return { w, h, at: (x, y) => { const k = Math.round(y) * stride + Math.round(x) * bpp; return [px[k], px[k + 1], px[k + 2]]; } };
}
async function pressKey(key) {
  const code = 'Key' + key.toUpperCase();
  await cdp.send('Input.dispatchKeyEvent', { type: 'keyDown', key, code, text: key });
  await cdp.send('Input.dispatchKeyEvent', { type: 'keyUp', key, code });
}

async function s16Ground() {
  scenario = 'S16';
  await resetFrameErrors();
  await setLive('null');
  await page(`const w = __viz.world; w.badTotal = 0; w.badKinds = {}; w.badTimes.length = 0; return __t.waitFrames(3);`);
  const gs = (expr) => page(`const g = __viz.ground; return ${expr};`);
  const near = (v, e, tol = 1) => Array.isArray(e) ? e.every((x, i) => Math.abs(v[i] - x) <= tol) : Math.abs(v - e) <= tol;
  const kinds0 = await page(`return Object.assign({}, __viz.world.badKinds);`);
  const grew = async (k) => (await page(`return __viz.world.badKinds[${j(k)}] || 0;`)) - (kinds0[k] || 0);

  // 0. a feed that never sent a grid: nothing is drawn (this is also the simulator's case: it sends none)
  await page(`__viz.ingest(${j(withSpeed(0))}); return await __t.waitFrames(5);`);
  const none = await page(`const g = __viz.ground; return { visible: g.visible, active: g.active, seq: g.seq, cells: g.cells, updates: g.updates, inScene: !!g.mesh.parent, parentIsWorld: g.mesh.parent === __t.world3d() };`);
  check('no grid yet: the layer is hidden, empty and has seen no update', none.visible === false && none.active === false && none.seq === null && none.cells === 0 && none.updates === 0, j(none));
  check('the layer is a child of the lane group (it follows the ego motion like the lanes)', none.inScene && none.parentIsWorld, j(none));
  check('messages without a "ground" field do not make it appear', await gs('g.visible') === false);

  // 1. a grid arrives
  await page(`__viz.ingest(${j(G16_CLEAN(G16))}); return await __t.waitFrames(5);`);
  const a = await page(`const g = __viz.ground; return { visible: g.visible, active: g.active, seq: g.seq, cells: g.cells, nx: g.nx, ny: g.ny, counts: g.counts, updates: g.updates,
    tw: g.texture.image.width, th: g.texture.image.height, sx: g.mesh.scale.x, sy: g.mesh.scale.y, z: g.mesh.position.z, mat: g.mesh.material.transparent, depthWrite: g.mesh.material.depthWrite,
    c00: g.cellCentre(0, 0), c1911: g.cellCentre(19, 11), c103: g.cellCentre(10, 3), snap: __t.snap() };`);
  check('the layer appears, with the grid\'s seq and cell count', a.visible === true && a.active === true && a.seq === 41 && a.cells === 240 && a.nx === 20 && a.ny === 12, j(a));
  check('texture: one texel per cell (20 x 12)', a.tw === 20 && a.th === 12, `${a.tw}x${a.th}`);
  check('plane size is nx*cell by ny*cell (20 x 12 m), just above the ground (z 0.01), transparent, no depth write', a.sx === 20 && a.sy === 12 && a.z === 0.01 && a.mat === true && a.depthWrite === false, j([a.sx, a.sy, a.z, a.mat, a.depthWrite]));
  check('cell (0,0) is drawn at (x0+0.5, y0+0.5) = (4.5, -2.5)', near(a.c00, [4.5, -2.5], 1e-6), j(a.c00));
  check('cell (19,11) is drawn at (23.5, 8.5): x runs with ix and y with iy', near(a.c1911, [23.5, 8.5], 1e-6), j(a.c1911));
  check('cell (10,3) is drawn at (14.5, 0.5)', near(a.c103, [14.5, 0.5], 1e-6), j(a.c103));
  const exp = (() => {
    const c = { unknown: 0, paved: 0, grass: 0, obstacle: 0 };
    for (const ch of G16.rows) { const b = ch.charCodeAt(0) - 48; if (b & 4) c.obstacle++; else if ((b & 3) === 1) c.paved++; else if ((b & 3) === 2) c.grass++; else c.unknown++; }
    return c;
  })();
  check('cell counts by class (paved 15, grass 40, obstacle 2, unknown 183)', j(a.counts) === j(exp) && exp.paved === 15 && exp.grass === 40 && exp.obstacle === 2 && exp.unknown === 183, `${j(a.counts)} expected ${j(exp)}`);
  check('no frame errors, camera finite, nothing dropped', a.snap.frameErrors === 0 && a.snap.camFinite && a.snap.badTotal === 0, `${a.snap.frameErrors} bad=${a.snap.badTotal} ${j(a.snap.badKinds)}`);

  // 2. texel colours (RGBA bytes of the texture's own data); alpha = base * 0.4 for a low score, * 1/3 for isolated grass
  const PAVED = [165, 172, 186], GRASS = [80, 114, 78];
  const texels = [
    ['unknown cell: fully transparent', 0, 0, null, 0],
    ['paved: faint lighter grey', 1, 1, PAVED, 33],
    ['paved with a low score: 40% of that', 4, 4, PAVED, 13],
    ['obstacle on paved: not painted', 4, 2, null, 0],
    ['grass inside a block: dull green, stronger than paved', 10, 3, GRASS, 66],
    ['grass at a block corner with exactly 3 grass neighbours (one of them an obstacle cell): full strength', 7, 1, GRASS, 66],
    ['grass at another corner with exactly 3 grass neighbours (one of them low score): full strength', 12, 6, GRASS, 66],
    ['obstacle on grass: not painted', 7, 2, null, 0],
    ['grass with a low score: 40%', 12, 5, GRASS, 27],
    ['isolated grass (0 grass neighbours): one third', 15, 2, GRASS, 22],
    ['middle of three grass cells in a row (2 neighbours): one third', 15, 8, GRASS, 22],
    ['end of three in a row (1 neighbour): one third', 14, 8, GRASS, 22],
    ['lone grass cell in the grid corner (no neighbours off the grid): one third', 19, 11, GRASS, 22],
  ];
  for (const [what, ix, iy, rgb, alpha] of texels) {
    const t = await gs(`g.sample(${ix}, ${iy})`);
    const ok = t && Math.abs(t[3] - alpha) <= 1 && (rgb === null || near(t.slice(0, 3), rgb, 1));
    check(`texel (${ix},${iy}) ${what}`, ok, `got ${j(t)} expected ${j(rgb)} alpha ${alpha}`);
  }
  check('texel outside the grid: no sample', await gs('g.sample(20, 0)') === null && await gs('g.sample(0, -1)') === null);

  // 3. real pixels: top view, screenshot, compare each cell with an unknown cell next to it
  await page(`__viz.setView(2); return await __t.waitFrames(20, 600);`);
  // [name, cell, an unknown cell right next to it]: a difference to a neighbour is free of the soft glow behind the scene
  const probes = [['paved', 1, 1, 0, 1], ['grass', 7, 4, 6, 4], ['isolated', 15, 2, 15, 3], ['obstacleP', 4, 2, 5, 2], ['obstacleG', 7, 2, 6, 2], ['lowGrass', 12, 5, 13, 5]];
  const where = await page(`
    const g = __viz.ground, P = __viz.camera.position.constructor, out = {};
    const scr = (ix, iy) => { const [x, y] = g.cellCentre(ix, iy); const v = new P(x, y, 0.01).project(__viz.camera); return [(v.x * 0.5 + 0.5) * innerWidth, (-v.y * 0.5 + 0.5) * innerHeight, v.z]; };
    for (const [n, ix, iy, rx, ry] of ${j(probes)}) out[n] = { a: scr(ix, iy), r: scr(rx, ry) };
    out.iw = innerWidth; out.ih = innerHeight; out.visible = g.visible;
    return out;`);
  const shot = await cdp.send('Page.captureScreenshot', { format: 'png' });
  const pngBuf = Buffer.from(shot.data, 'base64');
  if (SHOT) {
    try { const f = path.resolve(SHOT).replace(/(\.png)?$/i, '.ground.png'); fs.mkdirSync(path.dirname(f), { recursive: true }); fs.writeFileSync(f, pngBuf); info(`ground screenshot written to ${f}`); }
    catch (e) { info(`ground screenshot failed: ${e.message}`); }
  }
  let png = null;
  try { png = decodePng(pngBuf); } catch (e) { check('screenshot can be decoded', false, e.message); }
  if (png) {
    const k = png.w / where.iw;
    const inView = Object.values(where).filter((v) => v && v.a).every((v) => [v.a, v.r].every(([x, y, z]) => x > 10 && y > 10 && x < where.iw - 10 && y < where.ih - 10 && z < 1));
    check('screenshot: the probed cells are inside the picture', inView, j(where));
    const d = {};
    for (const [n] of probes) {
      const p = png.at(where[n].a[0] * k, where[n].a[1] * k), r = png.at(where[n].r[0] * k, where[n].r[1] * k);
      d[n] = [p[0] - r[0], p[1] - r[1], p[2] - r[2]];
    }
    info(`pixel difference to the unknown cell next to it (r,g,b): ${j(d)}`);
    check('pixels: a paved cell is lighter than an unknown cell, in a neutral grey (no green cast)', d.paved.every((v) => v >= 8 && v <= 40) && d.paved[1] - d.paved[0] < 4, j(d.paved));
    check('pixels: a grass cell is greener than paved (g - r >= 5) and lighter than unknown', d.grass[1] - d.grass[0] >= 5 && d.grass[1] >= 15, j(d.grass));
    check('pixels: isolated grass is clearly weaker than a grass block (under 60%) but still visible', d.isolated[1] >= 3 && d.isolated[1] < 0.6 * d.grass[1], `${j(d.isolated)} vs ${j(d.grass)}`);
    check('pixels: grass with a low score is weaker than normal grass (under 70%) and stronger than isolated grass', d.lowGrass[1] < 0.7 * d.grass[1] && d.lowGrass[1] > d.isolated[1], `${j(d.lowGrass)} vs ${j(d.grass)} / ${j(d.isolated)}`);
    check('pixels: obstacle cells (on paved and on grass) are not painted', [...d.obstacleP, ...d.obstacleG].every((v) => Math.abs(v) <= 3), `${j(d.obstacleP)} ${j(d.obstacleG)}`);
    // the grass block really is where the grid says (cell (10,1) = world (14.5, -1.5)) and not mirrored in y: probe the mirrored position (cell (10,10))
    const mir = await page(`
      const g = __viz.ground, P = __viz.camera.position.constructor;
      const scr = (x, y) => { const v = new P(x, y, 0.01).project(__viz.camera); return [(v.x * 0.5 + 0.5) * innerWidth, (-v.y * 0.5 + 0.5) * innerHeight]; };
      return { grass: scr(14.5, -1.5), grassRef: scr(14.5, -2.5), mirror: scr(14.5, 7.5), mirrorRef: scr(14.5, 8.5) };`);
    const at = (q) => png.at(q[0] * k, q[1] * k), pg = at(mir.grass), pgr = at(mir.grassRef), pm = at(mir.mirror), pmr = at(mir.mirrorRef);
    check('pixels: world point (14.5, -1.5) is grass-green, its mirror in y (14.5, 7.5) is not painted', pg[1] - pgr[1] >= 15 && pg[1] - pg[0] >= 5 && Math.abs(pm[1] - pmr[1]) <= 3, `grass ${j(pg)} (next to it ${j(pgr)}) mirror ${j(pm)} (next to it ${j(pmr)})`);
  }
  await page(`__viz.setView(0); return await __t.waitFrames(5);`);

  // 4. ego motion: later messages carry no grid; the layer slides back by the distance driven (the lanes' way)
  await page(`__viz.ingest(${j(G16_CLEAN(G16, { ego: { speed: 10, steer: 0 } }))}); return await __t.waitFrames(2);`);
  const m0 = await page(`const g = __viz.ground; return { c: g.cellCentre(0, 0), odom: __viz.world.odom, lastAt: g.lastAt, updates: g.updates };`);
  await page(`__t.live = () => __viz.ingest(${j({ ego: { speed: 10, steer: 0 } })}); return true;`);
  await page(`return await __t.waitFrames(30, 1000);`);
  const m1 = await page(`const g = __viz.ground; return { c: g.cellCentre(0, 0), odom: __viz.world.odom, lastAt: g.lastAt, updates: g.updates, seq: g.seq, visible: g.visible };`);
  const driven = m1.odom - m0.odom;
  check('about 10 m were driven in 1 s with messages that carry no grid', driven > 5 && driven < 16, `driven ${driven.toFixed(2)} m`);
  check('the grid slid back by that distance (within 1.5 m: the part since the latest message is not sampled at the same instant, and frames are slow under software WebGL)', Math.abs((m0.c[0] - m1.c[0]) - driven) < 1.5, `moved ${(m0.c[0] - m1.c[0]).toFixed(2)} m, driven ${driven.toFixed(2)} m`);
  check('sideways position did not change', Math.abs(m1.c[1] - m0.c[1]) < 1e-6, j([m0.c, m1.c]));
  check('no new grid was seen (updates, lastAt, seq unchanged) and the layer is still shown', m1.updates === m0.updates && m1.lastAt === m0.lastAt && m1.seq === 41 && m1.visible === true, j([m0, m1]));
  await setLive('null');

  // 5. the 3 s rule: shown while younger than 3 s, gone after, measured on the viewer's own clock
  await page(`__viz.ingest(${j(G16_CLEAN(G16))}); return true;`);
  const exp3 = await page(`
    const g = __viz.ground, rec = [];
    __t.live = () => { rec.push({ age: performance.now() / 1000 - g.lastAt, visible: g.visible, active: g.active }); };
    await __t.until(() => performance.now() / 1000 - g.lastAt > 3.4, 6000);
    __t.live = null;
    return rec;`, 15000);
  const young = exp3.filter((r) => r.age < 2.85), old = exp3.filter((r) => r.age > 3.15);
  check('sampled before and after the 3 s mark', young.length >= 20 && old.length >= 3, `${young.length} young, ${old.length} old samples`);
  check('visible in every frame while the grid is younger than 2.85 s', young.every((r) => r.visible && r.active), j(young.filter((r) => !r.visible).slice(0, 2)));
  check('hidden (inactive) in every frame once it is older than 3.15 s, with no new message needed', old.every((r) => !r.visible && !r.active), j(old.filter((r) => r.visible).slice(0, 2)));
  const afterMsg = await page(`__viz.ingest(${j(withSpeed(0))}); return await __t.waitFrames(3).then(() => __viz.ground.visible);`);
  check('a message without a grid does not bring an expired layer back', afterMsg === false);

  // 6. a new grid brings it back; the same size re-uses the texture, another size replaces (and disposes) it
  const re = await page(`
    const g = __viz.ground, t1 = g.texture, up = g.updates; let disposed = false;
    t1.addEventListener('dispose', () => { disposed = true; });
    __viz.ingest(${j(G16_CLEAN({ ...G16, seq: 42 }))});
    await __t.waitFrames(3);
    const out = { visible: g.visible, seq: g.seq, same: g.texture === t1, disposedSame: disposed, updates: g.updates - up, texel: g.sample(10, 3) };
    __viz.ingest(${j(G16_CLEAN({ seq: 43, x0: -3, y0: -1, cell: 0.5, nx: 10, ny: 8, rows: '2'.repeat(80) }))});
    await __t.waitFrames(3);
    out.sizeNow = [g.nx, g.ny]; out.replaced = g.texture !== t1; out.disposedAfterResize = disposed; out.seq2 = g.seq; out.sx = g.mesh.scale.x; out.sy = g.mesh.scale.y;
    out.c00 = g.cellCentre(0, 0); out.t = g.sample(0, 0); out.tw = g.texture.image.width; out.th = g.texture.image.height;
    return out;`);
  check('a new grid brings the layer back', re.visible === true && re.seq === 42 && re.updates === 1, j(re));
  check('same size: the texture object is reused, not disposed', re.same === true && re.disposedSame === false, j(re));
  check('another size (10 x 8): a new texture, the old one disposed, plane resized to 5 x 4 m at (-3, -1)', re.replaced === true && re.disposedAfterResize === true && re.sizeNow[0] === 10 && re.sizeNow[1] === 8 && re.sx === 5 && re.sy === 4 && re.tw === 10 && re.th === 8 && re.seq2 === 43, j(re));
  check('after the resize cell (0,0) is at (-2.75, -0.75) and painted grass (isolated rule not applied inside an all-grass grid)', near(re.c00, [-2.75, -0.75], 1e-6) && near(re.t, [...GRASS, 66], 1), j([re.c00, re.t]));

  // 7. the G key
  await page(`__viz.ingest(${j(G16_CLEAN(G16))}); return await __t.waitFrames(3);`);
  check('before G: shown and enabled', await gs('g.visible && g.enabled') === true);
  await pressKey('g');
  await page(`return await __t.waitFrames(3);`);
  let kk = await gs('({ visible: g.visible, active: g.active, enabled: g.enabled })');
  check('G hides the layer (the grid is kept: still active)', kk.visible === false && kk.active === true && kk.enabled === false, j(kk));
  const upBefore = await gs('g.updates');
  await page(`__viz.ingest(${j(G16_CLEAN({ ...G16, seq: 44 }))}); return await __t.waitFrames(3);`);
  kk = await gs('({ visible: g.visible, seq: g.seq, updates: g.updates })');
  check('while hidden by G a new grid is still taken in but stays hidden', kk.visible === false && kk.seq === 44 && kk.updates === upBefore + 1, j(kk));
  await pressKey('g');
  await page(`return await __t.waitFrames(3);`);
  kk = await gs('({ visible: g.visible, enabled: g.enabled })');
  check('G again shows it', kk.visible === true && kk.enabled === true, j(kk));

  // 8. a bad grid: dropped whole, counted, the rest of the message is drawn, the last good grid stays
  await page(`__viz.world.badTimes.length = 0; return true;`);
  const before8 = await gs('({ seq: g.seq, lastAt: g.lastAt, updates: g.updates })');
  const badMsg = (g) => ({ ...CLEAN, ego: { ...CLEAN.ego, speed: 0 }, ground: g });
  await page(`__viz.ingest(${j(badMsg({ ...G16, seq: 99, rows: G16.rows.slice(1) }))}); return true;`);
  const pill8 = await page(`return await __t.pillUntil(/DATA ERRORS/, 1000);`);
  const s8 = await page(`const g = __viz.ground; return { seq: g.seq, lastAt: g.lastAt, updates: g.updates, visible: g.visible, snap: __t.snap() };`);
  check('wrong rows length: counted as ground_rows (once)', await grew('ground_rows') === 1, j(s8.snap.badKinds));
  check('the pill shows DATA ERRORS within a second', pill8.ok, `pill="${pill8.pill}"`);
  check('the rest of the message was applied (c1 and p1 are drawn)', s8.snap.ids.includes('c1') && s8.snap.ids.includes('p1'), j(s8.snap.ids));
  check('the last good grid stays (same seq, same update count and age), still visible', s8.seq === before8.seq && s8.updates === before8.updates && s8.lastAt === before8.lastAt && s8.visible === true, j([before8, s8]));
  for (const [what, g, kind] of [['nx 0', { ...G16, nx: 0 }, 'ground'], ['cell 5.1', { ...G16, cell: 5.1 }, 'ground'], ['an illegal character (@)', { ...G16, rows: '@' + G16.rows.slice(1) }, 'ground_rows'],
    ['rows is a number', { ...G16, rows: 5 }, 'ground_rows'], ['ground is an array', [1, 2], 'ground'], ['x0 is the NaN marker (text path)', null, 'ground']]) {
    const k0 = await grew(kind);
    if (g === null) await page(`__viz.onFeedText(${j('{"ego":{"speed":0},"ground":' + JSON.stringify(G16).replace('"x0":4', '"x0":NaN') + '}')}); return true;`);
    else await page(`__viz.ingest(${j(badMsg(g))}); return true;`);
    check(`bad grid (${what}): counted as ${kind} and the grid is not replaced`, (await grew(kind)) === k0 + 1 && (await gs('g.seq')) === before8.seq, `${await grew(kind)} vs ${k0}`);
  }

  // 9. a large grid (200 x 200 = the cell limit): taken in without a hiccup
  const big = { seq: 50, x0: -50, y0: -50, cell: 0.5, nx: 200, ny: 200, rows: Array.from({ length: 40000 }, (_, k) => String.fromCharCode(48 + ((k * 7 + (k >> 8)) % 16))).join('') };
  const bg = await page(`const t0 = performance.now(); __viz.ingest(${j(G16_CLEAN(big))}); const ms = performance.now() - t0; await __t.waitFrames(5);
    const g = __viz.ground; return { ms, cells: g.cells, seq: g.seq, visible: g.visible, snap: __t.snap() };`);
  check('a 200 x 200 grid (40000 cells) is applied: ingest under 250 ms, frames keep running', bg.cells === 40000 && bg.seq === 50 && bg.visible === true && bg.ms < 250 && bg.snap.frameErrors === 0, `ms=${bg.ms.toFixed(1)} ${j(bg.snap.frameErrors)}`);
  info(`200 x 200 grid ingest took ${bg.ms.toFixed(1)} ms (software WebGL, includes texture rebuild)`);

  // 10. tidy up: the later checks (and the console audit) must see a calm viewer
  await page(`__viz.ingest(${j(G16_CLEAN({ seq: 60, x0: 0, y0: 0, cell: 1, nx: 1, ny: 1, rows: '0' }))}); return true;`);
  const end = await page(`return __t.snap();`);
  check('no frame errors, camera and objects finite, no errors in the page-side live loop', end.frameErrors === 0 && end.camFinite && end.badFields.length === 0 && end.errs.length === 0, `${end.frameErrors} ${j(end.errs)}`);
  await setLive('null');
}

// ------------------------------------------------------------------------------------------------ S17: one object per class
// Every class the viewer knows (the 10 vehicle/people classes and the 12 static ones the LiDAR detector can name) is sent once, with a
// realistic size. Each model is normalised to the unit box, so the instance's world bounding box must equal l x w x h and sit on z = 0.
// (A model that failed to load falls back to a procedural shape, which is also boxed: hence the explicit "no fallback warning" check.)
// Also: no Kenney GLB is drawn transposed (its long axis along the box width), the lead-vehicle gap follows the yaw, and the class
// hysteresis (5 consistent frames) works for a static class.
const S17_CLASSES = [   // [class, l, w, h]; uniform = scaled evenly by height ('h') or length ('l'), so only that one dimension is exact
  ['car', 4.6, 1.9, 1.5], ['suv', 4.9, 2.0, 1.8], ['van', 5.2, 2.0, 2.0], ['truck', 8.5, 2.5, 3.3], ['bus', 11.5, 2.55, 3.3],
  ['motorcycle', 2.1, 0.8, 1.5], ['bicycle', 1.8, 0.6, 1.7, 'l'], ['pedestrian', 0.6, 0.6, 1.75, 'h'], ['cone', 0.4, 0.4, 0.7], ['unknown', 1.5, 1.5, 1.5],
  ['tree', 3, 3, 5], ['bush', 1.5, 1.5, 1], ['pole', 0.3, 0.3, 4], ['bench', 1.6, 0.5, 0.8], ['wall', 5, 0.4, 2.5], ['building', 8, 6, 8],
  ['fence', 3, 0.15, 1.2], ['barrier', 1.8, 0.4, 0.9], ['bin', 0.7, 0.7, 1.1], ['planter', 1, 1, 0.6], ['sign', 0.5, 0.1, 2.2], ['bollard', 0.25, 0.25, 0.9],
];
const S17_GLB = ['car', 'suv', 'van', 'truck', 'cone', 'bench', 'barrier', 'bin', 'planter', 'fence', 'sign'];   // classes with a normalised GLB scaled to the box (a tree and a bush are instanced crowns: S20)

async function s17EveryClass() {
  scenario = 'S17';
  await resetFrameErrors();
  await setLive('null');
  await page(`__viz.setView(0); return true;`);
  // wait for objects left by earlier scenarios to fade out
  await page(`return await __t.until(() => __viz.objs.size === 0, 3000);`);
  const rows = S17_CLASSES.map(([cls, l, w, h], i) => ({ id: 's17-' + cls, cls, x: 8 + (i % 6) * 14, y: -24 + Math.floor(i / 6) * 14, yaw: 0, l, w, h, vx: 0, vy: 0 }));
  const r = await page(`
    const rows = ${j(rows)}, ids = rows.map((r) => r.id);
    const msg = { ego: { speed: 0 }, objects: rows, lanes: [], path: [], lights: [] };
    __viz.ingest(msg);
    __t.live = () => __viz.ingest(msg);
    await __t.waitFrames(30, 1200);
    __t.live = null;
    const V = __viz.camera.position.constructor;
    const out = { size: __viz.objs.size, boxes: {}, cls: {}, stretch: {}, errs: __t.errs.slice() };
    for (const r of rows) {
      const o = __viz.objs.get(r.id);
      if (!o) continue;
      out.cls[r.id] = o.cls;
      o.inst.holder.updateMatrixWorld(true);
      const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
      const M4 = o.inst.holder.matrixWorld.constructor;
      o.inst.model.traverse((m) => {
        if (!m.isMesh) return;
        m.geometry.computeBoundingBox();
        const b = m.geometry.boundingBox;
        // a tree or bush is instanced (crowns): the world matrices are the instances' own, not the mesh's
        const mats = m.isInstancedMesh ? Array.from({ length: m.count }, (_, i) => { const im = new M4(); m.getMatrixAt(i, im); return im.premultiply(m.matrixWorld); }) : [m.matrixWorld];
        for (const W of mats) for (const x of [b.min.x, b.max.x]) for (const y of [b.min.y, b.max.y]) for (const z of [b.min.z, b.max.z]) {
          const p = new V(x, y, z).applyMatrix4(W);
          lo[0] = Math.min(lo[0], p.x - r.x); lo[1] = Math.min(lo[1], p.y - r.y); lo[2] = Math.min(lo[2], p.z);
          hi[0] = Math.max(hi[0], p.x - r.x); hi[1] = Math.max(hi[1], p.y - r.y); hi[2] = Math.max(hi[2], p.z);
        }
      });
      out.boxes[r.id] = { lo, hi };
      // model -> holder (scale 1 / the model's own extents, in the box frame). The box sets l, w, h, so the stretch per axis is l / ex ...
      const hold = o.inst.model.children[0], s = hold && hold.scale;
      if (s) { const ex = 1 / s.x, ey = 1 / s.y, ez = 1 / s.z; out.stretch[r.id] = { ex, ey, ez }; }
    }
    return out;`);
  check(`all ${S17_CLASSES.length} objects were created`, r.size === S17_CLASSES.length && S17_CLASSES.every(([c]) => r.cls['s17-' + c]), `size=${r.size} ${j(r.cls)}`);
  check('every object has the class it was sent with (aliases off)', S17_CLASSES.every(([c]) => r.cls['s17-' + c] === c), j(r.cls));
  check('no "failed, using fallback" warning was logged (every GLB loaded)', consoleLines(/failed, using fallback/, 'console.warning') === 0,
    consoleLog.filter((m) => /failed, using fallback/.test(m.text)).map((m) => m.text.slice(0, 120)).join(' | '));
  const near = (a, b, tol) => Math.abs(a - b) <= tol * Math.abs(b) + 1e-3;
  const bad = [], badZ = [], badC = [];
  for (const [cls, l, w, h, uni] of S17_CLASSES) {
    const b = r.boxes['s17-' + cls];
    if (!b) { bad.push(cls + ': no box'); continue; }
    const ext = [b.hi[0] - b.lo[0], b.hi[1] - b.lo[1], b.hi[2] - b.lo[2]];
    const dims = [l, w, h];
    const exact = uni === 'h' ? [2] : uni === 'l' ? [0] : [0, 1, 2];
    if (!exact.every((k) => near(ext[k], dims[k], 0.05))) bad.push(`${cls}: ${ext.map((v) => v.toFixed(3)).join(' x ')} wanted ${dims.join(' x ')}`);
    if (Math.abs(b.lo[2]) > 0.01 * h + 1e-3) badZ.push(`${cls}: z min ${b.lo[2].toFixed(3)}`);
    // centred on the object's position (in x, y)
    if (!uni && (Math.abs((b.lo[0] + b.hi[0]) / 2) > 0.05 * l + 1e-3 || Math.abs((b.lo[1] + b.hi[1]) / 2) > 0.05 * w + 1e-3)) badC.push(`${cls}: centre ${((b.lo[0] + b.hi[0]) / 2).toFixed(3)}, ${((b.lo[1] + b.hi[1]) / 2).toFixed(3)}`);
  }
  check('each instance bounding box equals l x w x h within 5% (boxed classes; pedestrian by height, bicycle by length)', bad.length === 0, bad.join(' | '));
  check('each instance stands on z = 0 (min z within 1% of h)', badZ.length === 0, badZ.join(' | '));
  check('each boxed instance is centred on its x, y', badC.length === 0, badC.join(' | '));
  const pole = r.boxes['s17-pole'];
  check('the pole (shaft + lamp head) is no wider than its 0.3 x 0.3 box and no taller than 4.0 m', pole && pole.hi[0] - pole.lo[0] <= 0.3 * 1.01 && pole.hi[1] - pole.lo[1] <= 0.3 * 1.01 && pole.hi[2] <= 4.0 * 1.01, j(pole));
  // the procedural builders (pole with its lamp head, bollard, wall, building, bus, unknown) draw inside the unit box by themselves: the final
  // fit to the box has nothing to squeeze (the old pole head made a 0.3 x 0.3 x 4 pole 0.48 x 0.48 x 5.5 before the fit)
  const outside = ['pole', 'bollard', 'wall', 'building', 'bus', 'unknown'].filter((c) => { const e = r.stretch['s17-' + c]; return !e || [e.ex, e.ey, e.ez].some((v) => Math.abs(v - 1) > 0.01); });
  check('the procedural pole, bollard, wall, building, bus and unknown builders already fit the unit box (no squeeze needed)', outside.length === 0, outside.map((c) => c + ' ' + j(r.stretch['s17-' + c])).join(' | '));
  // no GLB drawn transposed: with the model's extents (ex along l, ey along w, ez along h), swapping ex and ey must not look better
  const distortion = (ex, ey, ez, l, w, h) => { const s = [l / ex, w / ey, h / ez]; return Math.max(...s) / Math.min(...s); };
  const transposed = [];
  for (const cls of S17_GLB) {
    const e = r.stretch['s17-' + cls], [, l, w, h] = S17_CLASSES.find((c) => c[0] === cls);
    if (!e) { transposed.push(cls + ': no holder'); continue; }
    const mine = distortion(e.ex, e.ey, e.ez, l, w, h), swapped = distortion(e.ey, e.ex, e.ez, l, w, h);
    info(`${cls}: model extents ${e.ex.toFixed(3)} x ${e.ey.toFixed(3)} x ${e.ez.toFixed(3)}, distortion ${mine.toFixed(2)} (turned the other way: ${swapped.toFixed(2)})`);
    if (mine > swapped * 1.001) transposed.push(`${cls}: ${mine.toFixed(2)} vs ${swapped.toFixed(2)}`);
  }
  check('no GLB class is drawn transposed (its long side is along l, not w)', transposed.length === 0, transposed.join(' | '));
  const bench = r.stretch['s17-bench'], fence = r.stretch['s17-fence'];
  check('the bench and the wall fence are far less distorted than a 1:5 stretch (long raw X mapped to l)', bench && fence && distortion(bench.ex, bench.ey, bench.ez, 1.6, 0.5, 0.8) < 3 && distortion(fence.ex, fence.ey, fence.ez, 3, 0.15, 1.2) < 3,
    j([bench, fence]));
  const s = await page(`return __t.snap();`);
  check('no page errors: frameErrors 0, nothing non-finite, no errors in the live loop, no exception logged', s.frameErrors === 0 && s.badFields.length === 0 && s.errs.length === 0 && r.errs.length === 0 && !consoleLog.some((m) => m.kind === 'exception' && m.scenario === 'S17'),
    `${s.frameErrors} ${s.lastFrameError} ${j(s.badFields)} ${j(s.errs)}`);

  // class hysteresis for a static class: tree -> structure (an alias of wall) needs 5 consistent frames
  const h = await page(`
    const mk = (cls) => ({ ego: { speed: 0 }, objects: [{ id: 'sw', cls, x: 15, y: 0, yaw: 0, l: 5, w: 0.4, h: 2.5, vx: 0, vy: 0 }], lanes: [], path: [], lights: [] });
    const rec = { cls: [], inst: [], insts: [] };
    for (let k = 0; k < 4; k++) __viz.ingest(mk('tree'));              // starts as a tree
    const o = __viz.objs.get('sw'); const treeInst = o.inst;
    rec.start = o.cls;
    for (let k = 1; k <= 6; k++) { __viz.ingest(mk('structure')); rec.cls.push(o.cls); rec.inst.push(o.inst === treeInst ? 'tree-instance' : 'new-instance'); }
    rec.treeDetached = treeInst.holder.parent === null;
    for (let k = 0; k < 4; k++) __viz.ingest(mk('tree')); rec.afterTree = o.cls;   // wall -> tree needs 5 frames as well: still a wall after 4
    return rec;`);
  check('tree -> structure: still a tree for 4 frames, a wall on the 5th', j(h.cls) === j(['tree', 'tree', 'tree', 'tree', 'wall', 'wall']) && h.start === 'tree', j(h));
  check('the instance is swapped exactly then, and the old tree instance is removed from the scene', j(h.inst) === j(['tree-instance', 'tree-instance', 'tree-instance', 'tree-instance', 'new-instance', 'new-instance']) && h.treeDetached === true, j(h));
  check('and back: 4 frames of "tree" do not switch a wall back', h.afterTree === 'wall', j(h));

  // lead object follows the heading: a wall across the road (yaw 90 deg) counts by its width on the road
  const leadOf = (objects) => page(`
    const objects = ${j(objects)};
    const msg = { ego: { speed: 0, length: 4.7, width: 1.95 }, objects, lanes: [], path: [], lights: [] };
    __viz.ingest(msg); __t.live = () => __viz.ingest(msg);
    await __t.waitFrames(25, 800);
    __t.live = null;
    const el = document.getElementById('lead');
    return { shown: el.style.display === 'block', text: el.textContent };`);
  await page(`__t.live = null; return await __t.until(() => __viz.objs.size === 0, 3000);`);
  const wall = (extra) => ({ id: 'lw', cls: 'wall', x: 20, y: 0, yaw: 0, l: 5, w: 0.4, h: 2.5, vx: 0, vy: 0, ...extra });
  const a = await leadOf([wall({ yaw: Math.PI / 2 })]);
  check('wall across the road (yaw 90 deg, 5 x 0.4 m at x = 20): gap = 20 - 0.2 - 2.35 = 17 m (not 15 m from l = 5)', a.shown && a.text === '17 m', j(a));
  await page(`return await __t.until(() => __viz.objs.size === 0, 3000);`);
  const b = await leadOf([wall({ yaw: 0 })]);
  check('the same wall along the road (yaw 0): gap = 20 - 2.5 - 2.35 = 15 m (unchanged)', b.shown && b.text === '15 m', j(b));
  await page(`return await __t.until(() => __viz.objs.size === 0, 3000);`);
  const c = await leadOf([wall({ yaw: Math.PI / 2, y: 3 })]);
  check('a wall across the road whose centre is 3 m to the side still blocks the corridor (it reaches y = 0.5)', c.shown && c.text === '17 m', j(c));
  await page(`return await __t.until(() => __viz.objs.size === 0, 3000);`);
  const d = await leadOf([wall({ yaw: 0, y: 3 })]);
  check('the same wall lying along the road at y = 3 does not (it is 2.8 m clear of the corridor)', d.shown === false, j(d));
  await page(`return await __t.until(() => __viz.objs.size === 0, 3000);`);
  const e = await leadOf([wall({ yaw: Math.PI / 2, y: 4.2 })]);
  check('a crossing wall centred 4.2 m aside (reaches y = 1.7 > 1.0): not in the corridor', e.shown === false, j(e));
  await page(`return await __t.until(() => __viz.objs.size === 0, 3000);`);
  const s2 = await page(`return __t.snap();`);
  check('no frame errors after the lead checks', s2.frameErrors === 0 && s2.errs.length === 0, `${s2.frameErrors} ${j(s2.errs)}`);
}

// ------------------------------------------------------------------------------------------------ S18: side-by-side camera video
async function s18Video() {
  scenario = 'S18';
  const base = `http://127.0.0.1:${HTTP_PORT}/index.html?ws=ws://127.0.0.1:${WS_PORT}${SEDAN_EGO}`;
  const load = async (query) => {
    await cdp.send('Page.navigate', { url: base + query });
    await waitFor(() => page('return window.__ready === true;', 5000), 40000, 'window.__ready');
    await page(HELPERS);
  };
  const state = `
    const alphaAt = (cv) => { const t = document.createElement('canvas'); t.width = t.height = 1; const g = t.getContext('2d', { willReadFrequently: true }); g.drawImage(cv, cv.width >> 1, cv.height >> 1, 1, 1, 0, 0, 1, 1); return g.getImageData(0, 0, 1, 1).data[3]; };
    const v = document.getElementById('view'), i = document.getElementById('vid'), c = document.getElementById('c'), vp = document.getElementById('video');
    return { cls: document.body.className, viewLeft: v.getBoundingClientRect().left, viewW: v.getBoundingClientRect().width, win: innerWidth,
      canvasW: c.clientWidth, bufW: c.width, viewH: v.getBoundingClientRect().height, vidDisplay: getComputedStyle(vp).display, nat: i.width, vis: (i.width > 300 && alphaAt(i) > 0) ? 'visible' : 'hidden',
      note: document.getElementById('vidnote').textContent, help: document.getElementById('help').textContent, info: __viz.video(),
      aspect: __viz.camera.aspect };`;

  // no ?video: nothing changes, B does nothing, the help line does not offer it
  await load('');
  let r = await page(state);
  check('without ?video the page is as before: no panel, 3D view full width, help line has no B', r.cls === '' && r.vidDisplay === 'none' && r.viewLeft === 0 && r.viewW === r.win && !/B: video/.test(r.help), j(r));
  await pressKey('b');
  r = await page(state);
  check('B without a video source does nothing', r.cls === '' && r.info.url === null && r.info.shown === false, j(r));

  // a picture the test server has: panel shown, 3D view in the right half, picture loaded and polled
  const pic = encodeURIComponent(`http://127.0.0.1:${HTTP_PORT}/models/Textures/colormap.png`);
  await load(`&video=${pic}`);
  await waitFor(() => page(`return __viz.video().fetched >= 3 && document.getElementById('vid').width > 300;`, 3000), 8000, 'the video picture');
  r = await page(state);
  check('with ?video the panel is shown and the 3D view is the right half of the page', /video/.test(r.cls) && r.vidDisplay === 'block' && Math.abs(r.viewLeft - r.win / 2) <= 1 && Math.abs(r.viewW - r.win / 2) <= 1, j(r));
  check('the picture is loaded and visible, the label says camera video', r.nat > 0 && r.vis === 'visible' && /^camera video/.test(r.note), j(r));
  check('the renderer and camera follow the narrower view (canvas width = view width, aspect = w / h)', Math.abs(r.canvasW - r.viewW) <= 1 && Math.abs(r.aspect - r.viewW / r.viewH) < 0.02, j(r));
  check('the help line offers B', /B: video/.test(r.help), r.help);
  const n1 = (await page(state)).info.fetched; await new Promise((x) => setTimeout(x, 700)); const n2 = (await page(state)).info.fetched;
  check('the picture is polled about 8 times a second, one request at a time (3 to 12 in 0.7 s)', n2 - n1 >= 3 && n2 - n1 <= 12, `${n1} -> ${n2}`);

  await pressKey('b');
  r = await page(state);
  check('B hides the panel: 3D view back to full width', r.cls === '' && r.vidDisplay === 'none' && r.viewLeft === 0 && Math.abs(r.viewW - r.win) <= 1 && r.info.shown === false, j(r));
  const n3 = r.info.fetched; await new Promise((x) => setTimeout(x, 600));
  check('and polling stops while hidden', (await page(state)).info.fetched - n3 <= 1, `${n3}`);
  await pressKey('b');
  await waitFor(() => page(`return __viz.video().shown && __viz.video().fetched > ${n3} + 1;`, 3000), 6000, 'polling to resume');
  r = await page(state);
  check('B shows it again and polling resumes', /video/.test(r.cls) && r.info.shown === true, j(r));

  // , and . move the requested moment by 20 ms, and the request carries it
  r = await page(state);
  check('no lag was asked for before the keys are used (the source keeps its own default)', r.info.lag === null && /^camera video \(B: hide/.test(r.note), j(r));
  await pressKey('.'); await pressKey('.'); await pressKey('.');
  r = await page(state);
  check('. three times: lag 0.02 s (from the -0.04 s default, +0.02 each), shown in the label', r.info.lag === 0.02 && /lag 0\.02 s/.test(r.note), j(r));
  await pressKey(',');
  r = await page(state);
  check(', once: 0.00 s', r.info.lag === 0 && /lag 0\.00 s/.test(r.note), j(r));
  for (let k = 0; k < 110; k++) await pressKey(',');
  check('the lag is limited to -2 s', (await page(state)).info.lag === -2, j((await page(state)).info));
  await load(`&video=${pic}&lag=0.4`);
  await waitFor(() => page(`return document.getElementById('vid').width > 300;`, 3000), 8000, 'the picture with a start lag');
  r = await page(state);
  check('&lag= in the page address sets the starting lag', r.info.lag === 0.4, j(r.info));

  // a source that has no picture (404 here, 204 from the replay tool before the camera starts): panel stays, picture hidden, says so
  await load(`&video=${encodeURIComponent(`http://127.0.0.1:${HTTP_PORT}/no-such-picture.jpg`)}`);
  await waitFor(() => page(`return /no camera picture/.test(document.getElementById('vidnote').textContent);`, 3000), 8000, 'the no-picture note');
  r = await page(state);
  check('no picture available: the picture is hidden, the note says so, the 3D view still works', r.vis === 'hidden' && /no camera picture/.test(r.note) && r.vidDisplay === 'block', j(r));

  // only http(s) addresses are used
  for (const bad of ['javascript:alert(1)', 'file:///c:/x.jpg', 'data:image/png;base64,AAAA']) {
    await load(`&video=${encodeURIComponent(bad)}`);
    r = await page(state);
    check(`?video=${bad.slice(0, 20)} is ignored: no panel, no request, no B in the help line`, r.cls === '' && r.info.url === null && r.vidDisplay === 'none' && !/B: video/.test(r.help), j(r));
  }
  const errs = await page(`return __t.snap();`);
  check('no frame errors in S18', errs.frameErrors === 0 && errs.errs.length === 0, `${errs.frameErrors} ${j(errs.errs)}`);
}

// ------------------------------------------------------------------------------------------------ S19: structures
async function s19Structures() {
  scenario = 'S19';
  // a fresh page (S18 leaves a ?video= page behind)
  await cdp.send('Page.navigate', { url: `http://127.0.0.1:${HTTP_PORT}/index.html?ws=ws://127.0.0.1:${WS_PORT}${SEDAN_EGO}` });
  await waitFor(() => page('return window.__ready === true;', 5000), 40000, 'window.__ready');
  await page(HELPERS);
  await page(`
    window.__s = {};
    __s.PATH = [[0, 0], [20, 0], [40, 0], [60, 0]];
    __s.msg = (o) => Object.assign({ ego: { speed: 0, length: 4.7, width: 1.95 }, objects: [], lanes: [], path: __s.PATH, lights: [], points: [], structures: [] }, o);
    __s.feed = (m) => { __viz.ingest(m); __t.live = () => __viz.ingest(m); };
    __s.stop = async () => { __t.live = null; return await __t.until(() => __viz.structures.count === 0 && __viz.objs.size === 0, 8000); };
    __s.RING = [[20, -4], [30, -4], [30, 4], [20, 4]];                // counter-clockwise footprint, 10 x 8 m
    __s.WALL = [[10, 12], [18, 13], [26, 12.5], [34, 13]];
    __s.geoms = () => __viz.renderer.info.memory.geometries;
    __s.meshes = () => { let m = 0, l = 0; __viz.structures.group.traverse((o) => { if (o.isMesh) m++; if (o.isLineLoop) l++; }); return { meshes: m, lines: l, groups: __viz.structures.group.children.length }; };
    return true;`);
  const gone = () => page(`return await __s.stop();`);

  // --- 1. a ring and a polyline are drawn
  const base = await page(`await __s.stop(); await __t.waitFrames(5); return { geoms: __s.geoms(), tex: __viz.renderer.info.memory.textures };`);
  await page(`__s.feed(__s.msg({ structures: [
    { id: 7, h: 12, closed: true, pts: __s.RING },
    { id: 8, h: 3, t: 0.5, closed: false, pts: __s.WALL } ] })); return true;`);
  await page(`return await __t.until(() => __viz.structures.count === 2 && __viz.structures.get(7).a === 1 && __viz.structures.get(8).a === 1, 4000);`);
  await page(`return await __t.waitFrames(10, 300);`);
  const r1 = await page(`
    const ring = __viz.structures.get(7), wall = __viz.structures.get(8), sn = __t.snap();
    __t.live = null;                                    // the lane and path ribbons are rebuilt (disposed, uploaded again) with every message: count the geometries when no message is in flight
    await __t.waitFrames(2);
    return { ring, wall, in3d: __s.meshes(), geoms: __s.geoms(), snap: { pill: sn.pill, badTotal: sn.badTotal, frameErrors: sn.frameErrors, errs: sn.errs, hasData: sn.hasData } };`);
  check('a closed ring and an open polyline are alive (2 structures) and fully faded in', __num(r1.ring && r1.ring.a) === 1 && __num(r1.wall && r1.wall.a) === 1, j([r1.ring && r1.ring.a, r1.wall && r1.wall.a]));
  check('each is ONE mesh with one top line in the scene (2 groups, 2 meshes, 2 line loops)', j(r1.in3d) === j({ meshes: 2, lines: 2, groups: 2 }), j(r1.in3d));
  check('the ring has 4 corners (5 x 4 = 20 vertices in its prism); the polyline 4 points as a 2 x 4 strip (5 x 8 = 40)', r1.ring.n === 4 && r1.ring.closed === true && r1.ring.node.vertices === 20 && r1.wall.n === 4 && r1.wall.closed === false && r1.wall.node.vertices === 40, j([r1.ring.n, r1.ring.node.vertices, r1.wall.n, r1.wall.node.vertices]));
  check('they are visible and nearly opaque (side opacity about 0.82)', r1.ring.visible && r1.wall.visible && r1.ring.node.opacity > 0.75 && r1.wall.node.opacity > 0.75, j([r1.ring.node.opacity, r1.wall.node.opacity]));
  check('the GPU geometry count grew by 4 (a body and a line per structure)', r1.geoms - base.geoms === 4, `${base.geoms} -> ${r1.geoms}`);
  check('the drawn heights are the sent ones (12 and 3) and the thickness of the wall 0.5', r1.ring.h === 12 && r1.wall.h === 3 && r1.wall.t === 0.5, j([r1.ring.h, r1.wall.h, r1.wall.t]));
  check('the status pill is LIVE without DATA ERRORS and nothing was counted as bad data', /LIVE/.test(r1.snap.pill) && !/DATA ERRORS/.test(r1.snap.pill) && r1.snap.badTotal === 0, `${r1.snap.pill} bad=${r1.snap.badTotal}`);
  check('no frame errors, no errors in the live loop', r1.snap.frameErrors === 0 && r1.snap.errs.length === 0, j(r1.snap.errs));
  // the drawn corners are where they were sent (ego speed 0: nothing moves)
  const err1 = r1.ring.drawn.reduce((m, p, i) => Math.max(m, Math.hypot(p[0] - [[20, -4], [30, -4], [30, 4], [20, 4]][i][0], p[1] - [[20, -4], [30, -4], [30, 4], [20, 4]][i][1])), 0);
  check('the ring is drawn on its sent corners (within 1 cm)', err1 < 0.01, `${err1}`);

  // --- 2. the feed drops them: they hold, fade out and are removed; the GPU memory is released
  const f = await page(`
    __t.live = null;
    const t0 = performance.now(), rec = [];
    await __t.until(() => { rec.push([performance.now() - t0, __viz.structures.get(7) ? __viz.structures.get(7).a : null, __viz.structures.count]); return __viz.structures.count === 0; }, 6000);
    const ok = __viz.structures.count === 0;
    await __t.waitFrames(5);
    return { rec, ok, tEnd: performance.now() - t0, geoms: __s.geoms(), in3d: __s.meshes() };`);
  const firstDim = f.rec.find((q) => q[1] !== null && q[1] < 0.999), mono = f.rec.every((q, i, a) => i === 0 || q[1] === null || a[i - 1][1] === null || q[1] <= a[i - 1][1] + 1e-9);
  check('after the last message: stays fully drawn for about 0.35 s (the hold), then fades', firstDim && firstDim[0] > 250 && firstDim[0] < 900, j(firstDim));
  check('the fade only goes down', mono);
  check('it is removed within about 0.85 s (hold 0.35 + fade 0.5), by 3 s at the latest', f.ok && f.tEnd > 500 && f.tEnd < 3000, `${Math.round(f.tEnd)} ms`);
  check('the scene is empty and the GPU geometry count is back to the baseline', f.in3d.groups === 0 && f.geoms === base.geoms, j([f.in3d, base.geoms, f.geoms]));

  // --- 3. a message that is missing for 0.3 s (two lost messages at 10 Hz) does not dim a structure
  const hold = await page(`
    const m = __s.msg({ structures: [{ id: 7, h: 12, closed: true, pts: __s.RING }] });
    __s.feed(m); await __t.until(() => __viz.structures.get(7) && __viz.structures.get(7).a === 1, 3000);     // 10 Hz-ish (every frame) until it is in
    __t.live = null;
    let min = 1; const t0 = performance.now(); __viz.ingest(m);
    const timer = setInterval(() => __viz.ingest(m), 300);                 // a message every 0.30 s: two lost at 10 Hz
    await __t.until(() => { min = Math.min(min, __viz.structures.get(7).a); return performance.now() - t0 > 1600; }, 4000);
    clearInterval(timer);
    return { min };`);
  check('messages 0.30 s apart (two lost at 10 Hz): the structure never dims', hold.min === 1, j(hold));
  check('(all of them gone again)', await gone());

  // --- 4. hostile input
  const before = await page(`return { bad: __viz.world.badTotal, kinds: Object.assign({}, __viz.world.badKinds), fe: __viz.world.frameErrors };`);
  const hostile = await page(`
    const ring = (id) => ({ id, h: 5, closed: true, pts: __s.RING });
    const many = Array.from({ length: 100 }, (_, i) => ({ id: 100 + i, h: 4, closed: false, pts: [[10 + i * 0.1, -20 + i], [30, -20 + i]] }));
    const bigPts = Array.from({ length: 200 }, (_, i) => [i * 0.5, 20 + Math.sin(i)]);
    __viz.ingest(__s.msg({ structures: [ring(1), ring(1), { id: 2, h: 5, closed: false, pts: [[10, 5], [NaN, 6], [30, 7]] }, { id: 3, h: 5, closed: false, pts: bigPts },
      { id: 4, h: 'tall', closed: false, pts: [[1, 1], [2, 2]] }, { id: 5, h: 5, closed: false, pts: [[10, 5], [10, 5]] }, ...many ] }));
    __viz.ingest(__s.msg({ structures: 'not a list' }));
    __viz.ingest(__s.msg({ structures: { 0: ring(9) } }));
    __s.feed(__s.msg({ structures: [ring(1), ring(1), { id: 2, h: 5, closed: false, pts: [[10, 5], [NaN, 6], [30, 7]] }, { id: 3, h: 5, closed: false, pts: bigPts }, ...many] }));
    await __t.waitFrames(30, 800);
    const sn = __t.snap(), w = __viz.world;
    return { count: __viz.structures.count, has1: __viz.structures.get(1) !== null, snap: sn, bad: w.badTotal, kinds: Object.assign({}, w.badKinds), fe: w.frameErrors, lfe: w.lastFrameError };`);
  const added = (k) => (hostile.kinds[k] || 0) - (before.kinds[k] || 0);
  check('hostile structures: the NaN vertex, the 200 vertices, the bad height and the duplicate id are counted per kind', added('structure_pts') >= 2 && added('structure_item') >= 1 && added('structure_duplicate') >= 1 && added('structures') >= 1, j(hostile.kinds));
  check('100 structures sent at once: the cap is counted (structure_too_many) and no more than 64 are alive', added('structure_too_many') >= 1 && hostile.count <= 64 && hostile.count >= 30, `count ${hostile.count} ${j(hostile.kinds)}`);
  check('the valid structure in the same message is still drawn (id 1, once)', hostile.has1 && hostile.count > 0, j(hostile));
  check('the pill says DATA ERRORS (and is still LIVE), the bad counter rose', /DATA ERRORS/.test(hostile.snap.pill) && /LIVE/.test(hostile.snap.pill) && hostile.bad > before.bad, hostile.snap.pill);
  check('no frame errors, nothing non-finite, no errors in the live loop', hostile.fe === before.fe && hostile.snap.camFinite && hostile.snap.errs.length === 0 && !hostile.lfe, j([hostile.fe, hostile.lfe, hostile.snap.errs]));
  check('no structure was dropped by an exception (no structure_ingest / frame / lead kinds)', ['structure_ingest', 'structure_frame', 'structure_lead'].every((k) => !hostile.kinds[k]), j(hostile.kinds));
  check('the one that sanitizes but has no shape (two equal points) is counted as structure_degenerate by the viewer', added('structure_degenerate') >= 1, j(hostile.kinds));
  check('(the hostile feed fades out)', await gone());
  const gm = await page(`await __t.waitFrames(5); return { geoms: __s.geoms(), in3d: __s.meshes() };`);
  check('and the GPU geometry count is back to the baseline', gm.geoms === base.geoms && gm.in3d.groups === 0, j([gm, base.geoms]));

  // --- 5. 300 messages with changing ids and changing shapes: nothing leaks
  const leak = await page(`
    const rec = { maxLive: 0, maxGeoms: 0 };
    for (let k = 0; k < 300; k++) {
      const list = [];
      for (let q = 0; q < 3; q++) {
        const id = k * 3 + q, closed = (k + q) % 2 === 0, n = closed ? 3 + ((k + q) % 6) : 2 + ((k * 7 + q) % 8);
        const pts = closed ? Array.from({ length: n }, (_, i) => [15 + q * 20 + Math.cos(i / n * 6.283) * 6, -10 + k % 5 + Math.sin(i / n * 6.283) * 6])
                           : Array.from({ length: n }, (_, i) => [10 + i * 3 + q * 5, 14 + q * 3 + (i % 2) * 0.6]);
        list.push({ id, h: 3 + (k % 7), closed, t: 0.3 + (k % 4) * 0.1, pts });
      }
      __viz.ingest(__s.msg({ ego: { speed: 9 + (k % 5), length: 4.7, width: 1.95, yaw_rate: ((k % 9) - 4) * 0.05 }, structures: list }));
      if (k % 2 === 1) await __t.waitFrames(1);
      rec.maxLive = Math.max(rec.maxLive, __viz.structures.count); rec.maxGeoms = Math.max(rec.maxGeoms, __s.geoms());
    }
    rec.bad = __viz.world.badTotal; rec.fe = __viz.world.frameErrors;
    return rec;`);
  check('300 messages (900 different ids, 3..8 corners, rings and polylines): never more than 128 structures alive', leak.maxLive <= 128 && leak.maxLive >= 3, j(leak));
  check('(they all fade out)', await gone());
  const after = await page(`await __t.waitFrames(5); const s = __t.snap(); return { geoms: __s.geoms(), tex: __viz.renderer.info.memory.textures, in3d: __s.meshes(), fe: s.frameErrors, errs: s.errs };`);
  check('afterwards the GPU geometry count is back to the baseline and the structure group is empty', after.geoms === base.geoms && after.in3d.groups === 0, j([after, base.geoms]));
  check('textures unchanged, no frame errors, no errors in the live loop', after.tex === base.tex && after.fe === leak.fe && after.errs.length === 0, j([after.tex, base.tex, after.fe, leak.fe]));

  // --- 6. lead gap and warning tint: a wall across the planned path is the lead whether it is a box or a structure
  const lead = (extra, wait = 1500) => page(`
    __s.feed(__s.msg(${j(extra)}));
    await __t.waitFrames(25, ${wait});
    const el = document.getElementById('lead');
    const st = [...__viz.structures.ids].map((id) => __viz.structures.get(id)), ob = [...__viz.objs.values()];
    const r = { shown: el.style.display === 'block', text: el.textContent, cls: el.className,
      sTint: st.map((s) => [s.id, s.warn.level, ...s.warn.tint.map((v) => +v.toFixed(2))]), oTint: ob.map((o) => [o.id, o.targetWarn, +o.tint.r.toFixed(2), +o.tint.g.toFixed(2), +o.tint.b.toFixed(2)]) };
    await __s.stop();
    return r;`);
  const gap = (r) => Number.parseFloat(r.text);
  const wallBox = { id: 'wb', cls: 'wall', x: 15, y: 0, yaw: Math.PI / 2, l: 12, w: 0.4, h: 3, vx: 0, vy: 0 };
  const wallStruct = { id: 11, h: 3, t: 0.4, closed: false, pts: [[15, -6], [15, 6]] };
  for (const [speed, cls, level, tint] of [[12, 'red', 2, [1, 0.5, 0.45]], [4, 'amber', 1, [1, 0.8, 0.45]], [0, '', 0, [1, 1, 1]]]) {
    const ego = { speed, length: 4.7, width: 1.95 };
    const b = await lead({ ego, objects: [wallBox] });
    const w = await lead({ ego, structures: [wallStruct] });
    check(`ego ${speed} m/s, wall across the path at x = 15: the wall as a box shows the label (${b.text}, "${b.cls}")`, b.shown && b.cls === cls && b.oTint[0][1] === level, j(b));
    check(`... and the same wall as a structure shows the same label (${w.text}) within 1 m, the same colour class "${cls}" and the same tint`,
      w.shown && w.cls === b.cls && Math.abs(gap(w) - gap(b)) <= 1 && w.sTint[0][1] === level && w.sTint[0].slice(2).every((v, i) => Math.abs(v - tint[i]) < 0.03) && b.oTint[0].slice(2).every((v, i) => Math.abs(v - tint[i]) < 0.03), j([b, w]));
    if (speed === 0) check('at speed 0 the gap is 15 - 0.2 - 2.35 = 12.45 m for both ("12 m")', b.text === '12 m' && w.text === '12 m', j([b.text, w.text]));
  }
  const ego12 = { speed: 12, length: 4.7, width: 1.95 };
  let r = await lead({ ego: ego12, structures: [{ id: 12, h: 3, closed: false, pts: [[10, 2.5], [40, 2.5]] }] });
  check('a wall beside the path (2.5 m to the side, along it) is never the lead: no label, no tint', r.shown === false && r.sTint[0][1] === 0 && r.sTint[0].slice(2).every((v) => v === 1), j(r));
  r = await lead({ ego: ego12, structures: [{ id: 13, h: 3, closed: false, pts: [[15, 3], [15, 12]] }] });
  check('a wall across the road that ends 3 m to the side (its strip stops at y = 3) is not the lead', r.shown === false && r.sTint[0][1] === 0, j(r));
  r = await lead({ ego: ego12, structures: [{ id: 14, h: 6, closed: true, pts: [[22, -4], [32, -4], [32, 4], [22, 4]] }] });
  check('a building footprint (ring) in the path: the lead at its near face, 22 - 2.35 = 19.65 m (read at speed, so a little less)', r.shown && /^(1\d|20) m$/.test(r.text) && r.sTint[0][1] >= 1, j(r));
  r = await lead({ ego: ego12, structures: [{ id: 15, h: 6, closed: true, pts: [[22, 6], [32, 6], [32, 14], [22, 14]] }, { id: 16, h: 3, closed: false, pts: [[10, 14], [40, 14]] }] });
  check('buildings beside the road (a ring and a long wall off the path): nobody is the lead', r.shown === false && r.sTint.every((q) => q[1] === 0), j(r));
  // a bending path: the corridor follows the path, not the x axis
  const bend = [[0, 0], [20, 0], [40, 6], [60, 12]];
  r = await lead({ ego: { speed: 0, length: 4.7, width: 1.95 }, path: bend, structures: [{ id: 17, h: 3, closed: false, pts: [[30, -3], [30, 1.5]] }] });
  check('a wall on the straight-ahead line that the BENDING path has already left (path y = 3 at x = 30) is not the lead', r.shown === false, j(r));
  r = await lead({ ego: { speed: 0, length: 4.7, width: 1.95 }, path: bend, structures: [{ id: 18, h: 3, closed: false, pts: [[30, 1], [30, 7]] }] });
  check('the same wall moved onto the bending path is the lead (30 - 0.2 - 2.35 = 27 m)', r.shown && r.text === '27 m', j(r));
  // an object and a structure: the nearer one is the lead; the other has no tint
  r = await lead({ ego: ego12, objects: [{ id: 'car', cls: 'car', x: 11, y: 0, yaw: 0, l: 4.6, w: 1.9, h: 1.5, vx: 0, vy: 0 }], structures: [wallStruct] });
  check('a car 4 m in front of a wall in the path: the car is the lead (tint on the car, none on the wall)', r.shown && r.oTint[0][1] >= 1 && r.sTint[0][1] === 0, j(r));
  r = await lead({ ego: ego12, objects: [{ id: 'car', cls: 'car', x: 35, y: 0, yaw: 0, l: 4.6, w: 1.9, h: 1.5, vx: 0, vy: 0 }], structures: [wallStruct] });
  check('a wall in front of a car: the wall is the lead (tint on the wall, none on the car)', r.shown && r.sTint[0][1] >= 1 && r.oTint[0][1] === 0, j(r));
  r = await lead({ ego: ego12 });
  check('no structure, no object: no label', r.shown === false, j(r));

  const fin = await page(`const s = __t.snap(); return { fe: s.frameErrors, errs: s.errs, bad: s.badKinds };`);
  check('no frame errors in S19 and no structure_lead / structure_frame errors were counted', fin.fe === 0 && fin.errs.length === 0 && !fin.bad.structure_lead && !fin.bad.structure_frame, j(fin));
}
const __num = (v) => (typeof v === 'number' ? v : NaN);

// ------------------------------------------------------------------------------------------------ S20: trees and bushes are crowns, not the box
// A foliage cluster arrives as one "tree" / "bush" box of any size (the old detector: 7 .. 17 m long) or as one box per crown (a detector that splits
// foliage). The viewer draws crowns of a bounded size (a tree 2.5 .. 10 m tall, 1.4 .. 5.6 m across; a bush 0.5 .. 2.2 m), ONE for a box of about one
// crown, a ROW along the long side for a long box (rows for a long and wide one, 55 at most), instanced (2 draw calls an object), with no footprint
// plate under a tree, a bush or a pole. Everything else keeps what it had: fade, the filter's dead band, disposal (instance buffers freed, the
// geometry count back to the baseline), the lead and its warning tint, and the cost of a scene with 60 trees. (The arithmetic is tested in Node: tests/trees.test.mjs.)
async function s20Foliage() {
  scenario = 'S20';
  await cdp.send('Page.navigate', { url: `http://127.0.0.1:${HTTP_PORT}/index.html?ws=ws://127.0.0.1:${WS_PORT}${SEDAN_EGO}` });
  await waitFor(() => page('return window.__ready === true;', 5000), 40000, 'window.__ready');
  await page(HELPERS);
  await page(`
    window.__f = {};
    __f.msg = (objects, o) => Object.assign({ ego: { speed: 0, length: 4.7, width: 1.95 }, objects, lanes: [], path: [], lights: [], points: [] }, o);
    __f.feed = (m) => { __viz.ingest(m); __t.live = () => __viz.ingest(m); };
    __f.stop = async () => { __t.live = null; return await __t.until(() => __viz.objs.size === 0, 8000); };
    __f.geoms = () => __viz.renderer.info.memory.geometries;
    __f.tree = (id, x, y, l, w, h, cls = 'tree', yaw = 0) => ({ id, cls, x, y, yaw, l, w, h, vx: 0, vy: 0 });
    // the crowns of one object, in its own frame: one entry per instance, read from the instance matrices and the real vertices of the model
    __f.crowns = (o) => {
      o.inst.holder.updateMatrixWorld(true);
      const M4 = o.inst.holder.matrixWorld.constructor, meshes = [];
      o.inst.model.traverse((m) => { if (m.isInstancedMesh) meshes.push(m); });
      const out = [], mat = new M4(), v = [0, 0, 0];
      const n = meshes.length ? meshes[0].count : 0;
      for (let i = 0; i < n; i++) {
        let zmax = -1e9, zmin = 1e9, cx = 0, cy = 0, r = 0;
        for (const m of meshes) {
          m.getMatrixAt(i, mat); const e = mat.elements, pos = m.geometry.getAttribute('position');
          cx = e[12]; cy = e[13];
          for (let k = 0; k < pos.count; k++) {
            const x = pos.getX(k), y = pos.getY(k), z = pos.getZ(k);
            const wx = e[0] * x + e[4] * y + e[8] * z + e[12], wy = e[1] * x + e[5] * y + e[9] * z + e[13], wz = e[2] * x + e[6] * y + e[10] * z + e[14];
            zmax = Math.max(zmax, wz); zmin = Math.min(zmin, wz); r = Math.max(r, Math.hypot(wx - e[12], wy - e[13]));
          }
        }
        out.push({ cx, cy, r, zmax, zmin });
      }
      return { n, parts: meshes.length, crowns: out, counts: meshes.map((m) => m.count) };
    };
    __f.settle = async (m, ms = 1500) => { __f.feed(m); await __t.waitFrames(30, ms); };
    return true;`);

  // --- 0. warm up (the first tree uploads its geometry to the GPU), then the baseline
  await page(`await __f.settle(__f.msg([__f.tree('w1', 15, 6, 3, 3, 5), __f.tree('w2', 20, -6, 1.5, 1.5, 1, 'bush')])); await __f.stop(); await __t.waitFrames(5); return true;`);
  const base = await page(`return { geoms: __f.geoms() };`);

  // --- 1. a lone tree and a lone bush: ONE crown each, of about the size of the box, in the model's proportions; no plate
  const a = await page(`
    await __f.settle(__f.msg([__f.tree('t1', 15, 6, 3, 3, 5), __f.tree('b1', 20, -6, 1.5, 1.5, 1, 'bush'), { id: 'p1', cls: 'pole', x: 25, y: 8, yaw: 0, l: 0.3, w: 0.3, h: 4, vx: 0, vy: 0 },
      { id: 'c1', cls: 'car', x: 30, y: -8, yaw: 0, l: 4.6, w: 1.9, h: 1.5, vx: 0, vy: 0 }]));
    const t = __viz.objs.get('t1'), b = __viz.objs.get('b1'), p = __viz.objs.get('p1'), c = __viz.objs.get('c1');
    const plates = (o) => { let n = 0; o.inst.holder.traverse((x) => { if (x.isLineLoop || (x.isMesh && !x.isInstancedMesh && x.geometry.type === 'PlaneGeometry')) n++; }); return n; };
    return { tree: __f.crowns(t), bush: __f.crowns(b), plates: { tree: plates(t), bush: plates(b), pole: plates(p), car: plates(c) }, foot: { tree: t.inst.foot, bush: b.inst.foot, pole: p.inst.foot, car: !!c.inst.foot },
      cls: [t.cls, b.cls], a: [t.a, b.a], modelScale: [t.inst.model.scale.x, t.inst.model.scale.y, t.inst.model.scale.z], errs: __t.snap().frameErrors };`);
  check('a 3 x 3 x 5 tree is ONE crown (in each of the 2 model parts: leaves, bark)', a.tree.n === 1 && a.tree.parts === 2 && j(a.tree.counts) === '[1,1]', j([a.tree.n, a.tree.parts, a.tree.counts]));
  const tc = a.tree.crowns[0];
  check('its crown is about 5 m tall and 2.9 m across (the oak\'s own proportions, one uniform scale), standing on z = 0 at the box centre',
    tc && tc.zmax > 4.8 && tc.zmax < 5.5 && Math.abs(tc.zmin) < 0.02 && tc.r > 1.2 && tc.r < 1.9 && Math.abs(tc.cx) < 0.01 && Math.abs(tc.cy) < 0.01, j(tc));
  check('the model group itself is not scaled to the box (scale 1, 1, 1): the box does not stretch the tree', j(a.modelScale) === '[1,1,1]', j(a.modelScale));
  const bc = a.bush.crowns[0];
  check('a 1.5 x 1.5 x 1 bush is ONE crown about 1 m tall and 1.5 m across', a.bush.n === 1 && bc && bc.zmax > 0.9 && bc.zmax < 1.2 && bc.r > 0.6 && bc.r < 1.0, j(a.bush));
  check('no footprint plate (no plane, no outline) under a tree, a bush or a pole; the car keeps its plate', a.plates.tree === 0 && a.plates.bush === 0 && a.plates.pole === 0 && a.plates.car >= 2 && a.foot.tree === null && a.foot.bush === null && a.foot.pole === null && a.foot.car === true, j([a.plates, a.foot]));
  check('they are faded in and drawn with the class they were sent with; no frame error', a.a[0] === 1 && a.a[1] === 1 && a.cls[0] === 'tree' && a.cls[1] === 'bush' && a.errs === 0, j(a));

  // --- 2. boxes of the old detector: a 7.5 m cluster, a 14 m hedge, a stand, a 40 m monster, absurd sizes
  const sizes = await page(`
    const out = {};
    const run = async (name, objs) => { await __f.settle(__f.msg(objs), 1800); const o = __viz.objs.get(name); out[name] = __f.crowns(o); await __f.stop(); };
    await run('c75', [__f.tree('c75', 20, 5, 7.5, 4.4, 3.85)]);
    await run('hedge', [__f.tree('hedge', 20, -6, 14, 1.5, 1.3, 'bush')]);
    await run('stand', [__f.tree('stand', 25, 12, 17.8, 13.7, 6)]);
    await run('monster', [__f.tree('monster', 30, -12, 40, 30, 15)]);       // 15 m is the tallest box the sanitizer lets through (LIMITS.height)
    await run('turned', [__f.tree('turned', 20, 5, 2.2, 7.5, 3.5)]);
    await run('zero', [__f.tree('zero', 20, 5, 0, 0, 0)]);
    await run('huge', [__f.tree('huge', 20, 5, 60, 30, 15)]);           // the largest box the sanitizer lets through
    await run('tiny', [__f.tree('tiny', 20, 5, 0.3, 0.3, 0.3, 'bush')]);
    out.errs = __t.snap().frameErrors; out.bad = __viz.world.badTotal;
    return out;`, 120000);   // eight settles of 30 frames and 1.8 s each: more than the default 20 s call limit when the machine is busy (a slow renderer is not a hung page)
  const maxR = (s) => Math.max(...s.crowns.map((c) => c.r)), maxZ = (s) => Math.max(...s.crowns.map((c) => c.zmax));
  const c75 = sizes.c75;
  check('the old detector\'s 7.5 x 4.4 x 3.85 "tree" is a row of 3 .. 5 crowns, each 2.3 m across and about 4 m tall, not one 7.5 m tree', c75.n >= 3 && c75.n <= 5 && maxR(c75) < 1.9 && maxZ(c75) > 3.5 && maxZ(c75) < 4.8, j([c75.n, maxR(c75), maxZ(c75)]));
  const xs = c75.crowns.map((c) => c.cx).sort((p, q) => p - q);
  check('the row lies along the long side of the box (y = 0), the crowns evenly spaced', c75.crowns.every((c) => Math.abs(c.cy) < 0.01) && xs.slice(1).every((x, i) => Math.abs(x - xs[i] - (xs[1] - xs[0])) < 0.01), j(xs));
  const h14 = sizes.hedge, hx = h14.crowns.map((c) => c.cx);
  check('a 14 m hedge (bush box 14 x 1.5 x 1.3) is 7 .. 11 bushes, none taller than 2.2 m or wider than 2.6 m, spanning the box', h14.n >= 7 && h14.n <= 11 && maxZ(h14) < 2.2 && maxR(h14) < 1.3 && Math.max(...hx) - Math.min(...hx) > 9 && Math.max(...hx) - Math.min(...hx) < 14, j([h14.n, maxZ(h14), maxR(h14), Math.min(...hx), Math.max(...hx)]));
  check('a stand (17.8 x 13.7 x 6 m) is 6 .. 14 crowns in at least 3 rows, none taller than 10 m', sizes.stand.n >= 6 && sizes.stand.n <= 14 && new Set(sizes.stand.crowns.map((c) => c.cy.toFixed(1))).size >= 3 && maxZ(sizes.stand) <= 10.1, j([sizes.stand.n, maxZ(sizes.stand)]));
  check('a 40 x 30 x 15 m "tree" is at most 55 crowns, each at most 10 m tall and 5.6 m across', sizes.monster.n >= 1 && sizes.monster.n <= 55 && maxZ(sizes.monster) <= 10.1 && maxR(sizes.monster) <= 3.4, j([sizes.monster.n, maxZ(sizes.monster), maxR(sizes.monster)]));
  check('the same box turned (l 2.2, w 7.5) makes the row along y', sizes.turned.n >= 3 && sizes.turned.crowns.every((c) => Math.abs(c.cx) < 0.01), j(sizes.turned.crowns.map((c) => [c.cx, c.cy])));
  check('a zero-size tree is drawn at the nominal size; the largest box the sanitizer allows (60 x 30 x 15) and a 0.3 m bush stay inside the clamps', sizes.zero.n === 1 && maxZ(sizes.zero) > 4.5 && maxZ(sizes.zero) < 5.5 && maxZ(sizes.huge) <= 10.1 && sizes.huge.n <= 55 && maxR(sizes.huge) <= 3.4 && maxZ(sizes.tiny) >= 0.45 && maxZ(sizes.tiny) <= 0.6, j([maxZ(sizes.zero), maxZ(sizes.huge), maxR(sizes.huge), maxZ(sizes.tiny)]));
  check('none of that made a frame error or counted as bad data', sizes.errs === 0, j([sizes.errs, sizes.bad]));

  // --- 3. the dead band of the filter still applies: a fixed cluster whose box grows by 2 % (15 cm of 7.5 m) is not redrawn
  const calm = await page(`
    const grab = (o) => o.inst.crowns.meshes.map((m) => Array.from(m.instanceMatrix.array.slice(0, m.count * 16)));
    await __f.settle(__f.msg([__f.tree('calm', 20, 5, 7.5, 2.2, 3.5)]), 1500);
    const o = __viz.objs.get('calm'), before = grab(o), n0 = o.inst.crowns.st.n;
    await __f.settle(__f.msg([__f.tree('calm', 20, 5, 7.65, 2.25, 3.55)]), 1500);
    const after = grab(o);
    await __f.settle(__f.msg([__f.tree('calm', 20, 5, 12, 2.2, 3.5)]), 2500);
    const later = grab(o);
    await __f.stop();
    return { n0, same: JSON.stringify(before) === JSON.stringify(after), moved: JSON.stringify(before) !== JSON.stringify(later), nLater: o.inst.crowns.st.n };`, 60000);
  check('a 15 cm (2 %) change of a fixed cluster\'s box changes nothing that is drawn (the viewer filter\'s dead band, and the layout is a function of the smoothed box)', calm.same && calm.n0 >= 3, j(calm));
  check('a bigger change (to 12 m) does redraw: the row grew by whole crowns (3 -> 5)', calm.moved && calm.nLater > calm.n0, j(calm));

  // --- 4. fade in: the crowns grow from nothing with the object's own fade (no pop)
  const fade = await page(`
    const m = __f.msg([__f.tree('fd', 20, 5, 3, 3, 5)]);
    __viz.ingest(m); __t.live = () => __viz.ingest(m);
    const o = __viz.objs.get('fd'), zs = [];
    await __t.until(() => { zs.push(__f.crowns(o).crowns[0] ? __f.crowns(o).crowns[0].zmax : 0); return o.a >= 1; }, 3000);
    await __t.waitFrames(5);
    const final = __f.crowns(o).crowns[0].zmax;
    await __f.stop();
    return { zs, final };`);
  check('fade in: the first drawn crown is small (under 60 % of its final height), the height only grows, and ends at the full 5 m', fade.zs[0] < 0.6 * fade.final && fade.zs.every((z, i, q) => i === 0 || z >= q[i - 1] - 1e-6) && fade.final > 4.8 && fade.zs.length > 3, j([fade.zs.slice(0, 6), fade.final]));

  // --- 5. disposal: instance buffers are freed (the 'dispose' event), the geometry count goes back, 300 messages with changing ids leak nothing
  const leak = await page(`
    const watched = new Set(); let disposed = 0, created = 0, maxGeoms = 0;
    const watch = () => { for (const o of __viz.objs.values()) if (o.inst.crowns) for (const m of o.inst.crowns.meshes) if (!watched.has(m)) { watched.add(m); created++; m.addEventListener('dispose', () => { disposed++; }); } };
    let s = 12345; const rnd = () => ((s = (s * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff);
    await __f.settle(__f.msg([{ id: 'car', cls: 'car', x: 30, y: -8, yaw: 0, l: 4.6, w: 1.9, h: 1.5, vx: 0, vy: 0 }])); await __f.stop(); await __t.waitFrames(6);   // (the first car and pole upload their geometry for good: not a leak)
    const g0 = __f.geoms();
    for (let k = 0; k < 300; k++) {
      const list = [];
      for (let i = 0; i < 4; i++) { const bush = rnd() < 0.4; list.push(__f.tree('L' + ((k * 4 + i) % 97) + '-' + (k >> 3), 8 + rnd() * 80, -30 + rnd() * 60, 0.5 + rnd() * 16, 0.5 + rnd() * 9, 0.5 + rnd() * 9, bush ? 'bush' : 'tree')); }
      __viz.ingest(__f.msg(list)); watch(); if (k % 25 === 0) await __t.waitFrames(8); maxGeoms = Math.max(maxGeoms, __f.geoms());
    }
    await __f.stop(); await __t.waitFrames(6);
    return { created, disposed, g0, maxGeoms, geoms: __f.geoms(), objs: __viz.objs.size, scene: __viz.scene.children.length };`, 60000);
  check('300 messages of 4 trees/bushes with changing ids and sizes: every instance buffer that was created was freed (dispose event), none left', leak.created > 20 && leak.disposed === leak.created, j(leak));
  check('and the GPU geometry count is back to where it started (the crowns share the model\'s geometry; nothing per object)', leak.geoms === leak.g0 && leak.maxGeoms <= leak.g0 + 3 && leak.geoms <= base.geoms + 3, `${leak.g0} -> ${leak.geoms} (max ${leak.maxGeoms}; warm-up baseline ${base.geoms})`);

  // --- 6. cost: 60 trees in view
  const cost = await page(`
    const objs = []; let s = 99; const rnd = () => ((s = (s * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff);
    for (let i = 0; i < 60; i++) objs.push(__f.tree('m' + i, 6 + (i % 10) * 7, -30 + Math.floor(i / 10) * 11 + (i % 3), 2 + rnd() * 6, 1.5 + rnd() * 3, 2.5 + rnd() * 6, i % 5 === 0 ? 'bush' : 'tree'));
    await __f.settle(__f.msg(objs), 2500);
    const c0 = __viz.renderer.info.render.calls, crowns = [...__viz.objs.values()].reduce((a, o) => a + o.inst.crowns.st.n, 0);
    __viz.renderer.render(__viz.scene, __viz.camera);
    const calls = __viz.renderer.info.render.calls, tris = __viz.renderer.info.render.triangles;
    const t0 = performance.now(); for (let i = 0; i < 20; i++) __viz.renderer.render(__viz.scene, __viz.camera); const ms = (performance.now() - t0) / 20;
    const e = __t.snap();
    await __f.stop();
    return { n: __viz.objs.size, calls, c0, crowns, tris, ms, frameErrors: e.frameErrors };`, 60000);
  info(`60 tree/bush objects = ${cost.crowns} crowns, ${cost.calls} draw calls, ${cost.tris} triangles, one render() ${cost.ms.toFixed(1)} ms in software WebGL`);
  check('60 tree and bush objects (many crowns each) cost at most 2 draw calls an object (instanced), not one per crown', cost.calls <= 60 * 2 + 40 && cost.crowns >= 60, j(cost));
  check('and make no frame error', cost.frameErrors === 0, j(cost));

  // --- 7. a tree in the path is the lead, and the warning tint reaches its crowns
  const lead = await page(`
    const msg = __f.msg([__f.tree('lt', 6, 0, 3, 3, 5)], { path: [[0, 0], [20, 0], [40, 0]] });
    await __f.settle(msg, 1500);
    const o = __viz.objs.get('lt'), el = document.getElementById('lead');
    const tinted = o.inst.mats.some((m) => m.color.g < m.userData.base.g * 0.8), glow = o.inst.mats.some((m) => m.emissive && m.emissive.r > 0.1);
    const r = { shown: el.style.display === 'block', text: el.textContent, cls: el.className, tinted, glow };
    await __f.stop();
    return r;`);
  check('a tree 6 m ahead in the path is the lead (gap 6 - 1.5 - 2.35 = 2 m, red) and its crowns are tinted and glow', lead.shown && lead.text === '2 m' && lead.cls === 'red' && lead.tinted && lead.glow, j(lead));

  // the lead search uses the crowns that are drawn, not the box: a wide cluster box whose edge reaches into the lane (0.7 m from the path centre, the half corridor is 1.0 m)
  // but whose crowns do not is no lead; a single crown that does reach into the lane is, and its label sits over the crown
  const lead2 = await page(`
    const path = [[0, 0], [20, 0], [40, 0]], ego = { speed: 10, length: 4.7, width: 1.95 }, el = document.getElementById('lead'), out = {};
    for (const [name, y, l, w, h] of [['wide', 2.9, 7.5, 4.4, 3.85], ['near', 2.2, 3, 3, 5]]) {
      await __f.settle(__f.msg([__f.tree('lw', 14, y, l, w, h)], { ego, path }), 1500);
      const o = __viz.objs.get('lw'), cr = __f.crowns(o);
      out[name] = { shown: el.style.display === 'block', text: el.textContent, cls: el.className, n: cr.n, crownEdge: Math.min(...cr.crowns.map((c) => Math.abs(y + c.cy) - c.r)), boxEdge: y - w / 2 };
      await __f.stop();
    }
    return out;`);
  check('a wide cluster box (edge 0.7 m from the path centre) whose crowns are all further than the 1.0 m half corridor from it is no lead: no label',
    lead2.wide.n >= 2 && lead2.wide.boxEdge < 1.0 && lead2.wide.crownEdge > 1.0 && !lead2.wide.shown, j(lead2.wide));
  check('a tree whose one crown reaches into the corridor (edge 0.75 m from the path centre) is the lead, with a label', lead2.near.n === 1 && lead2.near.crownEdge < 1.0 && lead2.near.shown && /^\d+ m$/.test(lead2.near.text), j(lead2.near));

  // --- 8. class change: a tree that becomes a wall gets a plate and a box; its crowns are freed
  const sw = await page(`
    const mk = (cls) => __f.msg([{ id: 'sw', cls, x: 15, y: 0, yaw: 0, l: 5, w: 0.4, h: 2.5, vx: 0, vy: 0 }]);
    for (let k = 0; k < 4; k++) __viz.ingest(mk('tree'));
    const o = __viz.objs.get('sw'), meshes = o.inst.crowns.meshes.slice(); let freed = 0; meshes.forEach((m) => m.addEventListener('dispose', () => { freed++; }));
    for (let k = 0; k < 6; k++) __viz.ingest(mk('structure'));
    const r = { cls: o.cls, crowns: !!o.inst.crowns, foot: !!o.inst.foot, freed, nMeshes: meshes.length };
    await __f.stop();
    return r;`);
  check('tree -> wall (5 consistent frames): the crowns are freed, the wall has its plate and its box', sw.cls === 'wall' && !sw.crowns && sw.foot && sw.freed === sw.nMeshes && sw.nMeshes === 2, j(sw));

  const s = await page(`return __t.snap();`);
  check('no page errors in S20: frameErrors 0, nothing non-finite, nothing in the live loop', s.frameErrors === 0 && s.badFields.length === 0 && s.errs.length === 0 && s.badTotal === 0, `${s.frameErrors} ${j(s.badFields)} ${j(s.errs)} bad=${s.badTotal}`);
}

// ------------------------------------------------------------------------------------------------ S21: the ego is the go-kart
// The ego vehicle is models/gokart.glb (the project owner's go-kart chassis, 1.653 x 1.295 x 0.337 m), drawn at its TRUE size: the message's ego.length /
// width do not stretch it, and they do not move the lead gap either: with the kart drawn, ego.l / ego.w ARE its own size and the gap is measured from its nose
// (0.827 m), whatever the feed says (the real bridge always sends 4.7 x 1.95). The footprint plate follows the drawn size. The other traffic keeps the Kenney models, the warning tint never reaches the ego, the four camera presets keep the whole kart in view,
// and when the GLB cannot be loaded the ego is the sedan, drawn and sized as before, with one console warning. (A replacement vehicle: update the
// numbers in the shape check below.)
async function s21EgoKart() {
  scenario = 'S21';
  const load = async (query = '') => {
    await cdp.send('Page.navigate', { url: `http://127.0.0.1:${HTTP_PORT}/index.html?ws=ws://127.0.0.1:${WS_PORT}${query}` });
    await waitFor(() => page('return window.__ready === true;', 5000), 40000, 'window.__ready');
    await page(HELPERS);
    await page(`
      window.__k = {};
      __k.ego = () => { const e = __viz.ego; return { l: e.l, w: e.w, h: e.h, drawn: e.drawn, scale: e.inst.model.scale.toArray(), foot: e.inst.foot.scale.toArray() }; };
      __k.msg = (o, ego = { speed: 0, length: 4.7, width: 1.95 }) => Object.assign({ ego, objects: [], lanes: [], path: [[0, 0], [20, 0], [40, 0]], lights: [], points: [] }, o);
      __k.feed = (m) => { __viz.ingest(m); __t.live = () => __viz.ingest(m); };
      __k.stop = async () => { __t.live = null; return await __t.until(() => __viz.objs.size === 0, 8000); };
      __k.box = () => {            // the ego's drawn bounding box in the ego frame (the model is turned by exact quarter turns, so the box of the boxes is exact)
        const V = __viz.camera.position.constructor, lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
        __viz.ego.inst.holder.updateMatrixWorld(true);
        __viz.ego.inst.model.traverse((m) => {
          if (!m.isMesh) return;
          m.geometry.computeBoundingBox();
          const b = m.geometry.boundingBox;
          for (const x of [b.min.x, b.max.x]) for (const y of [b.min.y, b.max.y]) for (const z of [b.min.z, b.max.z]) {
            const p = new V(x, y, z).applyMatrix4(m.matrixWorld);
            for (let i = 0; i < 3; i++) { lo[i] = Math.min(lo[i], p.getComponent(i)); hi[i] = Math.max(hi[i], p.getComponent(i)); }
          }
        });
        return { lo, hi };
      };
      return true;`);
  };
  const near = (a, b, tol = 1e-6) => Math.abs(a - b) <= tol;
  const warnsBefore = consoleLines(/gokart\.glb failed/, 'console.warning');

  // --- 1. the model loaded: the ego is the kart, at its own size, on the ground, facing +x
  await load();
  await resetFrameErrors();
  const a = await page(`
    const e = __viz.ego, tpl = __viz.templates.ego, tris = (o) => { let n = 0; o.traverse((m) => { if (m.isMesh) n += (m.geometry.index ? m.geometry.index.count : m.geometry.attributes.position.count) / 3; }); return n; };
    const out = { has: !!tpl, nat: tpl && tpl.userData.natural, kart: __k.ego(), tris: tris(e.inst.model), carTris: tris(__viz.templates.car), sameAsCar: tpl === __viz.templates.car, box: __k.box() };
    // where the weight sits: the vertices above 0.2 m (the engine and its sprocket) in the ego frame
    const V = __viz.camera.position.constructor, v = new V();
    let n = 0, sx = 0, sy = 0;
    e.inst.model.traverse((m) => {
      if (!m.isMesh) return;
      const p = m.geometry.attributes.position;
      for (let i = 0; i < p.count; i++) { v.fromBufferAttribute(p, i).applyMatrix4(m.matrixWorld); if (v.z > 0.2) { n++; sx += v.x; sy += v.y; } }
    });
    out.high = { n, mx: sx / n, my: sy / n };
    // the lowest vertex in each corner of the footprint (the four tyres: |x| > 0.3 m, |y| > 0.3 m), in mm above the ground
    const q = [1e9, 1e9, 1e9, 1e9];
    e.inst.model.traverse((m) => {
      if (!m.isMesh) return;
      const p = m.geometry.attributes.position;
      for (let i = 0; i < p.count; i++) { v.fromBufferAttribute(p, i).applyMatrix4(m.matrixWorld); if (Math.abs(v.x) > 0.3 && Math.abs(v.y) > 0.3) { const k = (v.x > 0 ? 2 : 0) + (v.y > 0 ? 1 : 0); q[k] = Math.min(q[k], v.z * 1000); } }
    });
    out.tyreLow = q;
    const mats = []; e.inst.model.traverse((m) => { if (m.isMesh) mats.push(m.material); });
    out.mats = mats.map((m) => ({ type: m.type, c: [m.color.r, m.color.g, m.color.b], em: m.emissive ? [m.emissive.r, m.emissive.g, m.emissive.b] : null, metal: m.metalness }));
    return out;`);
  info(`ego template natural size ${a.nat && a.nat.map((x) => x.toFixed(4)).join(' x ')} m, ${a.tris} triangles (sedan ${a.carTris}); high vertices (z > 0.2 m): n=${a.high.n} mean x ${a.high.mx.toFixed(3)}, mean y ${a.high.my.toFixed(3)}; lowest vertex per tyre corner (mm) ${a.tyreLow.map((z) => z.toFixed(2)).join(' ')}`);
  check('the ego has its own template (models/gokart.glb loaded), not the sedan', a.has && !a.sameAsCar && a.tris > 100000 && a.tris > 10 * a.carTris, j({ has: a.has, tris: a.tris, carTris: a.carTris }));
  check('its true size is a go-kart: 1 to 2.5 m long, 0.8 to 1.6 m wide, 0.2 to 0.6 m high', a.nat && a.nat[0] > 1 && a.nat[0] < 2.5 && a.nat[1] > 0.8 && a.nat[1] < 1.6 && a.nat[2] > 0.2 && a.nat[2] < 0.6, j(a.nat));
  check('ego.drawn is exactly the template\'s own size and the model is scaled to it (no stretch before any message)', a.kart.drawn && [0, 1, 2].every((i) => near(a.kart.scale[i], a.nat[i]) && near(a.kart.scale[i], [a.kart.drawn.l, a.kart.drawn.w, a.kart.drawn.h][i])), j(a.kart));
  check('before any message ego.l, ego.w, ego.h (what the lead gap is measured with) are the kart\'s own size, not 4.7 x 1.95', near(a.kart.l, a.nat[0]) && near(a.kart.w, a.nat[1]) && near(a.kart.h, a.nat[2]), j(a.kart));
  check('the footprint plate is 6% larger than the drawn kart (x and y)', near(a.kart.foot[0], a.nat[0] * 1.06) && near(a.kart.foot[1], a.nat[1] * 1.06) && a.kart.foot[2] === 1, j(a.kart.foot));
  const ext = a.box.hi.map((v, i) => v - a.box.lo[i]);
  check('the drawn bounding box is the kart\'s size (within 1 mm), centred on the origin in x and y', [0, 1, 2].every((i) => near(ext[i], a.nat[i], 1e-3)) && near((a.box.lo[0] + a.box.hi[0]) / 2, 0, 1e-3) && near((a.box.lo[1] + a.box.hi[1]) / 2, 0, 1e-3), j(a.box));
  check('it stands on the ground (lowest point z = 0) on all four tyres: the lowest vertex in each corner of the footprint (|x|, |y| > 0.3 m) is within 3 mm of z = 0 (the converter levels the CAD pose, where the rear tyres hovered 40 mm)', near(a.box.lo[2], 0, 1e-3) && a.tyreLow.length === 4 && a.tyreLow.every((z) => z > -1 && z < 3), j([a.box.lo, a.tyreLow]));
  check('the plate matches the drawn size: plate / 1.06 = the bounding box in x and y within 1 mm', near(a.kart.foot[0] / 1.06, ext[0], 1e-3) && near(a.kart.foot[1] / 1.06, ext[1], 1e-3), j([a.kart.foot, ext]));
  check('the nose points to +x: the engine and its sprocket (vertices above 0.2 m) sit behind the centre (mean x < 0) and on the right (mean y < 0)', a.high.n > 1000 && a.high.mx < 0 && a.high.my < 0, j(a.high));
  check('the material is plain neutral grey, MeshStandardMaterial, not metal, no emissive', a.mats.length === 1 && a.mats.every((m) => m.type === 'MeshStandardMaterial' && near(m.c[0], m.c[1], 1e-3) && near(m.c[1], m.c[2], 1e-3) && m.c[0] > 0.3 && m.c[0] < 0.9 && m.em && m.em.every((v) => v === 0) && m.metal === 0), j(a.mats));

  // --- 2. the lead gap follows the DRAWN kart (its nose at 0.827 m), not the message: the sim-style message with no ego length first, then 4.7 x 1.95, 8 x 3 and 0.5 x 0.4
  const lead = (extra, ego) => page(`
    __k.feed(__k.msg(${j(extra)}, ${j(ego)}));
    await __t.waitFrames(25, 800);
    const el = document.getElementById('lead'), o = [...__viz.objs.values()][0];
    const r = { shown: el.style.display === 'block', text: el.textContent, cls: el.className, kart: __k.ego(), tint: o ? o.targetWarn : null };
    await __k.stop();
    return r;`);
  const car = { id: 'lead', cls: 'car', x: 20, y: 0, yaw: 0, l: 4.6, w: 1.9, h: 1.5, vx: 0, vy: 0 };
  let r = await lead({ objects: [car] }, { speed: 0 });
  check('a message without ego.length / width: the gap is measured from the kart\'s own length: 20 - 2.3 - 0.827 = 16.9 m, "17 m"', r.shown && r.text === '17 m' && near(r.kart.l, a.nat[0]), j(r));
  r = await lead({ objects: [car] }, { speed: 0, length: 4.7, width: 1.95 });
  check('a message with ego.length 4.7 / width 1.95 (what the bridge always sends) changes nothing: ego.l, ego.w stay the kart\'s own and the gap is still 16.873 m, "17 m"', r.shown && r.text === '17 m' && near(r.kart.l, a.nat[0]) && near(r.kart.w, a.nat[1]), j(r));
  check('... but the kart is still DRAWN at its own size (model scale and plate unchanged by the message)', [0, 1, 2].every((i) => near(r.kart.scale[i], a.nat[i])) && near(r.kart.foot[0], a.nat[0] * 1.06) && near(r.kart.foot[1], a.nat[1] * 1.06), j(r.kart));
  r = await lead({ objects: [car] }, { speed: 0, length: 8, width: 3 });
  check('ego.length 8 / width 3 does not move the gap either ("17 m", not 13.7 m) and the drawing is still the kart\'s own size', r.text === '17 m' && near(r.kart.l, a.nat[0]) && near(r.kart.scale[0], a.nat[0]) && near(r.kart.scale[1], a.nat[1]) && near(r.kart.foot[0], a.nat[0] * 1.06), j(r));
  r = await lead({ objects: [car] }, { speed: 0, length: 0.5, width: 0.4 });
  check('even a silly ego.length 0.5 / width 0.4 leaves the kart\'s ego.l / ego.w and the gap alone ("17 m")', r.text === '17 m' && near(r.kart.l, a.nat[0]) && near(r.kart.w, a.nat[1]), j(r));

  // --- 3. the warning tint reaches the lead, never the ego; the traffic is still the sedan
  const t = await page(`
    __k.feed(__k.msg({ objects: [{ id: 'lead', cls: 'car', x: 6, y: 0, yaw: 0, l: 4.6, w: 1.9, h: 1.5, vx: 0, vy: 0 }] }, { speed: 10, length: 4.7, width: 1.95 }));
    await __t.waitFrames(30, 1000);
    const o = __viz.objs.get('lead'), mats = []; __viz.ego.inst.model.traverse((m) => { if (m.isMesh) mats.push(m.material); });
    const out = { warn: o.targetWarn, leadTint: o.inst.mats.some((m) => m.emissive && m.emissive.r > 0.05),
      egoPlain: mats.every((m) => m.emissive.r === 0 && m.emissive.g === 0 && m.emissive.b === 0 && m.color.r === m.userData.base.r && m.color.g === m.userData.base.g && m.color.b === m.userData.base.b),
      egoInObjs: [...__viz.objs.values()].includes(__viz.ego), lineMat: __viz.ego.inst.lineMat && __viz.ego.inst.lineMat.color.getHex(),
      leadBox: (() => { const V = __viz.camera.position.constructor; let lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9]; o.inst.holder.updateMatrixWorld(true);
        o.inst.model.traverse((m) => { if (!m.isMesh) return; m.geometry.computeBoundingBox(); const b = m.geometry.boundingBox;
          for (const x of [b.min.x, b.max.x]) for (const y of [b.min.y, b.max.y]) for (const z of [b.min.z, b.max.z]) { const p = new V(x, y, z).applyMatrix4(m.matrixWorld); for (let i = 0; i < 3; i++) { lo[i] = Math.min(lo[i], p.getComponent(i)); hi[i] = Math.max(hi[i], p.getComponent(i)); } } });
        return hi.map((v, i) => v - lo[i]); })() };
    await __k.stop();
    return out;`);
  check('a car 6 m ahead at 10 m/s is a red-warning lead and glows, the ego is not tinted and has no glow', t.warn === 2 && t.leadTint && t.egoPlain && !t.egoInObjs, j(t));
  check('the traffic car is still the sedan at its sent size (4.6 x 1.9 x 1.5 within 5%)', near(t.leadBox[0], 4.6, 0.23) && near(t.leadBox[1], 1.9, 0.1) && near(t.leadBox[2], 1.5, 0.08), j(t.leadBox));

  // --- 4. the path ribbon is as wide as the kart (the drawn width, 1.3 m), not the 1.7 m of the car era, whatever ego.width says
  const rib = await page(`
    __k.feed(__k.msg({}, { speed: 0, length: 4.7, width: 1.95 }));
    await __t.waitFrames(5, 200);
    const pos = __t.world3d().children[1].geometry.getAttribute('position');
    const out = { w: Math.abs(pos.getY(0) - pos.getY(1)), kartW: __viz.ego.drawn.w };
    __t.live = null;
    return out;`);
  check('the planned-path ribbon is exactly as wide as the drawn kart (1.295 m), so never narrower than the kart, whatever ego.width says', near(rib.w, rib.kartW, 1e-3) && rib.w >= rib.kartW - 1e-3 && rib.kartW > 1.2, j(rib));

  // --- 5. the camera presets frame the whole kart
  const cam = await page(`
    const V = __viz.camera.position.constructor, out = [];
    for (let i = 0; i < 4; i++) {
      __viz.setView(i);
      await __t.waitFrames(40, 600);
      __viz.camera.updateMatrixWorld(true);
      const { lo, hi } = __k.box();
      let x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9, zmax = -1e9;
      for (const x of [lo[0], hi[0]]) for (const y of [lo[1], hi[1]]) for (const z of [lo[2], hi[2]]) { const p = new V(x, y, z).project(__viz.camera); x0 = Math.min(x0, p.x); x1 = Math.max(x1, p.x); y0 = Math.min(y0, p.y); y1 = Math.max(y1, p.y); zmax = Math.max(zmax, p.z); }
      out.push({ view: i, x0, x1, y0, y1, zmax, dist: __viz.camera.position.distanceTo(__viz.controls.target) });
    }
    __viz.setView(0);
    return out;`);
  info(cam.map((c) => `view ${c.view}: x ${c.x0.toFixed(2)}..${c.x1.toFixed(2)} y ${c.y0.toFixed(2)}..${c.y1.toFixed(2)} dist ${c.dist.toFixed(1)}`).join(' | '));
  check('in all four presets the whole kart is inside the picture (projected box within -1..1, in front of the camera)', cam.length === 4 && cam.every((c) => c.x0 >= -1 && c.x1 <= 1 && c.y0 >= -1 && c.y1 <= 1 && c.zmax < 1), j(cam));
  check('and it is not tiny: at least 3% of the picture height in every preset', cam.every((c) => (c.y1 - c.y0) / 2 >= 0.03), j(cam.map((c) => +((c.y1 - c.y0) / 2).toFixed(3))));
  check('with a margin: its lowest edge is above 95% of the picture height (clear of the hint line) and the sides inside 95% of the width, in every preset', cam.every((c) => c.y0 >= -0.9 && c.x0 >= -0.95 && c.x1 <= 0.95), j(cam.map((c) => [+c.x0.toFixed(2), +c.x1.toFixed(2), +c.y0.toFixed(2)])));
  check('the close preset (3) keeps the kart clearly in the lower half but not at the edge: lowest edge above 90% of the height', cam[3].y0 >= -0.8 && cam[3].y1 <= 0.2, j(cam[3]));
  let s = await page(`return __t.snap();`);
  check('no frame errors, nothing non-finite, no console warning for the kart in the normal case', s.frameErrors === 0 && s.badFields.length === 0 && s.errs.length === 0 && consoleLines(/gokart\.glb failed/, 'console.warning') === warnsBefore, `${s.frameErrors} ${j(s.badFields)} ${j(s.errs)}`);

  // --- 6. the GLB cannot be loaded (404): the ego is the sedan as before (a car-sized ego.length / width stretches it, the sim's 1.65 x 1.3 does not), one warning, the viewer works
  HTTP_BLOCK.add('/models/gokart.glb');
  try {
    await load();
    await resetFrameErrors();
    const f = await page(`
      const k0 = __k.ego(), out = { k0, hasTpl: !!__viz.templates.ego, sedanTpl: __viz.templates.car && __viz.templates.car.userData.natural };
      const lead = { id: 'lead', cls: 'car', x: 20, y: 0, yaw: 0, l: 4.6, w: 1.9, h: 1.5, vx: 0, vy: 0 };
      __k.feed(__k.msg({ objects: [lead] }, { speed: 0, length: 1.65, width: 1.3 }));        // what the sim sends: the go-kart's size, not a car
      await __t.waitFrames(20, 600);
      out.small = __k.ego(); out.smallLead = document.getElementById('lead').textContent; out.smallBox = __k.box();
      __k.feed(__k.msg({ objects: [lead] }, { speed: 0, length: 5, width: 1.0 }));          // a car-sized length, a width too small for a car: only the width is ignored
      await __t.waitFrames(20, 600);
      out.mixed = __k.ego();
      __k.feed(__k.msg({ objects: [{ id: 'lead', cls: 'car', x: 20, y: 0, yaw: 0, l: 4.6, w: 1.9, h: 1.5, vx: 0, vy: 0 }] }, { speed: 0, length: 5, width: 2 }));
      await __t.waitFrames(25, 800);
      out.k1 = __k.ego(); out.box = __k.box(); out.lead = document.getElementById('lead').textContent;
      const sw = document.getElementById('status').textContent; out.pill = sw;
      await __k.stop();
      return out;`);
    check('without gokart.glb there is no ego template and no ego.drawn', f.hasTpl === false && f.k0.drawn === null, j(f.k0));
    check('the ego is the sedan with the old defaults: 4.7 x 1.95 x 1.45, stretched to those numbers (plate 6% larger)', near(f.k0.l, 4.7) && near(f.k0.w, 1.95) && near(f.k0.h, 1.45) && [4.7, 1.95, 1.45].every((v, i) => near(f.k0.scale[i], v)) && near(f.k0.foot[0], 4.7 * 1.06) && near(f.k0.foot[1], 1.95 * 1.06), j(f.k0));
    check('the sim\'s message (ego.length 1.65 / width 1.3) is not a car: the sedan stays 4.7 x 1.95 x 1.45 (model, plate, drawn box), not squashed to a kart-sized car; the gap is measured from it (20 - 2.3 - 2.35 = 15.35 m, "15 m")',
      [4.7, 1.95, 1.45].every((v, i) => near(f.small.scale[i], v)) && near(f.small.l, 4.7) && near(f.small.w, 1.95) && near(f.small.foot[0], 4.7 * 1.06) && near(f.small.foot[1], 1.95 * 1.06)
      && near(f.smallBox.hi[0] - f.smallBox.lo[0], 4.7, 0.25) && near(f.smallBox.hi[1] - f.smallBox.lo[1], 1.95, 0.1) && f.smallLead === '15 m', j([f.small, f.smallBox, f.smallLead]));
    check('ego.length 5 with a too small width 1.0: the sedan becomes 5 long and keeps its natural 1.95 width', near(f.mixed.l, 5) && near(f.mixed.w, 1.95) && near(f.mixed.scale[0], 5) && near(f.mixed.scale[1], 1.95), j(f.mixed));
    check('a message with ego.length 5 / width 2 stretches the sedan to 5 x 2 x 1.45 and the plate to 5.3 x 2.12, exactly as before', [5, 2, 1.45].every((v, i) => near(f.k1.scale[i], v)) && near(f.k1.foot[0], 5.3) && near(f.k1.foot[1], 2.12) && near(f.box.hi[0] - f.box.lo[0], 5, 0.25) && near(f.box.hi[1] - f.box.lo[1], 2, 0.1), j([f.k1, f.box]));
    check('the gap uses the same numbers (20 - 2.3 - 2.5 = 15.2 m, "15 m") and the viewer is LIVE', f.lead === '15 m' && /LIVE/.test(f.pill), j([f.lead, f.pill]));
    s = await page(`return __t.snap();`);
    check('exactly one console warning about the model, no frame errors', consoleLines(/^model gokart\.glb failed, the ego car is drawn as the sedan/, 'console.warning', 'S21') === 1 && s.frameErrors === 0 && s.badFields.length === 0 && s.errs.length === 0,
      `${consoleLines(/^model gokart\.glb failed/, 'console.warning', 'S21')} ${s.frameErrors} ${j(s.errs)}`);
  } finally { HTTP_BLOCK.delete('/models/gokart.glb'); }

  // --- 7. ?ego=sedan asks for the sedan on purpose: no kart, no request for the file, no warning (what S0..S20 use, see SEDAN_EGO)
  const before7 = consoleLines(/gokart\.glb failed/, 'console.warning', 'S21');
  await load(SEDAN_EGO);
  const q = await page(`return { hasTpl: !!__viz.templates.ego, k: __k.ego() };`);
  check('?ego=sedan: the ego is the sedan (no ego.drawn, 4.7 x 1.95 x 1.45) and gokart.glb was not even asked for', q.hasTpl === false && q.k.drawn === null && near(q.k.l, 4.7) && near(q.k.scale[2], 1.45)
    && consoleLines(/gokart\.glb failed/, 'console.warning', 'S21') === before7, j(q));
  await load();   // leave a normal page behind
}

// ------------------------------------------------------------------------------------------------ S22: the shipped default (the go-kart), end to end
// S0..S20 run on the sedan ego (see SEDAN_EGO); this loads the page the way it ships, with the go-kart, and sends a message like the bridge's one (ego.length 4.7)
// through the socket and the same parse + sanitize path. Only cheap assertions that do not depend on frame timing (the kart makes a software renderer slow).
async function s22KartDefault() {
  scenario = 'S22';
  await cdp.send('Page.navigate', { url: `http://127.0.0.1:${HTTP_PORT}/index.html?ws=ws://127.0.0.1:${WS_PORT}` });
  await waitFor(() => page('return window.__ready === true;', 5000), 40000, 'window.__ready');
  await page(HELPERS);
  await resetFrameErrors();
  const warnsBefore = consoleLog.filter((m) => m.scenario === 'S22').length;
  const MSG = {
    ego: { speed: 0, steer: 0, length: 4.7, width: 1.95 },                              // the real bridge always sends 4.7 x 1.95
    objects: [
      { id: 'lead', cls: 'car', x: 30, y: 0, yaw: 0, l: 4.6, w: 1.9, h: 1.5, vx: 0, vy: 0 },
      { id: 'tree', cls: 'tree', x: 15, y: 7, yaw: 0, l: 3, w: 3, h: 5, vx: 0, vy: 0 },
      { id: 'ped', cls: 'pedestrian', x: 12, y: -5, yaw: 1.5, l: 0.6, w: 0.6, h: 1.7, vx: 0, vy: 0 },
      { id: 'cone', cls: 'cone', x: 10, y: 4, yaw: 0, l: 0.4, w: 0.4, h: 0.7, vx: 0, vy: 0 },
    ],
    lanes: [{ type: 'dashed', pts: [[-10, 1.8], [0, 1.8], [40, 1.8], [80, 1.8]] }, { type: 'solid', pts: [[-10, -1.8], [80, -1.8]] }],
    path: [[0, 0], [20, 0], [40, 0], [60, 0]],
    lights: [],
    points: [1, 2, 0.1, 3, -2, 0.5, 5, 1, 1, -2, 3, 0.2, 8, 0, 2],
    structures: [{ id: 5, h: 6, closed: false, t: 0.4, pts: [[10, 14], [20, 14], [30, 14], [40, 14]] }],
  };
  const text = JSON.stringify(MSG);
  const r0 = await page(`return __viz.world.recv;`);
  const sockets = wsSend(text);                                                     // a real WebSocket frame first
  check('the page has an open socket and a server frame reaches the viewer (world.recv moves)', sockets >= 1 && await page(`return await __t.until(() => __viz.world.recv !== ${r0}, 4000);`), `sockets=${sockets}`);
  // keep the message coming through the socket handler's own text path (parse, sanitize, ingest), like a 10 Hz feed
  await page(`const text = ${j(text)}; __viz.onFeedText(text); __t.live = () => __viz.onFeedText(text); return true;`);
  const ok = await page(`return await __t.until(() => __viz.objs.size === 4 && [...__viz.objs.values()].every((o) => o.a >= 1) && __viz.structures.count === 1, 25000);`, 30000);
  check('all four objects and the structure are alive and faded in', ok, '');
  await page(`return await __t.waitFrames(8, 300);`);
  const r = await page(`
    const el = document.getElementById('lead'), k = __viz.ego, objs = Object.fromEntries([...__viz.objs].map(([id, o]) => [id, { cls: o.cls, visible: o.inst.holder.visible, a: o.a, crowns: !!o.inst.crowns, parent: !!o.inst.holder.parent }]));
    const pos = __t.world3d().children[1].geometry.getAttribute('position');
    const s = __t.snap();
    return { lead: { shown: el.style.display === 'block', text: el.textContent }, kart: { l: k.l, w: k.w, drawn: k.drawn, scale: k.inst.model.scale.toArray() }, objs,
      laneVerts: __t.laneVerts(), pathVerts: pos.count, ribbon: Math.abs(pos.getY(0) - pos.getY(1)), structs: __viz.structures.count, pts: s.ptsCount, pill: s.pill, snap: s };`);
  check('the lead label is the gap from the kart\'s nose: 30 - 2.3 - 0.827 = 26.873 m, "27 m", although the message says ego.length 4.7 (a 4.7 m car would give 25 m)', r.lead.shown && r.lead.text === '27 m', j(r.lead));
  check('the ego is the kart: ego.l / ego.w are its own size (not 4.7 x 1.95) and it is drawn at that size', r.kart.drawn && Math.abs(r.kart.l - r.kart.drawn.l) < 1e-9 && Math.abs(r.kart.w - r.kart.drawn.w) < 1e-9 && r.kart.l < 2.5 && r.kart.scale[0] === r.kart.drawn.l && r.kart.scale[1] === r.kart.drawn.w, j(r.kart));
  check('lanes, the planned path, the structure and the point cloud are all drawn', r.laneVerts > 0 && r.pathVerts > 0 && r.structs === 1 && r.pts >= 5, j([r.laneVerts, r.pathVerts, r.structs, r.pts]));
  check('the path ribbon is as wide as the kart (1.295 m)', Math.abs(r.ribbon - r.kart.drawn.w) < 1e-3, `${r.ribbon} vs ${r.kart.drawn.w}`);
  check('a tree (crowns), a pedestrian and a cone are drawn, each in the scene and visible, with the class that was sent', r.objs.tree && r.objs.tree.cls === 'tree' && r.objs.tree.crowns && r.objs.tree.parent && r.objs.tree.visible
    && r.objs.ped && r.objs.ped.cls === 'pedestrian' && r.objs.ped.parent && r.objs.ped.visible && r.objs.cone && r.objs.cone.cls === 'cone' && r.objs.cone.parent && r.objs.cone.visible, j(r.objs));
  check('the pill is LIVE with no DATA ERRORS and nothing counted as bad data', /LIVE/.test(r.pill) && !/DATA ERRORS/.test(r.pill) && r.snap.badTotal === 0, `${r.pill} bad=${r.snap.badTotal}`);
  check('no frame errors (__viz.world.frameErrors == 0), nothing non-finite, nothing in the live loop', r.snap.frameErrors === 0 && r.snap.badFields.length === 0 && r.snap.errs.length === 0 && r.snap.camFinite, `${r.snap.frameErrors} ${j(r.snap.errs)}`);
  await page(`__t.live = null; return await __t.until(() => __viz.objs.size === 0 && __viz.structures.count === 0, 12000);`, 20000);
  const mine = consoleLog.filter((m) => m.scenario === 'S22').slice(warnsBefore).filter((m) => !environmental(m));
  check('zero console errors, warnings and exceptions in S22', mine.length === 0, mine.slice(0, 4).map((m) => `${m.kind}: ${m.text.split('\n')[0].slice(0, 140)}`).join(' | '));
}

// ------------------------------------------------------------------------------------------------ main
async function waitFor(fn, ms, what) {
  const t0 = Date.now();
  for (;;) {
    try { const v = await fn(); if (v) return v; } catch { /* retry */ }
    if (Date.now() - t0 > ms) throw new Error(`timed out waiting for ${what}`);
    await new Promise((r) => setTimeout(r, 150));
  }
}

async function main() {
  const browser = findBrowser();
  if (!browser || !fs.existsSync(browser)) throw new Error('no Chrome or Edge found (use --chrome <path>)');
  if (!fs.existsSync(path.join(ROOT, 'index.html'))) throw new Error(`no index.html in ${ROOT}`);
  console.log(`root     ${ROOT}\nbrowser  ${browser}\nports    http ${HTTP_PORT}, devtools ${DEBUG_PORT}, idle ws ${WS_PORT}`);

  // refuse to talk to somebody else's browser
  const busy = await fetch(`http://127.0.0.1:${DEBUG_PORT}/json/version`, { signal: AbortSignal.timeout(1500) }).then(() => true, () => false);
  if (busy) throw new Error(`something already answers on the DevTools port ${DEBUG_PORT}`);

  await startHttp();
  await startIdleWs();

  profileDir = fs.mkdtempSync(path.join(os.tmpdir(), 'viewer-e2e-'));
  const args = [
    `--remote-debugging-port=${DEBUG_PORT}`, '--remote-allow-origins=*', `--user-data-dir=${profileDir}`,
    '--headless=new', '--no-first-run', '--no-default-browser-check', '--disable-extensions',
    '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist',
    '--window-size=900,600', '--disable-background-timer-throttling', '--disable-renderer-backgrounding',
    '--disable-backgrounding-occluded-windows', 'about:blank',
  ];
  chromeProc = spawn(browser, args, { stdio: 'ignore', windowsHide: true });
  chromePid = chromeProc.pid;
  chromeProc.on('error', (e) => console.log(`browser failed to start: ${e.message}`));
  console.log(`browser pid ${chromePid}`);

  const targets = await waitFor(async () => {
    const list = await (await fetch(`http://127.0.0.1:${DEBUG_PORT}/json`)).json();
    return list.find((t) => t.type === 'page' && t.webSocketDebuggerUrl) ? list : null;
  }, 20000, 'the browser page target');
  const target = targets.find((t) => t.type === 'page' && t.webSocketDebuggerUrl);
  cdp = new Cdp(target.webSocketDebuggerUrl);
  await cdp.open();
  wireConsole();
  for (const d of ['Runtime', 'Log', 'Page']) await cdp.send(`${d}.enable`);

  const url = `http://127.0.0.1:${HTTP_PORT}/index.html?ws=ws://127.0.0.1:${WS_PORT}${SEDAN_EGO}`;
  scenario = 'load';
  console.log(`open     ${url}`);
  await cdp.send('Page.navigate', { url });
  try {
    await waitFor(() => page('return window.__ready === true;', 5000), 40000, 'window.__ready');
  } catch (e) {
    check('page reaches window.__ready', false, e.message);
    return;
  }
  check('page reaches window.__ready', true);
  await page(HELPERS);

  const steps = [s0FreshPage, s1Clean, s2Poison, s3Recovery, s4TextPath, s5RenderLoopSurvives, s6CameraHeals, s7StateHeals,
    s8SpeedHold, s9ObjectCap, s10Yaw, s11ViewerError, s12OrbitNaN, s13IngestException, s14SanitizerEndToEnd, s15PillStates, s16Ground, s17EveryClass, s18Video, s19Structures, s20Foliage, s21EgoKart, s22KartDefault];
  for (const step of steps) {
    if (ONLY && !ONLY.has('S' + step.name.match(/^s(\d+)/)[1])) continue;
    try { await step(); }
    catch (e) {
      check(`${scenario} ran to the end`, false, e.message);
      if (e instanceof Hung) { console.log('the page stopped answering; remaining scenarios skipped'); break; }
    }
  }

  // console / exception audit
  scenario = 'console';
  const unexpected = [], expected = [], noise = [];
  for (const m of consoleLog) {
    const why = deliberate(m);
    if (why) expected.push(m); else if (environmental(m)) noise.push(m); else unexpected.push(m);
  }
  check('no console errors / warnings / exceptions other than the deliberate ones', unexpected.length === 0,
    unexpected.slice(0, 6).map((m) => `[${m.scenario}] ${m.kind}: ${m.text.split('\n')[0].slice(0, 160)}`).join(' | '));
  info(`deliberate messages seen: ${expected.length} (${[...new Set(expected.map((m) => m.text.slice(0, 60)))].join(' ; ')})`);
  if (noise.length) info(`ignored browser/WebGL messages: ${noise.length} (${[...new Set(noise.map((m) => m.text.slice(0, 80)))].join(' ; ')})`);
}

const hard = setTimeout(async () => {
  console.log(`FAIL HARD TIMEOUT after ${HARD_TIMEOUT_S} s (last scenario: ${scenario}); the page or the test is stuck`);
  failed++;
  await cleanup();
  console.log(`\n${passed}/${passed + failed} passed`);
  process.exit(1);
}, HARD_TIMEOUT_S * 1000);

let crashed = false;
try { await main(); }
catch (e) { crashed = true; console.log(`FAIL ${scenario} test run aborted: ${e && e.message || e}`); failed++; }
clearTimeout(hard);
await cleanup();
console.log(`\n${passed}/${passed + failed} assertions passed${crashed ? ' (run aborted)' : ''}`);
process.exit(failed === 0 && !crashed ? 0 : 1);
