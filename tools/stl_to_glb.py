"""Convert the go-kart chassis STL (binary, millimetres) to a compact web GLB.

Usage:  python -B -I tools/stl_to_glb.py <in.stl> <out.glb> [--lib DIR] [--budget N] [--no-yaw] [--no-level] [--report report.json]
  --lib DIR   folder that holds the fast_simplification package (MIT, pip install fast-simplification==0.2.0 --target DIR);
              it is added to sys.path AFTER numpy and scipy are imported, so that -I (which ignores PYTHONPATH) can stay on.
  --no-level  keep the CAD pose: skip the levelling step (see below). Default: levelled.
Needs numpy, scipy (BSD) and fast_simplification (MIT). Takes one to two minutes for the 880k-triangle chassis (66 to 93 s in two runs).
The project owner's chassis CAD (an STL file) is private and is not in the project; this script is how models/gokart.glb was made from it
(see CREDITS.md).
If the kart comes out facing backwards (the front end here was decided from the geometry, not from a label): set FILE_FRONT_IS_MINUS_X
below to False and run the script again; that is the whole change (it turns the model half a turn about the vertical axis). The e2e
check of the engine position in tests/viewer_e2e.mjs S21 would then be the other way round.

Pipeline: read + validate -> weld exact duplicate vertices -> drop degenerate triangles -> connected
components -> drop stray components (far from the body) -> mm to m -> rotate into the viewer frame
(180 deg about z so the kart's front, the file's -x end, points to +x; optional yaw correction) ->
level the kart (see below; skipped by --no-level) ->
per-component quadric decimation (small parts kept whole) -> smooth normals split at sharp edges ->
hand-written GLB (float32 POSITION/NORMAL, uint32 indices, one mesh, one material 'KartMetal').

Levelling: in the CAD the rear axle line sits about 40 mm higher than the front one (all four tyres are the same part), so with
z=0 at the lowest point the front tyres touch the ground and the rear tyres hover. After the z rotation, and before decimation, the
lowest point of each of the four tyres is taken from the full-resolution vertices, a plane z = a x + b y + c is least-squares fitted
through the four points, and the whole kart is turned as ONE rigid body by the minimal rotation (Rodrigues) that takes that plane's
normal to +z: a pitch about y plus a small roll about x, no yaw, so axle, bearings, frame and engine stay connected (the frame and
the engine tilt by the same angle; the rake is not in the original CAD pose). A four point plane has one degree of freedom left
(the two diagonals need not agree), so a small warp can remain: the height of each tyre bottom above the lowest one is printed and
written to the report (tyre_residual_mm). The angles applied are printed and written to the report too (level_pitch_nose_up_deg,
level_roll_left_up_deg). --no-level reproduces the unlevelled (CAD pose) output exactly.

Output GLB contract (glTF is Y-up, so the vertices are stored Y-up):
  kart frame (x forward, y left, z up, metres)  ->  glTF vertex (X, Y, Z) = (x, z, -y)
  Loaded with GLTFLoader and rotated by rotation.x = +PI/2 (exactly what app.js normalise(..., {turn:true})
  does) the geometry is Z-up, front +X, left +Y.  Kart frame origin: x,y at the centre of the stray-free
  bounding box (after the yaw correction), z=0 at the lowest wheel point.
"""
import sys, os, json, struct, math, time
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
fs = None      # fast_simplification, imported in main() (see --lib)

FILE_FRONT_IS_MINUS_X = True      # the kart's front is the file's -x end (rear engine and axle at +x of the file; decided from the geometry, not from the file); False = the other end is the front
CORNER_ANGLE_DEG = 38.0           # smooth-normal split angle
SMALL_KEEP = 2500                 # components up to this many triangles are kept whole
MID_MAX = 12000                   # components up to this many triangles (frame, bearings) are only halved
BIG_FLOOR = 6000
STRAY_MARGIN_MM = 100.0           # a component entirely further than this from the body core box is a stray
STRAY_MAX_DIAG_FRAC = 0.25        # ... and its own bbox diagonal is below this fraction of the body diagonal


def read_stl(path):
    size = os.path.getsize(path)
    with open(path, 'rb') as f:
        f.read(80)
        n = struct.unpack('<I', f.read(4))[0]
        if 84 + 50 * n != size:
            raise SystemExit('STL size mismatch: %d triangles need %d bytes, file has %d' % (n, 84 + 50 * n, size))
        dt = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
        arr = np.fromfile(f, dtype=dt, count=n)
    v = arr['v']
    if not np.isfinite(v).all() or not np.isfinite(arr['n']).all():
        raise SystemExit('STL contains non-finite numbers')
    return v.astype(np.float32), arr['n'].astype(np.float32)


def weld(tri):
    """tri (T,3,3) float32 -> unique vertices (V,3) float32, faces (T,3) int64 (exact-position weld)."""
    flat = np.ascontiguousarray(tri.reshape(-1, 3))
    key = flat.view(np.dtype((np.void, 12))).ravel()
    _, first, inv = np.unique(key, return_index=True, return_inverse=True)
    return flat[first], inv.reshape(-1, 3).astype(np.int64)


def components(nv, faces):
    e = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]]])
    g = coo_matrix((np.ones(len(e), np.int8), (e[:, 0], e[:, 1])), shape=(nv, nv))
    nc, lab = connected_components(g, directed=False)
    return nc, lab


def face_normals_areas(P, F):
    c = np.cross(P[F[:, 1]] - P[F[:, 0]], P[F[:, 2]] - P[F[:, 0]])
    a = np.linalg.norm(c, axis=1)
    return c / np.maximum(a, 1e-30)[:, None], a / 2


def surface_samples(P, F, n):
    """Area-weighted random points on the triangles plus the vertices (fixed seed)."""
    _, ar = face_normals_areas(P, F)
    rng = np.random.default_rng(1)
    idx = rng.choice(len(F), size=n, p=ar / ar.sum())
    u, v = rng.random(n), rng.random(n)
    f = u + v > 1
    u[f], v[f] = 1 - u[f], 1 - v[f]
    A, B, C = P[F[idx, 0]], P[F[idx, 1]], P[F[idx, 2]]
    return np.concatenate([P, A + (B - A) * u[:, None] + (C - A) * v[:, None]])


def decimate_component(P, F, target):
    """P in metres. Quadric decimation (done in millimetres: the decimator's thresholds are absolute and spike at metre scale)
    in repeated passes, because it stalls early on some closed meshes. Every pass is gated: if a vertex ends up further than
    tol from the original surface (the quadric then places spikes) the pass is rejected (and retried less aggressively)."""
    if target >= len(F):
        return P, F
    Pm = P * 1000.0
    diag = float(np.linalg.norm(np.ptp(Pm, axis=0)))
    tol = 0.004 * diag + 4.0                # mm: max distance of a decimated vertex from the original surface
    tree = cKDTree(surface_samples(Pm, F, 150000))
    P2, F2 = Pm, F.astype(np.int32)
    for k in range(8):
        n0 = len(F2)
        ok = False
        for agg in (5.0, 3.0):
            P3, F3 = fs.simplify(P2, F2.astype(np.int32), target_count=int(min(target, n0 - 1)), agg=agg)
            d, _ = tree.query(P3)
            if d.max() <= tol:
                ok = True
                break
        if not ok:
            break
        P2, F2 = P3, F3
        if len(F2) <= target * 1.03 or len(F2) > 0.97 * n0:
            break
    return P2 * 0.001, F2.astype(np.int64)


def smooth_normals(P, F, angle_deg):
    """Per-corner normals: area-weighted average of the incident face normals within angle_deg of the corner's own face.
    Returns welded (positions (N,3), normals (N,3), indices (T,3))."""
    fn, area = face_normals_areas(P, F)
    T = len(F)
    nv = len(P)
    corner_v = F.reshape(-1)
    corner_f = np.repeat(np.arange(T), 3)
    order = np.argsort(corner_v, kind='stable')
    cv_sorted = corner_v[order]
    cf_sorted = corner_f[order]
    start = np.searchsorted(cv_sorted, np.arange(nv))
    deg = np.bincount(corner_v, minlength=nv)
    maxdeg = int(deg.max())
    rank = np.arange(len(order)) - start[cv_sorted]
    pad = np.full((nv, maxdeg), -1, np.int64)
    pad[cv_sorted, rank] = cf_sorted
    cosT = math.cos(math.radians(angle_deg))
    own_n = fn[corner_f]
    acc = np.zeros((3 * T, 3))
    for k in range(maxdeg):
        nf = pad[corner_v, k]
        ok = nf >= 0
        nfc = np.where(ok, nf, 0)
        d = np.einsum('ij,ij->i', own_n, fn[nfc])
        w = np.where(ok & (d >= cosT), area[nfc], 0.0)
        acc += fn[nfc] * w[:, None]
    ln = np.linalg.norm(acc, axis=1)
    acc = np.where(ln[:, None] > 1e-20, acc / np.maximum(ln, 1e-20)[:, None], own_n)
    # weld corners with the same position index and (almost) the same normal
    q = np.round(acc * 500).astype(np.int64)
    keyarr = np.column_stack([corner_v, q])
    _, first, inv = np.unique(keyarr, axis=0, return_index=True, return_inverse=True)
    pos = P[corner_v[first]]
    nrm = acc[first]
    return pos, nrm, inv.reshape(-1, 3)


def tyre_lowest_points(PK, FK, cl, tyre_ids):
    """(4,3) array: the vertex with the minimum z of each tyre component (full-resolution vertices, kart frame, metres)."""
    pts = []
    for c in tyre_ids:
        vv = np.unique(FK[cl == c])
        pts.append(PK[vv[np.argmin(PK[vv, 2])]])
    return np.array(pts)


def level_kart(PK, FK, cl, tyre_ids):
    """Rotate the whole kart (one rigid body) by the minimal rotation that makes the plane through the four tyre bottoms horizontal.
    Returns (rotated vertices, info dict)."""
    pts = tyre_lowest_points(PK, FK, cl, tyre_ids)
    cen = pts.mean(0)
    A = np.column_stack([pts[:, 0] - cen[0], pts[:, 1] - cen[1], np.ones(len(pts))])
    (a, b, _), *_ = np.linalg.lstsq(A, pts[:, 2] - cen[2], rcond=None)
    nrm = np.array([-a, -b, 1.0]); nrm /= np.linalg.norm(nrm)
    ez = np.array([0.0, 0.0, 1.0])
    axis = np.cross(nrm, ez)                       # rotation axis (horizontal), |axis| = sin(angle)
    s = float(np.linalg.norm(axis))
    ang = math.atan2(s, float(nrm @ ez))
    k = axis / s
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    R = np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * (K @ K)      # Rodrigues
    assert abs(np.linalg.det(R) - 1) < 1e-12 and np.abs(R @ R.T - np.eye(3)).max() < 1e-12
    out = (PK - cen) @ R.T + cen
    rv = k * ang                                   # rotation vector: rv[1] about y (positive = nose down), rv[0] about x (positive = left side up)
    after = tyre_lowest_points(out, FK, cl, tyre_ids)
    resid = (after[:, 2] - after[:, 2].min()) * 1000.0
    info = {'applied': True, 'pitch_nose_up_deg': math.degrees(-rv[1]), 'roll_left_up_deg': math.degrees(rv[0]), 'tilt_deg': math.degrees(ang),
            'plane_slope_x': float(a), 'plane_slope_y': float(b),
            'tyre_bottom_before_mm': ((pts[:, 2] - pts[:, 2].min()) * 1000.0).tolist(), 'tyre_residual_mm': resid.tolist(),
            'tyre_bottom_xy_m': after[:, :2].tolist()}
    print('levelling: tyre bottoms above the lowest one before (mm): %s' % np.round(info['tyre_bottom_before_mm'], 1).tolist())
    print('levelling: plane slope dz/dx %.5f dz/dy %.5f -> pitch %.3f deg nose up, roll %.3f deg (positive = left side up), total tilt %.3f deg' % (a, b, info['pitch_nose_up_deg'], info['roll_left_up_deg'], info['tilt_deg']))
    print('levelling: tyre bottoms above the lowest one after (mm): %s (max %.2f)' % (np.round(resid, 2).tolist(), resid.max()))
    return out, info


def build_glb(pos, nrm, idx, meta_extra=None):
    pos = np.ascontiguousarray(pos, '<f4')
    nrm = np.ascontiguousarray(nrm, '<f4')
    idx = np.ascontiguousarray(idx.reshape(-1), '<u4')
    pb, nb, ib = pos.tobytes(), nrm.tobytes(), idx.tobytes()
    binchunk = pb + nb + ib
    pad = (-len(binchunk)) % 4
    binchunk += b'\0' * pad
    j = {
        'asset': {'version': '2.0', 'generator': 'stl_to_glb.py (go-kart chassis, Y-up glTF: X=kart x forward, Y=kart z up, Z=-kart y)'},
        'scene': 0,
        'scenes': [{'nodes': [0]}],
        'nodes': [{'name': 'GoKart', 'mesh': 0}],
        'meshes': [{'name': 'GoKart', 'primitives': [{'attributes': {'POSITION': 0, 'NORMAL': 1}, 'indices': 2, 'material': 0, 'mode': 4}]}],
        'materials': [{'name': 'KartMetal', 'pbrMetallicRoughness': {'baseColorFactor': [0.62, 0.62, 0.62, 1.0], 'metallicFactor': 0.0, 'roughnessFactor': 0.75}}],
        'accessors': [
            {'bufferView': 0, 'componentType': 5126, 'count': len(pos), 'type': 'VEC3', 'min': [float(x) for x in pos.min(0)], 'max': [float(x) for x in pos.max(0)]},
            {'bufferView': 1, 'componentType': 5126, 'count': len(nrm), 'type': 'VEC3'},
            {'bufferView': 2, 'componentType': 5125, 'count': len(idx), 'type': 'SCALAR', 'min': [int(idx.min())], 'max': [int(idx.max())]},
        ],
        'bufferViews': [
            {'buffer': 0, 'byteOffset': 0, 'byteLength': len(pb), 'target': 34962},
            {'buffer': 0, 'byteOffset': len(pb), 'byteLength': len(nb), 'target': 34962},
            {'buffer': 0, 'byteOffset': len(pb) + len(nb), 'byteLength': len(ib), 'target': 34963},
        ],
        'buffers': [{'byteLength': len(binchunk)}],
    }
    if meta_extra:
        j['asset']['extras'] = meta_extra
    js = json.dumps(j, separators=(',', ':')).encode('utf-8')
    js += b' ' * ((-len(js)) % 4)
    total = 12 + 8 + len(js) + 8 + len(binchunk)
    return (struct.pack('<III', 0x46546C67, 2, total) + struct.pack('<II', len(js), 0x4E4F534A) + js +
            struct.pack('<II', len(binchunk), 0x004E4942) + binchunk)


def main():
    args = [a for a in sys.argv[1:]]
    budget = 180000
    yaw_fix = True
    level = True
    report_path = None
    lib = None
    pos_args = []
    i = 0
    while i < len(args):
        if args[i] == '--budget': budget = int(args[i + 1]); i += 2
        elif args[i] == '--no-yaw': yaw_fix = False; i += 1
        elif args[i] == '--no-level': level = False; i += 1
        elif args[i] == '--report': report_path = args[i + 1]; i += 2
        elif args[i] == '--lib': lib = args[i + 1]; i += 2
        else: pos_args.append(args[i]); i += 1
    stl, out = pos_args
    global fs
    if lib: sys.path.append(lib)
    import fast_simplification
    fs = fast_simplification
    t0 = time.time()
    tri, fnorm = read_stl(stl)
    print('read %d triangles' % len(tri))
    P, F = weld(tri)
    print('welded vertices %d (from %d)' % (len(P), 3 * len(tri)))
    P64 = P.astype(np.float64)
    fn, area = face_normals_areas(P64, F)
    keep = (F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2]) & (area > 1e-9)
    # winding vs the file's stored normals (only used to report)
    agree = np.einsum('ij,ij->i', fn[keep], fnorm[keep].astype(np.float64))
    print('dropped degenerate triangles: %d; winding agrees with stored normals: %.4f of triangles' % ((~keep).sum(), (agree > 0).mean()))
    F = F[keep]
    # connected components
    nc, lab = components(len(P), F)
    flab = lab[F[:, 0]]
    comps = []
    for c in range(nc):
        m = flab == c
        if not m.any():
            continue
        vv = np.unique(F[m])
        comps.append({'id': c, 'mask': m, 'n': int(m.sum()), 'mn': P64[vv].min(0), 'mx': P64[vv].max(0)})
    print('components: %d' % len(comps))
    # --- strays: core box = bbox of the largest-bbox component (the frame), the rest decided by distance to it
    for c in comps:
        c['diag'] = float(np.linalg.norm(c['mx'] - c['mn']))
    frame = max(comps, key=lambda c: c['diag'])
    core_mn, core_mx = frame['mn'].copy(), frame['mx'].copy()
    # grow the core box by every component that overlaps it with the margin (wheels, brackets that stick out of the frame box)
    body_diag = float(np.linalg.norm(core_mx - core_mn))
    removed = []
    changed = True
    kept_ids = set([frame['id']])
    while changed:
        changed = False
        for c in comps:
            if c['id'] in kept_ids:
                continue
            gap = np.maximum(np.maximum(core_mn - c['mx'], c['mn'] - core_mx), 0.0)
            dist = float(np.linalg.norm(gap))
            if dist <= STRAY_MARGIN_MM or c['diag'] >= STRAY_MAX_DIAG_FRAC * body_diag:
                kept_ids.add(c['id'])
                core_mn = np.minimum(core_mn, c['mn']); core_mx = np.maximum(core_mx, c['mx'])
                changed = True
    for c in comps:
        if c['id'] not in kept_ids:
            removed.append({'bbox_mm': [[round(float(x), 1) for x in c['mn']], [round(float(x), 1) for x in c['mx']]], 'triangles': c['n']})
    print('removed strays:', removed)
    kept = [c for c in comps if c['id'] in kept_ids]
    print('kept components %d, triangles %d' % (len(kept), sum(c['n'] for c in kept)))

    # --- tyres (4 identical big components) -> yaw estimate and ground
    big = sorted(kept, key=lambda c: -c['n'])[:12]
    counts = {}
    for c in big:
        counts.setdefault(c['n'], []).append(c)
    tyres = [g for n, g in counts.items() if len(g) == 4 and n > 20000]
    yaw = 0.0
    wheel_z_min = None
    tyre_ids = set()
    if tyres:
        tyres = tyres[0]
        cen = np.array([(c['mn'] + c['mx']) / 2 for c in tyres])
        cen = cen[np.argsort(cen[:, 0])]
        fr, re = cen[:2], cen[2:]
        fr = fr[np.argsort(fr[:, 1])]; re = re[np.argsort(re[:, 1])]
        # wheelbase vectors rear-minus-front per side, axle vectors left(+y)-right(-y)
        wb = [re[0] - fr[0], re[1] - fr[1]]
        ax = [fr[1] - fr[0], re[1] - re[0]]
        ang = [math.atan2(v[1], v[0]) for v in wb] + [math.atan2(v[1], v[0]) - math.pi / 2 for v in ax]
        theta = float(np.mean(ang))              # direction of file +x_rear in the file's xy plane (rad)
        print('wheel centres (mm):', cen.round(1).tolist(), 'wheelbase/axle angles (deg):', np.degrees(ang).round(2).tolist())
        tyre_ids = set(c['id'] for c in tyres)
        if yaw_fix:
            yaw = theta
    # rotation in the file xy plane: kart front direction (file) = -x rotated by yaw  -> rotate so it becomes +x
    # file front angle = pi + yaw (front = -x) ; rotate by -(that)
    front_angle = (math.pi if FILE_FRONT_IS_MINUS_X else 0.0) + yaw
    ca, sa = math.cos(-front_angle), math.sin(-front_angle)
    Rz = np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1.0]])
    assert abs(np.linalg.det(Rz) - 1) < 1e-12                # proper rotation, no mirroring
    print('yaw correction applied: %.3f deg; total z rotation %.3f deg' % (math.degrees(yaw) if yaw_fix else 0.0, math.degrees(-front_angle)))

    # --- assemble the kept mesh in metres, kart frame
    kmask = np.zeros(len(F), bool)
    for c in kept:
        kmask |= c['mask']
    used_v = np.unique(F[kmask])
    remap = np.full(len(P), -1, np.int64); remap[used_v] = np.arange(len(used_v))
    PK = (P64[used_v] @ Rz.T) * 0.001
    FK = remap[F[kmask]]
    cl = flab[kmask]
    level_info = {'applied': False}
    if level and tyre_ids:
        PK, level_info = level_kart(PK, FK, cl, sorted(tyre_ids))
    print('input kart extents (m, before re-centring) x[%.4f %.4f] y[%.4f %.4f] z[%.4f %.4f]' % (PK[:,0].min(),PK[:,0].max(),PK[:,1].min(),PK[:,1].max(),PK[:,2].min(),PK[:,2].max()))
    # signed volume (outward winding check)
    vol = np.einsum('ij,ij->i', PK[FK[:, 0]], np.cross(PK[FK[:, 1]], PK[FK[:, 2]])).sum() / 6
    print('total signed volume %.6f m^3 (positive = outward CCW winding)' % vol)

    # --- decimation: small comps whole, mid comps (frame, bearings) halved, big comps (tyres, rims, engine) to r*n; r solved to hit the budget
    cids = np.unique(cl)
    cinfo = [(c, int((cl == c).sum())) for c in cids]
    def target_for(n, r):
        if n <= SMALL_KEEP: return n
        if n <= MID_MAX: return int(0.5 * n)
        return max(BIG_FLOOR, int(r * n))
    def total_for(r):
        return sum(target_for(n, r) for _, n in cinfo)
    lo, hi = 0.0, 1.0
    for _ in range(40):
        mid = (lo + hi) / 2
        if total_for(mid) > budget: hi = mid
        else: lo = mid
    r = lo
    print('decimation ratio r=%.4f -> planned %d triangles' % (r, total_for(r)))
    parts = []
    tyre_zmin = []
    nin = nout = 0
    for c, n in cinfo:
        sel = FK[cl == c]
        vv = np.unique(sel)
        rm = np.full(len(PK), -1, np.int64); rm[vv] = np.arange(len(vv))
        Pc, Fc = PK[vv], rm[sel]
        tgt = target_for(n, r)
        P2, F2 = decimate_component(Pc, Fc, tgt)
        # drop triangles that collapsed to nothing
        ok = (F2[:, 0] != F2[:, 1]) & (F2[:, 1] != F2[:, 2]) & (F2[:, 0] != F2[:, 2])
        F2 = F2[ok]
        nin += n; nout += len(F2)
        parts.append((P2, F2))
        if c in tyre_ids: tyre_zmin.append(P2[:, 2].min())
        if n > SMALL_KEEP:
            print('  comp %d: %d -> %d  bbox z before [%.4f %.4f] after [%.4f %.4f]  xy-extent before %s after %s' % (c, n, len(F2), Pc[:, 2].min(), Pc[:, 2].max(), P2[:, 2].min(), P2[:, 2].max(), np.ptp(Pc[:, :2], axis=0).round(4), np.ptp(P2[:, :2], axis=0).round(4)))
    print('decimated %d -> %d triangles' % (nin, nout))
    # concatenate (components stay separate meshes; no cross-component welding)
    allP, allF, base = [], [], 0
    for P2, F2 in parts:
        allP.append(P2); allF.append(F2 + base); base += len(P2)
    DP = np.concatenate(allP); DF = np.concatenate(allF)
    # origin from the decimated geometry: x,y at the bbox centre, z=0 at the lowest tyre point
    mn, mx = DP.min(0), DP.max(0)
    zg = min(tyre_zmin) if tyre_zmin else mn[2]
    offset = np.array([(mn[0] + mx[0]) / 2, (mn[1] + mx[1]) / 2, zg])
    DP = DP - offset
    print('final kart frame extents x[%.4f %.4f] y[%.4f %.4f] z[%.4f %.4f] m' % (DP[:, 0].min(), DP[:, 0].max(), DP[:, 1].min(), DP[:, 1].max(), DP[:, 2].min(), DP[:, 2].max()))
    pos, nrm, idx = smooth_normals(DP, DF, CORNER_ANGLE_DEG)
    print('output vertices %d, triangles %d' % (len(pos), len(idx)))
    # kart frame (x fwd, y left, z up) -> glTF Y-up (X, Y, Z) = (x, z, -y)
    gp = np.stack([pos[:, 0], pos[:, 2], -pos[:, 1]], 1)
    gn = np.stack([nrm[:, 0], nrm[:, 2], -nrm[:, 1]], 1)
    meta = {'frame': 'glTF Y-up; kart (x fwd, y left, z up) -> (X,Y,Z)=(x,z,-y); metres; origin x,y bbox centre, z=0 lowest wheel point'}
    glb = build_glb(gp, gn, idx, meta)
    with open(out, 'wb') as f:
        f.write(glb)
    ext = gp.max(0) - gp.min(0)
    kext = [float(ext[0]), float(ext[2]), float(ext[1])]
    print('wrote %s: %d bytes, %d triangles, kart extents x,y,z = %.4f %.4f %.4f m, %.1fs' % (out, len(glb), len(idx), kext[0], kext[1], kext[2], time.time() - t0))
    if report_path:
        with open(report_path, 'w') as f:
            json.dump({'bytes': len(glb), 'triangles': int(len(idx)), 'vertices': int(len(pos)), 'size_m': kext, 'removed': removed, 'yaw_deg': math.degrees(yaw) if yaw_fix else 0.0,
                       'gltf_min': gp.min(0).tolist(), 'gltf_max': gp.max(0).tolist(), 'decimation_ratio': r, 'rot_z_deg': math.degrees(-front_angle), 'offset_m': offset.tolist(), 'input_triangles_kept': nin,
                       'level': level_info}, f, indent=1)


if __name__ == '__main__':
    main()
