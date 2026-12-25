"""Step 2 of the skin: one smooth closed surface around the volumes of build/skin_prims.json, in numpy.
 - Signed distance of each volume (capsule exact, ellipsoid by the usual first-order bound) on a regular grid.
 - Smooth union (polynomial smooth-min with a blend radius k) inside each group; every finger and the thumb blend
   with the palm group, and the fingers are then joined by a plain minimum, so adjacent fingers never web together.
 - Surface nets: one vertex per grid cell that the surface crosses (mean of the edge crossings), one quad per grid
   edge that crosses the surface; quads are oriented outward and split in triangles.
 - Taubin smoothing (no shrinkage) removes the grid steps; the forearm is opened at the cut plane.
Writes build/skin_mesh_raw.json (rest pose, world coordinates, metres).

Usage: .venv/Scripts/python.exe tools/skin_surface.py [--h 0.0008] [--k 0.004]
"""
import argparse, json, time
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--h", type=float, default=0.0008, help="grid step (m)")
ap.add_argument("--k", type=float, default=0.004, help="blend radius inside a group (m)")
ap.add_argument("--kj", type=float, default=0.004, help="blend radius between a finger and the palm (m)")
ap.add_argument("--kp", type=float, default=0.008, help="blend radius inside the palm group (pads, forearm, webs) (m)")
ap.add_argument("--taubin", type=int, default=10)
args = ap.parse_args()
ROOT = Path(__file__).resolve().parents[1]
P = json.load(open(ROOT / "build" / "skin_prims.json"))
t0 = time.time()
BIG = 0.05

# grid around all the volumes
lo = np.full(3, 1e9); hi = np.full(3, -1e9)
for pr in P["prims"]:
    if pr["type"] == "capsule":
        for q in (pr["p0"], pr["p1"]): lo = np.minimum(lo, np.array(q) - pr["r"]); hi = np.maximum(hi, np.array(q) + pr["r"])
    else:
        e = max(pr["radii"]); lo = np.minimum(lo, np.array(pr["c"]) - e); hi = np.maximum(hi, np.array(pr["c"]) + e)
lo -= 0.004; hi += 0.004
lo[0] = max(lo[0], P["cut_x"] - 0.004)
h = args.h
n = np.ceil((hi - lo) / h).astype(int) + 1
xs, ys, zs = (lo[k] + h * np.arange(n[k]) for k in range(3))


def box(c_lo, c_hi):
    """Index slices of the grid sub-box covering [c_lo, c_hi]."""
    a = np.clip(np.floor((c_lo - lo) / h).astype(int), 0, n - 1); b = np.clip(np.ceil((c_hi - lo) / h).astype(int) + 1, 0, n)
    return tuple(slice(a[k], b[k]) for k in range(3))


def sdf(pr, sl):
    X, Y, Z = np.meshgrid(xs[sl[0]], ys[sl[1]], zs[sl[2]], indexing="ij")
    p = np.stack([X, Y, Z], -1).astype(np.float64)
    if pr["type"] == "capsule":
        a, b = np.array(pr["p0"]), np.array(pr["p1"]); ab = b - a
        t = np.clip(((p - a) @ ab) / (ab @ ab), 0, 1)
        return np.linalg.norm(p - (a + t[..., None] * ab), axis=-1) - pr["r"]
    R = np.array(pr["R"]).reshape(3, 3); r = np.array(pr["radii"])
    q = (p - np.array(pr["c"])) @ R                       # local coordinates (R columns are the axes)
    k0 = np.linalg.norm(q / r, axis=-1); k1 = np.linalg.norm(q / (r * r), axis=-1)
    return k0 * (k0 - 1) / np.maximum(k1, 1e-9)


def smin(a, b, k):
    hh = np.clip(0.5 + 0.5 * (b - a) / k, 0, 1)
    return b * (1 - hh) + a * hh - k * hh * (1 - hh)


groups = {}
for pr in P["prims"]:
    g = groups.setdefault(pr["group"], np.full(n, BIG, np.float32))
    if pr["type"] == "capsule":
        pa, pb = np.array(pr["p0"]), np.array(pr["p1"]); m = pr["r"] + 2 * args.kp
        sl = box(np.minimum(pa, pb) - m, np.maximum(pa, pb) + m)
    else:
        m = max(pr["radii"]) + 2 * args.kp; sl = box(np.array(pr["c"]) - m, np.array(pr["c"]) + m)
    # the palm group (pads, carpus, forearm sections) blends more softly than the fingers
    k = args.kp if pr["group"] == "palm" else args.k
    g[sl] = smin(g[sl], sdf(pr, sl).astype(np.float32), k)
palm = groups.pop("palm")
D = palm.copy()
for name, g in groups.items():
    D = np.minimum(D, smin(palm, g, args.kj))
D[0] = BIG                                                 # the cut face stays open below (removed after meshing)
t1 = time.time()

# ---------------------------------------------------------------- surface nets
inside = D < 0
c = [inside[i:n[0] - 1 + i, j:n[1] - 1 + j, k:n[2] - 1 + k] for i in (0, 1) for j in (0, 1) for k in (0, 1)]
cnt = sum(x.astype(np.int8) for x in c)
active = (cnt > 0) & (cnt < 8)
ci = np.argwhere(active)
vid = np.full(active.shape, -1, np.int32); vid[tuple(ci.T)] = np.arange(len(ci))
corner = np.array([(i, j, k) for i in (0, 1) for j in (0, 1) for k in (0, 1)])
edges = [(a, b) for a in range(8) for b in range(a + 1, 8) if np.abs(corner[a] - corner[b]).sum() == 1]
vals = np.stack([D[ci[:, 0] + i, ci[:, 1] + j, ci[:, 2] + k] for i, j, k in corner], 1)
acc = np.zeros((len(ci), 3)); num = np.zeros(len(ci))
for a, b in edges:
    va, vb = vals[:, a], vals[:, b]; cross = (va < 0) != (vb < 0)
    t = np.where(cross, va / np.where(cross, va - vb, 1), 0)
    acc += cross[:, None] * (corner[a] + t[:, None] * (corner[b] - corner[a])); num += cross
V = lo + h * (ci + acc / np.maximum(num, 1)[:, None])
tris = []
for ax in range(3):
    o1, o2 = [(1, 2), (0, 2), (0, 1)][ax]
    sh = [slice(None)] * 3; sh2 = [slice(None)] * 3; sh2[ax] = slice(1, None); sh[ax] = slice(0, -1)
    s0, s1 = inside[tuple(sh)], inside[tuple(sh2)]
    e = np.argwhere(s0 != s1)
    e = e[(e[:, o1] > 0) & (e[:, o2] > 0) & (e[:, o1] < n[o1] - 1) & (e[:, o2] < n[o2] - 1)]
    out_pos = ~inside[tuple(e.T)]                               # True: the outside is at the lower end of the edge
    def cell(d1, d2):
        q = e.copy(); q[:, o1] -= d1; q[:, o2] -= d2; return vid[tuple(q.T)]
    a, b, cc, d = cell(1, 1), cell(0, 1), cell(0, 0), cell(1, 0)
    ok = (a >= 0) & (b >= 0) & (cc >= 0) & (d >= 0)
    a, b, cc, d, out_pos = a[ok], b[ok], cc[ok], d[ok], out_pos[ok]
    T = np.concatenate([np.stack([a, b, cc], 1), np.stack([a, cc, d], 1)])
    flip = np.concatenate([out_pos, out_pos])
    nrm = np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]])[:, ax]
    want = np.where(flip, -1.0, 1.0)                            # outward normal along -ax when the outside is below
    T[nrm * want < 0] = T[nrm * want < 0][:, [0, 2, 1]]
    tris.append(T)
F = np.concatenate(tris)
F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]

# ---------------------------------------------------------------- Taubin smoothing (lambda/mu), keeps the volume
E = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
deg = np.bincount(E[:, 0], minlength=len(V)).astype(float)
def lap(X):
    s = np.zeros_like(X); np.add.at(s, E[:, 0], X[E[:, 1]]); return s / np.maximum(deg, 1)[:, None] - X
for _ in range(args.taubin):
    V = V + 0.5 * lap(V); V = V - 0.53 * lap(V)
# open the forearm at the cut plane: drop faces proximal to it
keep = (V[F].min(1)[:, 0] > P["cut_x"])
F = F[keep]
used = np.unique(F); remap = np.full(len(V), -1); remap[used] = np.arange(len(used)); V = V[used]; F = remap[F]
out = ROOT / "build" / "skin_mesh_raw.json"
json.dump(dict(verts=np.round(V, 6).reshape(-1).tolist(), faces=F.reshape(-1).tolist()), open(out, "w"))
print("RESULT_JSON " + json.dumps(dict(grid=n.tolist(), verts=len(V), faces=len(F), sdf_s=round(t1 - t0, 1), total_s=round(time.time() - t0, 1),
      bbox_mm=[int(v) for v in np.r_[V.min(0), V.max(0)] * 1000])))
