"""Step 1 of the skin: the volumes the skin wraps, taken from myohand_r.xml at its rest pose (open hand), written to
build/skin_prims.json for tools/skin_blender.py (Blender makes one smooth surface out of them), together
with the bone segments that tools/skin_weights.py uses to bind the surface to the bones.

Volumes: forearm and metacarpal capsules of the model, the palm pads, a wrist ellipsoid, finger capsules with skin
radii (thinner than the model's collision capsules, which touch between adjacent fingers), the soft pulps, and thin
webs between the finger bases and in the first web space.

Usage: .venv/Scripts/python.exe tools/skin_primitives.py
"""
import json
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build"
OUT.mkdir(exist_ok=True)
m = mujoco.MjModel.from_xml_path(str(ROOT / "public" / "model" / "myohand_r.xml"))
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
B = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
G = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)
FOREARM_CUT = 0.42                      # world x where the skin of the forearm ends (open edge)


def capsule_ends(geom):
    g = G(geom); assert g >= 0, geom
    a = d.geom_xmat[g].reshape(3, 3)[:, 2]; c = d.geom_xpos[g]; h = m.geom_size[g][1]
    p0, p1 = c - a * h, c + a * h
    return (p0, p1) if p0[0] < p1[0] else (p1, p0), m.geom_size[g][0]     # proximal first (fingers point to +x)


prims, segs = [], []


# group: volumes of one group blend smoothly; each finger (and the thumb) blends with the palm group but not with the
# other fingers, so adjacent fingers stay separate
GROUP = "palm"


def cap(p0, p1, r, name):
    prims.append(dict(type="capsule", name=name, group=GROUP, p0=list(map(float, p0)), p1=list(map(float, p1)), r=float(r)))


def ell(c, R, radii, name):
    prims.append(dict(type="ellipsoid", name=name, group=GROUP, c=list(map(float, c)), R=np.asarray(R).reshape(9).tolist(), radii=list(map(float, radii))))


def seg(name, body, p0, p1, nbrs):
    segs.append(dict(name=name, body=body, p0=list(map(float, p0)), p1=list(map(float, p1)), nbrs=nbrs))


# forearm: elliptical sections tapering to the wrist (adult distal forearm about 6.5 x 5 cm, wrist about 5.6 x 3.6 cm);
# the model's collision capsules (6 cm round) would make a drum
wrist = np.array([0.523, 0.004, 1.165])
f_start = np.array([FOREARM_CUT - 0.03, -0.004, 1.160])
for t in np.linspace(0, 1, 12):
    c = f_start + t * (wrist - np.array([0.008, 0, 0]) - f_start)
    ell(c, np.eye(3), (0.028, 0.033 - 0.005 * t, 0.025 - 0.007 * t), f"forearm{t:.1f}")
ell(np.array([0.528, 0.004, 1.166]), np.eye(3), (0.024, 0.029, 0.016), "carpus")
# metacarpals and palm pads (the pads are ellipsoid geoms of the model)
mc = {n: f"{e}mc_r" for n, e in ((2, "second"), (3, "third"), (4, "fourth"), (5, "fifth"))}
MC_GEOM = {2: "2mcskin_coll_r", 3: "3mcskin_coll_r", 4: "4mcski_r", 5: "5mcskin_r"}
mc_ends = {}
for n, g in MC_GEOM.items():
    (p0, p1), r = capsule_ends(g); mc_ends[n] = (p0, p1); cap(p0, p1, r, g)
for gname in ("thenar_pad", "hypothenar_pad", "palm_heel_pad", "mc_heads_pad"):
    g = G(gname); ell(d.geom_xpos[g], d.geom_xmat[g], m.geom_size[g] * 0.9, gname)
# thumb (its metacarpal belongs to the palm group, the phalanges to their own)
(t0, t1), _ = capsule_ends("1mcskin_r"); cap(t0, t1, 0.0095, "thumb_mc")
GROUP = "th"
(u0, u1), _ = capsule_ends("proximal_thumb_coll_r"); cap(u0, u1, 0.0085, "thumb_prox")
(v0, v1), _ = capsule_ends("distal_thumb_coll_r"); v1 = v1 + (v1 - v0) / np.linalg.norm(v1 - v0) * 0.003
cap(v0, v1, 0.0068, "thumb_dist")
# fingers: skin radii (mm) per phalanx, so that adjacent fingers keep a gap at rest
R_SKIN = {2: (8.2, 7.3, 6.4), 3: (8.4, 7.5, 6.5), 4: (7.8, 7.0, 6.2), 5: (6.8, 6.2, 5.6)}
GEOMS = {n: (f"proxph{n}_coll_r", f"midph{n}_coll_r", f"distph{n}_coll_r") for n in (2, 3, 4)}
GEOMS[5] = ("5proxph_coll_r", "5midph_coll_r", "5distph_coll_r")
BODIES = {n: (f"{n}proxph_r", f"midph{n}_r", f"distph{n}_r") for n in (2, 3, 4, 5)}
fing = {}
for n in (2, 3, 4, 5):
    GROUP = f"f{n}"
    ends = []
    for k, g in enumerate(GEOMS[n]):
        (p0, p1), _ = capsule_ends(g)
        if k == 2: p1 = p1 + (p1 - p0) / np.linalg.norm(p1 - p0) * 0.004         # the distal capsule was shortened for the pulp
        ends.append((p0, p1)); cap(p0, p1, R_SKIN[n][k] / 1000, g)
    fing[n] = ends
# soft pulps: ellipsoid fitted to the flex vertices (principal axes), slightly enlarged so the skin wraps them
for f in range(m.nflex):
    nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_FLEX, f)
    GROUP = "th" if "thumb" in nm else "f" + nm[-3]
    a, nv = m.flex_vertadr[f], m.flex_vertnum[f]
    P = d.flexvert_xpos[a:a + nv]; c = P.mean(0)
    w, V = np.linalg.eigh(np.cov((P - c).T))
    half = np.abs((P - c) @ V).max(0)
    ell(c, V, half + 0.0006, mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_FLEX, f))
GROUP = "palm"
# webs: thin skin folds between the finger bases (to about a third of the proximal phalanx)
for a_, b_ in ((2, 3), (3, 4), (4, 5)):
    pa, pb = fing[a_][0][0] + 0.25 * (fing[a_][0][1] - fing[a_][0][0]), fing[b_][0][0] + 0.25 * (fing[b_][0][1] - fing[b_][0][0])
    c = 0.5 * (pa + pb) + np.array([0, 0, -0.002]); x = (fing[a_][0][1] - fing[a_][0][0]); x /= np.linalg.norm(x)
    y = pa - pb; y -= np.dot(y, x) * x; y /= np.linalg.norm(y); z = np.cross(x, y)
    ell(c, np.column_stack([x, y, z]), (0.010, 0.5 * np.linalg.norm(pa - pb), 0.0035), f"web{a_}{b_}")
# first web space (thumb-index)
pa = t1; pb = mc_ends[2][0] + 0.6 * (mc_ends[2][1] - mc_ends[2][0])
c = 0.5 * (pa + pb); x = pb - pa; L = np.linalg.norm(x); x /= L
z = np.array([0, 0, 1.0]); z -= np.dot(z, x) * x; z /= np.linalg.norm(z); y = np.cross(z, x)
ell(c, np.column_stack([x, y, z]), (0.5 * L + 0.006, 0.014, 0.0065), "web1")
# soft tissue between the bases of the first and second metacarpals (without it a small tunnel opens on the dorsum)
pa = t0 + 0.35 * (t1 - t0); pb = mc_ends[2][0] + 0.2 * (mc_ends[2][1] - mc_ends[2][0])
ell(0.5 * (pa + pb), np.eye(3), (0.014, 0.5 * np.linalg.norm(pa - pb) + 0.006, 0.011), "thumb_base")

# bone segments (rest pose) and which segments a vertex may blend with (the kinematic neighbours)
(f0, f1), _ = capsule_ends("radius_coll_2_r")
seg("forearm", "radius_r", np.array([FOREARM_CUT - 0.02, f0[1], f0[2]]), wrist, ["carpus"])
seg("carpus", "lunate_r", wrist, d.xpos[B("capitate_r")] + np.array([0.008, 0, 0]), ["forearm", "mc2", "mc3", "mc4", "mc5", "th_mc"])
for n in (2, 3, 4, 5):
    seg(f"mc{n}", "lunate_r", *mc_ends[n], ["carpus", f"pp{n}"] + [f"mc{k}" for k in (n - 1, n + 1) if 2 <= k <= 5] + (["th_mc"] if n == 2 else []))
    for k, (pre, nm) in enumerate((("pp", "proximal"), ("mp", "middle"), ("dp", "distal"))):
        nb = [f"mc{n}" if k == 0 else f"{('pp', 'mp')[k - 1]}{n}"] + ([f"{('mp', 'dp')[k]}{n}"] if k < 2 else [])
        seg(f"{pre}{n}", BODIES[n][k], *fing[n][k], nb)
seg("th_mc", "firstmc_r", t0, t1, ["carpus", "th_pp", "mc2"])
seg("th_pp", "proximal_thumb_r", u0, u1, ["th_mc", "th_dp"])
seg("th_dp", "distal_thumb_r", v0, v1, ["th_pp"])

# tendons under the skin: the muscle-tendon paths at rest, from the distal forearm to the fingertips, as thin cords
# (tendon ~1.2 mm + skin) in the group of the nearest bone. The skin then covers them and shows the extensor ridges
SA = np.array([s["p0"] for s in segs]); SB = np.array([s["p1"] for s in segs])
def nearest_seg(p):
    ab = SB - SA; t = np.clip(np.einsum("sk,sk->s", p - SA, ab) / np.einsum("sk,sk->s", ab, ab), 0, 1)
    return segs[int(np.argmin(np.linalg.norm(p - (SA + t[:, None] * ab), axis=1)))]["name"]
import sys; sys.path.insert(0, str(Path(__file__).resolve().parent))
from skin_sdf import SkinSDF
base = SkinSDF(prims=dict(prims=list(prims), cut_x=FOREARM_CUT))   # the skin without the cords
n_cords = 0; n_far = 0
for ten in range(m.ntendon):
    adr, num = d.ten_wrapadr[ten], d.ten_wrapnum[ten]
    pts, obj = d.wrap_xpos.reshape(-1, 3)[adr:adr + num], d.wrap_obj.reshape(-1)[adr:adr + num]   # flat point arrays
    for k in range(num - 1):
        if obj[k] == -2 or obj[k + 1] == -2: continue          # a pulley splits the path
        p, q = pts[k], pts[k + 1]
        if min(p[0], q[0]) < 0.53 or np.linalg.norm(q - p) < 1e-4: continue
        # a straight stretch of the model's path may bowstring far from the bone: only cords within 4 mm of the skin
        if base(np.array([p, q, 0.5 * (p + q)])).max() > 0.004: n_far += 1; continue
        nm = nearest_seg(0.5 * (p + q))
        GROUP = f"f{nm[2]}" if nm[:2] in ("pp", "mp", "dp") else "th" if nm in ("th_pp", "th_dp") else "palm"
        cap(p, q, 0.0016, f"cord_{ten}_{k}"); n_cords += 1
GROUP = "palm"
(OUT / "skin_prims.json").write_text(json.dumps(dict(prims=prims, segs=segs, cut_x=FOREARM_CUT), indent=0))
print("RESULT_JSON " + json.dumps(dict(prims=len(prims), cords=n_cords, cords_too_far=n_far, segs=len(segs), out=str(OUT / "skin_prims.json"))))
