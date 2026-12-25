"""Step 3 of the skin: binds build/skin_mesh.json to the bones and writes the page's files public/model/skin.json
(header) + public/model/skin.bin (data).
 - Each vertex follows the bone segment nearest to it, blended with the kinematic neighbours of that segment only
   (weights exp(-(d - dmin)/sigma), at most 4): a joint bends smoothly, and the side of a finger is never pulled by
   the next finger.
 - Each vertex also gets the circulation region whose capillary bed colours it (pulp / middle / proximal phalanx of
   each finger, thenar, hypothenar, palm, dorsum; the forearm has none).
 - The rest pose of every bone body (qpos0) is stored: the page skins with pose(t) * rest^-1.
Binary layout (little endian): positions f32[n*3], indices u32[f*3], skinIndex u16[n*4], skinWeight f32[n*4], region u8[n].

Usage: .venv/Scripts/python.exe tools/skin_weights.py [--sigma 0.0015]
"""
import argparse, json
from pathlib import Path

import mujoco
import numpy as np

ap = argparse.ArgumentParser(); ap.add_argument("--sigma", type=float, default=0.0015); args = ap.parse_args()
ROOT = Path(__file__).resolve().parents[1]
M = json.load(open(ROOT / "build" / "skin_mesh.json")); P = json.load(open(ROOT / "build" / "skin_prims.json"))
V = np.array(M["verts"], float).reshape(-1, 3); F = np.array(M["faces"], np.int64).reshape(-1, 3)
segs = P["segs"]; names = [s["name"] for s in segs]; S = len(segs)
A = np.array([s["p0"] for s in segs]); B = np.array([s["p1"] for s in segs])
# distance of every vertex to every segment
AB = B - A
t = np.clip(np.einsum("nsk,sk->ns", V[:, None, :] - A[None], AB) / np.einsum("sk,sk->s", AB, AB), 0, 1)
D = np.linalg.norm(V[:, None, :] - (A[None] + t[..., None] * AB[None]), axis=-1)
near = D.argmin(1)
allowed = np.zeros((S, S), bool)
for i, s in enumerate(segs):
    allowed[i, i] = True
    for nb in s["nbrs"]: allowed[i, names.index(nb)] = True
Dm = np.where(allowed[near], D, np.inf)
W = np.exp(-(Dm - Dm.min(1, keepdims=True)) / args.sigma)
idx = np.argsort(-W, 1)[:, :4]; w = np.take_along_axis(W, idx, 1); w /= w.sum(1, keepdims=True)
# circulation regions (must match the bed regions of vessels.json)
REG = ["none", "pulp1", "prox1", "thenar", "hypothenar", "palm", "dorsum"] + [f"{k}{n}" for n in (2, 3, 4, 5) for k in ("pulp", "mid", "prox")]
nrm = np.zeros_like(V)
fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
for k in range(3): np.add.at(nrm, F[:, k], fn)
nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
palmar = nrm[:, 2] < 0.15                                   # the palm faces down (-z) at rest
region = np.zeros(len(V), np.uint8)
for i, nm in enumerate(names):
    sel = near == i
    if nm.startswith(("dp", "mp", "pp")):
        n = nm[2]; region[sel] = REG.index({"dp": "pulp", "mp": "mid", "pp": "prox"}[nm[:2]] + n)
    elif nm == "th_dp": region[sel] = REG.index("pulp1")
    elif nm == "th_pp": region[sel] = REG.index("prox1")
    elif nm == "th_mc": region[sel & palmar] = REG.index("thenar"); region[sel & ~palmar] = REG.index("dorsum")
    elif nm == "mc5": region[sel & palmar] = REG.index("hypothenar"); region[sel & ~palmar] = REG.index("dorsum")
    elif nm.startswith("mc") or nm == "carpus": region[sel & palmar] = REG.index("palm"); region[sel & ~palmar] = REG.index("dorsum")
# rest pose of the bone bodies
m = mujoco.MjModel.from_xml_path(str(ROOT / "public" / "model" / "myohand_r.xml")); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
bones = []
for s in segs:
    b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, s["body"])
    bones.append(dict(name=s["name"], body=s["body"], pos=d.xpos[b].round(7).tolist(), mat=d.xmat[b].round(7).tolist()))
bones_rest = bones
# the skin's volumes (without the tendon cords), each in the frame of its nearest bone segment: the page evaluates
# their signed distance in any pose (inside any volume = inside the hand, also where the skinned surface of a folded
# finger dips into the palm) to draw tendons and vessels under the skin
SEG_A, SEG_B = A, B
def nearest_bone(p):
    ab = SEG_B - SEG_A; tt = np.clip(np.einsum("sk,sk->s", p - SEG_A, ab) / np.einsum("sk,sk->s", ab, ab), 0, 1)
    return int(np.argmin(np.linalg.norm(p - (SEG_A + tt[:, None] * ab), axis=1)))
shell = []
for pr in P["prims"]:
    if pr["name"].startswith("cord_"): continue
    if pr["type"] == "capsule":
        p0, p1 = np.array(pr["p0"]), np.array(pr["p1"]); k = nearest_bone(0.5 * (p0 + p1))
    else:
        c = np.array(pr["c"]); k = nearest_bone(c)
    Rb, pb = np.array(bones_rest[k]["mat"]).reshape(3, 3), np.array(bones_rest[k]["pos"])
    loc = lambda x: (Rb.T @ (np.asarray(x) - pb)).round(7).tolist()
    if pr["type"] == "capsule": shell.append(dict(b=k, g=pr["group"], t="c", p0=loc(p0), p1=loc(p1), r=pr["r"]))
    else: shell.append(dict(b=k, g=pr["group"], t="e", c=loc(c), R=(Rb.T @ np.array(pr["R"]).reshape(3, 3)).round(7).reshape(9).tolist(), radii=pr["radii"]))
out = ROOT / "public" / "model"
blob =[V.astype("<f4").tobytes(), F.astype("<u4").tobytes(), idx.astype("<u2").tobytes(), w.astype("<f4").tobytes(), region.tobytes()]
(out / "skin.bin").write_bytes(b"".join(blob))
(out / "skin.json").write_text(json.dumps(dict(nverts=len(V), nfaces=len(F), bones=bones, regions=REG,
                                               shell=dict(prims=shell, k=0.004, kj=0.004, kp=0.008), layout=["position", "index", "skinIndex", "skinWeight", "region"],
                                               note="tools/skin_primitives.py -> skin_surface.py -> skin_blender.py -> skin_weights.py")))
blend = (w[:, 1] > 0.05).mean()
print("RESULT_JSON " + json.dumps(dict(verts=len(V), faces=len(F), bin_kb=round(sum(len(x) for x in blob) / 1024), blended_frac=round(float(blend), 3),
      regions={r: int((region == i).sum()) for i, r in enumerate(REG)}, shell_prims=len(shell))))
