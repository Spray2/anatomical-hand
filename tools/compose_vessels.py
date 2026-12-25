"""Builds the 1D blood network of the hand: arteries, veins and capillary beds as nodes fixed to the bones of
myohand_r.xml (body-local coordinates), written to public/model/vessels.json. The page turns it into a pulsatile
resistance-compliance circuit (Poiseuille resistance from radius and length, compliance from distensibility).

Anatomy (right hand, classic pattern): radial and ulnar arteries at the wrist; the ulnar artery forms the superficial
palmar arch (closed by the superficial palmar branch of the radial artery), the radial artery passes the anatomical
snuffbox and forms the deep palmar arch (closed by the deep branch of the ulnar artery); three common palmar digital
arteries (joined by the palmar metacarpal arteries from the deep arch) split at the web spaces into the proper palmar
digital arteries, two per finger, that meet in a distal arch in the pulp. The thumb gets the princeps pollicis, the
radial side of the index the radialis indicis. Veins drain dorsally: dorsal digital veins -> dorsal metacarpal veins
-> dorsal venous arch -> cephalic (radial) and basilic (ulnar) veins. Venae comitantes and palmar veins are not drawn: the radii of the dorsal digital veins are effective radii of the bundle of parallel veins of a finger (a single 0.6 mm vein would drop 17 mmHg per phalanx).

Usage: .venv/Scripts/python.exe tools/compose_vessels.py
"""
import json
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
m = mujoco.MjModel.from_xml_path(str(ROOT / "public" / "model" / "myohand_r.xml"))
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
Z = np.array([0.0, 0.0, 1.0])
FINGERS = {2: ("second", "indice"), 3: ("third", "medio"), 4: ("fourth", "anulare"), 5: ("fifth", "mignolo")}
CAPS = {"radius_r": "radius_coll_2_r", "firstmc_r": "1mcskin_r", "proximal_thumb_r": "proximal_thumb_coll_r",
        "distal_thumb_r": "distal_thumb_coll_r", "secondmc_r": "2mcskin_coll_r", "thirdmc_r": "3mcskin_coll_r",
        "fourthmc_r": "4mcski_r", "fifthmc_r": "5mcskin_r", "5proxph_r": "5proxph_coll_r", "midph5_r": "5midph_coll_r",
        "distph5_r": "5distph_coll_r"}
for n in (2, 3, 4):
    CAPS[f"{n}proxph_r"] = f"proxph{n}_coll_r"; CAPS[f"midph{n}_r"] = f"midph{n}_coll_r"; CAPS[f"distph{n}_r"] = f"distph{n}_coll_r"
BONE_R = {"distph": 0.0055}           # the distal phalanx capsule was thinned for the pulps: use the real bone + skin size

body_id = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
geom_id = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)


def frame(bone):
    """Capsule centre, proximal->distal unit u, palmar unit P, radial unit S, half length, radius."""
    g = geom_id(CAPS[bone]); assert g >= 0, bone
    a = d.geom_xmat[g].reshape(3, 3)[:, 2].copy()
    u = a if a[0] > 0 else -a                                   # fingers, palm and forearm point to +x
    P = -Z - np.dot(-Z, u) * u; P /= np.linalg.norm(P)          # the palm faces down (-z)
    S = np.cross(u, P)                                         # radial side (+y, thumb side) for a right hand
    r = next((v for k, v in BONE_R.items() if bone.startswith(k)), m.geom_size[g][0])
    return d.geom_xpos[g].copy(), u, P, S, m.geom_size[g][1], r


def pt(bone, t, palm, side):
    """World point at t (-1 proximal end, +1 distal end) along the bone, offset palm*r palmar and side*r radial."""
    c, u, P, S, h, r = frame(bone)
    return c + u * (t * h) + P * (palm * r) + S * (side * r)


nodes, edges, beds = [], [], []
index = {}


try:                                   # keep the vessels under the skin (tools/skin_primitives.py must have run)
    import sys; sys.path.insert(0, str(Path(__file__).resolve().parent))
    from skin_sdf import SkinSDF
    SKIN = SkinSDF(); SKIN_CUT = SKIN.P["cut_x"] + 0.01
except FileNotFoundError:
    SKIN = None
DEPTH = {"a": 0.0025, "v": 0.0015}     # arteries deeper than the subcutaneous dorsal veins
moved = []


def node(name, body, p, kind):
    b = body_id(body); assert b >= 0, body
    if SKIN is not None and kind in DEPTH and p[0] > SKIN_CUT:
        q = SKIN.push_inside(p, DEPTH[kind])
        if np.linalg.norm(q - p) > 1e-4: moved.append((name, round(float(np.linalg.norm(q - p)) * 1000, 1)))
        p = q
    R = d.xmat[b].reshape(3, 3)
    index[name] = len(nodes)
    nodes.append(dict(name=name, body=body, kind=kind, p=[round(float(v), 6) for v in R.T @ (p - d.xpos[b])]))
    return name


def edge(a, b, kind, r, label):
    edges.append(dict(a=index[a], b=index[b], kind=kind, r=r, label=label))


def chain(names, kind, r, label):
    rs = r if isinstance(r, (list, tuple)) else [r] * (len(names) - 1)
    for i in range(len(names) - 1):
        edge(names[i], names[i + 1], kind, rs[i], label)


def bed(name, art, vein, body, region, share, label):
    """Capillary bed: arterioles from the artery node(s) to a bed node (tissue blood volume), venules to the vein node.
    `share` is the fraction of resting hand flow it should carry (the page turns it into resistances)."""
    arts = art if isinstance(art, list) else [art]
    p = np.mean([np.array(_world(a)) for a in arts] + [np.array(_world(vein))], axis=0)
    node(name, body, p, "bed")
    beds.append(dict(node=index[name], arts=[index[a] for a in arts], vein=index[vein], region=region, share=share, label=label))


def _world(name):
    n = nodes[index[name]]; b = body_id(n["body"])
    return d.xpos[b] + d.xmat[b].reshape(3, 3) @ np.array(n["p"])


# ---------------------------------------------------------------- forearm (boundary nodes at the proximal end)
fa = "radius_r"
for nm, side, kind in (("ra", 0.75, "a"), ("ua", -1.35, "a")):
    node(f"{nm}0", fa, pt(fa, -0.2, 0.9, side), "bc_a")
    node(f"{nm}1", fa, pt(fa, 0.6, 0.9, side), kind)
    node(f"{nm}2", fa, pt(fa, 1.15, 0.85, side), kind)       # at the wrist crease (pulse point of the radial artery)
chain(["ra0", "ra1", "ra2"], "a", [0.00125, 0.00118], "Arteria radiale")
chain(["ua0", "ua1", "ua2"], "a", [0.0013, 0.00122], "Arteria ulnare")
for nm, side, lab in (("ce", 0.9, "Vena cefalica"), ("ba", -1.4, "Vena basilica")):
    node(f"{nm}0", fa, pt(fa, -0.2, -0.95, side), "bc_v")
    node(f"{nm}1", fa, pt(fa, 0.6, -0.95, side), "v")
    node(f"{nm}2", fa, pt(fa, 1.15, -0.9, side), "v")

# ---------------------------------------------------------------- wrist and palm arteries
mc = {n: f"{FINGERS[n][0]}mc_r" for n in FINGERS}
sc = d.xpos[body_id("scaphoid_r")]; pis = d.xpos[body_id("pisiform_r")]
node("snuff", "scaphoid_r", sc + np.array([0.004, 0.014, 0.006]), "a")              # anatomical snuffbox, dorsal-radial
node("ra_in", "secondmc_r", 0.5 * (pt("secondmc_r", -0.85, 1.2, 0.6) + pt("firstmc_r", -0.6, 0.8, -0.8)), "a")
chain(["ra2", "snuff", "ra_in"], "a", 0.0011, "Arteria radiale")
node("guyon", "pisiform_r", pis + np.array([0.006, 0.0, -0.006]), "a")             # Guyon's canal, palmar to the pisiform
chain(["ua2", "guyon"], "a", 0.0012, "Arteria ulnare")
# deep palmar arch at the metacarpal bases
for n in (2, 3, 4, 5):
    node(f"dpa{n}", mc[n], pt(mc[n], -0.55, 1.25, -0.55 if n < 5 else 0.0), "a")
node("dub", "fifthmc_r", pt("fifthmc_r", -0.85, 1.3, -0.9), "a")                   # deep branch of the ulnar artery
chain(["ra_in", "dpa2", "dpa3", "dpa4", "dpa5", "dub"], "a", [0.0011, 0.001, 0.0009, 0.0009, 0.00095], "Arcata palmare profonda")
edge("guyon", "dub", "a", 0.00095, "Ramo profondo dell'arteria ulnare")
# superficial palmar arch, more distal and superficial (level of the extended thumb's distal border)
node("spa_u", "fifthmc_r", pt("fifthmc_r", -0.3, 1.9, -0.6), "a")
for n in (5, 4, 3, 2):
    node(f"spa{n}", mc[n], pt(mc[n], 0.15 if n in (3, 4) else 0.05, 1.9, -0.55), "a")
node("spa_r", "secondmc_r", pt("secondmc_r", -0.4, 1.9, 1.4), "a")
chain(["guyon", "spa_u", "spa5", "spa4", "spa3", "spa2", "spa_r"], "a", [0.00095, 0.00095, 0.00093, 0.0009, 0.0008, 0.0006], "Arcata palmare superficiale")
node("rspb", "firstmc_r", pt("firstmc_r", -0.6, 1.0, -0.6), "a")                   # superficial palmar branch, over the thenar
chain(["ra2", "rspb", "spa_r"], "a", 0.0005, "Ramo palmare superficiale dell'arteria radiale")

# web spaces: common palmar digital arteries split into the proper digital arteries
for a_, b_, arch in ((2, 3, "spa2"), (3, 4, "spa4"), (4, 5, "spa5")):
    w = f"web{a_}{b_}"
    node(w, mc[a_], 0.5 * (pt(mc[a_], 0.95, 1.3, -0.9) + pt(mc[b_], 0.95, 1.3, 0.9)), "a")
    edge(arch, w, "a", 0.00086, "Arteria digitale palmare comune")
    edge(f"dpa{b_}", w, "a", 0.00055, "Arteria metacarpale palmare")

# ---------------------------------------------------------------- fingers: proper digital arteries, pulp arch, dorsal veins
SRC = {(2, "r"): None, (2, "u"): "web23", (3, "r"): "web23", (3, "u"): "web34", (4, "r"): "web34", (4, "u"): "web45",
       (5, "r"): "web45", (5, "u"): None}
for n, (en, it) in FINGERS.items():
    px, md, ds = f"{n}proxph_r", f"midph{n}_r", f"distph{n}_r"
    for s, sgn, nm in (("r", 1, "radiale"), ("u", -1, "ulnare")):
        pts = [node(f"pd{n}{s}0", px, pt(px, -0.85, 0.75, 0.8 * sgn), "a"),
               node(f"pd{n}{s}1", md, pt(md, -0.8, 0.75, 0.8 * sgn), "a"),
               node(f"pd{n}{s}2", ds, pt(ds, -0.7, 0.75, 0.85 * sgn), "a")]
        src = SRC[(n, s)]
        if src is None and n == 2:                                       # radialis indicis, from the deep arch
            node("rind", mc[2], pt(mc[2], 0.2, 1.1, 1.0), "a")
            chain(["ra_in", "rind", pts[0]], "a", 0.00055, "Arteria radiale dell'indice")
        elif src is None:                                                # ulnar side of the little finger, from the superficial arch
            node("pd5u_m", mc[5], pt(mc[5], 0.6, 1.2, -1.0), "a")
            chain(["spa_u", "pd5u_m", pts[0]], "a", 0.0006, "Arteria digitale propria · mignolo (ulnare)")
        else:
            edge(src, pts[0], "a", 0.0006, f"Arteria digitale propria · {it} ({nm})")
        chain(pts, "a", [0.0006, 0.0005], f"Arteria digitale propria · {it} ({nm})")
    node(f"pulp{n}", ds, pt(ds, 0.3, 0.9, 0.0), "a")                     # distal arch in the pulp
    edge(f"pd{n}r2", f"pulp{n}", "a", 0.0003, f"Arcata distale · {it}")
    edge(f"pd{n}u2", f"pulp{n}", "a", 0.0003, f"Arcata distale · {it}")
    vs = [node(f"dv{n}3", ds, pt(ds, -0.2, -1.05, 0.0), "v"), node(f"dv{n}2", md, pt(md, 0.0, -1.0, 0.0), "v"),
          node(f"dv{n}1", px, pt(px, 0.0, -1.0, 0.0), "v"), node(f"dv{n}0", mc[n], pt(mc[n], 0.85, -1.05, 0.0), "v")]
    chain(vs, "v", [0.0005, 0.00065, 0.0008], f"Vena digitale dorsale · {it}")
    bed(f"bed{n}_pulp", f"pulp{n}", f"dv{n}3", ds, f"pulp{n}", 0.10, f"Letto capillare del polpastrello · {it}")
    bed(f"bed{n}_mid", [f"pd{n}r1", f"pd{n}u1"], f"dv{n}2", md, f"mid{n}", 0.02, f"Letto capillare della falange media · {it}")
    bed(f"bed{n}_prox", [f"pd{n}r0", f"pd{n}u0"], f"dv{n}1", px, f"prox{n}", 0.025, f"Letto capillare della falange prossimale · {it}")

# thumb: princeps pollicis -> two proper digital arteries -> pulp arch
tp, td = "proximal_thumb_r", "distal_thumb_r"
node("pp0", "firstmc_r", pt("firstmc_r", 0.1, 1.1, -0.5), "a")
chain(["ra_in", "pp0"], "a", 0.00062, "Arteria principale del pollice")
for s, sgn, nm in (("r", 1, "radiale"), ("u", -1, "ulnare")):
    a0 = node(f"pd1{s}0", tp, pt(tp, -0.85, 0.75, 0.8 * sgn), "a"); a1 = node(f"pd1{s}1", td, pt(td, -0.7, 0.75, 0.85 * sgn), "a")
    edge("pp0", a0, "a", 0.00065, f"Arteria digitale propria · pollice ({nm})"); edge(a0, a1, "a", 0.00055, f"Arteria digitale propria · pollice ({nm})")
node("pulp1", td, pt(td, 0.3, 0.9, 0.0), "a")
edge("pd1r1", "pulp1", "a", 0.0003, "Arcata distale · pollice"); edge("pd1u1", "pulp1", "a", 0.0003, "Arcata distale · pollice")
tv = [node("dv13", td, pt(td, -0.2, -1.05, 0.0), "v"), node("dv12", tp, pt(tp, 0.0, -1.0, 0.0), "v"),
      node("dv11", "firstmc_r", pt("firstmc_r", 0.3, -1.0, 0.0), "v")]
chain(tv, "v", [0.0005, 0.0008], "Vena digitale dorsale · pollice")
bed("bed1_pulp", "pulp1", "dv13", td, "pulp1", 0.10, "Letto capillare del polpastrello · pollice")
bed("bed1_prox", ["pd1r0", "pd1u0"], "dv12", tp, "prox1", 0.03, "Letto capillare della falange prossimale · pollice")

# ---------------------------------------------------------------- dorsal venous arch and the veins of the forearm
for n in (2, 3, 4, 5):
    node(f"dva{n}", mc[n], pt(mc[n], -0.1, -1.15, 0.0), "v")
chain([f"dv{n}0" for n in (2,)] + ["dva2"], "v", 0.0008, "Vena metacarpale dorsale")
for n in (3, 4, 5):
    edge(f"dv{n}0", f"dva{n}", "v", 0.0008, "Vena metacarpale dorsale")
node("ce_root", "scaphoid_r", sc + np.array([0.008, 0.018, 0.014]), "v")             # cephalic origin over the snuffbox
node("ba_root", "triquetrum_r", d.xpos[body_id("triquetrum_r")] + np.array([0.006, -0.014, 0.012]), "v")
chain(["dv11", "ce_root"], "v", 0.0009, "Vena digitale dorsale · pollice")
chain(["ce_root", "dva2", "dva3", "dva4", "dva5", "ba_root"], "v", [0.0012, 0.0011, 0.001, 0.001, 0.0011], "Arcata venosa dorsale")
chain(["ce_root", "ce2", "ce1", "ce0"], "v", [0.0016, 0.0018, 0.0018], "Vena cefalica")
chain(["ba_root", "ba2", "ba1", "ba0"], "v", [0.0013, 0.00145, 0.00145], "Vena basilica")

# ---------------------------------------------------------------- palm beds
bed("bed_thenar", ["rspb", "pp0"], "ce_root", "firstmc_r", "thenar", 0.09, "Letto capillare dell'eminenza tenar")
bed("bed_hypo", ["spa_u", "pd5u_m"], "ba_root", "fifthmc_r", "hypothenar", 0.07, "Letto capillare dell'eminenza ipotenar")
bed("bed_palm", ["spa3", "spa4", "dpa3"], "dva3", "thirdmc_r", "palm", 0.09, "Letto capillare del palmo")
bed("bed_dorsum", ["dpa2", "dpa5"], "dva4", "fourthmc_r", "dorsum", 0.05, "Letto capillare del dorso")

tot = sum(b["share"] for b in beds)
for b in beds:
    b["share"] = round(b["share"] / tot, 4)
lengths = []
for e in edges:
    pa, pb = _world(nodes[e["a"]]["name"]), _world(nodes[e["b"]]["name"])
    e["len"] = round(float(np.linalg.norm(pa - pb)), 5); lengths.append(e["len"])
out = dict(nodes=nodes, edges=edges, beds=beds,
           note="Built by tools/compose_vessels.py from myohand_r.xml. Positions are body-local (m), radii inner (m).")
(ROOT / "public" / "model" / "vessels.json").write_text(json.dumps(out, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")
print("RESULT_JSON " + json.dumps(dict(nodes=len(nodes), edges=len(edges), beds=len(beds), moved_under_skin=len(moved),
      moved_max_mm=max([x[1] for x in moved], default=0),
      bc=[n["name"] for n in nodes if n["kind"].startswith("bc")], len_mm=[round(min(lengths) * 1000, 1), round(max(lengths) * 1000, 1)],
      short=[(nodes[e["a"]]["name"], nodes[e["b"]]["name"], round(e["len"] * 1000, 1)) for e in edges if e["len"] < 0.004])))
