"""Build a right forearm + hand MJCF for the browser from MyoSim's component XML files (data only).

MyoSim (Apache-2.0, vendor/myo_sim) ships the right arm as four XML components (assets, tendons, muscles, chain) and
derives its hand model by pruning the arm. This script does the same with the mujoco package only, without running
MyoSim's Python: the arm is assembled with MuJoCo <include>s, then the proximal joints, the actuators that do not act on
the wrist and hand, their tendons and the unused wrapping geoms are removed, and the arm is posed with the forearm
in front of the body (the same preview pose MyoSim bakes).

Usage: .venv/Scripts/python.exe tools/compose_hand.py
Writes public/model/myohand_r.xml and the mesh files it uses, prints RESULT_JSON.
"""
import json, os, re, shutil, sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODELS = ROOT / "vendor" / "myo_sim" / "myo_sim" / "models"
OUT = ROOT / "public" / "model"

HAND_ACTUATORS = {
    "ECRL", "ECRB", "ECU", "FCR", "FCU", "PL", "PT", "PQ", "FDS5", "FDS4", "FDS3", "FDS2", "FDP5", "FDP4", "FDP3",
    "FDP2", "EDC5", "EDC4", "EDC3", "EDC2", "EDM", "EIP", "EPL", "EPB", "FPL", "APL", "OP", "RI2", "LU_RB2",
    "UI_UB2", "RI3", "LU_RB3", "UI_UB3", "RI4", "LU_RB4", "UI_UB4", "RI5", "LU_RB5", "UI_UB5"}
REMOVED_JOINTS = {
    "sternoclavicular_r2_r", "sternoclavicular_r3_r", "unrotscap_r3_r", "unrotscap_r2_r", "acromioclavicular_r2_r",
    "acromioclavicular_r3_r", "acromioclavicular_r1_r", "unrothum_r1_r", "unrothum_r3_r", "unrothum_r2_r",
    "elv_angle_r", "shoulder_elv_r", "shoulder1_r2_r", "shoulder_rot_r", "elbow_flexion_r"}
PREVIEW_POSE = {"elv_angle_r": 1.57, "shoulder_elv_r": 1.57, "shoulder_rot_r": -1.57}
PHANTOMS = {"clavphant_r", "scapphant_r", "humphant_r", "humphant1_r"}
ARM_ROLL_DEG = -25          # forearm roll that levels the knuckles (no supinator in MyoHand)
ARM_EXTRA_MASS = 3.0        # kg on the arm root besides the modelled forearm/hand (the page can change it for a fall)

# 1. assemble the arm from its components (their own <compiler>/<size>/<option> are dropped, as MyoSim does, so
#    mesh paths resolve against the models folder)
import xml.etree.ElementTree as ET
A = MODELS / "arm" / "assets"
root = ET.Element("mujoco", {"model": "myohand_r"})
ET.SubElement(root, "compiler", angle="radian", meshdir=MODELS.as_posix(), texturedir=MODELS.as_posix(),
              balanceinertia="true", inertiafromgeom="auto", boundmass="0.001", boundinertia="0.0001")
ET.SubElement(root, "option", timestep="0.002")
for f in ("myoarm_r_assets.xml", "myoarm_r_tendon.xml", "myoarm_r_muscle.xml"):
    for child in ET.parse(A / f).getroot():
        if child.tag not in {"compiler", "size", "option"}:
            root.append(child)
wb = ET.SubElement(root, "worldbody")
ET.SubElement(wb, "light", name="key", pos="0.6 -0.8 1.8", dir="-0.3 0.4 -1", directional="true")
arm = ET.SubElement(wb, "body", name="myoarm_r_root", pos="0 0 1.0")
ET.SubElement(arm, "site", name="arm_root_attach_r", size="0.01")
for child in ET.parse(A / "myoarm_r_chain.xml").getroot():
    arm.append(child)
# APL path. In MyoSim the abductor pollicis longus runs straight from the distal radius to the base of the thumb
# metacarpal and has ~0 mm of CMC flexion/extension arm and +2.7 mm of abduction arm, so the thumb CMC could be
# extended with 1.1 N·m against 11.5 N·m of flexion (APL gave 0.006 N·m). Smutz et al. 1998 (as tabulated by
# Valero-Cuevas et al. 2003): APL extends the CMC by 7.2 +- 3.4 mm and abducts it by 10.5 +- 3.3 mm. The real tendon
# turns around the radial border of the carpus (first dorsal compartment): its first metacarpal site becomes a via point
# on the trapezium and the next one moves on the metacarpal base. Positions fitted by grid search (body-local, so
# independent of the pose): arms 5.2 mm extension, 9.0 mm abduction (within the SDs; a single moved insertion reached
# 7.7 / 5.0 mm at most).
APL_VIA = ("trapezium_r", (-0.0022, 0.01186, -0.00253))
APL_P7 = (0.00407, 0.00938, -0.00473)
_bodies = {e.get("name"): e for e in root.iter("body")}
_sites = {e.get("name"): (e, parent) for parent in root.iter("body") for e in parent.findall("site")}
_p6, _p6_parent = _sites["APL-P6_r"]
_p6_parent.remove(_p6); _p6.set("pos", " ".join(f"{v:.5f}" for v in APL_VIA[1])); _bodies[APL_VIA[0]].append(_p6)
_sites["APL-P7_r"][0].set("pos", " ".join(f"{v:.5f}" for v in APL_P7))
spec = mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))

# 2. prune to wrist and hand (before compiling: the shoulder tendons use sites on the torso, which is not loaded)
for a in list(spec.actuators):
    if a.name not in HAND_ACTUATORS:
        spec.delete(a)
keep = {a.target for a in spec.actuators}
for t in list(spec.tendons):
    if t.name not in keep:
        spec.delete(t)
wrapped = set()
for t in spec.tendons:
    for k in range(len(t.path)):
        tg = t.path[k].target
        if tg is not None and tg.__class__.__name__ == "MjsGeom":
            wrapped.add(tg.name)
for g in list(spec.geoms):
    if g.group == 3 and g.name not in wrapped:
        spec.delete(g)

model = spec.compile(); data = mujoco.MjData(model)        # bake the preview pose into the body frames
for j, v in PREVIEW_POSE.items():
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)
    if jid >= 0:
        data.qpos[model.jnt_qposadr[jid]] = v
mujoco.mj_forward(model, data)
for b in spec.bodies:
    if not b.name:
        continue
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, b.name)
    if bid <= 0:
        continue
    pid = model.body_parentid[bid]
    R = np.zeros(9); mujoco.mju_quat2Mat(R, data.xquat[pid])
    b.pos = R.reshape(3, 3).T @ (data.xpos[bid] - data.xpos[pid])
    qi = np.array([data.xquat[pid][0], *(-data.xquat[pid][1:])]); q = np.zeros(4)
    mujoco.mju_mulQuat(q, qi, data.xquat[bid]); b.quat = q
for e in list(spec.equalities):
    if e.name1 in REMOVED_JOINTS or e.name2 in REMOVED_JOINTS:
        spec.delete(e)
for j in REMOVED_JOINTS:
    jt = spec.joint(j)
    if jt is not None:
        spec.delete(jt)
for b in PHANTOMS:
    body = spec.body(b)
    if body is not None and len(body.joints) == 0:
        body.inertia = [1e-4] * 3

# passive elasticity: MyoHand has zero joint stiffness and its muscles give no passive force inside their working
# range, so a released finger stayed where the muscles left it (FDS5 released: little finger still at 88-90 deg after
# 4 s). Each joint gets a linear spring toward the relaxed-hand posture (k in N·m/rad, rest angle in degrees).
#   MCP flexion: k 0.04 (Shi et al. 2020, healthy index MCP 0.033-0.047 N·m/rad, resting angle 40-58 deg);
#   rest cascade 40-55 deg from index to little (relaxed hand: MCP 45-75, PIP 0-20, DIP 0-10 deg in clinical texts).
#   PIP, DIP, thumb, MCP abduction, wrist and forearm: estimates scaled from the MCP value (no measurement read);
#   wrist deviation stiffer than flexion (Formica et al. 2012: radial-ulnar stiffer than flexion-extension).
PASSIVE = [  # regex on the joint name, k, rest angle (deg); first match wins
    (r"^mcp2_flexion", 0.04, 40), (r"^mcp3_flexion", 0.04, 45), (r"^mcp4_flexion", 0.04, 50), (r"^mcp5_flexion", 0.04, 55),
    (r"^mcp\d_abduction", 0.03, 0), (r"^pm\d", 0.03, 15), (r"^md\d", 0.015, 5),
    (r"^cmc_flexion", 0.05, 0), (r"^cmc_abduction", 0.05, 15), (r"^mp_flexion", 0.03, -10), (r"^ip_flexion", 0.015, -5),
    (r"^flexion", 0.4, 0), (r"^deviation", 0.8, 0), (r"^pro_sup", 0.15, 0),
]
# damping (N·m·s/rad): MyoSim's 0.05 on the finger joints made a released finger take ~4 s to settle (time constant
# c/k = 1.7 s at the PIP). Lower values give c/k of 0.25-0.3 s, so a released finger settles in about a second.
DAMPING = [(r"^mcp\d_", 0.01), (r"^pm\d", 0.008), (r"^md\d", 0.004), (r"^(cmc_|mp_|ip_)", 0.01)]
# extension stops: MyoHand stops the MCP at exactly 0 deg, while real MCP joints hyperextend 20-45 deg passively: stop
# at -30 deg. PIP and DIP keep MyoSim's 0 deg: with -10/-15 the "open" gesture rested on those stops, because
# without the intrinsic extensor mechanism EDC hyperextends the interphalangeal joints while straightening the MCP.
EXT_STOP = [(r"^mcp\d_flexion", -30)]
# thumb MP: MyoHand stops its flexion at 45 deg; normal active MP flexion is 50-60 deg on average (30-90 between
# people; clinical norms, e.g. Hume et al. 1990). Flexion is negative in MyoHand: the lower limit goes to -60 deg
THUMB_FLEX_STOP = [(r"^mp_flexion", -60)]
# wrist deviation, + = toward the thumb: MyoHand gives -10..25 deg, i.e. 25 toward the thumb and 10 toward the little
# finger, the reverse of a real wrist. Normal values (AAOS): radial 20, ulnar 30. Only the range changes, not the axis
WRIST_DEV_RANGE = ("deviation_r", -30, 20)
for jt in spec.joints:
    for pat, deg in EXT_STOP + THUMB_FLEX_STOP:
        if re.match(pat, jt.name):
            jt.range = [np.radians(deg), jt.range[1]]; break
    if jt.name == WRIST_DEV_RANGE[0]:
        jt.range = np.radians(WRIST_DEV_RANGE[1:])
passive_set = {}
for jt in spec.joints:
    for pat, k, rest in PASSIVE:
        if re.match(pat, jt.name):
            jt.stiffness = [k, 0, 0]       # MuJoCo 3.17: stiffness is a 3-vector (linear term first)
            jt.springref = np.radians(rest); passive_set[jt.name] = (k, rest); break
    for pat, c in DAMPING:
        if re.match(pat, jt.name):
            jt.damping = [c, 0, 0] if hasattr(jt.damping, "__len__") else c; break

# forearm volumes: MyoSim's radius capsule (3 cm radius) reaches the wrist and sticks out below the palm (its lowest
# point 1.13 m vs the palm pads 1.14-1.15 m), so a fall on the hand landed on the forearm. The forearm tapers toward
# the wrist: the capsules lose their distal end (the capsule's +z points to the elbow: checked, axis world -x).
TRIM = {"radius_coll_r": 0.045, "radius_coll_2_r": 0.03, "radius_coll_3_r": 0.03, "ulna_coll_r": 0.02}
for g in spec.geoms:
    if g.name in TRIM:
        dlt = TRIM[g.name]
        ft = np.array(g.fromto, dtype=float)
        if np.all(np.isfinite(ft)):                       # defined by end points: move the distal one ("to") inward
            u = (ft[3:] - ft[:3]) / np.linalg.norm(ft[3:] - ft[:3])
            ft[3:] -= u * dlt; g.fromto = ft.tolist()       # (checked: trimming "from" moved the centre toward the wrist)
        else:
            size = list(g.size); size[1] -= dlt / 2; g.size = size
            R = np.zeros(9); mujoco.mju_quat2Mat(R, np.array(g.quat, dtype=float)); z = R.reshape(3, 3)[:, 2]
            g.pos = (np.array(g.pos, dtype=float) + z * dlt / 2).tolist()

# palm pads. MyoSim's contact capsules are centred on the metacarpals (1 cm radius) and the carpus has none, so an
# object slides under the palm up to the wrist. Rigid ellipsoids for the soft tissue of the palm (thenar and
# hypothenar eminences, palm heel, pad under the metacarpal heads), placed in world coordinates of this pose (palm
# facing -z) and attached to the bone that carries them. Soft tissue proper comes with the deformable stage.
PADS = [  # name, body, world centre, radii along world x, y, z
    ("thenar_pad", "trapezium_r", (0.552, 0.032, 1.150), (0.022, 0.015, 0.010)),
    ("hypothenar_pad", "hamate_r", (0.556, -0.010, 1.152), (0.026, 0.011, 0.009)),
    ("palm_heel_pad", "capitate_r", (0.536, 0.008, 1.153), (0.016, 0.020, 0.009)),
    ("mc_heads_pad", "thirdmc_r", (0.594, 0.010, 1.166), (0.013, 0.030, 0.007)),
]
m0 = spec.compile(); d0 = mujoco.MjData(m0); mujoco.mj_forward(m0, d0)
for name, body, c, radii in PADS:
    bid = mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_BODY, body)
    R = np.zeros(9); mujoco.mju_quat2Mat(R, d0.xquat[bid]); R = R.reshape(3, 3)
    qi = np.array([d0.xquat[bid][0], *(-d0.xquat[bid][1:])])
    g = spec.body(body).add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_ELLIPSOID, size=list(radii),
                                 pos=(R.T @ (np.array(c) - d0.xpos[bid])).tolist(), quat=qi.tolist())
    g.group, g.contype, g.conaffinity, g.condim = 4, 1, 0, 3
    g.rgba = [0.8, 0.7, 0.5, 0.8]

# 2b. the short thumb muscles. MyoHand moves the thumb with EPL, EPB, FPL, APL and OP only: without abductor pollicis
# brevis, flexor pollicis brevis and adductor pollicis the thumb MP cannot flex on its own (FPL flexes the IP more) and
# the thumb cannot be brought onto the index: over 486 combinations of OP, FPL, APL, FDS2, FDP2 and the lumbrical the
# thumb tip stayed >= 26 mm from the index tip, while the bones can touch it. Points are placed in world coordinates
# of this pose (palm facing -z, fingers +x, radial side +y) from the anatomy and attached to their bones; the thumb
# rests pronated with its pad facing the index (-y), the MP flexion axis points dorsally (+z) toward the thumb's ulnar
# border. Signs checked afterwards with the moment arms (NOTES.md).
#   APB: scaphoid tubercle / trapezium ridge / flexor retinaculum -> radial side of the base of the proximal phalanx,
#        over the palmar-radial surface of the metacarpal (superficial thenar);
#   FPB (superficial head): flexor retinaculum / trapezium tubercle -> radial sesamoid, palmar base of the proximal
#        phalanx, over the palmar side of the metacarpal head (it flexes the MP);
#   ADPo, ADPt (adductor, oblique and transverse heads): capitate and bases of the 2nd-3rd metacarpals / palmar shaft of
#        the 3rd metacarpal -> ulnar sesamoid, ulnar base of the proximal phalanx, deep across the palm.
#   Points on the thumb are given in its own frame at the joint they cross: (bone, joint, along, pad, radial) in metres,
#   from the joint anchor along the bone (u), toward the pad (p: the way the tip moves when the joint flexes) and
#   toward the radial border (r = -MP flexion axis, palmar for the hand). Near the MP the tendons hug the joint, a few
#   millimetres to the pad side, so the MP moment arm stays a flexor's over the whole flexion range (a first try with
#   a via point 1 cm proximal gave -20 mm at rest and flipped to +19 mm with the MP flexed).
_j = lambda n: next(mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_JOINT, c) for c in (n, n + "_r") if mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_JOINT, c) >= 0)
_A = lambda n: d0.xanchor[_j(n)].copy()
_cmc, _mp, _ip = _A("cmc_flexion"), _A("mp_flexion"), _A("ip_flexion")
_ax_mp = d0.xaxis[_j("mp_flexion")].copy()
_u_mc = (_mp - _cmc) / np.linalg.norm(_mp - _cmc); _u_pp = (_ip - _mp) / np.linalg.norm(_ip - _mp)
def _pad(u, ax):                 # flexion is negative in MyoHand: the tip moves along -(ax x u)
    p = -np.cross(ax, u); return p / np.linalg.norm(p)
_frames = {"mc": (_cmc, _u_mc, _pad(_u_mc, _ax_mp), -_ax_mp), "mp": (_mp, _u_pp, _pad(_u_pp, _ax_mp), -_ax_mp)}
def thumb_pt(frame, along, pad, radial):
    o, u, p, r = _frames[frame]
    return tuple(o + u * along + p * pad + r * radial)
MC_LEN = float(np.linalg.norm(_mp - _cmc))
# Forces: physiological cross-sections (Jacobson et al. 1992, as tabulated by Valero-Cuevas et al. 2003, J Biomech
# 36:1019): APB 0.68, FPB 0.66, OP 1.02, adductor 1.94 cm² (Jacobson; Valero-Cuevas list 4.0). They are scaled to
# MyoHand's own OP (180 N for 1.02 cm²), so the new muscles keep MyoSim's proportions: APB 120, FPB 116, adductor
# 342 N split equally between the heads (the split is uncertain: Stamenkovic et al. 2014 found the oblique head larger,
# the ARMS hand model the transverse). Target moment arms (Smutz et al. 1998, key pinch; MyoHand signs: flexion -):
#   APB  CMC flex -3.9, abd +16.5, MP flex -0.7;  FPB  CMC flex -13.5, abd +10.5, MP flex -5.3;
#   adductor  CMC flex -32, abd -18.8, MP flex -4.9.
F_OP, PCSA_OP = 180.0, 1.02
_F = lambda pcsa: F_OP * pcsa / PCSA_OP
THUMB_MUSCLES = [  # name, F0 (N), [(body, world point), ...]
    # APB and FPB: origins on the flexor retinaculum (palmar to the carpal bones) and a via point on the thenar side of
    # the metacarpal at 30 % of its length, fitted by grid search to Smutz's CMC arms (within 10 mm of the first
    # anatomical guess); a second via point at the metacarpal head keeps the MP arm a flexor's
    ("APB", float(os.environ.get("F_APB", _F(0.68))), [("trapezium_r", (0.5345, 0.0165, 1.1415)),
                                                ("firstmc_r", thumb_pt("mc", 0.30 * MC_LEN, -0.006, 0.016)),
                                                ("firstmc_r", thumb_pt("mc", MC_LEN - 0.006, 0.000, 0.007)),
                                                ("proximal_thumb_r", thumb_pt("mp", 0.006, 0.0, 0.006))]),
    ("FPB", float(os.environ.get("F_FPB", _F(0.66))), [("trapezium_r", (0.5420, 0.0090, 1.1500)),
                                                ("firstmc_r", thumb_pt("mc", 0.30 * MC_LEN, 0.008, 0.016)),
                                                ("firstmc_r", thumb_pt("mc", MC_LEN - 0.006, 0.007, 0.006)),
                                                ("proximal_thumb_r", thumb_pt("mp", 0.006, 0.006, 0.003))]),
    ("ADPo", float(os.environ.get("F_ADPO", _F(0.97))), [("capitate_r", (0.5530, 0.0100, 1.1680)),
                                                  ("firstmc_r", thumb_pt("mc", MC_LEN - 0.006, 0.005, -0.004)),
                                                  ("proximal_thumb_r", thumb_pt("mp", 0.006, 0.004, -0.005))]),
    ("ADPt", float(os.environ.get("F_ADPT", _F(0.97))), [("thirdmc_r", (0.5850, 0.0090, 1.1680)),
                                                  ("firstmc_r", thumb_pt("mc", MC_LEN - 0.006, 0.005, -0.004)),
                                                  ("proximal_thumb_r", thumb_pt("mp", 0.006, 0.004, -0.005))]),
]
# the carpal origins above are world points of the FINISHED model, whose arm is rolled -25 deg about the forearm axis
# in section 3, while m0/d0 are not rolled yet: unroll them before converting (the first version skipped this and put
# the origins 6-12 mm off toward the ulna). The thumb points come from d0's own anchors: already consistent
_wr, _el = d0.xpos[mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_BODY, "lunate_r")].copy(), d0.xpos[mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_BODY, "ulna_r")].copy()
_ax = (_wr - _el) / np.linalg.norm(_wr - _el)
_qr = np.zeros(4); mujoco.mju_axisAngle2Quat(_qr, _ax, np.radians(ARM_ROLL_DEG)); _Rr = np.zeros(9); mujoco.mju_quat2Mat(_Rr, _qr); _Rr = _Rr.reshape(3, 3)
def unroll(p):
    return _wr + _Rr.T @ (np.array(p) - _wr)
_CARPAL = {"trapezium_r", "capitate_r", "thirdmc_r", "scaphoid_r"}
for name, force, pts in THUMB_MUSCLES:
    ten = spec.add_tendon(name=f"{name}_tendon")
    for k, (body, p) in enumerate(pts):
        if body in _CARPAL: p = unroll(p)
        bid = mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_BODY, body)
        R = np.zeros(9); mujoco.mju_quat2Mat(R, d0.xquat[bid]); R = R.reshape(3, 3)
        spec.body(body).add_site(name=f"{name}-P{k + 1}_r", pos=(R.T @ (np.array(p) - d0.xpos[bid])).tolist(), size=[0.0025, 0, 0], group=3)
        ten.wrap_site(f"{name}-P{k + 1}_r")
    act = spec.add_actuator(name=name, target=f"{name}_tendon", trntype=mujoco.mjtTrn.mjTRN_TENDON)
    # the same Hill-type parameters as MyoSim's muscles (class myoarm_forearm_muscle); length range from the compiler
    act.set_to_muscle(timeconst=[0.01, 0.04], tausmooth=0, range=[0.75, 1.05], force=force, scale=200, lmin=0.5, lmax=1.6,
                      vmax=1.5, fpmax=1.3, fvmax=1.2)
    act.ctrlrange, act.ctrllimited = [0, 1], True
# length range: the compiler's own search (all joints free) gave 19-79 mm, a range no short thumb muscle has (it sets
# the optimal length: L0 = range / 0.3). The tendon lengths over the thumb joints' ranges instead (grid of the four
# thumb joints, the rest at the rest pose), as the OpenSim-derived ranges of MyoSim's muscles are
_mt = spec.compile(); _dt = mujoco.MjData(_mt)
_tj = [_j(n) for n in ("cmc_flexion", "cmc_abduction", "mp_flexion", "ip_flexion")]
_grid = [np.linspace(*_mt.jnt_range[j], 7) for j in _tj]
_lens = {name: [] for name, _, _ in THUMB_MUSCLES}
_tid = {name: mujoco.mj_name2id(_mt, mujoco.mjtObj.mjOBJ_TENDON, f"{name}_tendon") for name, _, _ in THUMB_MUSCLES}
import itertools
for vals in itertools.product(*_grid):
    _dt.qpos[:] = _mt.qpos0
    for j, v in zip(_tj, vals): _dt.qpos[_mt.jnt_qposadr[j]] = v
    mujoco.mj_kinematics(_mt, _dt); mujoco.mj_tendon(_mt, _dt)
    for name in _lens: _lens[name].append(_dt.ten_length[_tid[name]])
THUMB_LR = {}
for name, _, _ in THUMB_MUSCLES:
    THUMB_LR[name] = [float(min(_lens[name])), float(max(_lens[name]))]
    spec.actuator(name).lengthrange = THUMB_LR[name]
# APL's new path is longer than the one its MyoSim length range (0.2048-0.2284 m) was computed for: recompute it over
# the joints it crosses (wrist flexion and deviation, thumb CMC), the same way
_aj = [_j(n) for n in ("flexion", "deviation", "cmc_flexion", "cmc_abduction")]
_at = mujoco.mj_name2id(_mt, mujoco.mjtObj.mjOBJ_TENDON, "APL_tendon"); _al = []
for vals in itertools.product(*[np.linspace(*_mt.jnt_range[j], 7) for j in _aj]):
    _dt.qpos[:] = _mt.qpos0
    for j, v in zip(_aj, vals): _dt.qpos[_mt.jnt_qposadr[j]] = v
    mujoco.mj_kinematics(_mt, _dt); mujoco.mj_tendon(_mt, _dt); _al.append(_dt.ten_length[_at])
THUMB_LR["APL"] = [float(min(_al)), float(max(_al))]
spec.actuator("APL").lengthrange = THUMB_LR["APL"]

# 2c. long-finger muscle paths. Given goals one by one (2 s each), every long finger missed 11-12 of 16 realistic
# postures (DIP ~ 0.7 PIP) and all the hook postures (MCP < 30, PIP > 40): it bent too much at the MCP and too little at
# PIP and DIP. MyoHand's mean moment arms are close to Lee et al. 2015 (PLoS ONE 10:e0121712, Tables 3-6, an OpenSim
# finger model validated on An et al. 1983) for the index, not for the other fingers: e.g. FDP3 PIP 11.1 vs 7.9 mm and DIP
# 3.6 vs 5.2, EDC4 DIP -4.9 vs -1.7, the ulnar interossei extending the PIP by 2.4-2.6 mm vs 0.2-0.8, RI2 extending
# the MCP near 0 deg. tools/fit_finger_paths.py moves the path sites lying on each finger's own bones (body frames,
# at most 6 mm) so that every mean arm matches Lee's (MCP 0-90, abduction -15..15, PIP 0-90, DIP 0-50 deg) while the
# curve keeps MyoHand's shape and the wrist arms stay as they are; EIP takes Lee's EDC2 values, EDM keeps its MCP arm
# and gets EDC5's at the IP joints (Lee has no EDM). Static check (postures the muscles can hold, 375 per finger):
# index 5 -> 7 %, middle 62 -> 25 %, ring 58 -> 27 %, little 34 -> 33 % not holdable; the index hook now needs EDC at
# 60 % instead of 100 %. Left as fitted: RI2 abducts 2.9 mm (Lee 5.6), LU_RB5 extends the PIP 2.0 mm (Lee 0.4).
# UI_UB2, UI_UB3, UI_UB5 were refitted afterwards by tools/fit_intrinsic_mcp.py (same json): their MCP flexion arm fell
# with flexion as in MyoHand and crossed zero near 90 deg (UI_UB3 -1.2 mm); now >= 0.5 mm at every angle, same means.
# Length ranges: recomputed in 2e, after the extensor mechanism.
_fp = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "finger_paths.json")))["sites"]
for n, v in _fp.items():
    s = spec.site(n)
    if np.abs(np.array(s.pos) - v["from"]).max() > 1e-5:         # the positions were fitted in these body frames
        raise RuntimeError(f"site {n}: {list(s.pos)} is not the position finger_paths.json was fitted from {v['from']}")
    s.pos = v["to"]
_mt = spec.compile(); _dt = mujoco.MjData(_mt)

# 2d. extensor mechanism. MyoHand (like the OpenSim model of Lee et al. 2015 it follows) runs each finger extensor as
# one continuous tendon from the forearm to the distal phalanx, so its whole tension acts at the MCP, the PIP and the
# DIP at once. Then "straighten the MCP and bend the PIP" (hook, intrinsic-minus posture) needs FDP and EDC in a ratio
# between 4.3 and 4.5 (middle finger: FDP 206 N x 11.8/7.9 mm, EDC 85 N x 6.7/4.2 mm), which at full EDC gives about
# 0.02 N·m of MCP extension, less than the 0.045 N·m the MCP spring alone asks at -20 deg: every hook posture failed,
# whatever the controller (integral term, 100x lower penalty, row weights, a hold pattern computed at the target).
# In the hand the extensor tendon ends in the extensor hood over the proximal phalanx and its tension is shared there
# (Winslow's rhombus): the central slip to the base of the middle phalanx extends the PIP, the lateral slips run beside
# the PIP close to its axis (dorsal in extension, migrating palmar in flexion) and join into the terminal tendon on the
# distal phalanx. With MuJoCo pulleys each extensor (EDC2-5, EIP, EDM) becomes a tendon network: the trunk as before up
# to the hood (the last path site on the proximal phalanx), then two branches carrying half the tension each:
#   central slip:  hood -> PIP wrap -> first site on the middle phalanx;
#   lateral bands: hood -> a point beside the PIP on the proximal phalanx (4 mm proximal to the joint, 1.5 mm dorsal to
#                  its axis, 3 mm to the side) -> a point beside it on the middle phalanx (5 mm distal, same offsets)
#                  -> the extensor's distal site on the middle phalanx (EDC5's for EDM, which has one) -> DIP wrap ->
#                  distal phalanx.
# The equal share is an assumption (the real share changes with posture and with the intrinsics' pull); the posture
# dependence kept here is geometric: the lateral bands' PIP arm is small and shrinks with flexion, but stays extensor
# (EXT_LBwrap below). The intrinsics join the bands (after the extensors). Length ranges: 2e.
EXTENSORS = {"EDC2": 2, "EIP": 2, "EDC3": 3, "EDC4": 4, "EDC5": 5, "EDM": 5}
# m, the lateral bands' smallest distance from the PIP axis (see EXT_LBwrap). With the bands' sites 1.5 mm dorsal, their
# PIP arm goes from 1.2-1.5 mm in extension to this value in flexion (palmar migration that stops short of the axis).
# 1.2 mm kept the arm constant and the ring finger could not hold 40 of 375 postures (hook coupling); 0.6 mm: 18
LB_RADIUS = 0.0006
def _quat_rot(q, v):
    r = np.zeros(9); mujoco.mju_quat2Mat(r, np.asarray(q, float)); return r.reshape(3, 3) @ v
def _ext_items(mm, tname):
    t = mujoco.mj_name2id(mm, mujoco.mjtObj.mjOBJ_TENDON, tname); items = []
    for w in range(mm.tendon_adr[t], mm.tendon_adr[t] + mm.tendon_num[t]):
        ty, oid = mm.wrap_type[w], int(mm.wrap_objid[w])
        if ty == mujoco.mjtWrap.mjWRAP_SITE:
            items.append(("site", mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_SITE, oid), int(mm.site_bodyid[oid])))
        elif ty in (mujoco.mjtWrap.mjWRAP_SPHERE, mujoco.mjtWrap.mjWRAP_CYLINDER):
            side = int(mm.wrap_prm[w]); items.append(("geom", mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_GEOM, oid),
                                                      mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_SITE, side) if side >= 0 else ""))
        else:
            raise RuntimeError(f"{tname}: unexpected wrap type {ty}")
    return items
_dt = mujoco.MjData(_mt); mujoco.mj_forward(_mt, _dt)
_radial = _dt.xanchor[_j("mcp2_flexion")] - _dt.xanchor[_j("mcp5_flexion")]       # toward the thumb, world frame
EXT_SITES = {}
for F in (2, 3, 4, 5):
    jp, jd = _j(f"pm{F}_flexion"), _j(f"md{F}_flexion")
    b1, b2, b3 = int(_mt.body_parentid[_mt.jnt_bodyid[jp]]), int(_mt.jnt_bodyid[jp]), int(_mt.jnt_bodyid[jd])
    anc = _mt.body_pos[b2].copy()                                     # PIP anchor in the proximal phalanx frame
    ax1 = _quat_rot(_mt.body_quat[b2], _mt.jnt_axis[jp]); ax2 = _mt.jnt_axis[jp].copy()
    u1 = anc / np.linalg.norm(anc); u2 = _mt.body_pos[b3] / np.linalg.norm(_mt.body_pos[b3])
    edc = _ext_items(_mt, f"EDC{F}_tendon")
    hood1 = [it for it in edc if it[0] == "site" and it[2] == b1][-1]
    mid2 = [it for it in edc if it[0] == "site" and it[2] == b2][0]
    def _dorsal(p, ax, u):
        v = p - ax * (p @ ax); v -= u * (v @ u); return v / np.linalg.norm(v)
    n1 = _dorsal(_mt.site_pos[mujoco.mj_name2id(_mt, mujoco.mjtObj.mjOBJ_SITE, hood1[1])] - anc, ax1, u1)
    n2 = _dorsal(_mt.site_pos[mujoco.mj_name2id(_mt, mujoco.mjtObj.mjOBJ_SITE, mid2[1])], ax2, u2)
    side = 1.0 if (_dt.xmat[b2].reshape(3, 3) @ ax2) @ _radial > 0 else -1.0
    lb1 = anc - 0.004 * u1 + 0.0015 * n1 + 0.003 * side * ax1
    lb2 = 0.005 * u2 + 0.0015 * n2 + 0.003 * side * ax2
    n1name, n2name = (mujoco.mj_id2name(_mt, mujoco.mjtObj.mjOBJ_BODY, b) for b in (b1, b2))
    spec.body(n1name).add_site(name=f"EXT_LB1_{F}", pos=lb1.tolist(), size=[0.0008, 0, 0])
    spec.body(n2name).add_site(name=f"EXT_LB2_{F}", pos=lb2.tolist(), size=[0.0008, 0, 0])
    # the ulnar lateral band (mirror image across the finger's midplane), for the ulnar interosseous
    spec.body(n1name).add_site(name=f"EXT_LB1U_{F}", pos=(lb1 - 0.006 * side * ax1).tolist(), size=[0.0008, 0, 0])
    spec.body(n2name).add_site(name=f"EXT_LB2U_{F}", pos=(lb2 - 0.006 * side * ax2).tolist(), size=[0.0008, 0, 0])
    # a thin cylinder on the PIP axis keeps the lateral bands dorsal to it: a straight band from 1.5 mm dorsal 4 mm
    # proximal to 1.5 mm dorsal 5 mm distal crossed to the palmar side past 30 deg of flexion and became a PIP flexor
    # (+2.2 mm at 90 deg), the boutonniere state, not the intact finger's palmar migration that stops at the axis
    qz = np.zeros(4); mujoco.mju_quatZ2Vec(qz, ax1)
    g = spec.body(n1name).add_geom(name=f"EXT_LBwrap_{F}", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[LB_RADIUS, 0.006, 0],
                                   pos=anc.tolist(), quat=qz.tolist())
    g.contype, g.conaffinity, g.group, g.rgba = 0, 0, 3, [0.19, 0.83, 0.78, 0.2]
    spec.body(n1name).add_site(name=f"EXT_LBside_{F}", pos=(anc + 0.006 * n1).tolist(), size=[0.0008, 0, 0])
    EXT_SITES[F] = dict(prox=b1, mid=b2, dist=b3, edc_mid_last=[it for it in edc if it[0] == "site" and it[2] == b2][-1][1])
def _wrap(t, it):
    if it[0] == "site": t.wrap_site(it[1])
    else: t.wrap_geom(it[1], it[2])
for name, F in EXTENSORS.items():
    items = _ext_items(_mt, f"{name}_tendon"); S = EXT_SITES[F]
    ih = max(i for i, it in enumerate(items) if it[0] == "site" and it[2] == S["prox"])
    head, tail = items[:ih + 1], items[ih + 1:]
    mids = [it for it in tail if it[0] == "site" and it[2] == S["mid"]]
    pip_wrap = [it for it in tail[:tail.index(mids[0])] if it[0] == "geom"]
    after_mid = tail[tail.index(mids[-1]) + 1:]                       # DIP wrap and the distal phalanx sites
    lateral_mid = mids[-1][1] if len(mids) > 1 else S["edc_mid_last"]
    if len(mids) == 1:
        # EDM has one site on the middle phalanx: its lateral branch borrows EDC5's distal site there, and then follows
        # EDC5's terminal tendon too (they share it in the hand). With its own DIP wrap and last site (EDM-P9 lies on
        # the wrap cylinder) the length jumped by 4 mm at 60 deg of DIP flexion and the DIP arm changed sign
        edc_tail = _ext_items(_mt, f"EDC{F}_tendon")
        after_mid = edc_tail[[it[1] for it in edc_tail].index(lateral_mid) + 1:]
    old = spec.tendon(f"{name}_tendon"); dflt, sl = old.default(), list(old.springlength)
    spec.delete(old)
    t = spec.add_tendon(name=f"{name}_tendon", default=dflt); t.springlength = sl
    for it in head: _wrap(t, it)
    t.wrap_pulley(2); _wrap(t, head[-1])
    for it in pip_wrap: _wrap(t, it)
    _wrap(t, mids[0])
    t.wrap_pulley(2); _wrap(t, head[-1])
    t.wrap_site(f"EXT_LB1_{F}"); t.wrap_geom(f"EXT_LBwrap_{F}", f"EXT_LBside_{F}"); t.wrap_site(f"EXT_LB2_{F}")
    t.wrap_site(lateral_mid)
    for it in after_mid: _wrap(t, it)
# The intrinsics join the lateral bands. In MyoHand the lumbricals (LU_RB) and the ulnar interossei (UI_UB) cross the
# PIP over its main wrap and end on the middle phalanx; the path fit (2c) then took Lee's means, which made UI_UB2 a
# weak PIP flexor (+1.0 mm in extension) while An et al. 1983 measured the intrinsics as PIP extensors, through the
# lateral bands (the intrinsic-plus posture: MCP flexed, IP joints straight). Now each runs, after its last site on the
# proximal phalanx, along its lateral band (radial for the lumbrical, ulnar for the interosseous) over the same thin PIP
# cylinder to the band's site on the middle phalanx: PIP extension 1.2-1.5 mm straight, 0.6 mm flexed, all fingers.
# Not along the terminal tendon, although in the hand the bands form it. Tried, it extended the DIP (1-1.7 mm, half the
# tension through a pulley) whatever the PIP posture: in the hand the terminal tendon slackens when the PIP flexes (the
# lateral bands migrate palmar), which fixed pulley shares cannot model. Then the ring finger, whose FDP has a small
# DIP arm (1.9 mm straight, Lee's mean 3.3), could not flex its DIP while its only MCP adductor (UI_UB4) pulled: 6 of
# 16 finger-test postures missed instead of 1, and 40 (whole tension: 75) of 375 static postures could not be held.
for F in (2, 3, 4, 5):
    S = EXT_SITES[F]
    for name, band in ((f"LU_RB{F}", ""), (f"UI_UB{F}", "U")):
        items = _ext_items(_mt, f"{name}_tendon")
        ih = max(i for i, it in enumerate(items) if it[0] == "site" and it[2] == S["prox"])
        old = spec.tendon(f"{name}_tendon"); dflt, sl = old.default(), list(old.springlength)
        spec.delete(old)
        t = spec.add_tendon(name=f"{name}_tendon", default=dflt); t.springlength = sl
        for it in items[:ih + 1]: _wrap(t, it)
        t.wrap_site(f"EXT_LB1{band}_{F}"); t.wrap_geom(f"EXT_LBwrap_{F}", f"EXT_LBside_{F}"); t.wrap_site(f"EXT_LB2{band}_{F}")
_mt = spec.compile(); _dt = mujoco.MjData(_mt)

# 2e. length ranges of the long-finger muscles. A muscle's length range sets where it is strong: MuJoCo maps it onto
# normalised fibre lengths 0.75-1.05 (optimal length L0 = range / 0.3) and the active force falls to zero at 0.5 and
# 1.6. MyoSim's ranges are the min and max of the muscle-tendon length over the joint ranges (OpenSim's), and for 17
# of the 25 finger muscles they still match this model within a few mm. Eight did not, on MyoSim's own paths: FDS4,
# FDP5, LU_RB4 and UI_UB4 were 6-8 mm too long, so in a fist they sat at 0.57-0.60 of their optimal length and gave a
# fraction of their force (FDS4 4 % of 171 N, FDP5 4 % of 237 N); RI5 and LU_RB5 were 3.4-3.8 mm wide while their
# length changes by 11-15 mm (RI5 reached -0.4: no force at all); RI2, UI_UB3, UI_UB5 by a factor 0.65-1.9. After the
# path fit (2c) and the extensor network (2d) the ranges were only shifted, which kept those errors. All of them are
# now the min and max over a grid of the finger's joints (full ranges) and the wrist, as MyoSim does and as 2b does
# for the thumb; so every finger muscle sits between 0.75 and 1.05 over that grid.
FINGER_MUSCLES = {f"{p}{F}": F for F in (2, 3, 4, 5) for p in ("FDS", "FDP", "EDC", "RI", "LU_RB", "UI_UB")}
FINGER_MUSCLES.update(EIP=2, EDM=5)
FINGER_LR = {}
for F in (2, 3, 4, 5):
    names = [n for n, f in FINGER_MUSCLES.items() if f == F]
    acts = [mujoco.mj_name2id(_mt, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in names]
    if min(acts) < 0: raise RuntimeError(f"finger {F}: missing actuator among {names}")
    js = [_j(f"mcp{F}_flexion"), _j(f"mcp{F}_abduction"), _j(f"pm{F}_flexion"), _j(f"md{F}_flexion"), _j("flexion"), _j("deviation")]
    lo = np.full(len(acts), np.inf); hi = np.full(len(acts), -np.inf)
    for vals in itertools.product(*[np.linspace(*_mt.jnt_range[j], k) for j, k in zip(js, (7, 5, 7, 6, 5, 5))]):
        _dt.qpos[:] = _mt.qpos0
        for j, v in zip(js, vals): _dt.qpos[_mt.jnt_qposadr[j]] = v
        mujoco.mj_kinematics(_mt, _dt); mujoco.mj_comPos(_mt, _dt); mujoco.mj_tendon(_mt, _dt); mujoco.mj_transmission(_mt, _dt)
        L = _dt.actuator_length[acts]; lo = np.minimum(lo, L); hi = np.maximum(hi, L)
    for n, a, l, h in zip(names, acts, lo, hi):
        FINGER_LR[n] = [float(l), float(h)]
        spec.actuator(n).lengthrange = FINGER_LR[n]
# guard against wrap jumps (a site lying on a wrap surface makes the path switch side: EDM jumped by 4 mm before the
# fix above): sweep every finger joint in 0.5 deg steps from three base postures; a muscle's length may not change by
# more than 0.5 mm per step (the largest moment arm, FDP at the MCP, is about 15 mm: 0.13 mm per 0.5 deg)
for F in (2, 3, 4, 5):
    names = [n for n, f in FINGER_MUSCLES.items() if f == F]
    acts = [mujoco.mj_name2id(_mt, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in names]
    js = [_j(f"mcp{F}_flexion"), _j(f"pm{F}_flexion"), _j(f"md{F}_flexion")]
    for base in ((0, 0, 0), (45, 45, 20), (80, 90, 60)):
        for k, j in enumerate(js):
            prev = None
            for v in np.arange(_mt.jnt_range[j][0], _mt.jnt_range[j][1], np.radians(0.5)):
                _dt.qpos[:] = _mt.qpos0
                for jj, b in zip(js, base): _dt.qpos[_mt.jnt_qposadr[jj]] = np.radians(b)
                _dt.qpos[_mt.jnt_qposadr[j]] = v
                mujoco.mj_kinematics(_mt, _dt); mujoco.mj_comPos(_mt, _dt); mujoco.mj_tendon(_mt, _dt); mujoco.mj_transmission(_mt, _dt)
                L = _dt.actuator_length[acts].copy()
                if prev is not None and np.abs(L - prev).max() > 5e-4:
                    i = int(np.argmax(np.abs(L - prev)))
                    raise RuntimeError(f"{names[i]}: length jumps by {abs(L[i] - prev[i]) * 1000:.1f} mm at "
                                       f"{mujoco.mj_id2name(_mt, mujoco.mjtObj.mjOBJ_JOINT, j)} = {np.degrees(v):.1f} deg (base {base})")
                prev = L

# 2f. the terminal tendon slackens when the PIP flexes. In the hand the lateral bands slide palmar beside a flexing PIP
# and their path shortens while the central slip's lengthens over the joint, so the bands go slack: with the PIP at 90
# deg the DIP cannot be actively extended (Elson's test; the reason one cannot bend the PIP alone with the fingertip
# straight). The pulley network of 2d shares the tension half and half whatever the posture, so EDC extended the DIP
# just as hard with the PIP flexed (review). MuJoCo pulleys have fixed shares; the page (main.js, terminalSlack) changes
# the share at run time, from two passive tendons added here per finger that copy EDC's two branches (no stiffness, no
# actuator, not drawn): EXT_CS_F (hood -> central slip insertion) and EXT_LB_F (hood -> lateral bands -> distal
# phalanx). s = how much shorter the bands' branch got than the central slip's since the straight finger (m);
# share of the bands w = 0.5 (1 + tanh(min(s, 0) / W)); the tension the slack bands lose stays on the hood (proximal
# phalanx) instead of moving to the central slip. Moving it to the central slip made EDC's MCP/PIP ratio that of FDS
# (2.5 vs 2.8): the two cancelled, and the middle and ring fingers could not hold 50 and 43 of 375 static postures
# (PIP 60-80 deg), against 0 and 11. With the hood: 0 / 0 / 9 / 1. W = 4 mm: EDC's DIP extension at PIP 90 deg falls to
# 11-29 % of the straight finger's (2 mm: 1-7 %, 3 mm: 5-18 %). With 3 mm the page's pinch went wrong: the idle ring
# finger, closing, bent its DIP before its PIP and settled at PIP 21 / DIP 37 instead of 45 / 25 (pinch error 2.9 deg,
# was 1.4); with 4 mm 0.7 deg. W is stored in the model (numeric "terminal_slack_w")
EXT_SLACK_W = 0.004
for F in (2, 3, 4, 5):
    t = mujoco.mj_name2id(_mt, mujoco.mjtObj.mjOBJ_TENDON, f"EDC{F}_tendon")
    branches, cur = [], None
    for w in range(_mt.tendon_adr[t], _mt.tendon_adr[t] + _mt.tendon_num[t]):
        ty, oid = _mt.wrap_type[w], int(_mt.wrap_objid[w])
        if ty == mujoco.mjtWrap.mjWRAP_PULLEY: cur = []; branches.append(cur); continue
        if cur is None: continue
        if ty == mujoco.mjtWrap.mjWRAP_SITE: cur.append(("site", mujoco.mj_id2name(_mt, mujoco.mjtObj.mjOBJ_SITE, oid)))
        else:
            side = int(_mt.wrap_prm[w])
            cur.append(("geom", mujoco.mj_id2name(_mt, mujoco.mjtObj.mjOBJ_GEOM, oid), mujoco.mj_id2name(_mt, mujoco.mjtObj.mjOBJ_SITE, side) if side >= 0 else ""))
    if len(branches) != 2: raise RuntimeError(f"EDC{F}: expected 2 pulley branches, found {len(branches)}")
    for key, br in zip(("CS", "LB"), branches):
        tt = spec.add_tendon(name=f"EXT_{key}_{F}")                  # default class: no stiffness, damping or limit
        for it in br: _wrap(tt, it)
spec.add_numeric(name="terminal_slack_w", data=[EXT_SLACK_W])

# 3. the arm. Its root slides vertically and has a mass, driven by a stiff position actuator ("arm_lift"): in normal
#    use it behaves like the old mocap target, and for a fall the page switches the actuator off and the arm drops
#    under its own weight (a mocap body is infinitely heavy: it would push into the table with unbounded force).
#    The root is also rolled -25 deg about the forearm axis through the wrist, as a shoulder rotation would do:
#    MyoHand has no supinator, and with the palm down the knuckle line slopes 24 deg toward the little finger
#    (measured); -25 deg levels it (0.5 deg). The hand's contact capsules have contype 1 / conaffinity 0 (no
#    self-contact): every object gets conaffinity 1.
bid = lambda n: mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_BODY, n)
wrist, elbow = d0.xpos[bid("lunate_r")].copy(), d0.xpos[bid("ulna_r")].copy()
axis = (wrist - elbow) / np.linalg.norm(wrist - elbow)
q_roll = np.zeros(4); mujoco.mju_axisAngle2Quat(q_roll, axis, np.radians(ARM_ROLL_DEG))
R_roll = np.zeros(9); mujoco.mju_quat2Mat(R_roll, q_roll); R_roll = R_roll.reshape(3, 3)
root = spec.body("myoarm_r_root")
root0 = np.array(root.pos, dtype=float)
root.pos = (wrist + R_roll @ (root0 - wrist)).tolist(); root.quat = q_roll.tolist()
root.mass, root.inertia, root.explicitinertial = ARM_EXTRA_MASS, [0.02, 0.02, 0.02], True   # upper arm and shoulder share
arm = root.add_joint(name="arm_z", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=(R_roll.T @ [0, 0, 1]).tolist(),
                     range=[-0.25, 0.50], damping=[2.0, 0, 0])
# forearm pitch about a lateral axis through the elbow: horizontal for normal use, tilted down for a fall on the
# outstretched hand (with the forearm horizontal the forearm, not the palm, hit the table first: measured)
root_pos, elbow_w = np.array(root.pos, dtype=float), d0.xpos[bid("ulna_r")].copy()
elbow_local = R_roll.T @ (elbow_w - root_pos)               # elbow in the root frame (root rotated by R_roll)
pitch = root.add_joint(name="arm_pitch", type=mujoco.mjtJoint.mjJNT_HINGE, pos=elbow_local.tolist(),
                       axis=(R_roll.T @ [0, 1, 0]).tolist(), range=[np.radians(-15), np.radians(75)], damping=[5.0, 0, 0])
# (positive pitch lowers the hand: about world +y, x turns toward -z; measured: -50 deg raised it)
root.ipos = elbow_local.tolist()                            # the extra mass sits at the elbow pivot
lift = spec.add_actuator(name="arm_lift", target="arm_z", trntype=mujoco.mjtTrn.mjTRN_JOINT)
lift.set_to_position(kp=8000, kv=400)
lift.ctrlrange, lift.ctrllimited = [-0.25, 0.50], True
tilt = spec.add_actuator(name="arm_tilt", target="arm_pitch", trntype=mujoco.mjtTrn.mjTRN_JOINT)
tilt.set_to_position(kp=3000, kv=60)
tilt.ctrlrange, tilt.ctrllimited = [np.radians(-15), np.radians(75)], True
G = mujoco.mjtGeom
fl = spec.worldbody.add_geom(name="floor", type=G.mjGEOM_PLANE, size=[3, 3, 0.1], rgba=[0.12, 0.13, 0.16, 1])
fl.contype, fl.conaffinity = 0, 1
table = spec.worldbody.add_body(name="table", pos=[0.62, 0.0, 1.03])
tg = table.add_geom(name="table_top", type=G.mjGEOM_BOX, size=[0.24, 0.2, 0.015], rgba=[0.32, 0.34, 0.38, 1])
tg.contype, tg.conaffinity, tg.friction = 0, 1, [1.0, 0.005, 0.0001]
# a dumbbell lying across under the palm: the end plates rest on the table and keep the handle 2.6 cm above it, so
# the fingers can wrap under the handle (a palm-down grasp of a ball cannot lift it: the palm lands on top and the
# fingers never get below its equator, measured on the page)
# flat (square) plates: round ones let the dumbbell roll away from the fingers; the handle is long enough to keep the
# plates clear of the thumb and the little finger
# handle 25 mm (a standard one-inch bar): with 28 mm the fingers of this model wrap it poorly and it lifts 1 kg at most
plate_h, plate_hh, handle_r, handle_hh = 0.035, 0.0125, 0.0125, 0.10
top = 1.03 + 0.015
obj = spec.worldbody.add_body(name="dumbbell", pos=[0.62, 0.0, top + plate_h])   # under the knuckles once the arm is rolled
obj.add_freejoint(name="dumbbell_free")
along_y = [0.70710678, -0.70710678, 0, 0]                      # geom z axis -> world y
parts = [("handle", G.mjGEOM_CAPSULE, [handle_r, handle_hh, 0], [0, 0, 0], along_y, 0.2, [0.62, 0.64, 0.68, 1])]
for s, nm in ((1, "plate_l"), (-1, "plate_r")):
    parts.append((nm, G.mjGEOM_BOX, [plate_h, plate_hh, plate_h], [0, s * (handle_hh + plate_hh), 0], [1, 0, 0, 0], 0.4, [0.18, 0.19, 0.22, 1]))
for nm, typ, size, pos, quat, mass, rgba in parts:
    g = obj.add_geom(name=nm, type=typ, size=size, pos=pos, quat=quat, mass=mass, rgba=rgba)
    g.contype, g.conaffinity, g.condim, g.friction = 1, 1, 4, [1.2, 0.01, 0.0005]

# injury scenarios: a hammer (0.45 kg steel head, the weight of a common 16 oz claw hammer, plus a 0.15 kg handle)
# and a basketball (0.6 kg, 12 cm radius). Both wait on the floor beside the table; the page places and launches them.
def solid(g):
    g.contype, g.conaffinity, g.condim = 1, 1, 3
hammer = spec.worldbody.add_body(name="hammer", pos=[1.1, 0.45, 0.02])
hammer.add_freejoint(name="hammer_free")
solid(hammer.add_geom(name="hammer_head", type=G.mjGEOM_BOX, size=[0.016, 0.055, 0.016], mass=0.45, rgba=[0.55, 0.57, 0.6, 1]))
solid(hammer.add_geom(name="hammer_handle", type=G.mjGEOM_CAPSULE, size=[0.012, 0.14, 0], pos=[0.15, 0, 0],
                      quat=[0.70710678, 0, 0.70710678, 0], mass=0.15, rgba=[0.55, 0.35, 0.18, 1]))
ball = spec.worldbody.add_body(name="ball", pos=[1.1, -0.45, 0.12])
ball.add_freejoint(name="ball_free")
bg = ball.add_geom(name="ball_geom", type=G.mjGEOM_SPHERE, size=[0.12, 0, 0], mass=0.6, rgba=[0.85, 0.42, 0.18, 1])
solid(bg); bg.solref = [0.01, 1.0]                       # a pumped ball: stiff and nearly elastic contact

# contact stiffness. MuJoCo's default (solref time constant 0.02 s) behaves like ~1.7 N/mm against a 0.6 kg hammer
# (measured: 320 N peak at 10 m/s), far softer than skin and pulp over bone. Time constant 0.005 s (2.5 time steps)
# gives ~24 N/mm for that mass. Hand, table, dumbbell and hammer get it; the inflated ball keeps 0.01 s.
# The palm pads keep a soft contact (0.02 s): thenar and hypothenar carry 1-2 cm of fat and muscle, and with the hard
# setting a 10 cm fall on the hand broke the radius (3.4 kN), which falls that small do not do.
HARD, SOFT_PAD = [0.005, 1.0], [0.02, 1.0]
for g in spec.geoms:
    if g.name.endswith("_pad"):
        g.solref = SOFT_PAD
    elif g.group == 4 or g.name in ("table_top", "handle", "plate_l", "plate_r", "hammer_head", "hammer_handle", "floor"):
        g.solref = HARD

model = spec.compile()

# 3b. deformable fingertip pulps (stage 3). A volumetric flex ("flexcomp", linear-elastic FEM) under each distal
# phalanx, with trilinear dofs (8 nodes: the 4 dorsal ones pinned to the bone, the 4 palmar ones free) so it costs
# little; it needs MuJoCo's "discrete" integrator and the CG solver (flex elasticity is integrated implicitly only
# there). The distal capsules shrink to about the bone, so the soft pulp, not a rigid capsule, meets the objects.
# Contact groups: hand capsules contype 1 / conaffinity 0, objects and surfaces conaffinity 3, pulps contype 2 /
# conaffinity 0 -> pulps touch objects and surfaces, not the hand's own capsules.
PULP = dict(young=float(os.environ.get("PULP_E", 1e5)), poisson=0.45, damping=0.002, count=3, mass=0.0015,
            thickness=float(os.environ.get("PULP_T", 0.006)), width=0.007, bone_r=0.004)
PULP_BODIES = {f"distph{n}_r": f"distph{n}_coll_r" for n in (2, 3, 4)}
PULP_BODIES["distph5_r"] = "5distph_coll_r"               # MyoSim names the little finger's geoms the other way round
PULP_BODIES["distal_thumb_r"] = "distal_thumb_coll_r"
for g in spec.geoms:
    if g.name in ("table_top", "floor", "handle", "plate_l", "plate_r", "hammer_head", "hammer_handle", "ball_geom"):
        g.conaffinity = 3
m1 = spec.compile(); d1 = mujoco.MjData(m1); mujoco.mj_forward(m1, d1)
pulps = []
for body, cap in PULP_BODIES.items():
    gid = mujoco.mj_name2id(m1, mujoco.mjtObj.mjOBJ_GEOM, cap); b = mujoco.mj_name2id(m1, mujoco.mjtObj.mjOBJ_BODY, body)
    assert gid >= 0 and b >= 0, f"missing {cap} / {body}"
    R_g = d1.geom_xmat[gid].reshape(3, 3); c = d1.geom_xpos[gid].copy(); half = m1.geom_size[gid][1]
    u = R_g[:, 2] * np.sign(R_g[:, 2][0] if abs(R_g[:, 2][0]) > 0.3 else 1)   # finger direction
    palm = np.array([0, 0, -1.0]) - u * (u @ [0, 0, -1.0]); palm /= np.linalg.norm(palm)   # palmar side, normal to the finger
    X, Z = u, -palm; Y = np.cross(Z, X); Rw = np.stack([X, Y, Z], 1)
    # the pulp wraps the tip as well: it reaches 4 mm past the end of the bone, which loses 2 mm (with the relaxed
    # fingers curled, the rigid tip of the capsule touched the table first and the pulp carried 0.2-1.2 N)
    sa = np.array([half + 0.006, PULP["width"], PULP["thickness"] / 2])      # semi-axes: along, across, palmar thickness
    centre = c + palm * (PULP["bone_r"] + sa[2] * 0.6) + u * 0.004
    R_b = d1.xmat[b].reshape(3, 3)
    q = np.zeros(4); mujoco.mju_mat2Quat(q, (R_b.T @ Rw).flatten())
    pulps.append(dict(body=body, pos=R_b.T @ (centre - d1.xpos[b]), quat=q, spacing=sa))   # count 3: extent = 2 x spacing
    gcap = spec.geom(cap); ul = R_b.T @ u                                     # finger direction in the body frame
    ft = np.array(gcap.fromto, dtype=float)
    if np.all(np.isfinite(ft)):                                               # end points: pull the distal one in by 2 mm
        e1, e2 = ft[:3], ft[3:]
        if e1 @ ul > e2 @ ul: e1 = e1 - ul * 0.002
        else: e2 = e2 - ul * 0.002
        gcap.fromto = [*e1, *e2]; gcap.size = [PULP["bone_r"], 0, 0]
    else:
        gcap.size = [PULP["bone_r"], gcap.size[1] - 0.001, 0]                # the rigid capsule shrinks to the bone
        gcap.pos = (np.array(gcap.pos, dtype=float) - ul * 0.001).tolist()    # and loses 2 mm at the tip
    extra = spec.geom(cap.replace("_coll_r", "_coll_2_r"))
    if extra is not None:
        extra.contype = 0                                                     # the old flat pulp ellipsoid stops colliding

# 4. write a self-contained XML: meshes and textures copied next to it
xml = spec.to_xml()
import xml.etree.ElementTree as ET2
tree = ET2.fromstring(xml)
opt = tree.find("option") if tree.find("option") is not None else ET2.SubElement(tree, "option")
opt.set("integrator", "discrete"); opt.set("solver", "CG")
for p in pulps:
    body = next(e for e in tree.iter("body") if e.get("name") == p["body"])
    # an intermediate body with the base class: MyoSim's "myoarm" class makes every joint limited, and the flex node
    # joints inherited limited="true" without a range (compile error)
    holder = ET2.SubElement(body, "body", name=f"pulpframe_{p['body']}", childclass="main")
    fc = ET2.SubElement(holder, "flexcomp", name=f"pulp_{p['body']}", type="ellipsoid", dim="3", dof="trilinear",
                        count=f"{PULP['count']} {PULP['count']} {PULP['count']}", spacing=" ".join(f"{v:.5f}" for v in p["spacing"]),
                        radius="0.0005", mass=str(PULP["mass"]), rgba="0.85 0.55 0.5 1",
                        pos=" ".join(f"{v:.5f}" for v in p["pos"]), quat=" ".join(f"{v:.6f}" for v in p["quat"]))
    ET2.SubElement(fc, "elasticity", young=str(PULP["young"]), poisson=str(PULP["poisson"]), damping=str(PULP["damping"]))
    # the thumb pulp also meets the other pulps (conaffinity 2 against their contype 2), so a pinch presses pulp on
    # pulp instead of passing through (stage 3 left pulps blind to each other); fingers still ignore each other
    ET2.SubElement(fc, "contact", contype="2", conaffinity="2" if p["body"] == "distal_thumb_r" else "0", condim="3",
                   solref="0.005 1", selfcollide="none")
    ET2.SubElement(fc, "pin", id="1 3 5 7")                                   # dorsal nodes (z fastest: odd = +z) on the bone
xml = ET2.tostring(tree, encoding="unicode")
(OUT / "meshes").mkdir(parents=True, exist_ok=True)
copied = {}
for f in sorted(set(re.findall(r'file="([^"]+)"', xml))):
    src = Path(f) if Path(f).is_absolute() else MODELS / f
    if not src.exists():
        hits = list(MODELS.rglob(Path(f).name)); src = hits[0] if hits else src
    if not src.exists():
        print("MISSING", f, file=sys.stderr); continue
    shutil.copyfile(src, OUT / "meshes" / src.name)
    copied[f] = f"meshes/{src.name}"
for f, rel in copied.items():
    xml = xml.replace(f'file="{f}"', f'file="{rel}"')
xml = re.sub(r'meshdir="[^"]*"', 'meshdir="."', xml)
xml = re.sub(r'texturedir="[^"]*"', 'texturedir="."', xml)
(OUT / "myohand_r.xml").write_text(xml, encoding="utf-8")

m = mujoco.MjModel.from_xml_path(str(OUT / "myohand_r.xml"))    # the written file must compile on its own
nm = lambda t, i: mujoco.mj_id2name(m, t, i)
print("RESULT_JSON " + json.dumps({
    "mujoco": mujoco.__version__, "nbody": m.nbody, "njnt": m.njnt, "nq": m.nq, "nu": m.nu, "ntendon": m.ntendon,
    "nmesh": m.nmesh, "ngeom": m.ngeom, "neq": m.neq, "timestep": m.opt.timestep, "files": len(copied),
    "mb": round(sum((OUT / r).stat().st_size for r in copied.values()) / 1e6, 2),
    "joints": [nm(mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(m.njnt)],
    "actuators": [nm(mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(m.nu)],
    "mass_kg": round(float(sum(m.body_mass)), 3), "passive_joints": len(passive_set),
    "nflex": m.nflex, "nflexvert": m.nflexvert, "nv": m.nv, "integrator": int(m.opt.integrator), "solver": int(m.opt.solver)}))
