"""Composes the piano scene: 88 physical keys plus a right and a left muscle-driven hand (feasibility study).

Input:  public/model/myohand_r.xml (from tools/compose_hand.py). Output: public/piano/duo.xml.
Standard library only (no mujoco package): it edits the XML; the page compiles it with the WebAssembly build.

- The left hand is the right one mirrored across y: S = diag(1,-1,1) in every local frame. Positions and slide axes are
  polar vectors (S v); hinge axes and the vector part of quaternions are axial (-S v), so a joint angle means the same
  thing on both hands. Meshes are mirrored with scale "1 -1 1".
- Each arm hangs from a fixed shoulder: three shoulder hinges, the elbow, then MyoHand's own forearm rotation and wrist.
  Shoulder and elbow are torque motors with the strength and the lag of muscles, not muscles: MyoHand has none there.
  The forearm muscles that start on the humerus keep the straight-elbow origin their lengths were tuned for, fixed to
  the forearm: they cross the elbow close to its axis, and their small effect on it is neglected.
- The deformable pulps (flexcomp) are replaced by rigid ellipsoids of the same size with a soft contact: 60 extra
  degrees of freedom per hand cost too much with two hands.
Frame: x from the player into the piano, y to the player's left, z up; origin at the front edge of the keyboard, middle
of its width, on top of the white keys. Metres, newtons, radians.
"""
import copy
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "public/model/myohand_r.xml"
OUT = ROOT / "public/piano/duo.xml"

# keyboard geometry: 52 white keys on 1222 mm, 23.5 mm pitch (usual modern keyboard)
PITCH, WHITE_W, WHITE_L = 0.0235, 0.0225, 0.150
BLACK_W, BLACK_X, BLACK_H = 0.0100, 0.052, 0.012       # black keys start 52 mm from the front, 12 mm above the whites
DIP = 0.010                 # key dip at the front (9.6-9.9 mm measured in US 8,865,989 B2)
PIVOT = 0.230               # ESTIMATE: distance from the front edge to the balance rail
DOWNWEIGHT = 0.46           # N at the front: mean of down 52 g and up 40 g (US 8,865,989 B2)
FRICTION = 0.06             # N at the front: 6.1 g (same source)
M_EFF = 0.20                # kg, ESTIMATE: inertia of key + action + hammer seen at the key front

SHIFT = (-0.595, 0.0, -1.072)     # brings the hand of myohand_r.xml over the front of the keys

# arm. Upper arm: humerus frame of MyoHand (head at the origin, elbow axis at ELBOW). The player's shoulders are fixed
ELBOW = (0.0061, -0.2904, -0.0123)
ELBOW_FROM_ROOT = (0.26423, 0.02948, 0.12953)   # m, world axes: MyoHand's elbow from the root of its arm (compiled model)
SHOULDER_Y = 0.19            # m from the middle of the body, ESTIMATE (adult half breadth between the joint centres)
BODY_Y = 0.02                # m, the player sits at the middle of the keyboard
UPPER_ARM = 1.998            # kg, MyoHand's humerus body
# N m, both ways. Shoulder abduction 45.4, elbow flexion 57.0, extension 40.4: Saul et al. 2015, table 2 (middle-aged
# adults). Shoulder flexion as abduction and rotation 25: ESTIMATES
MOTORS = {"sh_flex": (-45, 45), "sh_abd": (-45, 45), "sh_rot": (-25, 25), "elbow": (-40.4, 57.0)}
MOTOR_LAG = 0.025            # s, ESTIMATE between the muscle model's activation (10 ms) and deactivation (40 ms)

AXIAL_REFS = ("name", "mesh", "joint", "tendon", "site", "geom", "sidesite")


def nums(s):
    return [float(v) for v in s.split()]


def fmt(v):
    return " ".join(f"{x:.6g}" for x in v)


def polar(v):
    return [v[0], -v[1], v[2]]


def axial(v):
    return [-v[0], v[1], -v[2]]


def mirror(el):
    for e in el.iter():
        if e.tag not in ("body", "geom", "site", "joint", "inertial"):
            continue
        if "pos" in e.attrib:
            e.set("pos", fmt(polar(nums(e.get("pos")))))
        if "quat" in e.attrib:
            q = nums(e.get("quat"))
            e.set("quat", fmt([q[0], *axial(q[1:])]))
        if e.tag == "joint":
            a = nums(e.get("axis", "0 0 1"))
            e.set("axis", fmt(polar(a) if e.get("type") == "slide" else axial(a)))


def rename(el, prefix):
    for e in el.iter():
        for k in AXIAL_REFS:
            if k in e.attrib:
                e.set(k, prefix + e.get(k))


def quat_to(u, v):
    """Rotation that takes direction u to direction v (shortest)."""
    nu, nv = math.dist(u, (0, 0, 0)), math.dist(v, (0, 0, 0))
    u, v = [x / nu for x in u], [x / nv for x in v]
    w = 1 + sum(x * y for x, y in zip(u, v))
    q = [w, u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
    n = math.sqrt(sum(x * x for x in q))
    return [x / n for x in q]


def main():
    src = ET.parse(SRC).getroot()
    out = ET.Element("mujoco", model="piano_duo")
    out.append(copy.deepcopy(src.find("compiler")))
    out.append(ET.Element("option", integrator="implicitfast", solver="Newton", timestep="0.002", cone="pyramidal"))
    ET.SubElement(out, "size", memory="64M")
    out.append(copy.deepcopy(src.find("default")))
    asset = ET.SubElement(out, "asset")
    world = ET.SubElement(out, "worldbody")
    tendon = ET.SubElement(out, "tendon")
    actuator = ET.SubElement(out, "actuator")
    for e in src.find("asset"):
        if e.tag != "mesh":
            asset.append(copy.deepcopy(e))

    # ---- keys
    keys, white = [], 0
    for midi in range(21, 109):
        black = midi % 12 in (1, 3, 6, 8, 10)
        y = (26 - (white if black else white + 0.5)) * PITCH
        x0, w = (BLACK_X, BLACK_W) if black else (0.0, WHITE_W)
        top, h = (BLACK_H, 0.018) if black else (0.0, 0.020)
        lever = PIVOT - x0
        inertia = M_EFF * PIVOT ** 2
        torque, k = DOWNWEIGHT * PIVOT, 0.2
        rng = DIP / lever
        b = ET.SubElement(world, "body", name=f"key{midi}", pos=fmt([PIVOT, y, 0]))
        ET.SubElement(b, "joint", name=f"key{midi}", axis="0 -1 0", range=fmt([0, rng]), limited="true",
                      stiffness=fmt([k]), springref=fmt([-torque / k]), damping="0.02",
                      frictionloss=fmt([FRICTION * PIVOT]), armature=fmt([inertia]), solreflimit="0.006 1")
        ET.SubElement(b, "inertial", pos=fmt([-PIVOT / 2, 0, 0]), mass="0.001", diaginertia="1e-6 1e-6 1e-6")
        ET.SubElement(b, "geom", name=f"key{midi}", type="box", group="1",
                      pos=fmt([(x0 + WHITE_L) / 2 - PIVOT, 0, top - h / 2]), size=fmt([(WHITE_L - x0) / 2, w / 2, h / 2]),
                      contype="0", conaffinity="1", friction="0.8 0.005 0.0001", solref="0.006 1",
                      rgba="0.06 0.06 0.07 1" if black else "0.95 0.94 0.9 1")
        keys.append(dict(midi=midi, black=black, y=round(y, 6), x0=x0, top=top, lever=round(lever, 6), range=rng))
        white += 0 if black else 1

    # ---- hands
    arm = next(b for b in src.find("worldbody") if b.get("name") == "myoarm_r_root")
    for side in "RL":
        p = side + "_"
        a = copy.deepcopy(arm)
        for j in [e for e in a if e.tag == "joint"]:            # arm_z, arm_pitch: replaced by the shoulder and elbow
            a.remove(j)
        for body in a.iter("body"):
            for f in list(body.findall("flexcomp")):
                body.remove(f)
                size = f.get("spacing")
                tip = f.get("name").replace("pulp_", "")
                ET.SubElement(body, "geom", name=f"pad_{tip}", type="ellipsoid", size=size, pos=f.get("pos"), quat=f.get("quat"),
                              mass=f.get("mass"), contype="1", conaffinity="0", group="4", rgba=f.get("rgba"),
                              solref="0.008 1", friction="0.8 0.005 0.0001")
                ET.SubElement(body, "site", name=f"tip_{tip}", pos=f.get("pos"), quat=f.get("quat"), size="0.002")
            for g in list(body.findall("geom")):                # shoulder girdle meshes: not needed
                if g.get("mesh", "").startswith(("thorax", "clavicle", "scapula")):
                    body.remove(g)
        for body in a.iter("body"):                             # masses: the humerus goes to the upper arm, the girdle away
            i = body.find("inertial")
            if body is a or body.get("name") in ("clavicle_r", "scapula_r", "humerus_r"):
                if i is not None:
                    i.set("mass", "0.01")
                    i.set("diaginertia", "1e-5 1e-5 1e-5")
                    i.attrib.pop("quat", None)
            for g in list(body.findall("geom")):
                if g.get("name") in ("humerus_r", "humerus_coll_r"):
                    body.remove(g)
        # MyoHand allows 25 deg toward the thumb and only 10 toward the little finger, the reverse of a real wrist
        # (radial 20, ulnar 30: AAOS normal values), and a pianist's hand in front of the body needs the ulnar side
        for j in a.iter("joint"):
            if j.get("name") == "deviation_r":
                j.set("range", "-0.523599 0.349066")
        side_y = BODY_Y + (-1 if side == "R" else 1) * SHOULDER_Y
        root = [u + s for u, s in zip(nums(a.get("pos")), SHIFT)]
        elbow = [root[0] + ELBOW_FROM_ROOT[0], root[1] + ELBOW_FROM_ROOT[1], root[2] + ELBOW_FROM_ROOT[2]]
        # everything below is written for the right hand, in a frame whose origin is the elbow; the left is its mirror
        a.set("pos", fmt([-v for v in ELBOW_FROM_ROOT]))
        up = [-0.07, 0.0, math.sqrt(sum(v * v for v in ELBOW) - 0.07 ** 2)]      # upper arm slightly forward
        lat = -SHOULDER_Y if side == "R" else SHOULDER_Y
        arm_el = ET.Element("body", name="upperarm", pos=fmt([elbow[0] + up[0], 0, elbow[2] + up[2]]))
        L = math.sqrt(sum(v * v for v in up))
        # inward swing of the elbow stops at 14 deg (trunk in the way, ESTIMATE)
        for n, ax, rng in (("sh_flex", "0 1 0", "-1.6 1.2"), ("sh_abd", "1 0 0", "-1.2 0.25"), ("sh_rot", fmt([-v / L for v in up]), "-1.4 1.4")):
            ET.SubElement(arm_el, "joint", name=n, type="hinge", axis=ax, range=rng, limited="true", damping="0.5", armature="0.005")
        ET.SubElement(arm_el, "inertial", pos=fmt([-v * 0.44 for v in up]), mass=fmt([UPPER_ARM]), diaginertia="0.014 0.014 0.002")
        ET.SubElement(arm_el, "geom", name="humerus", type="mesh", mesh="humerus_r", quat=fmt(quat_to(ELBOW, [-v for v in up])))
        fore = ET.SubElement(arm_el, "body", name="forearm", pos=fmt([-v for v in up]))
        ET.SubElement(fore, "joint", name="elbow", type="hinge", axis="0 -1 0", range="-1.0 1.4", limited="true", damping="0.5", armature="0.005")
        ET.SubElement(fore, "inertial", pos="0.1 0 0", mass="0.01", diaginertia="1e-5 1e-5 1e-5")
        fore.append(a)
        a = arm_el
        if side == "L":
            mirror(a)
        rename(a, p)
        a.set("pos", fmt([nums(a.get("pos"))[0], BODY_Y + lat, nums(a.get("pos"))[2]]))
        world.append(a)
        used = {g.get("mesh")[2:] for g in a.iter("geom") if "mesh" in g.attrib}
        for m in src.find("asset").findall("mesh"):
            if m.get("name") in used:
                m = copy.deepcopy(m)
                m.set("name", p + m.get("name"))
                m.set("file", "../model/" + m.get("file"))
                if side == "L":
                    m.set("scale", "1 -1 1")
                asset.append(m)
        for e in src.find("tendon"):
            e = copy.deepcopy(e)
            rename(e, p)
            tendon.append(e)
        for e in src.find("actuator"):
            if e.get("name") in ("arm_lift", "arm_tilt"):
                continue
            e = copy.deepcopy(e)
            rename(e, p)
            actuator.append(e)
    for side in "RL":                                            # after all the muscles
        for j, (lo, hi) in MOTORS.items():
            ET.SubElement(actuator, "general", name=f"{side}_{j}", joint=f"{side}_{j}", ctrllimited="true", ctrlrange=fmt([lo, hi]),
                          dyntype="filterexact", dynprm=fmt([MOTOR_LAG]), gainprm="1", biastype="none")
    for e in src.find("contact") if src.find("contact") is not None else []:
        for p in ("R_", "L_"):
            c = copy.deepcopy(e)
            for k in ("body1", "body2", "geom1", "geom2", "name"):
                if k in c.attrib:
                    c.set(k, p + c.get(k))
            node = out.find("contact")
            (node if node is not None else ET.SubElement(out, "contact")).append(c)
    ET.indent(out)
    OUT.write_text(ET.tostring(out, encoding="unicode"), encoding="utf-8")
    (ROOT / "public/piano/keys.json").write_text(json.dumps(dict(dip=DIP, pivot=PIVOT, mEff=M_EFF, downweight=DOWNWEIGHT, keys=keys)), encoding="utf-8")
    print(f"{OUT.name}: {len(keys)} keys, {len(actuator)} actuators")


if __name__ == "__main__":
    main()
