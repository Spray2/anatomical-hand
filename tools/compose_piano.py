"""Composes the piano scene: 88 physical keys plus a right and a left muscle-driven hand (feasibility study).

Input:  public/model/myohand_r.xml (from tools/compose_hand.py). Output: public/piano/duo.xml.
Standard library only (no mujoco package): it edits the XML; the page compiles it with the WebAssembly build.

- The left hand is the right one mirrored across y: S = diag(1,-1,1) in every local frame. Positions and slide axes are
  polar vectors (S v); hinge axes and the vector part of quaternions are axial (-S v), so a joint angle means the same
  thing on both hands. Meshes are mirrored with scale "1 -1 1".
- The arm root rides on three slides (x along the keys, y along the keyboard, z up) driven by position actuators: they
  stand for shoulder and elbow, which the model does not have.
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
        for j in [e for e in a if e.tag == "joint"]:            # arm_z, arm_pitch: replaced by the carriage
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
        a.set("pos", fmt([u + s for u, s in zip(nums(a.get("pos")), SHIFT)]))
        if side == "L":
            mirror(a)
        rename(a, p)
        car = ET.SubElement(world, "body", name=p + "carriage")
        for ax, v in (("x", "1 0 0"), ("y", "0 1 0"), ("z", "0 0 1")):
            ET.SubElement(car, "joint", name=f"{p}car_{ax}", type="slide", axis=v, range="-1 1", limited="true", damping="5")
        ET.SubElement(car, "inertial", pos="0 0 0", mass="0.5", diaginertia="0.001 0.001 0.001")
        car.append(a)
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
        for ax in "xyz":
            ET.SubElement(actuator, "general", name=f"{side}_car_{ax}", joint=f"{side}_car_{ax}", biastype="affine",
                          gainprm="6000", biasprm="0 -6000 -260")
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
