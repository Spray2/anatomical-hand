"""Internal loads the injury model can read, in the composed hand: body tree around the joints, and the loads of two
trial traumas with the hand relaxed (no muscle activation): a fall on the outstretched hand (arm dropped onto the
table) and a hammer dropped on the index finger.

Usage: .venv/Scripts/python.exe tools/injury_probe.py [--drop 0.15] [--mass 3]
Loads per bone: the 6D force each body receives from its parent (cfrc_int after mj_rnePostConstraint), split into
the component along the bone (compression/tension) and across it, at the joint at the bone's base.
"""
import argparse, json
from pathlib import Path

import mujoco
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--drop", type=float, default=0.15, help="arm height above the start before the fall (m)")
ap.add_argument("--mass", type=float, default=3.0, help="extra arm mass (kg)")
ap.add_argument("--hammer", type=float, default=0.3, help="hammer drop height above the finger (m)")
args = ap.parse_args()

m = mujoco.MjModel.from_xml_path(str(Path(__file__).resolve().parents[1] / "public" / "model" / "myohand_r.xml"))
d = mujoco.MjData(m)
N = lambda t, i: mujoco.mj_id2name(m, t, i)
B = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
out = {"tree": {}}
for j in range(m.njnt):
    b = m.jnt_bodyid[j]
    out["tree"][N(mujoco.mjtObj.mjOBJ_JOINT, j)] = f"{N(mujoco.mjtObj.mjOBJ_BODY, b)} <- {N(mujoco.mjtObj.mjOBJ_BODY, m.body_parentid[b])}"
WATCH = ["radius_r", "lunate_r", "scaphoid_r", "capitate_r", "secondmc_r", "2proxph_r", "midph2_r", "distph2_r", "thirdmc_r"]
arm_act = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "arm_lift")
armq = m.jnt_qposadr[J("arm_z")]


def body_load(name):
    """force (N) the body gets from its parent, in world axes, and its split along/across the bone's local x axis"""
    b = B(name)
    f = d.cfrc_int[b][3:].copy()                      # cfrc_int = [torque, force] in world axes, at the subtree com
    R = d.xmat[b].reshape(3, 3)
    ax = R[:, 0]                                      # MyoSim bones run along their local x (checked: fingers point +x)
    return float(np.linalg.norm(f)), float(abs(f @ ax)), float(np.linalg.norm(f - (f @ ax) * ax))


def run(label, steps, setup):
    mujoco.mj_resetData(m, d)
    m.body_mass[B("myoarm_r_root")] = args.mass
    m.actuator_gainprm[arm_act][0] = 8000; m.actuator_biasprm[arm_act][1] = -8000; m.actuator_biasprm[arm_act][2] = -400
    setup()
    peaks = {w: [0, 0, 0] for w in WATCH}; peak_contact = 0; t_peak = 0
    for k in range(steps):
        mujoco.mj_step(m, d)
        mujoco.mj_rnePostConstraint(m, d)
        for w in WATCH:
            tot, ax, tr = body_load(w)
            p = peaks[w]; p[0] = max(p[0], tot); p[1] = max(p[1], ax); p[2] = max(p[2], tr)
        f6 = np.zeros(6); s = 0
        for c in range(d.ncon):
            mujoco.mj_contactForce(m, d, c, f6); s += abs(f6[0])
        if s > peak_contact: peak_contact, t_peak = s, d.time
    out[label] = {"peak_contact_N": round(peak_contact, 1), "t_peak": round(t_peak, 3),
                  "bone_peaks_N(total,along,across)": {w: [round(v, 1) for v in p] for w, p in peaks.items()}}


def foosh():                                          # arm raised, then the actuator lets go
    d.qpos[armq] = args.drop; d.ctrl[arm_act] = args.drop
    mujoco.mj_forward(m, d)
    for _ in range(200): mujoco.mj_step(m, d)        # settle
    m.actuator_gainprm[arm_act][0] = 0; m.actuator_biasprm[arm_act][1] = 0; m.actuator_biasprm[arm_act][2] = 0


def hammer():                                         # hand lowered onto the table, hammer head above the index finger
    d.ctrl[arm_act] = -0.12
    for _ in range(600): mujoco.mj_step(m, d)
    mujoco.mj_forward(m, d)
    p = d.xpos[B("midph2_r")].copy()
    hq = m.jnt_qposadr[J("hammer_free")]
    d.qpos[hq:hq + 3] = p + [0.0, 0.0, args.hammer]; d.qpos[hq + 3:hq + 7] = [1, 0, 0, 0]
    d.qvel[m.jnt_dofadr[J("hammer_free")]:m.jnt_dofadr[J("hammer_free")] + 6] = 0
    mujoco.mj_forward(m, d)


run("foosh", 600, foosh)
run("hammer", 600, hammer)
print("RESULT_JSON " + json.dumps(out))
