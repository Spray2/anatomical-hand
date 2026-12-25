"""Checks of the composed hand with deformable pulps: stability at rest, pulps following the bones, step cost, and the
force-displacement of the index pulp pressed on the table by lowering the arm.

Usage: .venv/Scripts/python.exe tools/pulp_check.py
"""
import json, time
from pathlib import Path

import mujoco
import numpy as np

m = mujoco.MjModel.from_xml_path(str(Path(__file__).resolve().parents[1] / "public" / "model" / "myohand_r.xml"))
d = mujoco.MjData(m)
J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
A = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
B = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
lift, armq = A("arm_lift"), m.jnt_qposadr[J("arm_z")]
mass = sum(m.body_mass[b] for b in range(1, m.nbody) if m.body_rootid[b] == B("myoarm_r_root"))
ff = mass * 9.81 / m.actuator_gainprm[lift][0]
out = {}

def flex_offset(i, body):                      # mean distance of a pulp's vertices from its bone (should stay constant)
    a, n = m.flex_vertadr[i], m.flex_vertnum[i]
    return float(np.linalg.norm(d.flexvert_xpos[a:a + n].mean(0) - d.xpos[B(body)]))

fq = m.jnt_qposadr[J("dumbbell_free")]
d.qpos[fq:fq + 3] = [0.95, -0.15, 0.035]                  # dumbbell off the table, as the trauma scenarios do
mujoco.mj_forward(m, d)
FI = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_FLEX, "pulp_distph2_r")
off0 = flex_offset(FI, "distph2_r")
d.ctrl[lift] = ff
t = time.perf_counter()
for _ in range(1000):
    mujoco.mj_step(m, d)
dt = (time.perf_counter() - t) / 1000
out["rest"] = {"nan": bool(not np.all(np.isfinite(d.qpos))), "pulp_offset_mm": [round(off0 * 1000, 2), round(flex_offset(FI, "distph2_r") * 1000, 2)],
               "step_us": round(dt * 1e6, 1), "realtime_x": round(0.002 / dt, 1), "ncon": d.ncon}
# press the hand on the table: lower the arm slowly, record the force on the pulps and on the rest of the hand
rows = []
for k in range(0, 2600):
    d.ctrl[lift] = ff - 0.00005 * k                # 2.5 cm/s
    mujoco.mj_step(m, d)
    if k % 200 == 0:
        fp = fr = 0; f6 = np.zeros(6); who = set()
        for c in range(d.ncon):
            con = d.contact[c]; mujoco.mj_contactForce(m, d, c, f6)
            if con.flex[0] >= 0 or con.flex[1] >= 0:
                fp += abs(f6[0]); who.add(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_FLEX, max(con.flex)).replace("pulp_", ""))
            else:
                fr += abs(f6[0]); who.add(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, con.geom[0] if m.geom_bodyid[con.geom[0]] != 0 and m.body_rootid[m.geom_bodyid[con.geom[0]]] == B("myoarm_r_root") else con.geom[1]))
        rows.append([round(-d.qpos[armq] * 1000, 1), round(fp, 1), round(fr, 1), d.ncon, sorted(who)[:6]])
out["press"] = rows
out["nan_after"] = bool(not np.all(np.isfinite(d.qpos)))
print("RESULT_JSON " + json.dumps(out))
