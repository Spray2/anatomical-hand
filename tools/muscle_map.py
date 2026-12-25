"""For every muscle alone at full activation: which joints move and how far (deg after 0.6 s). Also joint ranges.

Usage: .venv/Scripts/python.exe tools/muscle_map.py
"""
import json
from pathlib import Path

import mujoco
import numpy as np

m = mujoco.MjModel.from_xml_path(str(Path(__file__).resolve().parents[1] / "public" / "model" / "myohand_r.xml"))
d = mujoco.MjData(m)
J = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(m.njnt)]
mujoco.mj_resetData(m, d)
for _ in range(300):
    mujoco.mj_step(m, d)
rest = d.qpos.copy()
out = {"ranges": {J[i]: [round(float(np.degrees(v)), 1) for v in m.jnt_range[i]] for i in range(m.njnt)},
       "rest": {J[i]: round(float(np.degrees(rest[i])), 1) for i in range(m.njnt)}, "muscles": {}}
for a in range(m.nu):
    mujoco.mj_resetData(m, d)
    d.ctrl[a] = 1.0
    for _ in range(300):
        mujoco.mj_step(m, d)
    dq = np.degrees(d.qpos - rest)
    top = sorted(((J[i], round(float(dq[i]), 1)) for i in range(m.njnt)), key=lambda x: -abs(x[1]))[:4]
    out["muscles"][mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a)] = [t for t in top if abs(t[1]) > 2]
print("RESULT_JSON " + json.dumps(out))
