"""Print how the composed hand is organised: geoms by group/type, bodies with world positions, wraps, muscles.

Usage: .venv/Scripts/python.exe tools/inspect_hand.py
"""
import json
from collections import Counter
from pathlib import Path

import mujoco
import numpy as np

m = mujoco.MjModel.from_xml_path(str(Path(__file__).resolve().parents[1] / "public" / "model" / "myohand_r.xml"))
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
T = mujoco.mjtGeom
N = lambda t, i: mujoco.mj_id2name(m, t, i)
geoms = Counter((int(m.geom_group[i]), mujoco.mjtGeom(m.geom_type[i]).name) for i in range(m.ngeom))
bodies = {N(mujoco.mjtObj.mjOBJ_BODY, i): [round(float(v), 3) for v in d.xpos[i]] for i in range(m.nbody)}
mesh_geoms = [(N(mujoco.mjtObj.mjOBJ_GEOM, i), N(mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[i]), int(m.geom_group[i]),
               N(mujoco.mjtObj.mjOBJ_MESH, m.geom_dataid[i])) for i in range(m.ngeom) if m.geom_type[i] == T.mjGEOM_MESH]
mus = []
for i in range(m.nu):
    t = m.actuator_trnid[i][0]
    mus.append([N(mujoco.mjtObj.mjOBJ_ACTUATOR, i), round(float(m.actuator_gainprm[i][2]), 1), int(m.ten_wrapnum[t]) if hasattr(m, 'ten_wrapnum') else None,
                round(float(m.actuator_lengthrange[i][0]), 3), round(float(m.actuator_lengthrange[i][1]), 3)])
wraps = Counter(int(m.wrap_type[k]) for k in range(m.nwrap))
print("RESULT_JSON " + json.dumps({
    "geoms_by_group_type": {f"{g}:{t}": n for (g, t), n in sorted(geoms.items())},
    "mesh_geoms": mesh_geoms, "bodies": bodies, "wrap_types": dict(wraps), "muscles_F0_wraps_range": mus,
    "mocap_ok": int(m.body_parentid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "myoarm_r_root")]) == 0,
    "materials": [N(mujoco.mjtObj.mjOBJ_MATERIAL, i) for i in range(m.nmat)],
    "gravity": list(m.opt.gravity)}, indent=None))
