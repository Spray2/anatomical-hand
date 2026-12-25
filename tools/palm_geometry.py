"""World placement of the palm: carpal and metacarpal bone extents and the contact capsules, to place palm pads.

Usage: .venv/Scripts/python.exe tools/palm_geometry.py
"""
import json
from pathlib import Path

import mujoco
import numpy as np

m = mujoco.MjModel.from_xml_path(str(Path(__file__).resolve().parents[1] / "public" / "model" / "myohand_r.xml"))
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
N = lambda t, i: mujoco.mj_id2name(m, t, i)
out = {"bones": {}, "capsules": {}}
for g in range(m.ngeom):
    name = N(mujoco.mjtObj.mjOBJ_GEOM, g)
    R = d.geom_xmat[g].reshape(3, 3); p = d.geom_xpos[g]
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
        k = m.geom_dataid[g]; va, vn = m.mesh_vertadr[k], m.mesh_vertnum[k]
        v = m.mesh_vert[va:va + vn] @ R.T + p
        out["bones"][name] = {"min": np.round(v.min(0), 3).tolist(), "max": np.round(v.max(0), 3).tolist()}
    elif m.geom_group[g] == 4:
        out["capsules"][name] = {"c": np.round(p, 3).tolist(), "axis": np.round(R[:, 2], 2).tolist(), "size": np.round(m.geom_size[g], 3).tolist()}
keep = ("capitate", "hamate", "trapezium", "trapezoid", "scaphoid_r", "lunate_r", "pisiform_r", "triquetrum_r", "1mc_r", "2mc_r", "3mc_r", "5mc_r", "radius_r", "ulna_r")
out["bones"] = {k: v for k, v in out["bones"].items() if k.startswith(keep)}
out["capsules"] = {k: v for k, v in out["capsules"].items() if "mc" in k or "radius" in k or "ulna" in k}
print("RESULT_JSON " + json.dumps(out))
