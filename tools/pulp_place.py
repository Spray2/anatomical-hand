"""Where do the pulps end up? Vertex centroid vs the bone and the holder body, at t=0 and after 0.2 s."""
from pathlib import Path

import mujoco
import numpy as np

m = mujoco.MjModel.from_xml_path(str(Path(__file__).resolve().parents[1] / "public" / "model" / "myohand_r.xml"))
d = mujoco.MjData(m)
B = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
mujoco.mj_forward(m, d)
for i in range(m.nflex):
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_FLEX, i)
    bone = name.replace("pulp_", "")
    a, n = m.flex_vertadr[i], m.flex_vertnum[i]
    cen = d.flexvert_xpos[a:a + n].mean(0); ext = d.flexvert_xpos[a:a + n].max(0) - d.flexvert_xpos[a:a + n].min(0)
    nodes = [int(x) for x in m.flex_nodebodyid[m.flex_nodeadr[i]:m.flex_nodeadr[i] + m.flex_nodenum[i]]] if m.nflexnode else []
    print(name, "bone", np.round(d.xpos[B(bone)], 3), "holder", np.round(d.xpos[B('pulpframe_' + bone)], 3),
          "centroid", np.round(cen, 3), "extent mm", np.round(ext * 1000, 1),
          "node bodies parents", sorted(set(int(m.body_parentid[b]) for b in nodes)), "holder id", B('pulpframe_' + bone))
