"""Why does the flex pulp not touch the plate? Prints flex contact settings and the lowest vertex while pressing."""
import mujoco
import numpy as np

XML = """<mujoco><option timestep="0.002" gravity="0 0 0" integrator="discrete" solver="CG"/>
<worldbody><geom name="plate" type="box" size="0.05 0.05 0.005" pos="0 0 -0.005"/>
<body name="bone" pos="0 0 0.02"><joint name="z" type="slide" axis="0 0 1" damping="5"/>
<geom type="capsule" size="0.004 0.01" euler="0 90 0" contype="0" conaffinity="0" mass="0.05"/>
<flexcomp name="pulp" type="ellipsoid" count="4 4 4" spacing="0.006 0.0047 0.004" dim="3" dof="DOF" radius="0.0005"
          mass="0.004" pos="0 0 -0.002">
<elasticity young="1e5" poisson="0.45" damping="0.002"/><contact condim="3" solref="0.005 1" selfcollide="none"/>
</flexcomp></body></worldbody>
<actuator><position joint="z" kp="20000" kv="200"/></actuator></mujoco>"""

for dof in ("trilinear", "full"):
    m = mujoco.MjModel.from_xml_string(XML.replace("DOF", dof)); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    print(dof, "contype", m.flex_contype, "conaff", m.flex_conaffinity, "dim", m.flex_dim,
          "vert z", round(d.flexvert_xpos[:, 2].min() * 1000, 2), round(d.flexvert_xpos[:, 2].max() * 1000, 2), "mm")
    for depth in [0.010, 0.015, 0.020, 0.025]:
        for _ in range(300):
            d.ctrl[0] += (-depth - d.ctrl[0]) * 0.05; mujoco.mj_step(m, d)
        print("  slide", round(d.qpos[0] * 1000, 2), "mm, lowest vertex", round(d.flexvert_xpos[:, 2].min() * 1000, 2), "mm, ncon", d.ncon,
              "bone z", round(d.xpos[1][2] * 1000, 2), "node bodies z", [round(d.xpos[b][2] * 1000, 1) for b in range(2, min(m.nbody, 5))],
              "parents", [int(m.body_parentid[b]) for b in range(2, min(m.nbody, 5))])
    print("  nbody", m.nbody, "flex_vertbodyid sample", list(m.flex_vertbodyid[:6]) if hasattr(m, "flex_vertbodyid") else None,
          "nodebody", list(m.flex_nodebodyid[:8]) if hasattr(m, "flex_nodebodyid") else None)
