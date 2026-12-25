"""Feasibility of a deformable fingertip pulp in MuJoCo 3.17: a flexcomp attached to a rigid "phalanx" pressed onto a
plate. Prints force-displacement, contact count and step cost for the dof variants.

Usage: .venv/Scripts/python.exe tools/flex_probe.py [--young 2e5] [--dof trilinear]
"""
import argparse, json, time

import mujoco
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--young", type=float, default=1e5, help="Young's modulus (Pa)")
ap.add_argument("--poisson", type=float, default=0.45)
ap.add_argument("--damping", type=float, default=0.002)
ap.add_argument("--dofs", default="full,trilinear,radial")
ap.add_argument("--count", default="4 4 4")
ap.add_argument("--dt", type=float, default=0.002)
ap.add_argument("--mass", type=float, default=0.004)
ap.add_argument("--integrator", default="discrete")
ap.add_argument("--solver", default="CG")
ap.add_argument("--spacing", default="0.006 0.0047 0.004", help="flexcomp spacing; the hand's index pulp is 0.014 0.007 0.003")
ap.add_argument("--pos", default="0 0 -0.002", help="pulp centre below the bone axis; the hand's is 0 0 -0.0058")
args = ap.parse_args()


def build(dof):
    # pulp: ellipsoid 9 x 7 x 6 mm half sizes under a capsule "bone"; the bone is a mocap driven down onto a plate
    return f"""
<mujoco>
  <option timestep="{args.dt}" gravity="0 0 0" integrator="{args.integrator}" solver="{args.solver}"/>
  <worldbody>
    <geom name="plate" type="box" size="0.05 0.05 0.005" pos="0 0 -0.005"/>
    <body name="bone" pos="0 0 0.02">
      <joint name="z" type="slide" axis="0 0 1" damping="5"/>
      <geom type="capsule" size="0.004 0.01" euler="0 90 0" contype="0" conaffinity="0" mass="0.05"/>
      <flexcomp name="pulp" type="ellipsoid" count="{args.count}" spacing="{args.spacing}" dim="3" dof="{dof}"
                radius="0.0005" mass="{args.mass}" rgba="0.9 0.6 0.5 1" pos="{args.pos}">
        <edge equality="false"/>
        <elasticity young="{args.young}" poisson="{args.poisson}" damping="{args.damping}"/>
        <contact condim="3" solref="0.005 1" selfcollide="none"/>
        {'<pin id="1 3 5 7"/>' if dof == 'trilinear' else ''}
      </flexcomp>
    </body>
  </worldbody>
  <actuator><position joint="z" kp="20000" kv="200"/></actuator>
</mujoco>"""


out = {}
for dof in args.dofs.split(","):
    try:
        m = mujoco.MjModel.from_xml_string(build(dof))
    except Exception as e:
        out[dof] = f"ERROR {e}"; continue
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    lo = d.flexvert_xpos[:, 2].min()                    # lowest pulp point at rest (the plate top is z = 0)
    rows = []; t_tot = 0; n = 0; bad = False
    for depth_mm in [0, 0.5, 1, 1.5, 2, 2.5, 3, 3.5, 4]:
        target = -(lo - 0.0) - depth_mm / 1000          # slide offset that puts the bone depth_mm lower than first touch
        for _ in range(int(0.8 / args.dt)):                # slow approach and settle (0.8 s per level)
            d.ctrl[0] += (target - d.ctrl[0]) * 0.02
            t = time.perf_counter(); mujoco.mj_step(m, d); t_tot += time.perf_counter() - t; n += 1
            if not np.all(np.isfinite(d.qacc)): bad = True; break
        if bad: rows.append([depth_mm, "UNSTABLE"]); break
        f6 = np.zeros(6); F = 0
        for c in range(d.ncon):
            mujoco.mj_contactForce(m, d, c, f6); F += abs(f6[0])
        rows.append([depth_mm, round(F, 2), d.ncon, round((d.qpos[0] - 0) * 1000, 2)])
    out[dof] = {"nv": m.nv, "nflexvert": int(m.nflexvert), "step_us": round(t_tot / n * 1e6, 1), "force_N_by_depth_mm": rows}
print("RESULT_JSON " + json.dumps(out))
