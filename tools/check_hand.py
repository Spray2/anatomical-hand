"""Sanity checks of the composed hand: muscles move the right joints, the run is faster than real time.

Usage: .venv/Scripts/python.exe tools/check_hand.py
"""
import json, time
from pathlib import Path

import mujoco
import numpy as np

m = mujoco.MjModel.from_xml_path(str(Path(__file__).resolve().parents[1] / "public" / "model" / "myohand_r.xml"))
d = mujoco.MjData(m)
J = lambda n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]
A = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)


def run(acts, secs=1.0):
    mujoco.mj_resetData(m, d)
    for n, v in acts.items():
        d.ctrl[A(n)] = v
    t0 = time.perf_counter()
    for _ in range(int(secs / m.opt.timestep)):
        mujoco.mj_step(m, d)
    return time.perf_counter() - t0


deg = lambda q: round(float(np.degrees(q)), 1)
out = {}
wall = run({})
out["rest"] = {j: deg(d.qpos[J(j)]) for j in ("flexion_r", "mcp2_flexion_r", "pm2_flexion_r", "md2_flexion_r")}
out["realtime_factor_rest"] = round(1.0 / wall, 1)
wall = run({"FDP2": 1, "FDP3": 1, "FDP4": 1, "FDP5": 1, "FDS2": 1, "FDS3": 1, "FDS4": 1, "FDS5": 1})
out["fist_flexors"] = {j: deg(d.qpos[J(j)]) for j in ("mcp2_flexion_r", "pm2_flexion_r", "md2_flexion_r", "mcp5_flexion_r", "pm5_flexion_r")}
out["realtime_factor_active"] = round(1.0 / wall, 1)
run({"EDC2": 1, "EDC3": 1, "EDC4": 1, "EDC5": 1, "EIP": 1, "EDM": 1})
out["extensors"] = {j: deg(d.qpos[J(j)]) for j in ("mcp2_flexion_r", "pm2_flexion_r", "md2_flexion_r")}
run({"FCR": 1, "FCU": 1, "PL": 1})
out["wrist_flexors"] = {"flexion_r": deg(d.qpos[J("flexion_r")])}
run({"ECRL": 1, "ECRB": 1, "ECU": 1})
out["wrist_extensors"] = {"flexion_r": deg(d.qpos[J("flexion_r")])}
# muscle force capacity and tendon forces in the fist
run({"FDP3": 1}, 0.5)
fid = A("FDP3")
out["FDP3"] = {"force_N": round(float(-d.actuator_force[fid]), 1), "F0_N": round(float(m.actuator_gainprm[fid][2]), 1),
               "tendon_len_m": round(float(d.ten_length[m.actuator_trnid[fid][0]]), 4)}
ranges = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i): [deg(m.jnt_range[i][0]), deg(m.jnt_range[i][1])] for i in range(m.njnt)}
out["ranges_deg"] = {k: ranges[k] for k in ("flexion_r", "deviation_r", "pro_sup_r", "mcp2_flexion_r", "pm2_flexion_r", "md2_flexion_r")}
print("RESULT_JSON " + json.dumps(out))
