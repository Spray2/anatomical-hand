"""Targeted refit: the ulnar interossei must flex the MCP at every angle.

After the path fit (fit_finger_paths.py) UI_UB2 and UI_UB3 extended the MCP slightly at 90 deg (-0.2 and -0.6 mm) and
UI_UB5 was at +0.1: MyoHand's own curves fall with flexion (UI_UB3 -0.36 mm at 90 deg in the original model) and the fit
kept their shape while lowering them to Lee's means (1.7-2.2 mm). In the hand the interossei pass palmar to the MCP
axis and flex it at every angle (An et al. 1979).
Here, for those muscles only, the path sites on the metacarpal and the proximal phalanx move again (body frames, at
most 4 mm from where they are), starting from the composed model, to keep:
  - the mean MCP flexion arm over 0-90 deg at Lee's value (at the straight finger and, half weight, at a mid posture);
  - the MCP abduction, PIP and wrist mean arms where they are (the PIP extension through the lateral bands, section 2d,
    is deliberate and is not Lee's);
while the MCP flexion arm stays at or above MIN_ARM at every 15 deg from 0 to 90 (with the PIP at 0 and at 60 deg).
Writes the new positions as the "to" of tools/finger_paths.json (the "from" stays MyoSim's original).
Usage: .venv/Scripts/python.exe tools/fit_intrinsic_mcp.py [--dry]
"""
import json, re, sys
from pathlib import Path
import mujoco, numpy as np

ROOT = Path(__file__).resolve().parents[1]
FP = ROOT / "tools" / "finger_paths.json"
DRY = "--dry" in sys.argv
MUSCLES = {"UI_UB2": 1.9, "UI_UB3": 2.2, "UI_UB5": 1.7}      # Lee 2015 mean MCP flexion arm (mm)
MIN_ARM = 0.5                                                # mm
D = np.pi / 180
xml = (ROOT / "public" / "model" / "myohand_r.xml").read_text(encoding="utf-8")
mesh = (ROOT / "public" / "model").as_posix()
xml = re.sub(r'meshdir="[^"]*"', f'meshdir="{mesh}"', xml); xml = re.sub(r'texturedir="[^"]*"', f'texturedir="{mesh}"', xml)
m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
O = mujoco.mjtObj
def J(n):
    for c in (n, n + "_r"):
        i = mujoco.mj_name2id(m, O.mjOBJ_JOINT, c)
        if i >= 0: return i
    raise KeyError(n)
def length(t, q):
    d.qpos[:] = m.qpos0
    for j, v in q.items(): d.qpos[m.jnt_qposadr[j]] = v * D
    mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); mujoco.mj_tendon(m, d)
    return d.ten_length[t]
def mean_arm(t, j, lo, hi, base):
    return -(length(t, {**base, j: hi}) - length(t, {**base, j: lo})) / ((hi - lo) * D) * 1000
def point_arm(t, j, a, base):
    return -(length(t, {**base, j: a + 0.5}) - length(t, {**base, j: a - 0.5})) / D * 1000

def measures(t, F):
    mcp, abd, pip = J(f"mcp{F}_flexion"), J(f"mcp{F}_abduction"), J(f"pm{F}_flexion")
    mid = {abd: 0, pip: 45, J(f"md{F}_flexion"): 25}
    r = {"mcp0": mean_arm(t, mcp, 0, 90, {}), "mcpmid": mean_arm(t, mcp, 0, 90, mid),
         "abd": mean_arm(t, abd, -15, 15, {}), "pip": mean_arm(t, pip, 0, 90, {}), "pipmid": mean_arm(t, pip, 0, 90, {mcp: 45}),
         **{f"w{n}": mean_arm(t, J(n), max(-40, m.jnt_range[J(n)][0] / D), min(40, m.jnt_range[J(n)][1] / D), {}) for n in ("flexion", "deviation")}}
    pts = {(a, p): point_arm(t, mcp, a, {pip: p}) for a in range(0, 91, 15) for p in (0, 60)}
    return r, pts

fp = json.loads(FP.read_text(encoding="utf-8"))
report = {}
for name, lee in MUSCLES.items():
    F = int(name[-1]); t = mujoco.mj_name2id(m, O.mjOBJ_TENDON, f"{name}_tendon")
    bodies = {int(m.jnt_bodyid[J(f"mcp{F}_flexion")]), int(m.body_parentid[m.jnt_bodyid[J(f"mcp{F}_flexion")]])}
    sites = [int(m.wrap_objid[w]) for w in range(m.tendon_adr[t], m.tendon_adr[t] + m.tendon_num[t])
             if m.wrap_type[w] == mujoco.mjtWrap.mjWRAP_SITE and int(m.site_bodyid[int(m.wrap_objid[w])]) in bodies
             and mujoco.mj_id2name(m, O.mjOBJ_SITE, int(m.wrap_objid[w])).startswith(name)]
    p0 = {s: m.site_pos[s].copy() for s in sites}
    before, pts0 = measures(t, F)
    target = {k: (lee if k in ("mcp0", "mcpmid") else v, 0.5 if k == "mcpmid" else 1.0) for k, v in before.items()}
    def resid(x):
        for i, s in enumerate(sites): m.site_pos[s] = p0[s] + x[3 * i:3 * i + 3]
        r, pts = measures(t, F)
        out = [(r[k] - target[k][0]) * np.sqrt(target[k][1]) for k in target]
        out += [3.0 * max(0.0, MIN_ARM - v) for v in pts.values()]          # 1 mm below the floor weighs 3 mm of mean
        out += list(x * 1000 / 4.0 * 0.3)
        return np.array(out)
    x = np.zeros(3 * len(sites)); lam = 1e-2
    if not DRY:
        r = resid(x); f = r @ r
        for it in range(80):
            Jm = np.zeros((len(r), len(x))); h = 2e-4
            for i in range(len(x)):
                xp = x.copy(); xp[i] += h; Jm[:, i] = (resid(xp) - r) / h
            H = Jm.T @ Jm; g = Jm.T @ r
            while True:
                step = -np.linalg.solve(H + lam * np.diag(np.diag(H) + 1e-9), g)
                xn = np.clip(x + step, -0.004, 0.004); rn = resid(xn); fn = rn @ rn
                if fn < f: x, r, f, lam = xn, rn, fn, max(lam / 3, 1e-6); break
                lam *= 4
                if lam > 1e6: break
            if lam > 1e6 or np.abs(step).max() < 1e-7: break
        resid(x)
    after, pts1 = measures(t, F)
    # wrap-jump guard along MCP flexion (0.5 deg steps, PIP 0 and 60)
    jump = max(abs(length(t, {J(f"mcp{F}_flexion"): a + 0.5, J(f"pm{F}_flexion"): p}) - length(t, {J(f"mcp{F}_flexion"): a, J(f"pm{F}_flexion"): p}))
               for a in np.arange(-20, 90, 0.5) for p in (0, 60)) * 1000
    curve = lambda pts, p: [round(pts[(a, p)], 2) for a in range(0, 91, 15)]
    report[name] = {"mean_before": {k: round(v, 2) for k, v in before.items()}, "mean_after": {k: round(v, 2) for k, v in after.items()},
                    "mcp_curve_pip0_before": curve(pts0, 0), "mcp_curve_pip0_after": curve(pts1, 0),
                    "mcp_curve_pip60_before": curve(pts0, 60), "mcp_curve_pip60_after": curve(pts1, 60),
                    "max_offset_mm": round(float(np.abs(x).max()) * 1000, 2), "largest_step_mm": round(jump, 3)}
    print(name, json.dumps(report[name], indent=1), flush=True)
    for s in sites:
        n = mujoco.mj_id2name(m, O.mjOBJ_SITE, s)
        if n not in fp["sites"]: raise RuntimeError(f"{n} is not in finger_paths.json")
        if np.abs(np.array(fp["sites"][n]["to"]) - p0[s]).max() > 1e-6: raise RuntimeError(f"{n}: composed model differs from finger_paths.json")
        fp["sites"][n]["to"] = [round(float(v), 6) for v in m.site_pos[s]]
if not DRY:
    fp.setdefault("report", {})["intrinsic_mcp"] = report
    FP.write_text(json.dumps(fp, indent=1), encoding="utf-8")
    print("written", FP)
