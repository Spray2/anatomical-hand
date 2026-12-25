"""Fit the long-finger muscle paths to measured mean moment arms (Lee et al. 2015, PLoS ONE 10:e0121712, Tables 3-6,
OpenSim model validated on An et al. 1983; mm, flexion and abduction +).
Mean moment arm over a range = -(L(q1) - L(q0)) / (q1 - q0) (exact for the mean of -dL/dq).
Ranges as in Lee: MCP flexion 0-90, MCP abduction (model -15..15), PIP 0-90, DIP 0-50 deg; other joints at 0 and, with
half weight, at a mid posture. Variables: the path sites of each tendon that lie on the finger's own bones (metacarpal and
phalanges), moved in their body frame, bounded to +-6 mm, with a small penalty on the offset. The wrist moment arms and
the arms at joints not in the target table are held at their current values.
Each joint's arm is also matched pointwise (0/30/60/90 deg...) to MyoHand's own curve shifted to Lee's mean, so the
OpenSim posture dependence is kept and wrapping jumps are avoided (a mean-only fit gave a flipping RI2 and a +116 mm
jump of EDM at PIP 90).
Usage: fit_finger_paths.py public/model/myohand_r.xml out.json [--dry]
The positions in out.json ("site_pos", body frames) went into tools/finger_paths.json with the original ones ("from"),
which compose_hand.py section 2c checks and applies."""
import json, sys
import mujoco, numpy as np

m = mujoco.MjModel.from_xml_path(sys.argv[1]); d = mujoco.MjData(m)
OUT = sys.argv[2]; DRY = "--dry" in sys.argv
def J(n):
    for c in (n, n + "_r"):
        i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, c)
        if i >= 0: return i
    raise KeyError(n)
A = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
D = np.pi / 180
# Lee 2015 mean moment arms (mm): [MCP flex, MCP abd, PIP, DIP]; None = not in the table (hold current value)
LEE = {
    2: dict(FDP=[11.4, 1.3, 8.5, 5.0], FDS=[12.4, 0.7, 7.4, None], EDC=[-7.4, -1.0, -3.6, -3.1],
            LU_RB=[3.8, 6.5, -2.6, None], RI=[5.5, 5.6, None, None], UI_UB=[1.9, -6.7, 0.6, None]),
    3: dict(FDP=[11.8, -0.1, 7.9, 5.2], FDS=[15.7, 0.3, 6.5, None], EDC=[-6.7, 0.4, -4.2, -2.8],
            LU_RB=[4.0, 3.9, -1.1, None], RI=[8.0, 8.1, None, None], UI_UB=[2.2, -3.8, -0.2, None]),
    4: dict(FDP=[9.1, -2.1, 6.2, 3.3], FDS=[9.7, 0.1, 5.0, None], EDC=[-5.8, 3.2, -2.9, -1.7],
            LU_RB=[3.0, 4.0, -0.4, None], RI=[5.4, 2.8, None, None], UI_UB=[1.7, -3.8, -0.7, None]),
    5: dict(FDP=[8.8, -2.2, 8.0, 5.5], FDS=[10.4, 2.2, 7.2, None], EDC=[-2.2, 2.9, -3.0, -2.0],
            LU_RB=[3.4, 2.4, -0.4, None], RI=[6.2, 4.1, None, None], UI_UB=[1.7, -6.1, -0.8, None]),
}
RANGES = [(0, 90), (-15, 15), (0, 90), (0, 50)]
MID = [45, 0, 45, 25]
WRIST = ["flexion", "deviation"]

def muscles(F):
    out = []
    for k, tgt in LEE[F].items():
        name = f"{k}{F}"
        if A(name) >= 0: out.append((name, tgt, 1.0))
    if F == 2: out.append(("EIP", LEE[2]["EDC"], 1.0))            # An et al. measured EI like EC
    if F == 5: out.append(("EDM", [None, None, -3.0, -2.0], 1.0))  # Lee has no EDM: keep its MCP, IP like their EDC5
    return out

def finger_joints(F):
    return [J(f"mcp{F}_flexion"), J(f"mcp{F}_abduction"), J(f"pm{F}_flexion"), J(f"md{F}_flexion")]

def tendon_of(name): return m.actuator_trnid[A(name)][0]

def path_sites(t):
    out = []
    for w in range(m.tendon_adr[t], m.tendon_adr[t] + m.tendon_num[t]):
        if m.wrap_type[w] == mujoco.mjtWrap.mjWRAP_SITE: out.append(int(m.wrap_objid[w]))
    return out

def length(t, qset):
    d.qpos[:] = m.qpos0
    for j, v in qset.items(): d.qpos[m.jnt_qposadr[j]] = v
    mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); mujoco.mj_tendon(m, d)
    return d.ten_length[t]

def mean_arm(t, j, lo, hi, base):
    q0 = dict(base); q1 = dict(base); q0[j] = lo * D; q1[j] = hi * D
    return -(length(t, q1) - length(t, q0)) / ((hi - lo) * D) * 1000   # mm

SAMPLES = [[0, 30, 60, 90], [-15, 0, 15], [0, 30, 60, 90], [0, 25, 50]]
CHECK = [[0, 15, 30, 45, 60, 75, 90], [-15, -7, 0, 7, 15], [0, 15, 30, 45, 60, 75, 90], [0, 12, 25, 37, 50]]
def point_arm(t, j, a):
    h = 0.5
    return -(length(t, {j: (a + h) * D}) - length(t, {j: (a - h) * D})) / (2 * h * D) * 1000

def arms(t, F, samples=SAMPLES):
    js = finger_joints(F)
    res = {}
    for k, j in enumerate(js):
        for a in samples[k]: res[("pt", k, a)] = point_arm(t, j, a)
    for post, w in (("zero", 1.0), ("mid", 0.5)):
        for k, j in enumerate(js):
            base = {} if post == "zero" else {jj: MID[kk] * D for kk, jj in enumerate(js) if kk != k}
            res[(post, k)] = mean_arm(t, j, *RANGES[k], base)
    for wn in WRIST:
        j = J(wn); r = m.jnt_range[j] / D
        res[("wrist", wn)] = mean_arm(t, j, max(-40, r[0]), min(40, r[1]), {})
    return res

report = {}; new_pos = {}
for F in (2, 3, 4, 5):
    js = finger_joints(F)
    fbodies = {int(m.jnt_bodyid[j]) for j in js} | {int(m.body_parentid[m.jnt_bodyid[js[0]]])}
    for name, tgt, _ in muscles(F):
        t = tendon_of(name)
        sites = [s for s in path_sites(t) if int(m.site_bodyid[s]) in fbodies]
        p0 = {s: m.site_pos[s].copy() for s in sites}
        before = arms(t, F)
        target = {}
        flips = {k for k in range(4) if min(before[("pt", k, a)] for a in SAMPLES[k]) < -0.8 < 0.8 < max(before[("pt", k, a)] for a in SAMPLES[k])}
        for key, v in before.items():
            if key[0] == "wrist": target[key] = (v, 1.0)
            elif key[0] == "pt":                       # keep MyoHand's (OpenSim) shape, shift its level to Lee's mean
                _, k, a = key; tv = tgt[k]
                if tv is None: target[key] = (v, 0.5)
                elif k in flips: target[key] = (tv, 0.3)
                else: target[key] = (v + tv - before[("zero", k)], 0.3)
            else:
                post, k = key; tv = tgt[k]
                wgt = (1.0 if post == "zero" else 0.5) * (0.5 if (k == 1 and name[:3] in ("FDP", "FDS", "EDC", "EIP", "EDM")) else 1.0)
                target[key] = (v if tv is None else tv, wgt if tv is not None else 1.0)
        keys = list(target)
        def resid(x):
            for i, s in enumerate(sites): m.site_pos[s] = p0[s] + x[3 * i:3 * i + 3]
            a = arms(t, F)
            r = [(a[k] - target[k][0]) * np.sqrt(target[k][1]) for k in keys]
            r += list(x * 1000 / 4.0 * 0.3)               # 0.3 mm of arm error per 4 mm of offset
            return np.array(r)
        x = np.zeros(3 * len(sites)); lam = 1e-2
        if not DRY and sites:
            r = resid(x); f = r @ r
            for it in range(60):
                Jm = np.zeros((len(r), len(x))); h = 2e-4
                for i in range(len(x)):
                    xp = x.copy(); xp[i] += h; Jm[:, i] = (resid(xp) - r) / h
                H = Jm.T @ Jm; g = Jm.T @ r
                while True:
                    step = -np.linalg.solve(H + lam * np.diag(np.diag(H) + 1e-9), g)
                    xn = np.clip(x + step, -0.006, 0.006); rn = resid(xn); fn = rn @ rn
                    if fn < f: x, r, f, lam = xn, rn, fn, max(lam / 3, 1e-6); break
                    lam *= 4
                    if lam > 1e6: break
                if lam > 1e6 or np.abs(step).max() < 1e-6: break
            resid(x)
        after = arms(t, F)
        chk = arms(t, F, CHECK); warn = []
        for k in range(4):
            c = [chk[("pt", k, a)] for a in CHECK[k]]
            if max(abs(c[i + 1] - c[i]) for i in range(len(c) - 1)) > 4 or (min(c) < -0.8 and max(c) > 0.8 and k not in flips and tgt[k] is not None):
                warn.append(f"j{k}:" + "/".join(f"{v:.1f}" for v in c))
        for i, s in enumerate(sites):
            new_pos[mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_SITE, s)] = [round(float(v), 6) for v in m.site_pos[s]]
        fmt = lambda a: [round(a[("zero", k)], 1) for k in range(4)]
        report[name] = dict(target=tgt, before=fmt(before), after=fmt(after),
                            mid_before=[round(before[("mid", k)], 1) for k in range(4)], mid_after=[round(after[("mid", k)], 1) for k in range(4)],
                            wrist_before=[round(before[("wrist", w)], 1) for w in WRIST], wrist_after=[round(after[("wrist", w)], 1) for w in WRIST],
                            sites=len(sites), warn=warn,max_offset_mm=round(float(np.abs(x).max()) * 1000, 1) if len(x) else 0)
        print(name, json.dumps(report[name]), flush=True)
json.dump(dict(site_pos=new_pos, report=report), open(OUT, "w"), indent=1)
