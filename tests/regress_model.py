"""Model-level regression checks for public/model/myohand_r.xml (no browser needed).

Returns a dict of metrics; tests/regress.py compares them with tests/baseline.json. Every check reads only the
compiled model, so it also works on an older copy (build/myohand_r.*.xml) to see what a change did.

  structure     body/joint/tendon/actuator counts
  fibre         normalised fibre length of every muscle over 600 random hand postures (fixed seed): MuJoCo's active
                force is zero below 0.5 and above 1.6, so samples outside that band are a muscle that can't pull
  wrap_jumps    every hand joint swept in 0.5 deg steps from three postures: a muscle's length may not change by
                more than 0.5 mm per step (a path switching side of a wrap surface)
  arms          moment-arm signs that the anatomy fixes (EDC and intrinsics extend the PIP at every posture, the
                long flexors flex it, ...) and the mean EDC PIP arm per finger
  holdable      per finger, how many of 375 static postures the muscles can hold against springs and gravity
                (bounded least squares, solved exactly; with the terminal tendon slack of main.js when the model has it)
  terminal      Elson's test: EDC's DIP extension with the PIP at 90 deg relative to the straight finger

Usage (standalone): .venv\\Scripts\\python.exe tests\\regress_model.py [model.xml]
"""
import itertools, json, re, sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "public" / "model" / "myohand_r.xml"
O = mujoco.mjtObj
D = np.pi / 180
FINGERS = (2, 3, 4, 5)
HAND_JOINTS = (["flexion", "deviation", "pro_sup", "cmc_flexion", "cmc_abduction", "mp_flexion", "ip_flexion"]
               + [f"{k}{F}_{t}" for F in FINGERS for k, t in (("mcp", "flexion"), ("mcp", "abduction"), ("pm", "flexion"), ("md", "flexion"))])
RELAX = dict(cmc_abduction=15, cmc_flexion=0, ip_flexion=-5, mp_flexion=-10,
             mcp2_flexion=40, mcp3_flexion=45, mcp4_flexion=50, mcp5_flexion=55,
             **{f"pm{F}_flexion": 15 for F in FINGERS}, **{f"md{F}_flexion": 5 for F in FINGERS})


def load(path=MODEL):
    """Compile a model XML; meshes always come from public/model (older copies in build/ have no meshes beside them)."""
    xml = Path(path).read_text(encoding="utf-8")
    mesh = (ROOT / "public" / "model").as_posix()
    xml = re.sub(r'meshdir="[^"]*"', f'meshdir="{mesh}"', xml)
    xml = re.sub(r'texturedir="[^"]*"', f'texturedir="{mesh}"', xml)
    m = mujoco.MjModel.from_xml_string(xml)
    return m, mujoco.MjData(m)


class Hand:
    def __init__(self, m, d):
        self.m, self.d = m, d
        self.muscles = [i for i in range(m.nu) if m.actuator_gaintype[i] == mujoco.mjtGain.mjGAIN_MUSCLE]
        self.names = [mujoco.mj_id2name(m, O.mjOBJ_ACTUATOR, i) for i in self.muscles]
        self.jid = {n: self._j(n) for n in HAND_JOINTS}
        # terminal tendon slack (compose_hand.py 2f, main.js updateSlack): None on models without the branch tendons
        k = mujoco.mj_name2id(m, O.mjOBJ_NUMERIC, "terminal_slack_w")
        self.slack = None
        if k >= 0:
            ids = {(b, F): mujoco.mj_name2id(m, O.mjOBJ_TENDON, f"EXT_{b}_{F}") for b in ("CS", "LB") for F in FINGERS}
            self.pose({}); mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); mujoco.mj_tendon(m, d)
            self.slack = {"W": float(m.numeric_data[m.numeric_adr[k]]), "ids": ids, "L0": d.ten_length.copy(),
                          "acts": {F: [self.act(n) for n in ({2: ["EDC2", "EIP"], 5: ["EDC5", "EDM"]}.get(F, [f"EDC{F}"]))] for F in FINGERS}}

    def slack_share(self, F, q):
        """bands' share w and d(lateral-band branch length)/d(joint) for the joints of finger F, at posture q"""
        s = self.slack; m, d = self.m, self.d
        def ten(qq):
            self.pose(qq); mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); mujoco.mj_tendon(m, d); return d.ten_length.copy()
        T = ten(q); cs, lb = s["ids"]["CS", F], s["ids"]["LB", F]
        ds = (T[lb] - s["L0"][lb]) - (T[cs] - s["L0"][cs])
        w = 0.5 * (1 + np.tanh(min(ds, 0.0) / s["W"]))
        dlb = {}
        for j in (f"mcp{F}_flexion", f"mcp{F}_abduction", f"pm{F}_flexion", f"md{F}_flexion"):
            qp = dict(q); qp[j] = qp.get(j, 0) + 0.01 / D
            dlb[j] = (ten(qp)[lb] - T[lb]) / 0.01
        return w, dlb

    def _j(self, n):
        for c in (n, n + "_r"):
            i = mujoco.mj_name2id(self.m, O.mjOBJ_JOINT, c)
            if i >= 0:
                return i
        raise KeyError(f"joint {n} not in model")

    def act(self, n):
        i = mujoco.mj_name2id(self.m, O.mjOBJ_ACTUATOR, n)
        if i < 0:
            raise KeyError(f"actuator {n} not in model")
        return i

    def clip(self, n, deg):
        lo, hi = self.m.jnt_range[self.jid[n]]
        return min(max(deg * D, lo), hi)

    def pose(self, q):                             # q: {joint: deg}, the rest at qpos0
        m, d = self.m, self.d
        d.qpos[:] = m.qpos0
        for n, v in q.items():
            d.qpos[m.jnt_qposadr[self.jid[n]]] = self.clip(n, v)

    def lengths(self, q=None):
        if q is not None:
            self.pose(q)
        m, d = self.m, self.d
        mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); mujoco.mj_tendon(m, d); mujoco.mj_transmission(m, d)
        return d.actuator_length.copy()

    def arm_mm(self, act, joint, q):
        """moment arm in mm, + = the muscle shortens when the joint angle grows (flexes / abducts)"""
        qp, qm = dict(q), dict(q)
        qp[joint] = q.get(joint, 0) + 0.5; qm[joint] = q.get(joint, 0) - 0.5
        return -1000 * (self.lengths(qp)[act] - self.lengths(qm)[act]) / (1.0 * D)

    def norm_len(self, L, a):
        m = self.m
        lr = m.actuator_lengthrange[a]; r = m.actuator_gainprm[a][:2]
        L0 = (lr[1] - lr[0]) / (r[1] - r[0])
        return r[0] + (L - lr[0]) / L0


def check_structure(h):
    m = h.m
    return {"nbody": int(m.nbody), "njnt": int(m.njnt), "ntendon": int(m.ntendon), "nu": int(m.nu), "nmuscle": len(h.muscles)}


def check_fibre(h, n=600, seed=7):
    rng = np.random.default_rng(seed)
    out = {}
    lo = np.full(len(h.muscles), np.inf); hi = np.full(len(h.muscles), -np.inf); bad = np.zeros(len(h.muscles), int)
    rng_j = [h.m.jnt_range[h.jid[j]] for j in HAND_JOINTS]
    for _ in range(n):
        q = {j: np.degrees(rng.uniform(r[0], r[1])) for j, r in zip(HAND_JOINTS, rng_j)}
        L = h.lengths(q)
        for k, a in enumerate(h.muscles):
            x = h.norm_len(L[a], a)
            lo[k] = min(lo[k], x); hi[k] = max(hi[k], x)
            bad[k] += not (0.5 < x < 1.6)
    for k, nm in enumerate(h.names):
        out[nm] = {"min": round(float(lo[k]), 3), "max": round(float(hi[k]), 3), "no_force": int(bad[k])}
    return out


def check_wrap_jumps(h, step_deg=0.5, limit_mm=0.5):
    bases = {"zero": {}, "relax": RELAX,
             "fist": {**{f"mcp{F}_flexion": 80 for F in FINGERS}, **{f"pm{F}_flexion": 90 for F in FINGERS},
                      **{f"md{F}_flexion": 60 for F in FINGERS}, "cmc_flexion": -30, "cmc_abduction": 40, "mp_flexion": -30, "ip_flexion": -30}}
    worst = {"mm": 0.0}
    jumps = []
    for bname, base in bases.items():
        for j in HAND_JOINTS:
            lo, hi = h.m.jnt_range[h.jid[j]]
            prev = None
            for v in np.arange(lo, hi, step_deg * D):
                L = h.lengths({**base, j: np.degrees(v)})[h.muscles]
                if prev is not None:
                    dl = np.abs(L - prev) * 1000; k = int(np.argmax(dl))
                    if dl[k] > worst["mm"]:
                        worst = {"mm": round(float(dl[k]), 3), "muscle": h.names[k], "joint": j, "deg": round(float(np.degrees(v)), 1), "base": bname}
                    if dl[k] > limit_mm:
                        jumps.append(f"{h.names[k]} {dl[k]:.2f} mm at {j}={np.degrees(v):.1f} ({bname})")
                prev = L
    return {"count": len(jumps), "list": jumps[:20], "largest_step": worst}


def check_arms(h, tol=0.05):
    viol = []
    edc_pip = {}
    grid = [(mcp, pip) for mcp in (0, 45, 90) for pip in (0, 30, 60, 90)]
    for F in FINGERS:
        mcp, pip, dip = f"mcp{F}_flexion", f"pm{F}_flexion", f"md{F}_flexion"
        A = {p: h.act(f"{p}{F}") for p in ("EDC", "LU_RB", "UI_UB", "FDS", "FDP")}
        vals = []
        for a_m, a_p in grid:
            q = {mcp: a_m, pip: a_p, dip: 0.6 * a_p}
            arms = {p: h.arm_mm(a, pip, q) for p, a in A.items()}
            vals.append(arms["EDC"])
            for p in ("EDC", "LU_RB", "UI_UB"):
                if arms[p] > tol:
                    viol.append(f"{p}{F} flexes the PIP ({arms[p]:+.2f} mm) at MCP {a_m} PIP {a_p}")
            for p in ("FDS", "FDP"):
                if arms[p] < tol:
                    viol.append(f"{p}{F} does not flex the PIP ({arms[p]:+.2f} mm) at MCP {a_m} PIP {a_p}")
            fdp_dip = h.arm_mm(A["FDP"], dip, q)
            if fdp_dip < tol:
                viol.append(f"FDP{F} does not flex the DIP ({fdp_dip:+.2f} mm) at MCP {a_m} PIP {a_p}")
        edc_pip[f"f{F}"] = round(float(np.mean(vals)), 2)
        for a_m in (0, 45, 90):
            q = {mcp: a_m, pip: 0, dip: 0}
            for p in ("LU_RB", "UI_UB"):
                v = h.arm_mm(A[p], mcp, q)
                if v < tol:
                    viol.append(f"{p}{F} does not flex the MCP ({v:+.2f} mm) at MCP {a_m}")
            for p in ("EDC",) + (("EIP",) if F == 2 else ("EDM",) if F == 5 else ()):
                a = A[p] if p in A else h.act(p)
                v = h.arm_mm(a, mcp, q)
                if v > -tol:
                    viol.append(f"{p} does not extend MCP{F} ({v:+.2f} mm) at MCP {a_m}")
    return {"violations": len(viol), "list": viol, "edc_pip_mean_mm": edc_pip}


def box_qp(H, f, hi, iters=100):
    """min 1/2 x'Hx - f'x, 0 <= x <= hi: projected Newton with Armijo on the projected path (as boxQP in main.js)"""
    n = len(f); x = np.clip(np.linalg.lstsq(H, f, rcond=None)[0], 0, hi)
    obj = lambda x: 0.5 * x @ H @ x - f @ x
    for _ in range(iters):
        g = H @ x - f
        free = ~(((x <= 0) & (g > 0)) | ((x >= hi) & (g < 0)))
        if not free.any():
            break
        dx = np.zeros(n)
        dx[free] = -np.linalg.solve(H[np.ix_(free, free)], g[free])
        if np.abs(dx).max() < 1e-12:
            break
        t, f0 = 1.0, obj(x)
        while True:
            xn = np.clip(x + t * dx, 0, hi)
            if obj(xn) <= f0 + 1e-4 * g @ (xn - x) or t < 1e-6:
                break
            t *= 0.5
        if np.abs(xn - x).max() < 1e-10:
            x = xn; break
        x = xn
    return x


def check_holdable(h, tol_nm=0.01):
    m, d = h.m, h.d
    out = {}
    for F in FINGERS:
        TJ = [f"mcp{F}_flexion", f"mcp{F}_abduction", f"pm{F}_flexion", f"md{F}_flexion"]
        dof = [m.jnt_dofadr[h.jid[j]] for j in TJ]
        L0 = h.lengths(RELAX)
        cross = np.zeros(m.nu, bool)
        for j in TJ:
            q = dict(RELAX); q[j] = q.get(j, 0) + 15
            cross |= np.abs(h.lengths(q) - L0) > 1e-5
        act = [a for a in h.muscles if cross[a]]

        def columns(q):
            L = h.lengths(q); R = np.zeros((4, len(act)))
            for k, j in enumerate(TJ):
                qp = dict(q); qp[j] = qp.get(j, 0) + 0.01 / D
                R[k] = (h.lengths(qp)[act] - L[act]) / 0.01
            if h.slack:                                  # slack lateral bands: their lost share stays on the hood
                w, dlb = h.slack_share(F, q)
                for a in h.slack["acts"][F]:
                    if a in act:
                        for k, j in enumerate(TJ): R[k, act.index(a)] += (w - 0.5) * dlb[j]
                L = h.lengths(q)
            gain = np.array([mujoco.mju_muscleGain(L[a], 0.0, m.actuator_lengthrange[a], m.actuator_acc0[a], m.actuator_gainprm[a][:9].copy()) for a in act])
            bias = np.array([mujoco.mju_muscleBias(L[a], m.actuator_lengthrange[a], m.actuator_acc0[a], m.actuator_biasprm[a][:9].copy()) for a in act])
            return R * gain[None, :], R @ bias

        bad = 0
        for vals in itertools.product((-25, 0, 25, 50, 75), (-13, 0, 13), (0, 20, 40, 60, 80), (0, 20, 40, 60, 80)):
            q = {**RELAX, **dict(zip(TJ, vals))}
            A_, pb = columns(q)
            h.pose(q); d.qvel[:] = 0; mujoco.mj_forward(m, d)
            b = np.array([d.qfrc_bias[i] - d.qfrc_passive[i] for i in dof]) - pb
            H = A_.T @ A_ + 1e-9 * np.eye(len(act))
            x = box_qp(H, A_.T @ b, np.ones(len(act)))
            bad += np.abs(A_ @ x - b).max() > tol_nm
        out[f"f{F}"] = int(bad)
    return out


def check_terminal(h):
    """Elson's test: the DIP extension EDC gives at full activation (N·m, MCP 0, DIP 0) with the PIP straight and at
    90 deg. In the hand the lateral bands go slack with the PIP flexed and the DIP cannot be actively extended"""
    m = h.m; out = {}
    for F in FINGERS:
        a = h.act(f"EDC{F}"); dip = f"md{F}_flexion"; vals = []
        for pip in (0, 90):
            q = {f"pm{F}_flexion": pip}
            L = h.lengths(q); qp = dict(q); qp[dip] = 0.01 / D
            arm = (h.lengths(qp)[a] - L[a]) / 0.01            # dL/dq: + = extensor
            if h.slack:
                w, dlb = h.slack_share(F, q); arm += (w - 0.5) * dlb[dip]
            L = h.lengths(q)
            F0 = -mujoco.mju_muscleGain(L[a], 0.0, m.actuator_lengthrange[a], m.actuator_acc0[a], m.actuator_gainprm[a][:9].copy())
            vals.append(float(arm * F0))
        out[f"f{F}"] = {"pip0_nm": round(vals[0], 4), "pip90_nm": round(vals[1], 4), "ratio": round(vals[1] / vals[0], 3)}
    return out


def run(path=MODEL):
    m, d = load(path)
    h = Hand(m, d)
    return {"structure": check_structure(h), "fibre": check_fibre(h), "wrap_jumps": check_wrap_jumps(h),
            "arms": check_arms(h), "holdable": check_holdable(h), "terminal": check_terminal(h)}


if __name__ == "__main__":
    print(json.dumps(run(sys.argv[1] if len(sys.argv) > 1 else MODEL), indent=1))
