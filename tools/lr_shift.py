"""Shift the length ranges of muscles whose path sites moved: the mean tendon length over a grid of the finger joints
and the wrist is computed with the old and the new site positions, and MyoSim's range moves by that amount (its width,
hence the optimal fibre length, is kept; shifting min and max separately gave negative widths for two intrinsics). apply(m, site_pos) edits m in place and returns {muscle: (old, new)}."""
import itertools
import mujoco, numpy as np

D = np.pi / 180
def _J(m, n):
    for c in (n, n + "_r"):
        i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, c)
        if i >= 0: return i
    raise KeyError(n)

def grid_minmax(m, tendons):
    d = mujoco.MjData(m)
    wr = [_J(m, "flexion"), _J(m, "deviation")]
    out = {}
    for F in (2, 3, 4, 5):
        js = [_J(m, f"mcp{F}_flexion"), _J(m, f"mcp{F}_abduction"), _J(m, f"pm{F}_flexion"), _J(m, f"md{F}_flexion")]
        vals = [np.linspace(*m.jnt_range[j], n) for j, n in zip(js + wr, (5, 3, 5, 4, 3, 3))]
        ts = [t for t, f in tendons.items() if f == F]
        if not ts: continue
        s = {t: 0.0 for t in ts}; n = 0
        for q in itertools.product(*vals):
            d.qpos[:] = m.qpos0
            for j, v in zip(js + wr, q): d.qpos[m.jnt_qposadr[j]] = v
            mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); mujoco.mj_tendon(m, d)
            for t in ts: s[t] += d.ten_length[t]
            n += 1
        for t in ts: out[t] = s[t] / n                      # mean length over the grid
    return out

def finger_of(name):
    if name == "EIP": return 2
    if name == "EDM": return 5
    return int(name[-1])

def apply(m, site_pos):
    sid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, n) for n in site_pos}
    # muscles whose tendon uses a moved site
    moved = set(sid.values()); mus = {}
    for a in range(m.nu):
        if m.actuator_trntype[a] != mujoco.mjtTrn.mjTRN_TENDON: continue
        t = m.actuator_trnid[a][0]
        for w in range(m.tendon_adr[t], m.tendon_adr[t] + m.tendon_num[t]):
            if m.wrap_type[w] == mujoco.mjtWrap.mjWRAP_SITE and m.wrap_objid[w] in moved:
                mus[a] = t; break
    names = {a: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a) for a in mus}
    tend = {t: finger_of(names[a]) for a, t in mus.items()}
    old = grid_minmax(m, tend)
    for n, p in site_pos.items(): m.site_pos[sid[n]] = p
    new = grid_minmax(m, tend)
    res = {}
    for a, t in mus.items():
        lr = m.actuator_lengthrange[a].copy()
        nl = [lr[0] + new[t] - old[t], lr[1] + new[t] - old[t]]       # same width: same optimal fibre length
        m.actuator_lengthrange[a] = nl
        res[names[a]] = ([float(v) for v in lr], [float(v) for v in nl])
    return res
