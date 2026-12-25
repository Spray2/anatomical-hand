"""Signed distance to the skin at arbitrary points (same volumes and blending as tools/skin_surface.py), used to keep
the vessels of tools/compose_vessels.py under the skin. Negative inside."""
import json
from pathlib import Path

import numpy as np

PRIMS = Path(__file__).resolve().parents[1] / "build" / "skin_prims.json"


def _sdf(pr, p):
    if pr["type"] == "capsule":
        a, b = np.array(pr["p0"]), np.array(pr["p1"]); ab = b - a
        t = np.clip(((p - a) @ ab) / (ab @ ab), 0, 1)
        return np.linalg.norm(p - (a + t[..., None] * ab), axis=-1) - pr["r"]
    R = np.array(pr["R"]).reshape(3, 3); r = np.array(pr["radii"])
    q = (p - np.array(pr["c"])) @ R
    k0 = np.linalg.norm(q / r, axis=-1); k1 = np.linalg.norm(q / (r * r), axis=-1)
    return k0 * (k0 - 1) / np.maximum(k1, 1e-9)


def _smin(a, b, k):
    h = np.clip(0.5 + 0.5 * (b - a) / k, 0, 1)
    return b * (1 - h) + a * h - k * h * (1 - h)


class SkinSDF:
    def __init__(self, k=0.004, kj=0.004, kp=0.008, prims=None):
        self.P = prims if prims is not None else json.load(open(PRIMS)); self.k, self.kj, self.kp = k, kj, kp

    def __call__(self, p):
        p = np.atleast_2d(np.asarray(p, float)); groups = {}
        for pr in self.P["prims"]:
            g = groups.get(pr["group"]); s = _sdf(pr, p)
            groups[pr["group"]] = s if g is None else _smin(g, s, self.kp if pr["group"] == "palm" else self.k)
        palm = groups.pop("palm"); D = palm
        for g in groups.values(): D = np.minimum(D, _smin(palm, g, self.kj))
        return D

    def push_inside(self, p, depth):
        """Move a point that is outside (or less than `depth` under) the skin to `depth` under it, along the gradient."""
        p = np.asarray(p, float)
        for _ in range(4):
            dv = self(p)[0]
            if dv <= -depth: break
            e = 2e-4; g = np.array([(self(p + e * np.eye(3)[k])[0] - self(p - e * np.eye(3)[k])[0]) / (2 * e) for k in range(3)])
            p = p - (dv + depth) * g / max(np.linalg.norm(g), 1e-9)
        return p
