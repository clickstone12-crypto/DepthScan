"""Cleaning and correcting TrueDepth depth before it's fused.

Three layers, applied in this order to every frame:

1. Rectifier: undoes the camera's lens distortion with the lookup table iOS
   provides (AVCameraCalibrationData.lensDistortionLookupTable). Without it,
   straight lines bow and flat surfaces come out curved at the edges.
2. DepthBias: a radial depth error that's left over after that (structured-light
   sensors read slightly long or short toward the edges). Learned per phone from
   flat surfaces it sees while you scan, saved to calib.json, then removed.
3. clean(): drops pixels that are known to be bad and scores the rest:
   - a thin border around the image (worst lens and depth quality)
   - "flying pixels": the smeared points along an object's outline, halfway
     between the object and what's behind it
   - surfaces seen at a steep angle (> ~75°), where depth gets noisy and biased
   Every surviving pixel gets a quality from 0 to 1 (straight-on, close, near the
   middle of the image = high), which the fusion uses as its weight.
"""

import json
import math
import os
import threading

import numpy as np


# ---------- calib.json helpers (shared with the gyro calibration) ----------

_calib_lock = threading.Lock()


def load_calib(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def save_calib(path, key, value):
    with _calib_lock:
        data = load_calib(path)
        if value is None:
            data.pop(key, None)
        else:
            data[key] = value
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(data, f, indent=1)
        os.replace(tmp, path)


# ---------- 1. lens distortion ----------

class Rectifier:
    """Builds and caches a pixel remap from Apple's distortion lookup table.

    The table holds the relative radial magnification at evenly spaced radii,
    from the distortion center (0) out to the farthest image corner. For each
    pixel of the *undistorted* output we look up where it sits in the distorted
    input, the same way Apple's sample code (lensDistortionPoint) does, and take
    the nearest input pixel. Nearest, not bilinear: blending depth across an edge
    would invent points that aren't there.
    """

    def __init__(self):
        self.key = None
        self.idx = None

    def remap(self, header, w, h):
        dist = header.get("distortion")
        if not dist:
            # The phone sends the table every few frames; reuse the last one in between.
            if self.key is not None and self.key[:2] == (w, h):
                return self.idx
            return None
        table = np.asarray(dist.get("table") or [], np.float64)
        ref_w, ref_h = dist.get("ref", [w, h])
        cx, cy = dist.get("center", [ref_w / 2, ref_h / 2])
        if table.size < 2 or ref_w <= 0:
            return None
        key = (w, h, round(cx, 2), round(cy, 2), ref_w, ref_h, hash(table.round(7).tobytes()))
        if key == self.key:
            return self.idx
        s = w / ref_w
        cx, cy = cx * s, cy * s
        r_max = math.hypot(max(cx, w - cx), max(cy, h - cy))
        u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
        dx, dy = u - cx, v - cy
        r = np.hypot(dx, dy)
        pos = np.clip(r / r_max * (table.size - 1), 0, table.size - 1)
        i0 = np.minimum(pos.astype(int), table.size - 2)
        frac = pos - i0
        mag = (1 - frac) * table[i0] + frac * table[i0 + 1]
        su = np.rint(cx + dx * (1 + mag)).astype(int)
        sv = np.rint(cy + dy * (1 + mag)).astype(int)
        inside = (su >= 0) & (su < w) & (sv >= 0) & (sv < h)
        flat = np.where(inside, sv.clip(0, h - 1) * w + su.clip(0, w - 1), -1)
        self.key, self.idx = key, flat
        return flat

    @staticmethod
    def apply(img, flat):
        h, w = img.shape[:2]
        src = img.reshape(h * w, -1)
        out = src[np.maximum(flat, 0).reshape(-1)]
        out[(flat < 0).reshape(-1)] = 0
        return out.reshape(img.shape)


# ---------- 2. learned radial depth bias ----------

class DepthBias:
    """Learns how much the sensor misreads depth toward the edges of the image.

    Whenever a frame is mostly one flat surface, fit a plane to just the middle
    of the image (where the sensor is best) and record how far the rest of the
    surface sits from it, relative to its distance, by radius from the center.
    Pooled over many frames at different tilts, what's left is the sensor's own
    radial error, modeled as  error/depth = a·r² + b·r⁴.  It's only switched on if
    it actually makes those flat surfaces flatter.
    """

    NEEDED = 25            # flat frames to collect before deciding
    BINS = np.linspace(0, 1.5, 16)

    def __init__(self, path):
        self.path = path
        self.coef = None
        d = load_calib(path).get("depth_bias")
        if d and "a" in d:
            self.coef = (float(d["a"]), float(d["b"]))
        self.restart()

    def restart(self):
        self.samples = []      # (r, rel_err) arrays per frame
        self.tilts = []
        self.note = None

    @property
    def ready(self):
        return self.coef is not None

    def forget(self):
        self.coef = None
        self.restart()
        save_calib(self.path, "depth_bias", None)

    def correct(self, z, rn):
        """z: depth in meters, rn: normalized radius per pixel."""
        if self.coef is None:
            return z
        a, b = self.coef
        r2 = rn * rn
        return z / (1 + a * r2 + b * r2 * r2)

    def observe(self, P, rn, valid):
        """P: (H,W,3) camera-space points, rn: (H,W) normalized radius, valid: (H,W) bool."""
        if self.coef is not None or len(self.samples) >= 200:
            return False
        pts, rr = P[valid], rn[valid]
        if len(pts) < 4000:
            return False
        rng = np.random.default_rng(len(self.samples) * 7919 + len(pts))
        sub = rng.choice(len(pts), min(len(pts), 8000), replace=False)
        pts, rr = pts[sub], rr[sub]
        # 1. Find the biggest flat surface in view (a desk or wall, usually with the
        #    object sitting on it) with RANSAC, loose enough to survive the bias itself.
        best = None
        for _ in range(80):
            a, b, c = pts[rng.choice(len(pts), 3, replace=False)]
            n = np.cross(b - a, c - a)
            nn = np.linalg.norm(n)
            if nn < 1e-9:
                continue
            n /= nn
            inl = np.abs((pts - a) @ n) < 0.012
            if best is None or inl.sum() > best.sum():
                best = inl
        if best is None or best.mean() < 0.5:
            return False
        # The surface has to reach both the middle and the corners of the image.
        if (best & (rr < 0.5)).sum() < 300 or (best & (rr > 1.0)).sum() < 300:
            return False
        p, r = pts[best], rr[best]
        # 2. Fit the plane and the radial error together, so the bias can't hide in the
        #    plane's tilt or offset: alternate between "plane through the corrected
        #    points" and "error/depth = c0 + a·r² + b·r⁴ against that plane".
        A = np.stack([np.ones_like(r), r * r, r ** 4], 1)
        k = np.zeros(3)
        for it in range(4):
            pc = p / (1.0 + A[:, 1:] @ k[1:])[:, None]
            c = pc.mean(0)
            n = np.linalg.svd(pc - c, full_matrices=False)[2][2]
            d = float(n @ c)
            if d < 0:
                n, d = -n, -d
            rel = (p @ n - d) / d
            if it == 1:                               # drop the edges of the object, then refit
                res = rel - A @ k
                ok = np.abs(res) * d < 0.006
                p, r, A, rel = p[ok], r[ok], A[ok], rel[ok]
                if len(p) < 2000:
                    return False
            k = np.linalg.lstsq(A, rel, rcond=None)[0]
        resid = (rel - A @ k) * d
        if np.percentile(np.abs(resid), 80) > 0.003:  # not flat enough to learn from
            return False
        self.samples.append((r, rel - k[0]))          # the constant part is just the plane's offset
        self.tilts.append(math.degrees(math.acos(min(1.0, abs(n[2])))))
        if len(self.samples) >= self.NEEDED and len(self.samples) % 5 == 0:
            return self._fit()
        return False

    def _fit(self):
        r = np.concatenate([s[0] for s in self.samples])
        e = np.concatenate([s[1] for s in self.samples])
        # Hold back every 4th frame to check the fit honestly.
        test_mask = np.concatenate([np.full(len(s[0]), i % 4 == 3) for i, s in enumerate(self.samples)])
        r2 = r * r
        A = np.stack([r2, r2 * r2], 1)
        coef, *_ = np.linalg.lstsq(A[~test_mask], e[~test_mask], rcond=None)
        # Judge by the *systematic* part: the average error in each ring of the image
        # (random noise averages out, a real lens/sensor bias doesn't).
        rt, et = r[test_mask], e[test_mask]
        ft = et - A[test_mask] @ coef
        ring = np.digitize(rt, self.BINS)
        before, after = [], []
        for k in np.unique(ring):
            m = ring == k
            if m.sum() >= 200:
                before.append(et[m].mean())
                after.append(ft[m].mean())
        before = float(np.sqrt(np.mean(np.square(before)))) if before else 0.0
        after = float(np.sqrt(np.mean(np.square(after)))) if after else 0.0
        spread = max(self.tilts) - min(self.tilts)
        self.last_fit = (before, after, spread)
        if before > 0.001 and after < 0.6 * before and spread > 10:
            self.coef = (float(coef[0]), float(coef[1]))
            save_calib(self.path, "depth_bias", {"a": self.coef[0], "b": self.coef[1],
                                                 "rms_before_pct": round(before * 100, 3),
                                                 "rms_after_pct": round(after * 100, 3),
                                                 "frames": len(self.samples)})
            return True
        if len(self.samples) >= 80:
            # Nothing systematic to fix (or the scans were too similar): stop collecting.
            self.note = "no systematic error found"
            self.samples = self.samples[-40:]
        return False

    def status(self):
        if self.coef is not None:
            return "on"
        if self.note:
            return self.note
        if len(self.samples) < self.NEEDED:
            return f"learning {len(self.samples)}/{self.NEEDED} (point at a flat surface)"
        return f"learning, {len(self.samples)} flat views so far (tilt the phone over a flat surface)"


# ---------- 3. cleaning and quality ----------

def backproject(z, K):
    h, w = z.shape
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    x = (u - K[0, 2]) / K[0, 0] * z
    y = (v - K[1, 2]) / K[1, 1] * z
    return np.stack([x, y, z], -1)


def normalized_radius(w, h, K):
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    return np.hypot((u - K[0, 2]) / (w / 2), (v - K[1, 2]) / (h / 2))


def clean(z, K, border=0.04, max_angle=75.0, z_ref=0.3):
    """z: depth in meters (0 = none). Returns (z_clean, quality, points, cos_view, z_free).

    z_free keeps steep-angle readings (they still show the space in front of them is
    empty) but not flying pixels; it's what free-space carving uses.

    quality = straight-on-ness x closeness x distance from the image edge, in 0..1."""
    h, w = z.shape
    z = z.copy()
    bx, by = int(round(w * border)), int(round(h * border))
    if bx or by:
        z[:by] = 0; z[h - by:] = 0; z[:, :bx] = 0; z[:, w - bx:] = 0

    # Flying pixels: a big depth jump to any neighbor means this pixel straddles an edge.
    pad = np.pad(z, 1, mode="edge")
    jump = np.zeros_like(z)
    for dy, dx in ((0, 1), (2, 1), (1, 0), (1, 2)):
        nb = pad[dy:dy + h, dx:dx + w]
        jump = np.maximum(jump, np.where(nb > 0, np.abs(nb - z), 0))
    z[jump > np.maximum(0.006, 0.025 * z)] = 0
    z_free = z.copy()

    # Viewing angle from the surface normal (cross product of neighboring points).
    P = backproject(z, K)
    dx = np.zeros_like(P); dy = np.zeros_like(P)
    dx[:, 1:-1] = P[:, 2:] - P[:, :-2]
    dy[1:-1] = P[2:] - P[:-2]
    n = np.cross(dx, dy)
    nn = np.linalg.norm(n, axis=-1)
    ok = (z > 0) & (nn > 0)
    ray = P / np.maximum(np.linalg.norm(P, axis=-1, keepdims=True), 1e-9)
    cosv = np.zeros_like(z)
    cosv[ok] = np.abs(np.einsum("ij,ij->i", n[ok], ray[ok])) / nn[ok]
    z[ok & (cosv < math.cos(math.radians(max_angle)))] = 0
    z[~ok] = 0

    rn = normalized_radius(w, h, K)
    q = np.clip(cosv, 0, 1) ** 1.5
    q *= np.clip((z_ref / np.maximum(z, 1e-3)) ** 2, 0.25, 1.5)
    q *= np.clip(1.0 - 0.35 * rn * rn, 0.3, 1.0)
    q[z == 0] = 0
    return z, q.astype(np.float32), P, cosv, z_free
