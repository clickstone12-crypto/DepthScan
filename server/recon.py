"""3D reconstruction for DepthScan.

Fuses depth frames from the phone into a TSDF voxel volume with Open3D.

TrueDepth frames carry no camera pose, so each frame is tracked against the
model built so far (frame-to-model ICP). The phone also sends its gyro
attitude. The first time you scan, GyroCalibrator works out how the gyro's axes
line up with the depth camera's by comparing gyro rotations with ICP rotations,
then saves that to calib.json. After that the gyro:
  - predicts each new pose, so ICP starts close to the answer
  - keeps predicting while tracking is lost, so it can pick back up
  - says which way is down, so scans come out upright
  - drives the "aim back" arrow in the viewer

LiDAR frames carry ARKit's pose (already gravity-aligned), so they're
integrated directly.
"""

import json
import math
import os
import threading
import time
from itertools import permutations, product

import numpy as np
import open3d as o3d
import open3d.core as o3c

o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)

# Defaults per sensor. Distances are meters.
PRESETS = {
    "truedepth": {
        "voxel": 0.002,       # 2 mm voxels (the iPhone 13 TrueDepth is noisier than that anyway)
        "block_res": 8,
        "block_count": 30000,
        "depth_min": 0.10,
        "depth_max": 0.60,    # ignore anything farther than this (background)
        "trunc": 4.0,         # truncation distance, in voxels
        "odo_thr": 0.01,      # max point distance for ICP correspondences
        "min_fitness": 0.6,   # share of overlapping pixels whose depth must agree with the model
        "max_jump": 0.03,     # a correction bigger than this counts as lost
    },
    "lidar": {
        "voxel": 0.01,        # 1 cm voxels
        "block_res": 8,
        "block_count": 50000,
        "depth_min": 0.20,
        "depth_max": 3.0,
        "trunc": 8.0,
        "odo_thr": 0.07,
        "min_fitness": 0.0,
        "max_jump": 1.0,
    },
}

# ARKit camera: x right, y up, looks down -z.  Open3D/OpenCV: x right, y down, looks down +z.
ARKIT_TO_CV = np.diag([1.0, -1.0, -1.0, 1.0])

# Camera-relative "up" choices for when the gyro isn't calibrated yet (TrueDepth, first scan).
MANUAL_UP = {"-y": (0, -1, 0), "+y": (0, 1, 0), "+x": (1, 0, 0), "-x": (-1, 0, 0)}


# ---------- small math helpers ----------

def quat_to_R(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rot_angle(R):
    return math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))


def rotation_between(a, b):
    """Rotation matrix turning unit vector a onto unit vector b."""
    a = np.asarray(a, float) / np.linalg.norm(a)
    b = np.asarray(b, float) / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    if c < -0.999999:  # opposite: turn 180° about any perpendicular axis
        axis = np.cross(a, [1, 0, 0])
        if np.linalg.norm(axis) < 1e-6:
            axis = np.cross(a, [0, 1, 0])
        axis /= np.linalg.norm(axis)
        return 2 * np.outer(axis, axis) - np.eye(3)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx / (1 + c)


def _axis_rotations():
    """The 24 rotations that map coordinate axes onto coordinate axes."""
    out = []
    for perm in permutations(range(3)):
        for signs in product((1, -1), repeat=3):
            M = np.zeros((3, 3))
            for row, (col, s) in enumerate(zip(perm, signs)):
                M[row, col] = s
            if np.linalg.det(M) > 0:
                out.append(M)
    return out


# Every way the gyro could relate to the camera: 24 axis mappings x 2 quaternion conventions.
CANDIDATES = [(C, conv) for C in _axis_rotations() for conv in (0, 1)]


class GyroCalibrator:
    """Finds C (device axes -> camera axes) by matching gyro and ICP rotations."""

    NEEDED = 10              # samples before deciding
    MIN_STEP = math.radians(4)

    def __init__(self, path):
        self.path = path
        self.C = None
        self.conv = 0
        try:
            with open(path) as f:
                d = json.load(f)["truedepth"]
            self.C = np.array(d["C"], float)
            self.conv = int(d["conv"])
        except (OSError, KeyError, ValueError, TypeError):
            pass
        self.restart()

    @property
    def ready(self):
        return self.C is not None

    def restart(self):
        self.err = np.zeros(len(CANDIDATES))
        self.n = 0
        self.anchor = None   # (R_world_cam, A_device) of the last sample
        self.ambiguous = False

    def forget(self):
        self.C = None
        self.restart()
        try:
            os.remove(self.path)
        except OSError:
            pass

    def device_rel(self, A0, A1, conv=None):
        conv = self.conv if conv is None else conv
        return A0.T @ A1 if conv == 0 else A0 @ A1.T

    def camera_rel(self, A0, A1):
        """Camera rotation (in the earlier camera's frame) implied by the gyro."""
        return self.C @ self.device_rel(A0, A1) @ self.C.T

    def add(self, R_wc, A):
        """Feed every successfully tracked TrueDepth frame. Returns True when it just finished."""
        if self.ready:
            return False
        if self.anchor is None:
            self.anchor = (R_wc, A)
            return False
        R0, A0 = self.anchor
        Rc = R0.T @ R_wc
        ang = rot_angle(Rc)
        if ang < self.MIN_STEP:
            return False
        self.anchor = (R_wc, A)
        if ang > math.radians(40):  # too big a step to trust
            return False
        for i, (C, conv) in enumerate(CANDIDATES):
            P = C @ self.device_rel(A0, A, conv) @ C.T
            self.err[i] += rot_angle(Rc.T @ P)
        self.n += 1
        if self.n < self.NEEDED:
            return False
        mean = self.err / self.n
        order = np.argsort(mean)
        best, second = mean[order[0]], mean[order[1]]
        if best < math.radians(4) and second > 2.0 * best:
            self.C, self.conv = CANDIDATES[order[0]]
            try:
                with open(self.path, "w") as f:
                    json.dump({"truedepth": {"C": self.C.tolist(), "conv": int(self.conv),
                                             "error_deg": round(math.degrees(best), 2)}}, f, indent=1)
            except OSError:
                pass
            return True
        # Rotating around just one axis can't tell some mappings apart.
        self.ambiguous = second < 1.5 * best
        if self.n > 40:  # start over rather than average in a bad stretch forever
            self.restart()
        return False

    def status(self):
        if self.ready:
            return "calibrated"
        if self.ambiguous:
            return f"learning {self.n}/{self.NEEDED}: tilt up/down too, not just side to side"
        return f"learning {min(self.n, self.NEEDED)}/{self.NEEDED}"


class Reconstructor:
    def __init__(self, calib_path):
        self.lock = threading.RLock()
        self.overrides = {"truedepth": {}, "lidar": {}}
        self.paused = False
        self.up_choice = "auto"
        # "plane" is depth-only ICP. "hybrid" adds the color image; in theory it helps on
        # flat scenes, but on recorded iPhone scans it tracked far worse, so it's off.
        self.method = os.environ.get("DEPTHSCAN_ICP", "plane")
        self.gyro = GyroCalibrator(calib_path)
        self._clear()

    # ---------- setup ----------

    def _clear(self):
        self.model = None
        self.mode = None
        self.shape = None
        self.frame_id = 0
        self.T = np.eye(4)            # current best guess of the camera pose (camera -> world)
        self.T_good = np.eye(4)       # last pose where tracking worked
        self.A_good = None            # gyro attitude at that pose
        self.ray_pose = None          # pose the raycast frame was rendered from
        self.lidar_t0 = None
        self.pivot_depth = 0.3        # typical distance to what you're scanning
        self.up_sum = np.zeros(3)
        self.ghost = None
        self.lost_run = 0
        self.stats = {"frames": 0, "integrated": 0, "lost": 0, "recovered": 0,
                      "tracking": "waiting", "fitness": 0.0, "fps": 0.0, "ms": 0,
                      "mode": None, "aim": None, "speed": 0, "imgRot": None}
        self._times = []

    def params(self, mode=None):
        mode = mode or self.mode or "truedepth"
        p = dict(PRESETS[mode])
        p.update(self.overrides.get(mode, {}))
        return p

    def reset(self):
        with self.lock:
            self._clear()
            self.paused = False
            if not self.gyro.ready:
                self.gyro.restart()

    def set_settings(self, mode, values):
        """Live settings from the viewer. voxel changes apply on the next reset."""
        allowed = {"voxel", "depth_min", "depth_max", "min_fitness", "max_jump", "odo_thr"}
        with self.lock:
            for k, v in values.items():
                if k in allowed and v is not None:
                    self.overrides.setdefault(mode, {})[k] = float(v)

    def _configure(self, mode, w, h, K):
        p = self.params(mode)
        dev = o3c.Device("CPU:0")
        self.K = np.asarray(K, dtype=np.float64)
        Kt = o3c.Tensor(self.K)
        self.model = o3d.t.pipelines.slam.Model(
            p["voxel"], int(p["block_res"]), int(p["block_count"]), o3c.Tensor(np.eye(4)), dev)
        self.input_frame = o3d.t.pipelines.slam.Frame(h, w, Kt, dev)
        self.raycast_frame = o3d.t.pipelines.slam.Frame(h, w, Kt, dev)
        self.mode = mode
        self.shape = (h, w)
        self.stats["mode"] = mode

    # ---------- per frame ----------

    def process(self, header, depth_u16, rgb):
        """depth_u16: (H, W) uint16, rgb: (H, W, 3) uint8. Returns a stats dict."""
        t_start = time.time()
        with self.lock:
            mode = header.get("mode", "truedepth")
            h, w = depth_u16.shape
            K = [[header["fx"], 0, header["cx"]], [0, header["fy"], header["cy"]], [0, 0, 1]]
            if self.model is None or self.mode != mode or self.shape != (h, w):
                if self.model is not None:
                    self._clear()
                self._configure(mode, w, h, K)

            p = self.params()
            scale = float(header.get("depthScale", 10000))
            imu = header.get("imu") or {}
            A = quat_to_R(imu["q"]) if "q" in imu else None
            g_dev = np.asarray(imu["g"], float) if "g" in imu else None
            self.stats["speed"] = round(math.degrees(float(imu.get("rate", 0.0))))

            # Throw away depth outside the working range before anything else.
            d = depth_u16.copy()
            d[(d < p["depth_min"] * scale) | (d > p["depth_max"] * scale)] = 0
            self.input_depth = d
            self.input_valid = d > 0
            valid = int(np.count_nonzero(self.input_valid))
            self.valid_frac = valid / d.size
            self.stats["frames"] += 1
            if valid < 500:
                self.stats["tracking"] = "nothing in range"
                self._finish(t_start)
                return dict(self.stats)

            self.input_frame.set_data_from_image("depth", o3d.t.geometry.Image(o3c.Tensor(d)))
            self.input_frame.set_data_from_image(
                "color", o3d.t.geometry.Image(o3c.Tensor(np.ascontiguousarray(rgb))))

            if mode == "lidar":
                ok, T = self._lidar_pose(header)
            else:
                ok, T = self._track(p, scale, A)

            if ok:
                if self.stats["tracking"] == "lost":
                    self.stats["recovered"] += 1
                self.lost_run = 0
                self.T = T
                self.T_good = T
                self.A_good = A
                self.pivot_depth = float(np.median(d[d > 0])) / scale
                self.stats["tracking"] = "paused" if self.paused else "ok"
                self.stats["aim"] = None
                if mode == "truedepth" and A is not None and self.gyro.add(T[:3, :3], A):
                    self.stats["calibratedNow"] = True
                if not self.paused or self.stats["integrated"] == 0:
                    self._set_pose(T)
                    self.model.integrate(self.input_frame, scale, p["depth_max"], p["trunc"])
                    self.frame_id += 1
                    self.stats["integrated"] += 1
                # Tracking already rendered the model from T to check the match. Raycasting
                # is the slowest step, so only re-render to pick up the newly added frame
                # every few frames (and for LiDAR, which skips that check).
                if mode == "lidar" or self.ray_pose is None or self.stats["integrated"] % 4 == 1 \
                        or not np.allclose(T, self.ray_pose, atol=1e-6):
                    self._raycast(T, p, scale)
            else:
                self.stats["lost"] += 1
                self.stats["tracking"] = "lost"
                self.stats["aim"] = self._aim(A)
                self.lost_run += 1
                # Lost almost right away (you moved before there was much model to hold on
                # to, or started pointed at the wrong thing): start over from this view
                # rather than making you find a view you barely saw.
                if mode == "truedepth" and self.stats["integrated"] < 30 and self.lost_run >= 8:
                    keep = {k: self.stats[k] for k in ("frames", "lost", "recovered")}
                    self._clear()
                    self._configure(mode, w, h, K)
                    self.stats.update(keep)
                    self.stats["restarted"] = True
                    self._finish(t_start)
                    return dict(self.stats)

            self._update_up(mode, g_dev)
            self.ghost = self._ghost_image(scale)
            self._finish(t_start)
            return dict(self.stats)

    def _set_pose(self, T):
        self.model.update_frame_pose(self.frame_id, o3c.Tensor(T))

    def _raycast(self, T, p, scale):
        if self.stats["integrated"] == 0:   # empty model: nothing to render (Open3D errors out)
            self.ray_pose = None
            self.ray_valid = np.zeros(self.shape, bool)
            return
        self._set_pose(T)
        self.model.synthesize_model_frame(
            self.raycast_frame, scale, p["depth_min"], p["depth_max"], p["trunc"], self.method == "hybrid")
        self.ray_pose = T.copy()
        self.ray_valid = self.raycast_frame.get_data("depth").cpu().numpy()[..., 0] > 0

    def _lidar_pose(self, header):
        pose = header.get("pose")
        if pose is None:
            return False, self.T
        T = np.asarray(pose, dtype=np.float64).reshape(4, 4, order="F") @ ARKIT_TO_CV
        # Keep ARKit's gravity-aligned rotation; just move the origin to where we started.
        if self.lidar_t0 is None:
            self.lidar_t0 = T[:3, 3].copy()
        T[:3, 3] -= self.lidar_t0
        return True, T

    def _guesses(self, A):
        """Candidate poses to start ICP from, best first.

        With the gyro we know how the phone turned since the last good frame,
        but not how far it moved. When scanning an object you mostly orbit it,
        so the first guess swings the camera around the point it was looking
        at; the second keeps the position and only turns; the last is simply
        the last good pose."""
        out = []
        if self.gyro.ready and A is not None and self.A_good is not None:
            R = self.T_good[:3, :3] @ self.gyro.camera_rel(self.A_good, A)
            if rot_angle(self.T_good[:3, :3].T @ R) > math.radians(0.5):
                d = self.pivot_depth
                pivot = self.T_good[:3, 3] + self.T_good[:3, 2] * d
                orbit = np.eye(4)
                orbit[:3, :3] = R
                orbit[:3, 3] = pivot - R[:, 2] * d
                turn = self.T_good.copy()
                turn[:3, :3] = R
                out += [orbit, turn]
        out.append(self.T_good.copy())
        return out

    def _try(self, guess, p, scale):
        """ICP from one starting pose, then check the result. Returns (ok, pose, match)."""
        lost = self.stats["tracking"] == "lost"
        if self.ray_pose is None or not np.allclose(guess, self.ray_pose, atol=1e-6):
            self._raycast(guess, p, scale)
        delta = None
        # Open3D runs ICP coarse-to-fine on an image pyramid. With a small object in a
        # 320x240 frame the coarsest level has too few points and the solve fails
        # ("singular 6x6 system"), so retry with fewer levels before giving up.
        for levels in self._pyramids():
            try:
                # When lost, search wider but demand a better match before trusting it.
                res = self.model.track_frame_to_model(
                    self.input_frame, self.raycast_frame, scale, p["depth_max"],
                    p["odo_thr"] * (3 if lost else 1), self._method(), levels)
                delta = res.transformation.cpu().numpy()
                break
            except Exception:
                continue
        if delta is None:
            # ICP couldn't run at all; if the phone barely moved the guess may still be right.
            match, coverage = self._agreement(guess, p, scale)
            need = p["min_fitness"] + (0.1 if lost else 0.0)
            return match >= need + 0.1 and coverage >= 0.3, guess, match
        jump = float(np.linalg.norm(delta[:3, 3]))
        if jump > p["max_jump"] * (3 if lost else 1) or rot_angle(delta[:3, :3]) > math.radians(25 if lost else 15):
            return False, guess, 0.0
        T = guess @ delta
        match, coverage = self._agreement(T, p, scale)
        need = p["min_fitness"] + (0.1 if lost else 0.0)
        return match >= need and coverage >= 0.3, T, match

    def _method(self):
        M = o3d.t.pipelines.odometry.Method
        return M.Hybrid if self.method == "hybrid" else M.PointToPlane

    def _pyramids(self):
        C = o3d.t.pipelines.odometry.OdometryConvergenceCriteria
        if self.shape[1] >= 640:
            return [[C(10), C(5), C(3)], [C(10), C(5)], [C(15)]]
        return [[C(10), C(5)], [C(15)]]

    def _agreement(self, T, p, scale):
        """Render the model from T and compare with this frame's depth.

        match: share of pixels (where both have a surface) whose depths agree within
               the sensor's noise. coverage: share of this frame the model covers.
        Doing this ourselves instead of trusting Open3D's ICP fitness, which drops
        to ~0.4 on the iPhone 13's noisy TrueDepth even when the alignment is right."""
        self._raycast(T, p, scale)
        ray = self.raycast_frame.get_data("depth").cpu().numpy()[..., 0]
        both = self.ray_valid & self.input_valid
        n_both = int(np.count_nonzero(both))
        n_in = max(int(np.count_nonzero(self.input_valid)), 1)
        if n_both < 200:
            return 0.0, n_both / n_in
        din = self.input_depth[both].astype(np.float32)
        diff = np.abs(din - ray[both]) / scale
        tol = np.maximum(0.006, 0.025 * din / scale)      # ~6 mm, more when farther
        return float(np.count_nonzero(diff < tol)) / n_both, n_both / n_in

    def _track(self, p, scale, A):
        if self.frame_id == 0 and self.stats["integrated"] == 0:
            return True, np.eye(4)
        guesses = self._guesses(A)
        if self.stats["tracking"] != "lost":
            guesses = guesses[:2]          # while tracking, the motion since last frame is small
        best_fit = 0.0
        for guess in guesses:
            ok, T, fitness = self._try(guess, p, scale)
            best_fit = max(best_fit, fitness)
            if ok:
                self.stats["fitness"] = round(fitness, 3)
                return True, T
        self.stats["fitness"] = round(best_fit, 3)
        self.T = guesses[0]
        if not np.allclose(guesses[0], self.ray_pose, atol=1e-6):
            self._raycast(guesses[0], p, scale)   # ghost shows the model from the best guess
        return False, guesses[0]

    def _aim(self, A):
        """While lost: which way to point the phone to get back to the last good view."""
        if not (self.gyro.ready and A is not None and self.A_good is not None):
            return None
        R = self.gyro.camera_rel(self.A_good, A)   # now, relative to the last good camera
        f = R[:, 2]                                 # where the camera looks now, in old image axes
        deg = math.degrees(math.acos(max(-1.0, min(1.0, f[2]))))
        v = np.array([-f[0], -f[1]])
        n = float(np.linalg.norm(v))
        if n < 1e-6:
            return {"dx": 0.0, "dy": 0.0, "deg": round(deg)}
        v /= n
        return {"dx": round(float(v[0]), 3), "dy": round(float(v[1]), 3), "deg": round(deg)}

    # ---------- which way is up ----------

    def _gravity_cam(self, g_dev):
        """Gravity direction in the current camera's axes, if we can know it."""
        if self.mode == "lidar":
            return self.T[:3, :3].T @ np.array([0.0, -1.0, 0.0])
        if self.gyro.ready and g_dev is not None and np.linalg.norm(g_dev) > 0.1:
            return self.gyro.C @ (g_dev / np.linalg.norm(g_dev))
        return None

    def _update_up(self, mode, g_dev):
        g_cam = self._gravity_cam(g_dev)
        if g_cam is None:
            self.stats["imgRot"] = None
            return
        # Rotate the 2D preview so gravity points down the screen (snapped to 90°).
        ang = math.degrees(math.atan2(g_cam[1], g_cam[0]))
        self.stats["imgRot"] = int(round((90 - ang) / 90.0)) % 4 * 90
        if mode == "truedepth" and self.stats["tracking"] in ("ok", "paused"):
            self.up_sum += -(self.T[:3, :3] @ g_cam)

    def up_vector(self):
        """World 'up' for display and export."""
        if self.mode == "lidar":
            return np.array([0.0, 1.0, 0.0])
        if self.up_choice in MANUAL_UP:
            return np.array(MANUAL_UP[self.up_choice], float)
        if np.linalg.norm(self.up_sum) > 1e-6:
            return self.up_sum / np.linalg.norm(self.up_sum)
        return np.array(MANUAL_UP["-y"], float)

    # ---------- images ----------

    def _ghost_image(self, scale):
        """Shaded render of the model from the raycast pose, cyan on black."""
        if self.ray_pose is None or self.stats["integrated"] == 0:
            return None
        try:
            z = self.raycast_frame.get_data("depth").cpu().numpy()[..., 0] / scale
        except Exception:
            return None
        valid = z > 0
        if not valid.any():
            return np.zeros(z.shape + (3,), np.uint8)
        fx, fy = self.K[0, 0], self.K[1, 1]
        with np.errstate(invalid="ignore", divide="ignore"):
            zz = np.where(valid, z, np.nan)
            dzdx = np.gradient(zz, axis=1) * fx / zz
            dzdy = np.gradient(zz, axis=0) * fy / zz
            n = np.stack([-dzdx, -dzdy, -np.ones_like(zz)], -1)
            n /= np.linalg.norm(n, axis=-1, keepdims=True)
        light = np.array([-0.3, -0.4, -0.87])   # from roughly behind the camera
        shade = np.clip(np.nan_to_num(n @ light), 0, 1) * 0.8 + 0.2
        shade[~valid] = 0
        return (shade[..., None] * np.array([90, 230, 255])).astype(np.uint8)

    def _finish(self, t_start):
        now = time.time()
        self._times = [t for t in self._times if now - t < 2.0] + [now]
        self.stats["fps"] = round(len(self._times) / 2.0, 1)
        self.stats["ms"] = int((now - t_start) * 1000)
        self.stats["calib"] = self.gyro.status() if self.mode == "truedepth" else "ARKit"

    # ---------- output ----------

    def poses(self):
        with self.lock:
            return self.T.copy(), self.T_good.copy()

    def points(self, max_points=80000):
        """Current surface as (N,3) float32 positions in meters and (N,3) uint8 colors."""
        with self.lock:
            if self.model is None or self.stats["integrated"] == 0:
                return None
            try:
                pcd = self.model.extract_pointcloud(3.0 if self.stats["integrated"] > 3 else 1.0)
            except Exception:
                return None
            if "positions" not in pcd.point or pcd.point.positions.shape[0] == 0:
                return None
            pos = pcd.point.positions.numpy().astype(np.float32)
            if "colors" in pcd.point:
                col = np.clip(pcd.point.colors.numpy() * 255, 0, 255).astype(np.uint8)
            else:
                col = np.full_like(pos, 200, dtype=np.uint8)
        if len(pos) > max_points:
            idx = np.random.default_rng(0).choice(len(pos), max_points, replace=False)
            pos, col = pos[idx], col[idx]
        return pos, col

    def export(self, path, keep_biggest=True):
        """Write the mesh to path (.stl, .obj or .ply). Millimeters, Z up, bottom at Z = 0."""
        with self.lock:
            if self.model is None or self.stats["integrated"] == 0:
                raise RuntimeError("Nothing scanned yet")
            mesh = self.model.extract_trianglemesh(3.0).to_legacy()
            up = self.up_vector()
        if len(mesh.triangles) == 0:
            raise RuntimeError("Mesh is empty, scan a bit more")

        if keep_biggest:
            clusters, counts, _ = mesh.cluster_connected_triangles()
            clusters = np.asarray(clusters)
            counts = np.asarray(counts)
            mesh.remove_triangles_by_mask(clusters != int(counts.argmax()))
            mesh.remove_unreferenced_vertices()

        mesh.rotate(rotation_between(up, [0, 0, 1]), center=(0, 0, 0))
        mesh.scale(1000.0, center=(0, 0, 0))   # STL has no units; Fusion assumes mm
        bb = mesh.get_axis_aligned_bounding_box()
        c, lo = bb.get_center(), bb.get_min_bound()
        mesh.translate((-c[0], -c[1], -lo[2]))
        mesh.compute_vertex_normals()
        mesh.compute_triangle_normals()
        if path.lower().endswith(".stl"):
            mesh.vertex_colors = o3d.utility.Vector3dVector()
        if not o3d.io.write_triangle_mesh(path, mesh):
            raise RuntimeError("Open3D couldn't write " + path)
        bb = mesh.get_axis_aligned_bounding_box().get_extent()
        return {"triangles": len(mesh.triangles), "size_mm": [round(float(x), 1) for x in bb]}
