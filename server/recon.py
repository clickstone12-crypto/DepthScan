"""3D reconstruction for DepthScan.

Fuses depth frames from the phone into a TSDF voxel volume with Open3D.

TrueDepth frames carry no camera pose, so each frame is tracked against the
model built so far (frame-to-model ICP). Two volumes are kept:
  - the object volume: fine (2 mm), only within the scan range; this is what you export
  - the room volume: coarse (1 cm), out to ~1.2 m, including the desk and whatever is
    behind the object. Tracking runs against this one, so there is far more
    still geometry to lock onto, then the pose is refined against the object volume.
When tracking is lost it tries, in order: the gyro's prediction, the last good pose,
keyframes (poses saved as you scanned) that face the same way the gyro says the
phone faces, and every few frames a global search (FPFH features + RANSAC) of the
whole room model. So you can pick tracking back up from any spot you already scanned.

The phone also sends its gyro attitude. The first time you scan, GyroCalibrator works out how the gyro's axes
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

from corrections import DepthBias, Rectifier, clean, load_calib, normalized_radius, save_calib

o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)

# Defaults per sensor. Distances are meters.
PRESETS = {
    "truedepth": {
        "voxel": 0.002,       # 2 mm voxels (the iPhone 13 TrueDepth is noisier than that anyway)
        "block_res": 8,
        "block_count": 20000,
        "depth_min": 0.10,
        "depth_max": 0.60,    # ignore anything farther than this (background)
        "trunc": 4.0,         # truncation distance, in voxels
        "odo_thr": 0.01,      # max point distance for ICP correspondences
        "min_fitness": 0.6,   # share of overlapping pixels whose depth must agree with the model
        "max_jump": 0.03,     # a correction bigger than this counts as lost
        "object_moves": 0.0,  # 1 = the object turns (turntable, your own head) and the phone stays put
        "background": 1.0,    # 1 = also track against the room behind/around the object
        "track_max": 1.2,     # how far the room volume reaches
        "room_voxel": 0.01,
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
        "object_moves": 0.0,
        "background": 0.0,    # ARKit tracks LiDAR scans itself
        "track_max": 3.0,
        "room_voxel": 0.02,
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


def so3_log(R):
    """Rotation matrix -> rotation vector (axis * angle)."""
    ang = rot_angle(R)
    if ang < 1e-9:
        return np.zeros(3)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if math.pi - ang < 1e-4:   # near 180°: fall back to the diagonal
        axis = np.sqrt(np.clip((np.diag(R) + 1) / 2, 0, 1))
        return axis * ang
    return w / (2 * math.sin(ang)) * ang


def so3_exp(v):
    ang = float(np.linalg.norm(v))
    if ang < 1e-12:
        return np.eye(3)
    k = v / ang
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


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
            d = load_calib(path)["truedepth"]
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
            save_calib(self.path, "truedepth", None)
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
                save_calib(self.path, "truedepth", {"C": self.C.tolist(), "conv": int(self.conv),
                                                    "error_deg": round(math.degrees(best), 2)})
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


WSCALE = 32.0      # weighted volumes store weight x 32 in Open3D's UInt16 weight field
WMAX = 25.0        # cap on accumulated weight, so later (better) views can still change things


class Volume:
    """One TSDF volume plus the Open3D frames used to feed and render it."""

    def __init__(self, voxel, block_res, block_count, K, w, h, trunc):
        dev = o3c.Device("CPU:0")
        Kt = o3c.Tensor(np.asarray(K, dtype=np.float64))
        self.voxel = voxel
        self.block_res = int(block_res)
        self.trunc = trunc
        self.model = o3d.t.pipelines.slam.Model(voxel, int(block_res), int(block_count),
                                                o3c.Tensor(np.eye(4)), dev)
        self.input = o3d.t.pipelines.slam.Frame(h, w, Kt, dev)
        self.ray = o3d.t.pipelines.slam.Frame(h, w, Kt, dev)
        self.shape = (h, w)
        self.integrated = 0
        self.ray_pose = None
        self.ray_valid = np.zeros(self.shape, bool)
        self.depth = np.zeros(self.shape, np.uint16)
        self.valid = np.zeros(self.shape, bool)
        self.n_valid = 0
        self.cloud = None            # cached point cloud + features for global relocalization
        self.cloud_at = -1
        self.K = np.asarray(K, dtype=np.float64)
        self.Kt = Kt
        self.weighted = False        # True once integrate_weighted has been used
        self.blocks = None           # blocks touched by the last weighted integration
        self._blank_color = None

    def set_input(self, d, rgb):
        self.rgb = rgb
        self.depth = d
        self.valid = d > 0
        self.n_valid = int(np.count_nonzero(self.valid))
        self.input.set_data_from_image("depth", o3d.t.geometry.Image(o3c.Tensor(d)))
        self.input.set_data_from_image("color", o3d.t.geometry.Image(o3c.Tensor(rgb)))

    def integrate(self, T, scale, dmax):
        self.model.update_frame_pose(self.integrated, o3c.Tensor(T))
        self.model.integrate(self.input, scale, dmax, self.trunc)
        self.integrated += 1

    def integrate_weighted(self, T, scale, dmax, quality, free_depth=None):
        """TSDF fusion where each pixel counts by its quality instead of 1.

        - Straight-on, close, central readings outweigh grazing, far, edge ones, so a
          second, better pass over the same spot sharpens it.
        - Weight is capped (WMAX), so the model never stops listening to new views.
        - Where a confident new view says the surface isn't where the model has it
          (it moved, or the first pass was wrong), the old evidence is cut back hard,
          so the new view overwrites it within a frame or two.
        free_depth: the frame's full-range depth. Where it shows the camera looking
        straight past a spot (to something beyond the scan range), that spot is free
        space, even though nothing in range was measured there.
        Written straight into Open3D's voxel arrays; same layout its own integrate uses.
        """
        free = self.depth if free_depth is None else free_depth
        self.weighted = True
        self.last_T = T.copy()
        vbg = self.model.voxel_grid
        img = o3d.t.geometry.Image(o3c.Tensor(self.depth))
        ext = o3c.Tensor(np.linalg.inv(T))
        blocks = vbg.compute_unique_block_coordinates(img, self.Kt, ext, scale, dmax, self.trunc)
        hm = vbg.hashmap()
        carve = self._free_space_blocks(hm, T, scale, free)
        hm.activate(blocks)
        self.blocks = blocks
        if carve is not None and len(carve):
            # Also revisit blocks the camera now sees straight through: whatever the model
            # had there is gone (or was wrong), and this is what lets a new pass erase it.
            blocks = o3c.Tensor(np.unique(np.concatenate([blocks.numpy(), carve]), axis=0))
        buf, _ = hm.find(blocks)
        coords, flat = vbg.voxel_coordinates_and_flattened_indices(buf)
        X = coords.numpy()
        idx = flat.numpy().reshape(-1)
        R32 = T[:3, :3].astype(np.float32)
        Xc = (X - T[:3, 3].astype(np.float32)) @ R32          # world -> camera
        z = Xc[:, 2]
        h, w = self.shape
        fx, fy, cx, cy = (np.float32(self.K[0, 0]), np.float32(self.K[1, 1]),
                          np.float32(self.K[0, 2]), np.float32(self.K[1, 2]))
        with np.errstate(divide="ignore", invalid="ignore"):
            # floor, not round: matches Open3D's own integrate and raycast
            u = np.floor(Xc[:, 0] / z * fx + cx)
            v = np.floor(Xc[:, 1] / z * fy + cy)
        ok = (z > 1e-4) & (u >= 0) & (u < w) & (v >= 0) & (v < h)
        pix = (v[ok] * w + u[ok]).astype(np.int64)
        z, idx = z[ok], idx[ok]
        dm = self.depth.reshape(-1)[pix].astype(np.float32) / scale
        df = free.reshape(-1)[pix].astype(np.float32) / scale
        trunc_m = np.float32(self.trunc * self.voxel)
        sdf = dm - z

        tsdf = vbg.attribute("tsdf").numpy().reshape(-1)
        wgt = vbg.attribute("weight").numpy().reshape(-1)
        col = vbg.attribute("color").numpy().reshape(-1, 3)
        w_now = wgt[idx]
        # Measured here: anything from just behind the surface outward. Free space far in
        # front only matters where the model already has something to correct.
        measured = (dm > 0) & (sdf >= -trunc_m) & ((sdf <= trunc_m) | (w_now > 0))
        # No usable in-range reading, but the ray clearly went past this voxel (to something
        # beyond the scan range, or a reading the cleaner kept for free space only).
        through = (dm == 0) & (df > 0) & (w_now > 0) & (z < np.minimum(df, dmax) - trunc_m - 2 * self.voxel)
        use = measured | through
        if not use.any():
            self.integrated += 1
            return
        sel = idx[use]
        pix_u = pix[use]
        through = through[use]
        q = quality.reshape(-1)[pix_u]
        q = np.where(through, np.float32(0.5), q)
        keep = q > 0
        sel, pix_u, through, q = sel[keep], pix_u[keep], through[keep], q[keep]
        t_new = np.where(through, np.float32(1.0), np.clip(sdf[use][keep] / trunc_m, -1.0, 1.0)).astype(np.float32)

        w_old = wgt[sel].astype(np.float32) / WSCALE
        t_old = tsdf[sel]
        # One side says "empty space here" and the other says "surface here": not noise,
        # something moved or was removed, so the old reading gives way fast. Two readings
        # that both put a surface nearby just average (that's noise or a tiny pose error,
        # and averaging is what makes a second pass sharper).
        conflict = ((w_old >= 1.0) & (np.abs(t_new - t_old) > 0.8) & (q > 0.35)
                    & ((t_new >= 0.99) | (t_old >= 0.99)))
        w_old[conflict] *= 0.35
        w_sum = w_old + q
        tsdf[sel] = (t_old * w_old + t_new * q) / w_sum
        near = np.abs(t_new) < 1.0                     # colour only matters near the surface
        if near.any():
            sn = sel[near]
            rgb = self.rgb.reshape(-1, 3)[pix_u[near]].astype(np.float32)
            wo, ws = w_old[near][:, None], w_sum[near][:, None]
            col[sn] = np.clip(np.rint((col[sn].astype(np.float32) * wo + rgb * q[near][:, None]) / ws), 0, 255)
        wgt[sel] = np.clip(np.rint(np.minimum(w_sum, WMAX) * WSCALE), 1, 65535)
        self.integrated += 1
        self.conflicts = int(conflict.sum())

    def _free_space_blocks(self, hm, T, scale, free):
        """Existing blocks that lie clearly in front of what this frame sees."""
        if self.integrated == 0:
            return None
        act = hm.active_buf_indices().to(o3c.int64)
        if act.shape[0] == 0:
            return None
        keys = hm.key_tensor()[act].numpy()
        size = self.block_res * self.voxel
        centers = (keys.astype(np.float64) + 0.5) * size
        Xc = (centers - T[:3, 3]) @ T[:3, :3]
        z = Xc[:, 2]
        h, w = self.shape
        with np.errstate(divide="ignore", invalid="ignore"):
            u = np.floor(Xc[:, 0] / z * self.K[0, 0] + self.K[0, 2])
            v = np.floor(Xc[:, 1] / z * self.K[1, 1] + self.K[1, 2])
        ok = (z > 0.05) & (u >= 0) & (u < w) & (v >= 0) & (v < h)
        if not ok.any():
            return None
        dm = np.zeros(len(z), np.float32)
        dm[ok] = free[v[ok].astype(int), u[ok].astype(int)] / scale
        margin = self.trunc * self.voxel + size * 0.9
        front = ok & (dm > 0) & (z < dm - margin)
        return keys[front].astype(np.int32)

    def weight_threshold(self, observations):
        """Open3D extraction threshold for 'seen about this many times'."""
        return observations * (WSCALE * 0.6 if self.weighted else 1.0)

    def raycast(self, T, scale, dmin, dmax):
        if self.integrated == 0:   # empty model: nothing to render (Open3D errors out)
            self.ray_pose = None
            self.ray_valid = np.zeros(self.shape, bool)
            return
        if self.weighted:
            # Model.synthesize_model_frame only knows blocks from Model.integrate, so render
            # straight from the voxel grid. Near the last view, its blocks are enough;
            # anywhere else (relocalizing), use every block in the model.
            vbg = self.model.voxel_grid
            near = self.ray_pose is not None and np.linalg.norm(T[:3, 3] - self.last_T[:3, 3]) < 0.05 \
                and rot_angle(self.last_T[:3, :3].T @ T[:3, :3]) < math.radians(12)
            if near and self.blocks is not None:
                blocks = self.blocks
            else:
                hm = vbg.hashmap()
                blocks = hm.key_tensor()[hm.active_buf_indices().to(o3c.int64)]
            h, w = self.shape
            res = vbg.ray_cast(blocks, self.Kt, o3c.Tensor(np.linalg.inv(T)), w, h, ["depth"],
                               scale, dmin, dmax, self.weight_threshold(0.3), self.trunc, 8)
            self.ray.set_data_from_image("depth", o3d.t.geometry.Image(res["depth"]))
            if self._blank_color is None:
                # Open3D's tracking reads the model frame's color even for depth-only ICP.
                self._blank_color = o3d.t.geometry.Image(o3c.Tensor(np.zeros((h, w, 3), np.float32)))
                self.ray.set_data_from_image("color", self._blank_color)
        else:
            self.model.update_frame_pose(self.integrated, o3c.Tensor(T))
            self.model.synthesize_model_frame(self.ray, scale, dmin, dmax, self.trunc, False)
        self.ray_pose = T.copy()
        self.ray_valid = self.ray_depth() > 0

    def ray_depth(self):
        return self.ray.get_data("depth").cpu().numpy()[..., 0]

    def icp(self, scale, dmax, thr):
        """Frame-to-model ICP against the current raycast. Returns delta or None.

        Open3D runs it coarse-to-fine on an image pyramid. With little in view the
        coarsest level can have too few points ("singular 6x6 system"), so retry
        with fewer levels before giving up."""
        C = o3d.t.pipelines.odometry.OdometryConvergenceCriteria
        levels = ([[C(10), C(5), C(3)], [C(10), C(5)], [C(15)]] if self.shape[1] >= 640
                  else [[C(10), C(5)], [C(15)]])
        for crit in levels:
            try:
                res = self.model.track_frame_to_model(
                    self.input, self.ray, scale, dmax, thr,
                    o3d.t.pipelines.odometry.Method.PointToPlane, crit)
                return res.transformation.cpu().numpy()
            except Exception:
                continue
        return None

    def agreement(self, T, scale, dmin, dmax, tol_min):
        """Render the model from T and compare with this frame's depth.

        match: share of pixels (where both have a surface) whose depths agree within
               the sensor's noise. coverage: share of this frame the model covers.
        We do this ourselves instead of trusting Open3D's ICP fitness, which sits
        around 0.4 on the iPhone 13's noisy TrueDepth even when aligned."""
        self.raycast(T, scale, dmin, dmax)
        both = self.ray_valid & self.valid
        n_both = int(np.count_nonzero(both))
        if n_both < 200:
            return 0.0, n_both / max(self.n_valid, 1)
        din = self.depth[both].astype(np.float32) / scale
        diff = np.abs(din - self.ray_depth()[both] / scale)
        tol = np.maximum(tol_min, 0.025 * din)
        return float(np.count_nonzero(diff < tol)) / n_both, n_both / max(self.n_valid, 1)


class Reconstructor:
    def __init__(self, calib_path):
        self.lock = threading.RLock()
        self.overrides = {"truedepth": {}, "lidar": {}}
        self.paused = False
        self.up_choice = "auto"
        self.gyro = GyroCalibrator(calib_path)
        self.bias = DepthBias(calib_path)
        self.rectifier = Rectifier()
        self.closed = None            # last smoothed, closed mesh (world coordinates)
        self._clear()

    # ---------- setup ----------

    def _clear(self):
        self.fine = None              # object volume for tracking: every raw reading, standard fusion
        self.keep = None              # object volume that gets exported: cleaned, quality-weighted
        self.room = None              # coarse volume for tracking (may be the same object)
        self.mode = None
        self.shape = None
        self.T = np.eye(4)            # current best guess of the camera pose (camera -> world)
        self.T_good = np.eye(4)       # last pose where tracking worked
        self.A_good = None            # gyro attitude at that pose
        self.q_good = None            # the same, as the phone's own quaternion (for its return-buzz)
        self.keyframes = []           # [(T, A)] spread over the scan, for relocalizing
        self.lidar_t0 = None
        self.t_good = None
        self.anchor = None            # (R_world_cam, A) at the start: ties ICP rotation to the gyro
        self.g_world = None           # gravity direction in the scan's frame, from the start
        self.g_now = None
        self.A_now = None
        self.gyro_disagree = 0
        self.object_moves = False
        self.t_now = 0.0
        self.R_gyro = None
        self.pivot_depth = 0.3        # typical distance to what you're scanning
        self.focus_sum = np.zeros(3)  # where the camera's been aimed (sum of points), for the closed mesh
        self.focus_n = 0
        self.up_sum = np.zeros(3)
        self.ghost = None
        self.lost_run = 0
        self.kf_cursor = 0
        self.stats = {"frames": 0, "integrated": 0, "lost": 0, "recovered": 0,
                      "tracking": "waiting", "fitness": 0.0, "fps": 0.0, "ms": 0,
                      "mode": None, "aim": None, "speed": 0, "imgRot": None,
                      "keyframes": 0, "how": None}
        self._times = []

    def params(self, mode=None):
        mode = mode or self.mode or "truedepth"
        p = dict(PRESETS[mode])
        p.update(self.overrides.get(mode, {}))
        return p

    def phone_range(self, mode):
        """Depth range the phone should send: the object range, or out to the room's reach."""
        p = self.params(mode)
        hi = max(p["depth_max"], p["track_max"]) if p["background"] else p["depth_max"]
        return [p["depth_min"], hi]

    def reset(self):
        with self.lock:
            self._clear()
            self.closed = None
            self.paused = False
            if not self.gyro.ready:
                self.gyro.restart()

    def set_settings(self, mode, values):
        """Live settings from the viewer. voxel and background changes apply on the next reset."""
        allowed = {"voxel", "depth_min", "depth_max", "min_fitness", "max_jump", "odo_thr",
                   "background", "track_max", "object_moves"}
        with self.lock:
            for k, v in values.items():
                if k in allowed and v is not None:
                    self.overrides.setdefault(mode, {})[k] = float(v)

    def _configure(self, mode, w, h, K):
        p = self.params(mode)
        self.K = np.asarray(K, dtype=np.float64)
        self.fine = Volume(p["voxel"], p["block_res"], p["block_count"], K, w, h, p["trunc"])
        self.keep = Volume(p["voxel"], p["block_res"], p["block_count"], K, w, h, p["trunc"])
        self.object_moves = bool(p["object_moves"])
        if p["background"] and not self.object_moves:
            self.room = Volume(p["room_voxel"], 8, 12000, K, w, h, 4.0)
        else:
            self.room = self.fine
        self.mode = mode
        self.shape = (h, w)
        self.stats["mode"] = mode

    @property
    def separate_room(self):
        return self.room is not self.fine

    def _room_range(self, p):
        return p["depth_min"], (max(p["depth_max"], p["track_max"]) if self.separate_room else p["depth_max"])

    def _room_tol(self):
        return 0.015 if self.separate_room else 0.006

    # ---------- per frame ----------

    def process(self, header, depth_u16, rgb):
        """depth_u16: (H, W) uint16, rgb: (H, W, 3) uint8. Returns a stats dict."""
        t_start = time.time()
        with self.lock:
            mode = header.get("mode", "truedepth")
            h, w = depth_u16.shape
            K = [[header["fx"], 0, header["cx"]], [0, header["fy"], header["cy"]], [0, 0, 1]]
            if self.fine is None or self.mode != mode or self.shape != (h, w):
                if self.fine is not None:
                    self._clear()
                self._configure(mode, w, h, K)

            p = self.params()
            scale = float(header.get("depthScale", 10000))
            imu = header.get("imu") or {}
            A = quat_to_R(imu["q"]) if "q" in imu else None
            g_dev = np.asarray(imu["g"], float) if "g" in imu else None
            self.stats["speed"] = round(math.degrees(float(imu.get("rate", 0.0))))
            self.stats["frames"] += 1
            self.stats["how"] = None
            depth_u16, depth_fuse, rgb, quality = self._correct(mode, header, depth_u16, rgb, scale)
            self.t_now = float(header.get("t", 0.0))
            self.A_now = A
            self.g_now = g_dev
            self.rate_now = float(imu.get("rate", 0.0))
            self.R_gyro = self._gyro_rotation(A)

            # Object depth: just the scan range. Room depth: out to the room volume's reach.
            rgb = np.ascontiguousarray(rgb)
            d_obj = depth_u16.copy()
            d_obj[(d_obj < p["depth_min"] * scale) | (d_obj > p["depth_max"] * scale)] = 0
            lo, hi = self._room_range(p)
            if self.separate_room:
                d_room = depth_u16.copy()
                d_room[(d_room < lo * scale) | (d_room > hi * scale)] = 0
            else:
                d_room = d_obj
            n_room = int(np.count_nonzero(d_room))
            n_obj = int(np.count_nonzero(d_obj))
            self.valid_frac = n_obj / d_obj.size
            if n_room < 500:
                self.stats["tracking"] = "nothing in range"
                self._finish(t_start)
                return dict(self.stats)
            self.fine.set_input(d_obj, rgb)
            if self.separate_room:
                self.room.set_input(d_room, rgb)

            if mode == "lidar":
                ok, T = self._lidar_pose(header)
            else:
                ok, T = self._track(p, scale, A, depth_u16)

            if ok:
                if self.stats["tracking"] == "lost":
                    self.stats["recovered"] += 1
                self.lost_run = 0
                if mode == "truedepth" and self.separate_room:
                    T = self._refine(T, p, scale, n_obj)
                if mode == "truedepth":
                    if self.anchor is None and A is not None and self.use_gyro:
                        self.anchor = (T[:3, :3].copy(), A)
                        g0 = self._gravity_cam(self.g_now)
                        self.g_world = None if g0 is None else T[:3, :3] @ g0
                    T = self._pull_to_gyro(T)
                    self.gyro_disagree = max(0, self.gyro_disagree - 1)
                self.T = T
                self.T_good = T
                self.A_good = A
                self.q_good = imu.get("q")
                self.t_good = self.t_now
                if n_obj:
                    self.pivot_depth = float(np.median(d_obj[d_obj > 0])) / scale
                self.stats["tracking"] = "paused" if self.paused else "ok"
                self.stats["aim"] = None
                if mode == "truedepth" and not self.object_moves and A is not None \
                        and self.gyro.add(T[:3, :3], A):
                    self.stats["calibratedNow"] = True
                first = self.room.integrated == 0
                if not self.paused or first:
                    if n_obj >= 500 or not self.separate_room:
                        # Two copies of the object: tracking locks on best to every raw
                        # reading (steep and edge pixels included), while the one you see
                        # and export gets only clean, quality-weighted readings.
                        self.fine.integrate(T, scale, p["depth_max"])
                        df = depth_fuse.copy()
                        df[(df < p["depth_min"] * scale) | (df > p["depth_max"] * scale)] = 0
                        self.keep.set_input(df, rgb)
                        q = np.where(df > 0, quality, 0).astype(np.float32)
                        self.keep.integrate_weighted(T, scale, p["depth_max"], q, self.free_depth)
                        self.focus_sum += T[:3, :3] @ np.array([0.0, 0.0, self.pivot_depth]) + T[:3, 3]
                        self.focus_n += 1
                    if self.separate_room:
                        self.room.integrate(T, scale, hi)
                    self.stats["integrated"] += 1
                    self._keyframe(T, A)
                # Tracking already rendered the room from T to check the match. Raycasting
                # is the slowest step, so only re-render to pick up the newly added frame
                # every few frames (and always for LiDAR, which skips that check).
                if (mode == "lidar" or self.room.ray_pose is None or self.stats["integrated"] % 4 == 1
                        or not np.allclose(T, self.room.ray_pose, atol=1e-6)):
                    self.room.raycast(T, scale, lo, hi)
            else:
                self.stats["lost"] += 1
                self.stats["tracking"] = "lost"
                if self.gyro_disagree >= 6 and not self.stats.get("hinted"):
                    self.stats["hinted"] = True
                    self.stats["hint"] = ("The view is turning but the phone isn't. If you're turning the object "
                                          "or your own head, set \"What's moving\" to \"The object\" and clear the scan.")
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

            self.stats["keyframes"] = len(self.keyframes)
            self._update_up(mode, g_dev)
            self.ghost = self._ghost_image(scale)
            self._finish(t_start)
            return dict(self.stats)

    def _correct(self, mode, header, depth_u16, rgb, scale):
        """Lens rectification, cleaning, learned depth bias. Returns (depth, rgb, quality)."""
        h, w = depth_u16.shape
        if mode == "truedepth":
            flat = self.rectifier.remap(header, w, h)
            if flat is not None:
                depth_u16 = Rectifier.apply(depth_u16, flat)
                rgb = Rectifier.apply(np.ascontiguousarray(rgb), flat)
            self.stats["lens"] = "corrected" if flat is not None else "no table from phone (update the app)"
        z = depth_u16.astype(np.float32) / scale
        rn = normalized_radius(w, h, self.K)
        if mode == "truedepth":
            zf, quality, P, _, zfree = clean(z, self.K, border=0.04, max_angle=75, z_ref=0.3)
            if self.stats["frames"] % 3 == 0:
                if self.bias.observe(P, rn, (zf > 0) & (zf < 1.0)):
                    self.stats["biasLearned"] = True
            z = self.bias.correct(z, rn)
            zf = self.bias.correct(zf, rn)
            zfree = self.bias.correct(zfree, rn)
            self.stats["bias"] = self.bias.status()
        else:
            zf, quality, _, _, zfree = clean(z, self.K, border=0.0, max_angle=80, z_ref=1.0)
        to_u16 = lambda a: np.clip(np.rint(a * scale), 0, 65535).astype(np.uint16)
        # Tracking keeps every reading (more geometry to lock onto); fusion gets the cleaned one.
        self.free_depth = to_u16(zfree)
        return to_u16(z), to_u16(zf), rgb, quality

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

    # ---------- tracking ----------

    @property
    def use_gyro(self):
        # When the object turns instead of the phone, the gyro says nothing about the
        # camera's pose relative to the object, so leave it out of tracking.
        return self.gyro.ready and not self.object_moves

    def _gyro_rotation(self, A):
        """Camera rotation now (world frame) according to the gyro, or None."""
        if self.use_gyro and A is not None and self.A_good is not None:
            return self.T_good[:3, :3] @ self.gyro.camera_rel(self.A_good, A)
        return None

    def _guesses(self, A):
        """Poses to start ICP from while tracking, best first.

        With the gyro we know how the phone turned since the last good frame, but
        not how far it moved. When scanning an object you mostly orbit it, so the
        first guess swings the camera around the point it was looking at; the
        second keeps the position and only turns; the last is the last good pose."""
        out = []
        R = self._gyro_rotation(A)
        if R is not None and rot_angle(self.T_good[:3, :3].T @ R) > math.radians(0.5):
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

    def _gyro_absolute(self):
        """Camera rotation according to the gyro since the start of the scan."""
        if not self.use_gyro or self.anchor is None or self.A_now is None:
            return None
        R0, A0 = self.anchor
        return R0 @ self.gyro.camera_rel(A0, self.A_now)

    def _pull_to_gyro(self, T):
        """Keep ICP's tiny per-frame rotation errors from piling up.

        Tilt (which way is down) comes from the accelerometer and doesn't drift, so the
        tracked camera's idea of gravity is pulled firmly (25 % a frame) onto the
        measured one: this is what stops flat surfaces from slowly bending. Heading
        comes from the gyro alone and drifts a little over minutes, so the overall
        rotation is only nudged toward it (5 % a frame)."""
        R_abs = self._gyro_absolute()
        if R_abs is None:
            return T
        T = T.copy()
        R = T[:3, :3] @ so3_exp(0.05 * so3_log(T[:3, :3].T @ R_abs))
        g_cam = self._gravity_cam(self.g_now)
        if g_cam is not None and self.g_world is not None:
            g_track = R @ g_cam                     # gravity, as the tracked pose sees it
            axis = np.cross(g_track, self.g_world)
            s, c = np.linalg.norm(axis), float(np.dot(g_track, self.g_world))
            if s > 1e-9:
                # While the phone is swinging, the phone's gravity estimate lags a little,
                # so lean on it less (and never by more than half a degree a frame).
                still = min(1.0, max(0.0, (1.5 - getattr(self, "rate_now", 0.0)) / 1.2))
                ang = min(math.atan2(s, c) * 0.25 * still, math.radians(0.5))
                R = so3_exp(axis / s * ang) @ R
        T[:3, :3] = R
        return T

    def _keyframe(self, T, A):
        """Remember poses spread over the scan, to relocalize from later."""
        for K_T, _ in self.keyframes:
            if (np.linalg.norm(K_T[:3, 3] - T[:3, 3]) < 0.06
                    and rot_angle(K_T[:3, :3].T @ T[:3, :3]) < math.radians(15)):
                return
        self.keyframes.append((T.copy(), A))
        if len(self.keyframes) > 300:
            self.keyframes.pop(1)

    def _keyframe_guesses(self, A, n=2):
        """While lost: keyframes facing the way the gyro says the phone faces now."""
        if not self.keyframes:
            return []
        R = self._gyro_rotation(A)
        if R is not None:
            order = sorted(self.keyframes, key=lambda k: rot_angle(k[0][:3, :3].T @ R))[:n]
            out = []
            for K_T, _ in order:
                g = K_T.copy()
                g[:3, :3] = R
                out.append(g)
            return out
        # No gyro yet: walk through the keyframes a couple per frame.
        out = []
        for _ in range(min(n, len(self.keyframes))):
            self.kf_cursor = (self.kf_cursor + 1) % len(self.keyframes)
            out.append(self.keyframes[self.kf_cursor][0].copy())
        return out

    def _try(self, vol, guess, p, scale, lo, hi, tol, lost):
        """ICP on `vol` from one starting pose, then check the result.
        Returns (ok, pose, match)."""
        if vol.ray_pose is None or not np.allclose(guess, vol.ray_pose, atol=1e-6):
            vol.raycast(guess, scale, lo, hi)
        thr = p["odo_thr"] * (1.5 if vol is self.room and self.separate_room else 1)
        delta = vol.icp(scale, hi, thr * (3 if lost else 1))
        need = p["min_fitness"] + (0.1 if lost else 0.0)
        if delta is None:
            # ICP couldn't run at all; if the phone barely moved the guess may still be right.
            if not self._plausible(guess, lost):
                return False, guess, 0.0
            match, coverage = vol.agreement(guess, scale, lo, hi, tol)
            return match >= need + 0.1 and coverage >= 0.3, guess, match
        jump = float(np.linalg.norm(delta[:3, 3]))
        max_jump = p["max_jump"] * (4 if lost else 1)
        if jump > max_jump or rot_angle(delta[:3, :3]) > math.radians(25 if lost else 15):
            return False, guess, 0.0
        T = guess @ delta
        if not self._plausible(T, lost):
            return False, guess, 0.0
        match, coverage = vol.agreement(T, scale, lo, hi, tol)
        return match >= need and coverage >= 0.3, T, match

    def _plausible(self, T, lost):
        """Reject ICP answers that disagree with the gyro or move impossibly fast.
        Flat scenes (a desk, a wall) can line up almost anywhere, so a good depth
        match alone isn't proof."""
        if self.R_gyro is not None:
            if rot_angle(T[:3, :3].T @ self.R_gyro) > math.radians(10 if lost else 5):
                return False
        R_abs = self._gyro_absolute()
        if R_abs is not None:
            # Tilt comes from the accelerometer and never drifts, so it gets a tight
            # limit. Heading comes from the gyro alone and drifts several degrees over
            # a minute of waving, so it only catches answers that are badly wrong.
            bad = rot_angle(T[:3, :3].T @ R_abs) > math.radians(25)
            g_cam = self._gravity_cam(self.g_now)
            if not bad and g_cam is not None and self.g_world is not None:
                c = float(np.clip(np.dot(T[:3, :3] @ g_cam, self.g_world), -1.0, 1.0))
                swing = min(getattr(self, "rate_now", 0.0), 1.5)   # gravity lags a fast swing
                bad = math.acos(c) > math.radians(8 + 8 * swing)
            if bad:
                self.gyro_disagree += 1
                return False
        if not lost and self.t_good is not None and self.t_now > self.t_good:
            dt = min(self.t_now - self.t_good, 1.0)
            if np.linalg.norm(T[:3, 3] - self.T_good[:3, 3]) > 0.02 + 0.8 * dt:
                return False
        return True

    def _track(self, p, scale, A, depth_u16):
        if self.room.integrated == 0:
            return True, np.eye(4)
        lo, hi = self._room_range(p)
        tol = self._room_tol()
        lost = self.stats["tracking"] == "lost"
        guesses = self._guesses(A)
        if not lost:
            guesses = guesses[:2]          # while tracking, the motion since last frame is small
        else:
            guesses = guesses + self._keyframe_guesses(A)
        best = 0.0
        for i, guess in enumerate(guesses):
            ok, T, match = self._try(self.room, guess, p, scale, lo, hi, tol, lost)
            best = max(best, match)
            if ok:
                self.stats["fitness"] = round(match, 3)
                if lost:
                    self.stats["how"] = "gyro" if i < len(guesses) - 2 or not self.keyframes else "keyframe"
                return True, T
        # Every few lost frames, search the whole room model for where this view fits.
        if lost and self.lost_run % 5 == 2 and self.room.integrated >= 10:
            g = self._global_guess(scale, depth_u16, hi)
            if g is not None:
                ok, T, match = self._try(self.room, g, p, scale, lo, hi, tol, True)
                best = max(best, match)
                if ok:
                    self.stats["fitness"] = round(match, 3)
                    self.stats["how"] = "search"
                    return True, T
        self.stats["fitness"] = round(best, 3)
        self.T = guesses[0]
        if not np.allclose(guesses[0], self.room.ray_pose if self.room.ray_pose is not None else np.zeros(4), atol=1e-6):
            self.room.raycast(guesses[0], scale, lo, hi)   # ghost shows the model from the best guess
        return False, guesses[0]

    def _refine(self, T, p, scale, n_obj):
        """Room tracking is coarse (1 cm voxels); line up against the fine object volume too."""
        f = self.fine
        if f.integrated < 3 or n_obj < 500:
            return T
        f.raycast(T, scale, p["depth_min"], p["depth_max"])
        delta = f.icp(scale, p["depth_max"], p["odo_thr"] * 0.6)
        if delta is None or np.linalg.norm(delta[:3, 3]) > 0.01 or rot_angle(delta[:3, :3]) > math.radians(3):
            return T
        return T @ delta   # small, bounded correction; skip a second check to save a raycast

    def _global_guess(self, scale, depth_u16, hi):
        """FPFH features + RANSAC: where in the room model does this frame fit?"""
        vox = 0.015
        r = self.room
        try:
            if r.cloud is None or r.integrated - r.cloud_at > 20:
                pc = r.model.extract_pointcloud(r.weight_threshold(2.0)).to_legacy().voxel_down_sample(vox)
                if len(pc.points) < 200:
                    return None
                pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=vox * 2.5, max_nn=30))
                feat = o3d.pipelines.registration.compute_fpfh_feature(
                    pc, o3d.geometry.KDTreeSearchParamHybrid(radius=vox * 5, max_nn=100))
                r.cloud, r.cloud_at = (pc, feat), r.integrated
            tgt, ftgt = r.cloud
            d = depth_u16.copy()
            d[d > hi * scale] = 0
            h, w = d.shape
            intr = o3d.camera.PinholeCameraIntrinsic(w, h, self.K[0, 0], self.K[1, 1], self.K[0, 2], self.K[1, 2])
            src = o3d.geometry.PointCloud.create_from_depth_image(
                o3d.geometry.Image(d), intr, depth_scale=scale, depth_trunc=hi).voxel_down_sample(vox)
            if len(src.points) < 100:
                return None
            src.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=vox * 2.5, max_nn=30))
            fsrc = o3d.pipelines.registration.compute_fpfh_feature(
                src, o3d.geometry.KDTreeSearchParamHybrid(radius=vox * 5, max_nn=100))
            reg = o3d.pipelines.registration
            res = reg.registration_ransac_based_on_feature_matching(
                src, tgt, fsrc, ftgt, True, vox * 1.5,
                reg.TransformationEstimationPointToPoint(False), 3,
                [reg.CorrespondenceCheckerBasedOnEdgeLength(0.9),
                 reg.CorrespondenceCheckerBasedOnDistance(vox * 1.5)],
                reg.RANSACConvergenceCriteria(30000, 0.999))
            if res.fitness < 0.25:
                return None
            return np.asarray(res.transformation)
        except Exception:
            return None

    def _aim(self, A):
        """While lost: which way to point the phone to get back to the last good view."""
        if not (self.use_gyro and A is not None and self.A_good is not None):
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
            # If the object turns, its own "up" only matches gravity at the start.
            if not self.object_moves or self.stats["integrated"] <= 1:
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
        """Shaded render of the (room) model from the raycast pose, cyan on black."""
        r = self.room
        if r is None or r.ray_pose is None or r.integrated == 0:
            return None
        z = r.ray_depth() / scale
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
        """Current object surface as (N,3) float32 positions in meters and (N,3) uint8 colors."""
        with self.lock:
            if self.keep is None or self.keep.integrated == 0:
                return None
            try:
                pcd = self.keep.model.extract_pointcloud(
                    self.keep.weight_threshold(2.0 if self.keep.integrated > 3 else 0.5))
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

    def raw_mesh(self):
        """The fused object surface as it is (meters, world frame)."""
        with self.lock:
            if self.keep is None or self.keep.integrated == 0:
                raise RuntimeError("Nothing scanned yet")
            mesh = self.keep.model.extract_trianglemesh(self.keep.weight_threshold(2.0)).to_legacy()
        if len(mesh.triangles) == 0:
            raise RuntimeError("Mesh is empty, scan a bit more")
        return mesh

    def build_closed(self, cut_table=True, keep_biggest=True, detail=9):
        """Smooth, closed version of the scan; kept for viewing and export."""
        import mesher
        mesh = self.raw_mesh()
        with self.lock:
            # Only trust "up" if we've actually measured it (or you picked it); otherwise
            # let the mesher go by the data alone.
            known = self.mode == "lidar" or self.up_choice in MANUAL_UP or np.linalg.norm(self.up_sum) > 1e-6
            up = self.up_vector() if known else None
            focus = self.focus_sum / self.focus_n if self.focus_n else None
        closed, info = mesher.build_closed(mesh, up, cut_table=cut_table, keep_biggest=keep_biggest,
                                           detail=detail, focus=focus)
        self.closed = closed
        return closed, info

    def export(self, path, keep_biggest=True, closed=False):
        """Write the object mesh to path (.stl, .obj or .ply). Millimeters, Z up, bottom at Z = 0."""
        if closed:
            if self.closed is None:
                raise RuntimeError("Build the closed mesh first")
            import open3d as _o3d
            mesh = _o3d.geometry.TriangleMesh(self.closed)
            keep_biggest = False
        else:
            mesh = self.raw_mesh()
        with self.lock:
            up = self.up_vector()
            focus = self.focus_sum / self.focus_n if self.focus_n else None

        if keep_biggest:
            import mesher
            mesher._keep_biggest(mesh, focus)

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
        return {"triangles": len(mesh.triangles), "size_mm": [round(float(x), 1) for x in bb],
                "watertight": __import__("mesher").edge_report(mesh) == 0}
