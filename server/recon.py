"""3D reconstruction for DepthScan.

Fuses depth frames from the phone into a TSDF voxel volume with Open3D.
- TrueDepth frames have no pose, so each frame is tracked against the model
  built so far (frame-to-model ICP). Keep the object still and move the phone.
- LiDAR frames carry ARKit's pose, so they're integrated directly.
"""

import threading
import time

import numpy as np
import open3d as o3d
import open3d.core as o3c

o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)

# Defaults per sensor. Distances are meters.
PRESETS = {
    "truedepth": {
        "voxel": 0.001,       # 1 mm voxels
        "block_res": 8,
        "block_count": 30000,
        "depth_min": 0.10,
        "depth_max": 0.45,    # ignore anything farther than this (background)
        "trunc": 4.0,         # truncation distance, in voxels
        "odo_thr": 0.01,      # max point distance for ICP correspondences
        "min_fitness": 0.5,   # share of in-range pixels that must match the model
        "max_jump": 0.03,     # a jump bigger than this between frames counts as lost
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


class Reconstructor:
    def __init__(self):
        self.lock = threading.RLock()
        self.overrides = {"truedepth": {}, "lidar": {}}
        self.paused = False
        self._clear()

    # ---------- setup ----------

    def _clear(self):
        self.model = None
        self.mode = None
        self.shape = None
        self.frame_id = 0
        self.T = np.eye(4)
        self.lidar_origin_inv = None
        self.stats = {"frames": 0, "integrated": 0, "lost": 0, "tracking": "waiting",
                      "fitness": 0.0, "fps": 0.0, "mode": None}
        self._times = []

    def params(self, mode=None):
        mode = mode or self.mode or "truedepth"
        p = dict(PRESETS[mode])
        p.update(self.overrides.get(mode, {}))
        return p

    def reset(self):
        with self.lock:
            self._clear()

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
        self.K = o3c.Tensor(np.asarray(K, dtype=np.float64))
        self.model = o3d.t.pipelines.slam.Model(
            p["voxel"], int(p["block_res"]), int(p["block_count"]),
            o3c.Tensor(np.eye(4)), dev)
        self.input_frame = o3d.t.pipelines.slam.Frame(h, w, self.K, dev)
        self.raycast_frame = o3d.t.pipelines.slam.Frame(h, w, self.K, dev)
        self.mode = mode
        self.shape = (h, w)
        self.frame_id = 0
        self.T = np.eye(4)
        self.lidar_origin_inv = None
        self.stats["mode"] = mode

    # ---------- per frame ----------

    def process(self, header, depth_u16, rgb):
        """depth_u16: (H, W) uint16, rgb: (H, W, 3) uint8. Returns a stats dict."""
        with self.lock:
            mode = header.get("mode", "truedepth")
            h, w = depth_u16.shape
            K = [[header["fx"], 0, header["cx"]],
                 [0, header["fy"], header["cy"]],
                 [0, 0, 1]]
            if self.model is None or self.mode != mode or self.shape != (h, w):
                self._configure(mode, w, h, K)

            p = self.params()
            scale = float(header.get("depthScale", 10000))

            # Throw away depth outside the working range before anything else.
            d = depth_u16.copy()
            d[(d < p["depth_min"] * scale) | (d > p["depth_max"] * scale)] = 0
            valid = np.count_nonzero(d)
            self.valid_frac = valid / d.size
            if valid < 500:
                self.stats["tracking"] = "nothing in range"
                self._tick()
                return dict(self.stats)

            self.input_frame.set_data_from_image("depth", o3d.t.geometry.Image(o3c.Tensor(d)))
            self.input_frame.set_data_from_image(
                "color", o3d.t.geometry.Image(o3c.Tensor(np.ascontiguousarray(rgb))))

            ok, T = self._pose(mode, header, scale, p)
            self.stats["frames"] += 1
            if ok:
                self.T = T
                self.stats["tracking"] = "ok" if not self.paused else "paused"
                if not self.paused:
                    self.model.update_frame_pose(self.frame_id, o3c.Tensor(T))
                    self.model.integrate(self.input_frame, scale, p["depth_max"], p["trunc"])
                    self.model.synthesize_model_frame(
                        self.raycast_frame, scale, p["depth_min"], p["depth_max"], p["trunc"], False)
                    self.frame_id += 1
                    self.stats["integrated"] += 1
            else:
                self.stats["lost"] += 1
                self.stats["tracking"] = "lost"
            self._tick()
            return dict(self.stats)

    def _pose(self, mode, header, scale, p):
        if mode == "lidar":
            pose = header.get("pose")
            if pose is None:
                return False, self.T
            T_arkit = np.asarray(pose, dtype=np.float64).reshape(4, 4, order="F")
            T = T_arkit @ ARKIT_TO_CV
            if self.lidar_origin_inv is None:
                self.lidar_origin_inv = np.linalg.inv(T)
            return True, self.lidar_origin_inv @ T

        # TrueDepth: first frame defines the origin, later frames track against the model.
        if self.frame_id == 0:
            return True, np.eye(4)
        try:
            res = self.model.track_frame_to_model(
                self.input_frame, self.raycast_frame, scale, p["depth_max"], p["odo_thr"])
        except Exception:
            self.stats["fitness"] = 0.0
            return False, self.T
        delta = res.transformation.cpu().numpy()
        # Open3D's fitness is inliers / all pixels; turn it into inliers / in-range pixels.
        fitness = float(res.fitness) / max(self.valid_frac, 1e-6)
        self.stats["fitness"] = round(min(fitness, 1.0), 3)
        jump = float(np.linalg.norm(delta[:3, 3]))
        if fitness < p["min_fitness"] or jump > p["max_jump"]:
            return False, self.T
        return True, self.T @ delta

    def _tick(self):
        now = time.time()
        self._times = [t for t in self._times if now - t < 2.0] + [now]
        self.stats["fps"] = round(len(self._times) / 2.0, 1)

    # ---------- output ----------

    def points(self, max_points=80000):
        """Current surface as (N,3) float32 positions in meters and (N,3) uint8 colors."""
        with self.lock:
            if self.model is None or self.frame_id == 0:
                return None
            try:
                pcd = self.model.extract_pointcloud(3.0)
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

    def camera_position(self):
        with self.lock:
            return self.T[:3, 3].astype(np.float32).copy()

    def export(self, path, keep_biggest=True):
        """Write the mesh to path (.stl, .obj or .ply). Units are millimeters, Z up."""
        with self.lock:
            if self.model is None or self.frame_id == 0:
                raise RuntimeError("Nothing scanned yet")
            mesh = self.model.extract_trianglemesh(3.0).to_legacy()
        if len(mesh.triangles) == 0:
            raise RuntimeError("Mesh is empty, scan a bit more")

        if keep_biggest:
            clusters, counts, _ = mesh.cluster_connected_triangles()
            clusters = np.asarray(clusters)
            counts = np.asarray(counts)
            mesh.remove_triangles_by_mask(clusters != int(counts.argmax()))
            mesh.remove_unreferenced_vertices()

        # Camera frame is y-down / z-forward. Rotate so the scan sits Z-up for CAD,
        # and convert meters -> millimeters (STL has no units; Fusion assumes mm).
        R = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], dtype=np.float64)
        mesh.rotate(R, center=(0, 0, 0))
        mesh.scale(1000.0, center=(0, 0, 0))
        # Center it on the origin with the bottom at Z = 0 so it lands somewhere sane in CAD.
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
        return {"triangles": len(mesh.triangles),
                "size_mm": [round(float(x), 1) for x in bb]}
