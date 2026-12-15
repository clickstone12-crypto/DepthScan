"""Turns the fused scan into a smooth, closed (watertight) mesh.

1. Take the object surface out of the voxel volume and keep the biggest piece.
2. Optionally cut away the table it's sitting on (the biggest flat surface that faces
   up), so you get the object and not a slab of desk.
3. Taubin smoothing: evens out sensor noise without shrinking the object the way
   plain averaging does.
4. Screened Poisson reconstruction: fits one continuous surface through all of it,
   which closes holes and gives a watertight mesh you can print or use in CAD.
5. If the table was cut, the bottom is flattened back onto the table plane, so the
   object stands flat.
"""

import numpy as np
import open3d as o3d


def _keep_biggest(mesh, focus=None):
    """Keep one connected piece: the biggest one, or if we know where the camera was
    aimed most of the scan, the biggest piece at that spot (so a fold in a bedsheet or
    the edge of the desk can't win over the thing you were actually scanning)."""
    clusters, counts, _ = mesh.cluster_connected_triangles()
    clusters, counts = np.asarray(clusters), np.asarray(counts)
    if len(counts) <= 1:
        return mesh
    best = int(counts.argmax())
    if focus is not None:
        V = np.asarray(mesh.vertices)
        T = np.asarray(mesh.triangles)
        cen = V[T].mean(1)
        dist = np.full(len(counts), np.inf)
        d_tri = np.linalg.norm(cen - focus, axis=1)
        np.minimum.at(dist, clusters, d_tri)
        score = counts * np.exp(-np.square(dist / 0.04))
        if score.max() > 0:
            best = int(score.argmax())
    mesh.remove_triangles_by_mask(clusters != best)
    mesh.remove_unreferenced_vertices()
    return mesh


def build_closed(mesh, up, cut_table=True, keep_biggest=True, smooth=True, detail=9, focus=None):
    """mesh: legacy TriangleMesh in meters. up: unit vector (or None). focus: the point the
    camera was aimed at most (or None). Returns (closed_mesh, info)."""
    info = {"table_cut": False}
    mesh = o3d.geometry.TriangleMesh(mesh)
    mesh.remove_duplicated_vertices()
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()
    if len(mesh.triangles) < 100:
        raise RuntimeError("Not enough scanned surface yet")
    if keep_biggest:
        _keep_biggest(mesh, focus)

    plane = None
    if cut_table:
        pc = o3d.geometry.PointCloud(mesh.vertices)
        (a, b, c, d), inliers = pc.segment_plane(0.004, 3, 1000)
        n = np.array([a, b, c])
        V = np.asarray(mesh.vertices)
        h = V @ n + d
        off = np.abs(h) > 0.01
        # The object is on whichever side of the plane most of the rest of the scan is.
        if off.any() and np.median(h[off]) < 0:
            n, d = -n, -d
        level = up is None or abs(np.dot(n, up)) > 0.85
        info["plane"] = {"inliers": round(len(inliers) / max(1, len(mesh.vertices)), 3),
                         "level": bool(level)}
        if level and len(inliers) > 0.12 * len(mesh.vertices):
            height = V @ n + d                 # how far above the table
            mesh.remove_vertices_by_mask(height < 0.004)
            if len(mesh.triangles) > 100:
                _keep_biggest(mesh, focus)
                plane = (n, d)
                info["table_cut"] = True

    if smooth:
        mesh = mesh.filter_smooth_taubin(number_of_iterations=10)
    mesh.compute_vertex_normals()

    P = np.asarray(mesh.vertices)
    N = np.asarray(mesh.vertex_normals)
    C = np.asarray(mesh.vertex_colors) if mesh.has_vertex_colors() else np.full_like(P, 0.75)
    if plane is not None:
        # Give Poisson a floor to close against: points on the table under the object.
        n, d = plane
        low = (P @ n + d) < 0.012
        if low.sum() > 20:
            floor = P[low] - np.outer(P[low] @ n + d, n)
            P = np.vstack([P, floor])
            N = np.vstack([N, np.tile(-n, (len(floor), 1))])
            C = np.vstack([C, C[low]])
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
    pcd.normals = o3d.utility.Vector3dVector(N)
    pcd.colors = o3d.utility.Vector3dVector(np.clip(C, 0, 1))

    closed, _ = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
        pcd, depth=int(detail), scale=1.1, linear_fit=True)
    if len(closed.triangles) == 0:
        raise RuntimeError("Couldn't build a closed surface from this scan")
    closed = closed.filter_smooth_taubin(number_of_iterations=4)
    if plane is not None:
        # Flatten anything that ballooned below the table back onto it: stands flat.
        n, d = plane
        V = np.asarray(closed.vertices)
        h = V @ n + d
        V[h < 0] -= np.outer(h[h < 0], n)
        closed.vertices = o3d.utility.Vector3dVector(V)
    # Open3D's Poisson leaves a few pinholes where its octree changes level; plug them.
    closed = plug_holes(closed)
    for attempt in range(3):
        if not edge_report(closed):
            break
        # Edges shared by more than two triangles (where the flattening folded a sliver),
        # or holes whose rim touches itself: drop the triangles around them so the rim
        # becomes one clean loop, and plug that.
        closed.remove_duplicated_triangles()
        closed.remove_non_manifold_edges()
        if attempt:
            _erode_rims(closed)
        closed.remove_unreferenced_vertices()
        closed = plug_holes(closed)
    closed.compute_vertex_normals()
    open_edges = edge_report(closed)
    info["open_edges"] = open_edges
    info["watertight"] = open_edges == 0
    info["triangles"] = len(closed.triangles)
    return closed, info


def _erode_rims(mesh):
    """Remove every triangle touching an open edge's corners (one ring around each hole)."""
    F = np.asarray(mesh.triangles)
    half = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    _, inv, counts = np.unique(np.sort(half, 1), axis=0, return_inverse=True, return_counts=True)
    bad_v = np.unique(half[counts[inv.reshape(-1)] != 2])
    if len(bad_v):
        mesh.remove_triangles_by_mask(np.isin(F, bad_v).any(1))


def plug_holes(mesh, max_loop=400):
    """Close small boundary loops with a fan of triangles around their centroid."""
    F = np.asarray(mesh.triangles)
    V = np.asarray(mesh.vertices)
    half = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    key = np.sort(half, 1)
    _, inv, counts = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    boundary = half[counts[inv.reshape(-1)] == 1]
    if len(boundary) == 0:
        return mesh
    nxt = {}
    for a, b in boundary:
        nxt.setdefault(int(a), int(b))
    newV, newF, colors = [V], [F], None
    if mesh.has_vertex_colors():
        colors = [np.asarray(mesh.vertex_colors)]
    count = len(V)
    seen = set()
    for start in list(nxt):
        if start in seen:
            continue
        loop, a = [], start
        while a not in seen and a in nxt and len(loop) <= max_loop:
            seen.add(a)
            loop.append(a)
            a = nxt[a]
        if a != start or len(loop) < 3 or len(loop) > max_loop:
            continue
        c = V[loop].mean(0)
        newV.append(c[None])
        if colors is not None:
            colors.append(colors[0][loop].mean(0)[None])
        # boundary half-edge a->b belongs to an existing triangle; the patch uses b->a
        tris = [[loop[(i + 1) % len(loop)], loop[i], count] for i in range(len(loop))]
        newF.append(np.array(tris))
        count += 1
    out = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.vstack(newV)),
                                    o3d.utility.Vector3iVector(np.vstack(newF).astype(np.int32)))
    if colors is not None:
        out.vertex_colors = o3d.utility.Vector3dVector(np.vstack(colors))
    return out


def edge_report(mesh):
    """Edges not shared by exactly two triangles (0 = closed)."""
    F = np.asarray(mesh.triangles)
    if len(F) == 0:
        return 0
    E = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1)
    _, counts = np.unique(E, axis=0, return_counts=True)
    return int(np.count_nonzero(counts != 2))


def preview_bytes(mesh, max_triangles=150000):
    """b'MSH0' | u32 vertices | u32 triangles | float32 xyz | uint8 rgb | uint32 indices."""
    m = mesh
    if len(m.triangles) > max_triangles:
        m = m.simplify_quadric_decimation(max_triangles)
    V = np.asarray(m.vertices, np.float32)
    F = np.asarray(m.triangles, np.uint32)
    if m.has_vertex_colors():
        C = np.clip(np.asarray(m.vertex_colors) * 255, 0, 255).astype(np.uint8)
    else:
        C = np.full((len(V), 3), 200, np.uint8)
    return b"MSH0" + np.array([len(V), len(F)], "<u4").tobytes() + V.tobytes() + C.tobytes() + F.tobytes()
