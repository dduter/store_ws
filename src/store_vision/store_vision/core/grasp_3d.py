"""3D point-cloud grasp candidate generation and OnRobot RG2 collision checking."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from math import atan2, cos, degrees, radians, sin
from typing import Any, Optional

import numpy as np
from scipy.spatial import cKDTree


@dataclass(frozen=True)
class GraspCandidate3D:
    """A 3D grasp candidate in robot base coordinates (mm)."""

    center_mm: tuple[float, float, float]
    yaw_deg: float
    tilt_deg: float
    approach_vec: tuple[float, float, float]
    open_width_mm: float
    grasp_width_mm: float
    grasp_force_n: float
    collision_points: int
    strategy: str
    score: float
    forward_xy: Optional[tuple[float, float]] = None


def build_virtual_wall_points(
    inbound_bounds: Optional[dict[str, Any]] = None,
    step_mm: float = 25.0,
) -> np.ndarray:
    """Generate boundary wall points for the inbound box to prevent blind-spot RG2 collisions."""
    if not inbound_bounds or "x_range" not in inbound_bounds or "y_range" not in inbound_bounds:
        return np.empty((0, 3), dtype=np.float64)
    x0, x1 = [float(v) for v in inbound_bounds["x_range"]]
    y0, y1 = [float(v) for v in inbound_bounds["y_range"]]
    z_floor = float(inbound_bounds.get("floor_z_mm", -115.0))
    z_top = 15.0

    xs = np.arange(x0, x1 + 1.0, step_mm)
    ys = np.arange(y0, y1 + 1.0, step_mm)
    zs = np.arange(z_floor, z_top + 1.0, step_mm)

    walls: list[np.ndarray] = []
    for y_wall in (y0, y1):
        xg, zg = np.meshgrid(xs, zs, indexing="ij")
        walls.append(np.stack((xg.ravel(), np.full(xg.size, y_wall), zg.ravel()), axis=1))
    for x_wall in (x0, x1):
        yg, zg = np.meshgrid(ys, zs, indexing="ij")
        walls.append(np.stack((np.full(yg.size, x_wall), yg.ravel(), zg.ravel()), axis=1))
    return np.vstack(walls) if walls else np.empty((0, 3), dtype=np.float64)


def _pca_3d(points: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return centroid, eigenvalues (ascending), and eigenvectors (columns) of 3D points."""
    center = np.mean(points, axis=0)
    centered = points - center
    cov = np.cov(centered.T)
    if cov.shape != (3, 3) or not np.all(np.isfinite(cov)):
        return center, np.array([1.0, 1.0, 1.0]), np.eye(3)
    eigvals, eigvecs = np.linalg.eigh(cov)
    return center, eigvals, eigvecs


def _normalize(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-9 else np.array([0.0, 0.0, 1.0], dtype=np.float64)


def extract_main_cluster(points: np.ndarray, eps_mm: float = 24.0) -> np.ndarray:
    """Keep the largest connected 3D cluster to strip leaked neighbor/floor points."""
    if len(points) < 20:
        return points
    sub = points[::max(1, len(points) // 1200)]
    tree = cKDTree(sub)
    n = len(sub)
    visited = np.zeros(n, dtype=bool)
    best_cluster: list[int] = []

    for start in range(n):
        if visited[start]:
            continue
        comp: list[int] = []
        q = deque([start])
        visited[start] = True
        while q:
            cur = q.popleft()
            comp.append(cur)
            for nb in tree.query_ball_point(sub[cur], r=eps_mm):
                if not visited[nb]:
                    visited[nb] = True
                    q.append(nb)
        if len(comp) > len(best_cluster):
            best_cluster = comp

    if len(best_cluster) < 8:
        return points
    return sub[best_cluster]


def _estimate_surface_normal(points: np.ndarray) -> np.ndarray:
    """Estimate upward-pointing surface normal via 3D PCA smallest eigenvector."""
    if len(points) < 6:
        return np.array([0.0, 0.0, 1.0], dtype=np.float64)
    _, _, eigvecs = _pca_3d(points)
    normal = _normalize(eigvecs[:, 0])
    if normal[2] < 0.0:
        normal = -normal
    return normal


def _edge_corner_weights(u: np.ndarray, v: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return reliability weights favoring rigid outer box corners/edges over a potentially crumpled center."""
    try:
        import cv2
        pts_2d = np.stack((u, v), axis=1).astype(np.float32)
        rect = cv2.minAreaRect(pts_2d)
        cx, cy = float(rect[0][0]), float(rect[0][1])
        box = cv2.boxPoints(rect).astype(np.float64)
        e0 = box[1] - box[0]
        e1 = box[2] - box[1]
        l0 = max(float(np.linalg.norm(e0)), 24.0)
        l1 = max(float(np.linalg.norm(e1)), 24.0)
        ax0 = e0 / float(np.linalg.norm(e0)) if float(np.linalg.norm(e0)) > 1e-6 else np.array([1.0, 0.0])
        ax1 = e1 / float(np.linalg.norm(e1)) if float(np.linalg.norm(e1)) > 1e-6 else np.array([0.0, 1.0])
        rel = np.stack((u - cx, v - cy), axis=1)
        nu = np.abs(rel @ ax0) / (0.5 * l0)
        nv = np.abs(rel @ ax1) / (0.5 * l1)
    except Exception:
        u_mid = 0.5 * (float(np.min(u)) + float(np.max(u)))
        v_mid = 0.5 * (float(np.min(v)) + float(np.max(v)))
        hu = max(0.5 * (float(np.max(u)) - float(np.min(u))), 12.0)
        hv = max(0.5 * (float(np.max(v)) - float(np.min(v))), 12.0)
        nu = np.abs(u - u_mid) / hu
        nv = np.abs(v - v_mid) / hv

    edge_prox = np.clip(np.maximum(nu, nv), 0.0, 1.0)
    corner_prox = np.clip(nu * nv, 0.0, 1.0)
    weights = 0.12 + 0.88 * (edge_prox ** 2) + 0.60 * corner_prox
    return weights, edge_prox


def _fit_box_front_plane(points: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Fit full box front plane weighting rigid outer edges/corners over crumpled interior points."""
    mean_pt, _, eigvecs = _pca_3d(points)
    init_normal = _normalize(eigvecs[:, 0])
    if init_normal[2] < 0.0:
        init_normal = -init_normal
    if len(points) < 12:
        maj = _normalize(np.array([eigvecs[0, 2], eigvecs[1, 2], 0.0], dtype=np.float64))
        return mean_pt, init_normal, maj, points

    rel0 = points - mean_pt
    t1_0 = _normalize(eigvecs[:, 2])
    t2_0 = _normalize(eigvecs[:, 1])
    w_geom, edge_prox = _edge_corner_weights(rel0 @ t1_0, rel0 @ t2_0)

    # Edge/corner-biased deterministic RANSAC to anchor the plane on uncrumpled outer borders
    rim_idx = np.flatnonzero(edge_prox >= 0.45)
    pool = rim_idx if len(rim_idx) >= 6 else np.arange(len(points))
    rng = np.random.default_rng(0)

    best_score = -float("inf")
    best_plane: Optional[tuple[np.ndarray, np.ndarray]] = None
    n_pool = len(pool)
    for _ in range(96):
        tri = rng.choice(pool, size=3, replace=(n_pool < 3))
        p0, p1, p2 = points[tri[0]], points[tri[1]], points[tri[2]]
        if np.linalg.norm(p1 - p0) < 12.0 or np.linalg.norm(p2 - p0) < 12.0:
            continue
        n = np.cross(p1 - p0, p2 - p0)
        nn = float(np.linalg.norm(n))
        if nn < 1e-6:
            continue
        n /= nn
        if n[2] < 0.0:
            n = -n
        if n[2] < 0.18:
            # Skip near-vertical narrow side walls when camera sees front face
            continue
        s = (points - p0) @ n
        inliers = np.abs(s) <= 7.5
        # Penalize candidates sitting underneath the box (where the whole box protrudes +11mm above)
        sticking_out = int(np.count_nonzero(s > 11.0))
        score = float(np.sum(w_geom[inliers])) - sticking_out * 2.5
        if score > best_score:
            best_score = score
            best_plane = (p0, n)

    if best_plane is not None:
        p_anchor, cur_n = best_plane
    else:
        p_anchor, cur_n = mean_pt, init_normal

    # Iterative edge-weighted PCA refinement on front-plane band
    inlier_pts = points
    for _ in range(2):
        s = (points - p_anchor) @ cur_n
        band = np.abs(s) <= 12.0
        if int(np.count_nonzero(band)) < 8:
            break
        inlier_pts = points[band]
        s_in = s[band]
        # Build tangent basis on candidate front plane
        up_ref = np.array([1.0, 0.0, 0.0], dtype=np.float64) if abs(cur_n[0]) < 0.9 else np.array([0.0, 1.0, 0.0], dtype=np.float64)
        u_ax = _normalize(np.cross(up_ref, cur_n))
        v_ax = _normalize(np.cross(cur_n, u_ax))
        rel_in = inlier_pts - np.mean(inlier_pts, axis=0)
        w_in, _ = _edge_corner_weights(rel_in @ u_ax, rel_in @ v_ax)
        abs_s = np.abs(s_in)
        w_res = np.where(abs_s <= 6.0, 1.0, np.maximum(0.0, 1.0 - ((abs_s - 6.0) / 8.0) ** 2))
        w_tot = w_in * w_res
        w_sum = float(np.sum(w_tot))
        if w_sum <= 1e-6:
            break
        w_mean = np.sum(inlier_pts * w_tot[:, None], axis=0) / w_sum
        centered = inlier_pts - w_mean
        cov = (centered * w_tot[:, None]).T @ centered / w_sum
        if not np.all(np.isfinite(cov)):
            break
        evals, evecs = np.linalg.eigh(cov)
        n_new = _normalize(evecs[:, int(np.argmin(evals))])
        if n_new[2] < 0.0:
            n_new = -n_new
        p_anchor = w_mean
        cur_n = n_new

    # Recompute front-rectangle center & long axis projected onto fitted front plane
    s_final = (points - p_anchor) @ cur_n
    front_mask = np.abs(s_final) <= 10.0
    front_pts = points[front_mask] if int(np.count_nonzero(front_mask)) >= 8 else inlier_pts
    if len(front_pts) >= 16:
        front_pts = extract_main_cluster(front_pts, eps_mm=16.0)

    up_ref = np.array([1.0, 0.0, 0.0], dtype=np.float64) if abs(cur_n[0]) < 0.9 else np.array([0.0, 1.0, 0.0], dtype=np.float64)
    u_ax = _normalize(np.cross(up_ref, cur_n))
    v_ax = _normalize(np.cross(cur_n, u_ax))
    rel_f = front_pts - p_anchor
    uv_all = np.stack((rel_f @ u_ax, rel_f @ v_ax), axis=1)
    if len(uv_all) >= 20:
        u_lo, u_hi = np.percentile(uv_all[:, 0], [3.0, 97.0])
        v_lo, v_hi = np.percentile(uv_all[:, 1], [3.0, 97.0])
        uv_keep = (uv_all[:, 0] >= u_lo) & (uv_all[:, 0] <= u_hi) & (uv_all[:, 1] >= v_lo) & (uv_all[:, 1] <= v_hi)
        uv = uv_all[uv_keep].astype(np.float32) if int(np.count_nonzero(uv_keep)) >= 8 else uv_all.astype(np.float32)
    else:
        uv = uv_all.astype(np.float32)

    plane_center = p_anchor
    major_xy = _normalize(np.array([u_ax[0], u_ax[1]], dtype=np.float64))
    try:
        import cv2
        rect = cv2.minAreaRect(uv)
        cx_uv, cy_uv = float(rect[0][0]), float(rect[0][1])
        plane_center = p_anchor + cx_uv * u_ax + cy_uv * v_ax
        # Guard against asymmetric partial-occlusion tails pulling rect center far off dense median
        med_uv = np.median(uv_all, axis=0)
        med_pt = p_anchor + float(med_uv[0]) * u_ax + float(med_uv[1]) * v_ax
        if float(np.linalg.norm(plane_center[:2] - med_pt[:2])) > 20.0:
            plane_center = med_pt
        box = cv2.boxPoints(rect).astype(np.float64)
        e0 = box[1] - box[0]
        e1 = box[2] - box[1]
        long_uv = e0 if float(np.linalg.norm(e0)) >= float(np.linalg.norm(e1)) else e1
        long_3d = float(long_uv[0]) * u_ax + float(long_uv[1]) * v_ax
        if np.hypot(long_3d[0], long_3d[1]) > 1e-4:
            major_xy = _normalize(np.array([long_3d[0], long_3d[1]], dtype=np.float64))
    except Exception:
        pass
    return plane_center, cur_n, major_xy, front_pts


def compute_clamped_approach(
    normal: np.ndarray,
    max_tilt_deg: float = 30.0,
) -> tuple[np.ndarray, float, float]:
    """Return (clamped_approach_vec, raw_tilt_deg, effective_tilt_deg)."""
    up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    n_up = _normalize(normal)
    if n_up[2] < 0.0:
        n_up = -n_up
    raw_tilt = float(degrees(np.arccos(np.clip(n_up[2], -1.0, 1.0))))
    if raw_tilt <= max_tilt_deg or raw_tilt < 1e-3:
        return _normalize(-n_up), round(raw_tilt, 1), round(raw_tilt, 1)

    horiz = np.array([n_up[0], n_up[1], 0.0], dtype=np.float64)
    h_norm = float(np.linalg.norm(horiz))
    if h_norm < 1e-6:
        return np.array([0.0, 0.0, -1.0], dtype=np.float64), round(raw_tilt, 1), 0.0
    horiz /= h_norm
    rad = radians(max_tilt_deg)
    clamped_up = cos(rad) * up + sin(rad) * horiz
    return _normalize(-clamped_up), round(raw_tilt, 1), round(max_tilt_deg, 1)


def _estimate_cylinder_centerline(points: np.ndarray, radius_mm: float = 31.5) -> tuple[np.ndarray, np.ndarray]:
    """Estimate cylinder center and major axis from partial top/side surface points."""
    surf_center, _, eigvecs = _pca_3d(points)
    axis = _normalize(eigvecs[:, 2])

    normal = _estimate_surface_normal(points)
    radial = normal - np.dot(normal, axis) * axis
    if np.linalg.norm(radial) < 0.2:
        radial = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        radial = radial - np.dot(radial, axis) * axis
    radial = _normalize(radial)
    if radial[2] < 0.0:
        radial = -radial
    true_center = surf_center - radial * float(radius_mm)
    return true_center, axis


def _is_exposed_edge(
    edge_pt: np.ndarray,
    dir_xy: np.ndarray,
    obstacles: np.ndarray,
    *,
    probe_dist_mm: float = 22.0,
    probe_radius_mm: float = 20.0,
) -> bool:
    """Return True if outside edge_pt drops off into free space rather than hitting an occluding object."""
    if len(obstacles) == 0:
        return True
    probe = edge_pt[:2] + dir_xy * probe_dist_mm
    d_xy = np.linalg.norm(obstacles[:, :2] - probe, axis=1)
    near = obstacles[d_xy <= probe_radius_mm]
    if len(near) == 0:
        return True
    # Occluded or against a wall if neighbor points sit at or above edge_pt Z - 10mm
    return not bool(np.any(near[:, 2] >= edge_pt[2] - 10.0))


def estimate_bottle_cap_direction(
    points: np.ndarray,
    center_xy: np.ndarray,
    major_xy: np.ndarray,
) -> Optional[tuple[float, float]]:
    """Estimate lying bottle cap direction along major_xy by comparing end-section volumes."""
    if len(points) < 20:
        return None
    m_xy = _normalize(np.asarray(major_xy[:2], dtype=np.float64))
    s_xy = np.array([-m_xy[1], m_xy[0]], dtype=np.float64)
    rel_xy = points[:, :2] - np.asarray(center_xy[:2], dtype=np.float64)
    proj_m = rel_xy @ m_xy
    proj_s = rel_xy @ s_xy

    p_min, p_max = float(np.percentile(proj_m, 2.0)), float(np.percentile(proj_m, 98.0))
    span = p_max - p_min
    if span < 60.0:
        return None

    pos_mask = proj_m >= (p_max - 0.35 * span)
    neg_mask = proj_m <= (p_min + 0.35 * span)
    if int(np.count_nonzero(pos_mask)) < 6 or int(np.count_nonzero(neg_mask)) < 6:
        return None

    z_floor = float(np.percentile(points[:, 2], 2.0))

    def _end_volume_proxy(mask: np.ndarray) -> float:
        w = float(np.percentile(proj_s[mask], 95.0) - np.percentile(proj_s[mask], 5.0))
        h = max(8.0, float(np.percentile(points[mask, 2], 90.0)) - z_floor)
        return max(1.0, w) * h

    vol_pos = _end_volume_proxy(pos_mask)
    vol_neg = _end_volume_proxy(neg_mask)
    cap_vec = m_xy if vol_pos <= vol_neg else -m_xy
    return (round(float(cap_vec[0]), 4), round(float(cap_vec[1]), 4))


def _resolve_product_family(label: str, cluster_xyz: Optional[np.ndarray] = None) -> str:
    low = label.strip().lower()
    if any(k in low for k in ("pepero", "paper_box")):
        return "pepero"
    if any(k in low for k in ("drink", "bottle", "tomato")):
        return "drink"
    if any(k in low for k in ("postick", "snack_bag")):
        return "postick"
    if "back" in low and cluster_xyz is not None and len(cluster_xyz) >= 8:
        try:
            import cv2
            rect = cv2.minAreaRect(cluster_xyz[:, :2].astype(np.float32))
            w_s, w_l = sorted([float(rect[1][0]), float(rect[1][1])])
            if w_s >= 125.0 or w_l >= 195.0 and w_s >= 100.0:
                return "postick"
            if w_l >= 170.0 and w_s < 72.0:
                return "drink"
            if w_s >= 72.0 and w_l >= 120.0:
                return "pepero"
        except Exception:
            pass
    return "generic"


def evaluate_rg2_collision(
    center_mm: np.ndarray,
    yaw_deg: float,
    open_width_mm: float,
    obstacle_points: np.ndarray,
    *,
    approach_vec: tuple[float, float, float] = (0.0, 0.0, -1.0),
    finger_thick_mm: float = 16.0,
    finger_width_mm: float = 22.0,
    finger_height_mm: float = 55.0,
    palm_height_mm: float = 65.0,
) -> int:
    """Count obstacle points intersecting the RG2 fingers and palm along approach_vec."""
    if len(obstacle_points) == 0:
        return 0

    deltas = obstacle_points - center_mm
    dist_sq = np.sum(deltas * deltas, axis=1)
    max_r = max(open_width_mm, finger_height_mm + palm_height_mm) + 40.0
    near = deltas[dist_sq <= max_r * max_r]
    if len(near) == 0:
        return 0

    # Local gripper basis: Z = -approach_vec (up along wrist), X = closing axis, Y = finger width
    z_axis = _normalize(-np.asarray(approach_vec, dtype=np.float64))
    rad = radians(yaw_deg)
    x_hint = np.array([cos(rad), sin(rad), 0.0], dtype=np.float64)
    x_axis = x_hint - np.dot(x_hint, z_axis) * z_axis
    if np.linalg.norm(x_axis) < 1e-6:
        x_axis = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    x_axis = _normalize(x_axis)
    y_axis = _normalize(np.cross(z_axis, x_axis))

    lx = near @ x_axis
    ly = near @ y_axis
    lz = near @ z_axis

    half_open = open_width_mm * 0.5
    half_fy = finger_width_mm * 0.5

    in_z_finger = (lz >= -5.0) & (lz <= finger_height_mm)
    in_y_finger = np.abs(ly) <= half_fy
    in_left = in_z_finger & in_y_finger & (lx >= -half_open - finger_thick_mm) & (lx <= -half_open + 2.0)
    in_right = in_z_finger & in_y_finger & (lx >= half_open - 2.0) & (lx <= half_open + finger_thick_mm)

    in_palm = (
        (lz > finger_height_mm)
        & (lz <= finger_height_mm + palm_height_mm)
        & (np.abs(lx) <= half_open + finger_thick_mm)
        & (np.abs(ly) <= 32.0)
    )
    return int(np.count_nonzero(in_left | in_right | in_palm))


def _filter_obstacles(world_xyz: np.ndarray, object_xyz: np.ndarray, self_radius_mm: float = 14.0) -> np.ndarray:
    """Return world points excluding the target object itself."""
    if len(world_xyz) == 0 or len(object_xyz) == 0:
        return world_xyz
    tree = cKDTree(object_xyz)
    dists, _ = tree.query(world_xyz, distance_upper_bound=self_radius_mm)
    return world_xyz[~np.isfinite(dists)]


def plan_3d_grasps_for_object(
    label: str,
    object_xyz: np.ndarray,
    world_xyz: np.ndarray,
    *,
    virtual_walls_xyz: Optional[np.ndarray] = None,
    depth_layer: int = 1,
    max_tilt_deg: float = 70.0,
    forward_xy_hint: Optional[tuple[float, float]] = None,
) -> list[GraspCandidate3D]:
    """Generate collision-checked 3D grasp candidates with full-plane/rim handling and normal-first priority."""
    if len(object_xyz) < 6:
        return []

    full_cluster = extract_main_cluster(object_xyz)
    prelim_family = _resolve_product_family(label, full_cluster)
    clean_xyz = full_cluster
    # pepero(정면 전체 평면)와 postick(바깥 실링 날개 포함)은 상단 16mm 절단 제외
    if prelim_family not in ("pepero", "postick"):
        z_span = float(np.max(clean_xyz[:, 2]) - np.min(clean_xyz[:, 2]))
        if len(clean_xyz) >= 20 and z_span > 22.0:
            z_top85 = float(np.percentile(clean_xyz[:, 2], 85.0))
            body_mask = clean_xyz[:, 2] >= (z_top85 - 16.0)
            if int(np.count_nonzero(body_mask)) >= 12:
                clean_xyz = extract_main_cluster(clean_xyz[body_mask])

    family = _resolve_product_family(label, clean_xyz)
    world_obstacles = _filter_obstacles(world_xyz, object_xyz, self_radius_mm=18.0)
    obstacles = world_obstacles
    if virtual_walls_xyz is not None and len(virtual_walls_xyz) > 0:
        obstacles = np.vstack((obstacles, virtual_walls_xyz)) if len(obstacles) > 0 else virtual_walls_xyz

    if family == "pepero":
        center, normal, major_xy, front_pts = _fit_box_front_plane(full_cluster)
        major_yaw = float(degrees(atan2(major_xy[1], major_xy[0])))
        clean_xyz = front_pts
    else:
        center, _, _ = _pca_3d(clean_xyz)
        normal = _estimate_surface_normal(clean_xyz)
        xy = clean_xyz[:, :2] - center[:2]
        xy_cov = np.cov(xy.T)
        if xy_cov.shape == (2, 2) and np.all(np.isfinite(xy_cov)):
            ev, evec = np.linalg.eigh(xy_cov)
            major_xy = _normalize(evec[:, int(np.argmax(ev))])
        else:
            major_xy = np.array([1.0, 0.0], dtype=np.float64)
        major_yaw = float(degrees(atan2(major_xy[1], major_xy[0])))

        if family in ("drink", "postick") and len(clean_xyz) >= 8:
            try:
                import cv2
                rect = cv2.minAreaRect(clean_xyz[:, :2].astype(np.float32))
                box_pts = cv2.boxPoints(rect).astype(np.float64)
                e0 = box_pts[1] - box_pts[0]
                e1 = box_pts[2] - box_pts[1]
                long_e = e0 if float(np.linalg.norm(e0)) >= float(np.linalg.norm(e1)) else e1
                if float(np.linalg.norm(long_e)) > 1e-3:
                    major_xy = _normalize(long_e)
                    major_yaw = float(degrees(atan2(major_xy[1], major_xy[0])))
                    rect_cx, rect_cy = float(rect[0][0]), float(rect[0][1])
                    center = np.array([rect_cx, rect_cy, float(center[2])], dtype=np.float64)
            except Exception:
                pass

    clamped_approach, raw_tilt_deg, eff_tilt_deg = compute_clamped_approach(normal, max_tilt_deg=max_tilt_deg)
    vert_approach = (0.0, 0.0, -1.0)
    tilted_approach = tuple(round(float(v), 3) for v in clamped_approach)

    # Top-edge center for steep leaning fallback (>50 deg)
    z_top85 = float(np.percentile(clean_xyz[:, 2], 85.0))
    top_pts = clean_xyz[clean_xyz[:, 2] >= z_top85]
    top_center = np.mean(top_pts, axis=0) if len(top_pts) >= 4 else center

    # Spec tuple: (pt, yaw, open_w, grasp_w, force_n, strategy, bonus, approach, tilt)
    raw_specs: list[tuple[np.ndarray, float, float, float, float, str, float, tuple[float, float, float], float]] = []

    if raw_tilt_deg > 50.0 and family != "drink":
        open_w, grasp_w, force_n = (
            (70.0, 0.0, 18.0) if family == "postick"
            else (110.0, 76.0, 5.0)
        )
        raw_specs.append((top_center, major_yaw + 90.0, open_w, grasp_w, force_n, "steep_top_edge_vertical", 4.0, vert_approach, 0.0))
        raw_specs.append((top_center, major_yaw, open_w, grasp_w, force_n, "steep_top_edge_vertical", 3.0, vert_approach, 0.0))

    forward_xy: Optional[tuple[float, float]] = None
    if family == "pepero":
        aligned_maj = major_xy
        if forward_xy_hint is not None and len(forward_xy_hint) >= 2:
            hv = np.array([float(forward_xy_hint[0]), float(forward_xy_hint[1])], dtype=np.float64)
            if float(np.linalg.norm(hv)) > 1e-6:
                hv = _normalize(hv)
                # 2D RefMatch 원근 오차(10~15°)로 3D 박스 축이 틀어지지 않도록 180° 부호 판별에만 사용
                if float(np.dot(aligned_maj, hv)) < 0.0:
                    aligned_maj = -aligned_maj
                forward_xy = (round(float(aligned_maj[0]), 4), round(float(aligned_maj[1]), 4))
        short_yaw = float(degrees(atan2(aligned_maj[1], aligned_maj[0]))) + 90.0
        # 법선 방향 접근을 항상 1순위로 제안하고, 로봇팔 전체 경로 가동범위 이탈 시 executor에서 수직 폴백
        raw_specs.append((center, short_yaw, 110.0, 76.0, 5.0, "box_short_axis", 30.0, tilted_approach, eff_tilt_deg))
        if eff_tilt_deg > 2.0:
            raw_specs.append((center, short_yaw, 110.0, 76.0, 5.0, "box_short_axis", 10.0, vert_approach, 0.0))
        for offset_mm, bonus in ((15.0, 6.0), (-15.0, 6.0)):
            pt = center + np.array([major_xy[0] * offset_mm, major_xy[1] * offset_mm, 0.0])
            raw_specs.append((pt, short_yaw, 110.0, 76.0, 10.0, "box_short_axis", bonus, tilted_approach, eff_tilt_deg))
        raw_specs.append((center, short_yaw + 30.0, 110.0, 76.0, 10.0, "box_angled_fallback", 1.0, vert_approach, 0.0))
        raw_specs.append((center, short_yaw - 30.0, 110.0, 76.0, 10.0, "box_angled_fallback", 1.0, vert_approach, 0.0))

    elif family == "drink":
        # 토마토주스(누운 사각 단면 63x63x208mm): 수평 시 위·아래 Z 중심, 경사(>10°) 시 표면 법선 안쪽 31.5mm 보정
        z_top = float(np.percentile(full_cluster[:, 2], 98.0))
        z_bot = float(np.percentile(full_cluster[:, 2], 2.0))
        bottle_thick_mm = 63.0
        if raw_tilt_deg > 10.0:
            surf_center = np.mean(clean_xyz, axis=0)
            drink_center = surf_center - normal * (0.5 * bottle_thick_mm)
            drink_center[0] = float(center[0])
            drink_center[1] = float(center[1])
        else:
            if (z_top - z_bot) >= 40.0:
                effective_bot = max(z_bot, z_top - bottle_thick_mm)
                center_z = 0.5 * (z_top + effective_bot)
            else:
                center_z = z_top - 0.5 * bottle_thick_mm
            drink_center = np.array([float(center[0]), float(center[1]), center_z], dtype=np.float64)
        forward_xy = None
        if forward_xy_hint is not None and len(forward_xy_hint) >= 2:
            hv = np.array([float(forward_xy_hint[0]), float(forward_xy_hint[1])], dtype=np.float64)
            if float(np.linalg.norm(hv)) > 1e-6:
                hv = _normalize(hv)
                forward_xy = (round(float(hv[0]), 4), round(float(hv[1]), 4))
        if forward_xy is None:
            forward_xy = estimate_bottle_cap_direction(full_cluster, center[:2], major_xy)
        if forward_xy is not None:
            fwd_vec = np.array([forward_xy[0], forward_xy[1]], dtype=np.float64)
            # 몸통(바닥) 쪽 점군의 단축 방향 정중앙으로 좌우 중심을 보정하고, 뚜껑 반대쪽으로 20mm 이동
            rel_body = clean_xyz[:, :2] - center[:2]
            proj_fwd = rel_body @ fwd_vec
            body_half = clean_xyz[proj_fwd <= 0.0]
            if len(body_half) >= 8:
                short_vec = np.array([-fwd_vec[1], fwd_vec[0]], dtype=np.float64)
                s_vals = (body_half[:, :2] - center[:2]) @ short_vec
                lat_shift = 0.5 * (float(np.percentile(s_vals, 5.0)) + float(np.percentile(s_vals, 95.0)))
                drink_center[:2] += short_vec * lat_shift
            fwd_yaw = float(degrees(atan2(forward_xy[1], forward_xy[0])))
            # T_g2c가 180° 회전 장착되어 있어 카메라 UP(-Y_img)은 -tcp_y 방향 -> yaw = fwd_yaw + 90
            short_yaw = fwd_yaw + 90.0
        else:
            short_yaw = major_yaw + 90.0
        for offset_mm, bonus in ((0.0, 12.0), (25.0, 5.0), (-25.0, 5.0)):
            pt = drink_center + np.array([major_xy[0] * offset_mm, major_xy[1] * offset_mm, 0.0])
            raw_specs.append((pt, short_yaw, 85.0, 20.0, 40.0, "square_bottle_center", bonus, vert_approach, 0.0))
        raw_specs.append((drink_center, short_yaw, 85.0, 20.0, 40.0, "square_bottle_center_tilted", 9.0, tilted_approach, eff_tilt_deg))

    elif family == "postick":
        # 바깥 실링 날개 전체 윤곽에서 가장 바깥쪽 4개 꼭짓점(8mm 내측)을 수직 핀치 (중앙 볼록부 파지 금지)
        fwd_hint_vec: Optional[np.ndarray] = None
        if forward_xy_hint is not None and len(forward_xy_hint) >= 2:
            hv = np.array([float(forward_xy_hint[0]), float(forward_xy_hint[1])], dtype=np.float64)
            if float(np.linalg.norm(hv)) > 1e-6:
                fwd_hint_vec = _normalize(hv)
                forward_xy = (round(float(fwd_hint_vec[0]), 4), round(float(fwd_hint_vec[1]), 4))
        z_floor = float(np.percentile(full_cluster[:, 2], 2.0))
        bag_pts = full_cluster
        bag_center_xy = np.mean(bag_pts[:, :2], axis=0)
        try:
            import cv2
            rect_p = cv2.minAreaRect(bag_pts[:, :2].astype(np.float32))
            corners_xy = cv2.boxPoints(rect_p).astype(np.float64)
            for v in corners_xy:
                outward = _normalize(v - bag_center_xy)
                inward = -outward
                d_v = np.linalg.norm(bag_pts[:, :2] - v, axis=1)
                near_v = bag_pts[d_v <= 40.0]
                if len(near_v) >= 3:
                    outer_idx = int(np.argmax((near_v[:, :2] - bag_center_xy) @ outward))
                    edge_corner_xy = near_v[outer_idx, :2]
                else:
                    edge_corner_xy = v
                pinch_xy = edge_corner_xy + inward * 8.0
                d_c = np.linalg.norm(bag_pts[:, :2] - pinch_xy, axis=1)
                near_c = bag_pts[d_c <= 30.0]
                if len(near_c) >= 3:
                    z_wing = float(np.percentile(near_c[:, 2], 35.0))
                    pinch_z = max(z_floor + 4.0, z_wing)
                else:
                    pinch_z = z_floor + 6.0
                pinch_pt = np.array([pinch_xy[0], pinch_xy[1], pinch_z], dtype=np.float64)
                is_exposed = _is_exposed_edge(
                    np.array([pinch_xy[0], pinch_xy[1], pinch_z + 15.0], dtype=np.float64),
                    outward,
                    obstacles,
                    probe_dist_mm=28.0,
                    probe_radius_mm=16.0,
                )
                exposed_bonus = 10.0 if is_exposed else 0.0
                corner_yaw = float(degrees(atan2(inward[1], inward[0]))) + 90.0
                if fwd_hint_vec is not None:
                    is_top = float(np.dot(v - center[:2], fwd_hint_vec)) >= 0.0
                else:
                    is_top = float(v[1]) >= float(center[1])
                top_bonus = 5.0 if is_top else 0.0
                r_xy = float(np.hypot(pinch_xy[0], pinch_xy[1]))
                reach_bonus = 14.0 if r_xy <= 615.0 else (4.0 if r_xy <= 635.0 else -10.0)
                raw_specs.append((pinch_pt, corner_yaw, 70.0, 0.0, 18.0, "bag_corner_pinch_45", reach_bonus + top_bonus + exposed_bonus, vert_approach, 0.0))
        except Exception:
            pass

        # 모든 코너가 벽에 막힌 경우에도 중앙 볼록부 대신 상·하단 얇은 실링 끝단(8mm 내측)만 폴백 선택
        for sign in (1.0, -1.0):
            end_dir = major_xy * sign
            proj_end = (bag_pts[:, :2] - bag_center_xy) @ end_dir
            if len(proj_end) == 0:
                continue
            rim_pt = bag_pts[int(np.argmax(proj_end))]
            if not _is_exposed_edge(np.array([rim_pt[0], rim_pt[1], z_floor + 20.0]), end_dir, obstacles):
                continue
            pinch_xy = rim_pt[:2] - end_dir * 8.0
            d_c = np.linalg.norm(bag_pts[:, :2] - pinch_xy, axis=1)
            near_c = bag_pts[d_c <= 30.0]
            pinch_z = max(z_floor + 4.0, float(np.percentile(near_c[:, 2], 35.0))) if len(near_c) >= 3 else (z_floor + 6.0)
            pinch_pt = np.array([pinch_xy[0], pinch_xy[1], pinch_z], dtype=np.float64)
            r_xy = float(np.hypot(pinch_xy[0], pinch_xy[1]))
            reach_bonus = 4.0 if r_xy <= 615.0 else -10.0
            raw_specs.append((pinch_pt, major_yaw, 70.0, 0.0, 18.0, "bag_seal_rim_pinch", reach_bonus - 2.0, vert_approach, 0.0))
    else:
        raw_specs.append((center, major_yaw + 90.0, 95.0, 20.0, 18.0, "generic_short_axis", 5.0, tilted_approach, eff_tilt_deg))
        raw_specs.append((center, major_yaw, 95.0, 20.0, 18.0, "generic_long_axis", 2.0, vert_approach, 0.0))

    postick_obstacles = obstacles
    if family == "postick":
        z_floor_p = float(np.percentile(full_cluster[:, 2], 2.0))
        above_floor_obs = world_obstacles[world_obstacles[:, 2] >= (z_floor_p + 8.0)]
        if virtual_walls_xyz is not None and len(virtual_walls_xyz) > 0:
            postick_obstacles = np.vstack((above_floor_obs, virtual_walls_xyz)) if len(above_floor_obs) > 0 else virtual_walls_xyz
        else:
            postick_obstacles = above_floor_obs

    pepero_tilted_obstacles = obstacles
    if family == "pepero":
        front_side_obs = world_obstacles[((world_obstacles - center) @ normal) >= -14.0]
        if virtual_walls_xyz is not None and len(virtual_walls_xyz) > 0:
            pepero_tilted_obstacles = np.vstack((front_side_obs, virtual_walls_xyz)) if len(front_side_obs) > 0 else virtual_walls_xyz
        else:
            pepero_tilted_obstacles = front_side_obs

    candidates: list[GraspCandidate3D] = []
    for pt, yaw_deg, open_w, grasp_w, force_n, strategy, bonus, app_vec, tilt_d in raw_specs:
        if family in ("drink", "pepero") and forward_xy is not None:
            norm_yaw = ((float(yaw_deg) + 180.0) % 360.0) - 180.0
            if norm_yaw == -180.0:
                norm_yaw = 180.0
        else:
            norm_yaw = 90.0 - ((90.0 - float(yaw_deg)) % 180.0)
        if family == "postick":
            eval_obs = postick_obstacles
        elif family == "pepero" and tilt_d > 2.0:
            eval_obs = pepero_tilted_obstacles
        else:
            eval_obs = obstacles
        cols = evaluate_rg2_collision(pt, norm_yaw, open_w, eval_obs, approach_vec=app_vec)
        layer_bonus = 15.0 if depth_layer > 1 else 0.0
        tilt_penalty = 0.0 if (family == "pepero" and strategy == "box_short_axis") else (tilt_d * 0.1)
        score = round(layer_bonus + bonus - cols * 25.0 - tilt_penalty, 2)
        candidates.append(
            GraspCandidate3D(
                center_mm=(round(float(pt[0]), 1), round(float(pt[1]), 1), round(float(pt[2]), 1)),
                yaw_deg=round(norm_yaw, 1),
                tilt_deg=tilt_d,
                approach_vec=app_vec,
                open_width_mm=float(open_w),
                grasp_width_mm=float(grasp_w),
                grasp_force_n=float(force_n),
                collision_points=cols,
                strategy=strategy,
                score=score,
                forward_xy=forward_xy,
            )
        )

    if family == "pepero" and eff_tilt_deg > 2.0:
        candidates.sort(key=lambda c: (0 if (c.tilt_deg > 2.0 and c.collision_points < 20) else 1, c.collision_points, -c.score))
    else:
        candidates.sort(key=lambda c: (c.collision_points, -c.score))
    return candidates
