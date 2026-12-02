"""Open3D 기반 3D 평면 분할 및 클러스터링으로 파지점 실루엣을 정밀화하는 유틸리티."""

from __future__ import annotations

import numpy as np
import open3d as o3d


def roi_depth_to_points_m(
    roi_depth_mm: np.ndarray,
    mask: np.ndarray,
    px1: int,
    py1: int,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """ROI 깊이 영상에서 마스크에 해당하는 픽셀을 카메라 기준 3D 좌표(m)로 역투영한다."""
    ys, xs = np.nonzero(mask)
    if ys.size == 0:
        return np.empty((0, 3), dtype=np.float64), ys, xs
    z_m = roi_depth_mm[ys, xs].astype(np.float64) * 0.001
    x_m = ((xs.astype(np.float64) + float(px1)) - float(cx)) * z_m / float(fx)
    y_m = ((ys.astype(np.float64) + float(py1)) - float(cy)) * z_m / float(fy)
    points_m = np.column_stack((x_m, y_m, z_m))
    return points_m, ys, xs


def fit_background_plane_open3d(
    border_points_m: np.ndarray,
    *,
    distance_threshold_m: float = 0.008,
    ransac_n: int = 3,
    num_iterations: int = 80,
    max_sample_points: int = 1500,
) -> np.ndarray | None:
    """Open3D RANSAC으로 배경(선반/작업대) 3D 평면 방정식 [a, b, c, d]를 추정한다.

    법선 벡터는 카메라 쪽(-Z)을 향하도록 정렬해, 평면보다 카메라에 가까운 물체가
    양(+)의 높이 값을 갖도록 반환한다.
    """
    n_pts = len(border_points_m)
    if n_pts < max(15, ransac_n):
        return None
    pts = border_points_m
    if n_pts > max_sample_points:
        step = max(1, n_pts // max_sample_points)
        pts = pts[::step][:max_sample_points]

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(pts)
    try:
        plane_model, inliers = pcd.segment_plane(
            distance_threshold=distance_threshold_m,
            ransac_n=ransac_n,
            num_iterations=num_iterations,
        )
    except RuntimeError:
        return None

    if len(inliers) < max(10, int(0.35 * len(pts))):
        return None

    plane = np.asarray(plane_model, dtype=np.float64)
    norm = float(np.linalg.norm(plane[:3]))
    if norm < 1e-8 or not np.isfinite(plane).all():
        return None
    plane /= norm
    # 카메라(+Z 전방) 기준 평면보다 가까운 점의 부호가 양수가 되도록 c <= 0 정렬
    if plane[2] > 0.0:
        plane = -plane
    return plane


def select_target_cluster_open3d(
    fg_points_m: np.ndarray,
    fg_ys: np.ndarray,
    fg_xs: np.ndarray,
    u0_roi: float,
    v0_roi: float,
    *,
    eps_m: float = 0.020,
    min_points: int = 10,
    max_cluster_points: int = 2500,
) -> tuple[np.ndarray, dict] | None:
    """Open3D DBSCAN 클러스터링으로 타겟 물체 군집과 3D OBB 메타데이터를 추출한다."""
    n_pts = len(fg_points_m)
    if n_pts < min_points:
        return None

    if n_pts > max_cluster_points:
        step = max(1, n_pts // max_cluster_points)
        sub_idx = np.arange(0, n_pts, step, dtype=np.intp)[:max_cluster_points]
    else:
        sub_idx = np.arange(n_pts, dtype=np.intp)

    sub_pts = fg_points_m[sub_idx]
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(sub_pts)

    eff_min_pts = min(min_points, max(5, len(sub_pts) // 10))
    labels = np.asarray(
        pcd.cluster_dbscan(eps=eps_m, min_points=eff_min_pts, print_progress=False),
        dtype=np.int32,
    )
    valid_labels = labels[labels >= 0]
    if valid_labels.size == 0:
        return None

    unique_labels, counts = np.unique(valid_labels, return_counts=True)
    min_cluster_size = max(eff_min_pts, int(0.15 * len(sub_pts)))

    best_label = -1
    best_score = float('inf')
    for lbl, cnt in zip(unique_labels, counts):
        if cnt < min_cluster_size and len(unique_labels) > 1:
            continue
        mask_lbl = labels == lbl
        c_u = float(np.mean(fg_xs[sub_idx[mask_lbl]]))
        c_v = float(np.mean(fg_ys[sub_idx[mask_lbl]]))
        dist = float(np.hypot(c_u - u0_roi, c_v - v0_roi))
        # 중심 거리 우선, 동일 거리대에서는 큰 군집 선호
        score = dist - 0.02 * float(cnt)
        if score < best_score:
            best_score = score
            best_label = int(lbl)

    if best_label < 0:
        best_label = int(unique_labels[int(np.argmax(counts))])

    cluster_sub_pts = sub_pts[labels == best_label]
    if len(cluster_sub_pts) < 4:
        return None

    # 선택된 3D 클러스터의 AABB(+여유 마진)로 원본 전경 픽셀을 정밀 필터링한다.
    c_min = cluster_sub_pts.min(axis=0) - eps_m
    c_max = cluster_sub_pts.max(axis=0) + eps_m
    keep_mask = np.all((fg_points_m >= c_min) & (fg_points_m <= c_max), axis=1)
    if np.count_nonzero(keep_mask) < min_points:
        return None

    cluster_pcd = o3d.geometry.PointCloud()
    cluster_pcd.points = o3d.utility.Vector3dVector(cluster_sub_pts)
    # 모서리 플라잉 픽셀(공중에 뜬 이상치 점) 제거
    if len(cluster_sub_pts) >= 32:
        try:
            filtered_pcd, _ = cluster_pcd.remove_statistical_outlier(nb_neighbors=16, std_ratio=1.5)
            if len(filtered_pcd.points) >= 12:
                cluster_pcd = filtered_pcd
        except RuntimeError:
            pass
    meta: dict = {
        'o3d_cluster_points': int(np.count_nonzero(keep_mask)),
        'o3d_clutter_count': int(max(0, len(unique_labels) - 1)),
    }
    try:
        obb = cluster_pcd.get_oriented_bounding_box()
        rot = np.asarray(obb.R, dtype=np.float64)
        pts_clean = np.asarray(cluster_pcd.points, dtype=np.float64)
        # 양 끝 2% 극단값을 제외한 백분위 기반 OBB 치수로 모서리 노이즈 팽창 방지
        if len(pts_clean) >= 30:
            proj = (pts_clean - np.asarray(obb.center, dtype=np.float64)) @ rot
            ext_arr = (np.percentile(proj, 98.0, axis=0) - np.percentile(proj, 2.0, axis=0)) * 1000.0
        else:
            ext_arr = np.asarray(obb.extent, dtype=np.float64) * 1000.0
        order = np.argsort(ext_arr)
        sorted_ext = ext_arr[order]
        meta['o3d_center_mm'] = [round(float(v) * 1000.0, 2) for v in obb.center]
        meta['o3d_extent_mm'] = [round(float(v), 2) for v in sorted_ext]
        meta['o3d_grasp_width_mm'] = round(float(sorted_ext[1]), 2)
        meta['_obb_rot'] = rot
        meta['_obb_thick_axis'] = rot[:, int(order[0])]
    except RuntimeError:
        aabb = cluster_pcd.get_axis_aligned_bounding_box()
        sorted_ext = sorted(float(v) * 1000.0 for v in aabb.get_extent())
        meta['o3d_center_mm'] = [round(float(v) * 1000.0, 2) for v in aabb.get_center()]
        meta['o3d_extent_mm'] = [round(v, 2) for v in sorted_ext]
        meta['o3d_grasp_width_mm'] = round(float(sorted_ext[1]), 2)

    # 표면 법선 기반 평탄도(흡착/접촉 안정성) 및 주변 클러터 3D 여유 거리 계산
    try:
        cluster_pcd.estimate_normals(
            search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.020, max_nn=20),
        )
        cluster_pcd.orient_normals_towards_camera_location(np.array([0.0, 0.0, 0.0]))
        normals = np.asarray(cluster_pcd.normals, dtype=np.float64)
        if len(normals) >= 10:
            mean_n = np.mean(normals, axis=0)
            n_norm = float(np.linalg.norm(mean_n))
            if n_norm > 1e-6:
                mean_n /= n_norm
                dots = np.clip(normals @ mean_n, -1.0, 1.0)
                angles_deg = np.rad2deg(np.arccos(dots))
                meta['o3d_flatness_std_deg'] = round(float(np.std(angles_deg)), 2)
    except RuntimeError:
        pass

    other_pts = sub_pts[labels != best_label]
    if len(other_pts) > 0:
        other_pcd = o3d.geometry.PointCloud()
        other_pcd.points = o3d.utility.Vector3dVector(other_pts)
        dists_m = np.asarray(cluster_pcd.compute_point_cloud_distance(other_pcd), dtype=np.float64)
        if dists_m.size > 0:
            meta['o3d_clearance_mm'] = round(float(np.min(dists_m)) * 1000.0, 2)

    return keep_mask, meta


def segment_depth_foreground_open3d(
    roi_depth_mm: np.ndarray,
    valid_d_raw: np.ndarray,
    border_bg: np.ndarray,
    inner_mask: np.ndarray,
    px1: int,
    py1: int,
    u0_roi: float,
    v0_roi: float,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    *,
    min_elev_mm: float = 7.0,
    max_elev_mm: float = 90.0,
    target_depth_mm: float | None = None,
    depth_gate_mm: float = 40.0,
) -> tuple[np.ndarray | None, np.ndarray | None, dict]:
    """Open3D 3D 평면 분할 및 DBSCAN으로 ROI 전경 마스크와 높이 맵(mm)을 생성한다."""
    border_valid = valid_d_raw & border_bg
    border_pts_m, _, _ = roi_depth_to_points_m(
        roi_depth_mm, border_valid, px1, py1, fx, fy, cx, cy,
    )
    plane = fit_background_plane_open3d(border_pts_m)
    if plane is None:
        return None, None, {}

    all_pts_m, all_ys, all_xs = roi_depth_to_points_m(
        roi_depth_mm, valid_d_raw, px1, py1, fx, fy, cx, cy,
    )
    if all_pts_m.shape[0] == 0:
        return None, None, {}

    elev_vals_mm = (all_pts_m @ plane[:3] + plane[3]) * 1000.0
    elev_map = np.full(roi_depth_mm.shape, np.nan, dtype=np.float32)
    elev_map[all_ys, all_xs] = elev_vals_mm.astype(np.float32)

    fg_sel = (
        inner_mask[all_ys, all_xs]
        & (elev_vals_mm >= min_elev_mm)
        & (elev_vals_mm <= max_elev_mm)
    )
    if target_depth_mm is not None and np.isfinite(target_depth_mm) and target_depth_mm > 0:
        z_mm = all_pts_m[:, 2] * 1000.0
        gated_sel = fg_sel & (np.abs(z_mm - float(target_depth_mm)) <= float(depth_gate_mm))
        if np.count_nonzero(gated_sel) >= 15:
            fg_sel = gated_sel
    if np.count_nonzero(fg_sel) < 10:
        return None, elev_map, {}

    fg_pts_m = all_pts_m[fg_sel]
    fg_ys = all_ys[fg_sel]
    fg_xs = all_xs[fg_sel]

    cluster_res = select_target_cluster_open3d(
        fg_pts_m, fg_ys, fg_xs, u0_roi, v0_roi,
    )
    meta: dict = {'o3d_used': True}
    if cluster_res is not None:
        keep_mask, cluster_meta = cluster_res
        fg_ys = fg_ys[keep_mask]
        fg_xs = fg_xs[keep_mask]
        thick_axis = cluster_meta.pop('_obb_thick_axis', None)
        cluster_meta.pop('_obb_rot', None)
        if thick_axis is not None:
            dot = float(np.clip(abs(np.dot(thick_axis, plane[:3])), 0.0, 1.0))
            cluster_meta['o3d_tilt_deg'] = round(float(np.rad2deg(np.arccos(dot))), 2)
        meta.update(cluster_meta)

    cand = np.zeros(roi_depth_mm.shape, dtype=np.uint8)
    cand[fg_ys, fg_xs] = 255
    return cand, elev_map, meta


def segment_all_clusters_open3d(
    roi_depth_mm: np.ndarray,
    valid_d_raw: np.ndarray,
    border_bg: np.ndarray,
    inner_mask: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    *,
    min_elev_mm: float = 7.0,
    max_elev_mm: float = 120.0,
    eps_m: float = 0.020,
    min_points: int = 30,
    max_points: int = 6000,
) -> list[dict]:
    """ROI 내 배경 평면을 제거한 뒤 Open3D DBSCAN으로 모든 개별 물체 군집과 OBB를 반환한다."""
    border_valid = valid_d_raw & border_bg
    border_pts_m, _, _ = roi_depth_to_points_m(
        roi_depth_mm, border_valid, 0, 0, fx, fy, cx, cy,
    )
    plane = fit_background_plane_open3d(border_pts_m)
    if plane is None:
        return []

    all_pts_m, all_ys, all_xs = roi_depth_to_points_m(
        roi_depth_mm, valid_d_raw, 0, 0, fx, fy, cx, cy,
    )
    if all_pts_m.shape[0] == 0:
        return []

    elev_vals_mm = (all_pts_m @ plane[:3] + plane[3]) * 1000.0
    fg_sel = (
        inner_mask[all_ys, all_xs]
        & (elev_vals_mm >= min_elev_mm)
        & (elev_vals_mm <= max_elev_mm)
    )
    n_fg = int(np.count_nonzero(fg_sel))
    if n_fg < min_points:
        return []

    fg_pts = all_pts_m[fg_sel]
    fg_ys = all_ys[fg_sel]
    fg_xs = all_xs[fg_sel]

    if n_fg > max_points:
        step = max(1, n_fg // max_points)
        sub_idx = np.arange(0, n_fg, step, dtype=np.intp)[:max_points]
    else:
        sub_idx = np.arange(n_fg, dtype=np.intp)

    sub_pts = fg_pts[sub_idx]
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(sub_pts)
    labels = np.asarray(
        pcd.cluster_dbscan(eps=eps_m, min_points=min_points, print_progress=False),
        dtype=np.int32,
    )
    valid_labels = labels[labels >= 0]
    if valid_labels.size == 0:
        return []

    unique_labels, counts = np.unique(valid_labels, return_counts=True)
    results: list[dict] = []
    for lbl, cnt in zip(unique_labels, counts):
        if cnt < min_points:
            continue
        lbl_mask = labels == lbl
        c_pts = sub_pts[lbl_mask]
        c_ys = fg_ys[sub_idx[lbl_mask]]
        c_xs = fg_xs[sub_idx[lbl_mask]]

        # 2D 마스크 복원 (원본 fg 픽셀 중 해당 군집 AABB 내 픽셀 포함)
        c_min = c_pts.min(axis=0) - eps_m
        c_max = c_pts.max(axis=0) + eps_m
        in_box = np.all((fg_pts >= c_min) & (fg_pts <= c_max), axis=1)
        mask = np.zeros(roi_depth_mm.shape, dtype=np.uint8)
        mask[fg_ys[in_box], fg_xs[in_box]] = 255

        cluster_pcd = o3d.geometry.PointCloud()
        cluster_pcd.points = o3d.utility.Vector3dVector(c_pts)
        info: dict = {
            'mask': mask,
            'points': int(np.count_nonzero(in_box)),
            'center_px': (float(np.mean(c_xs)), float(np.mean(c_ys))),
            'depth_mm': float(np.median(c_pts[:, 2]) * 1000.0),
        }
        try:
            obb = cluster_pcd.get_oriented_bounding_box()
            ext_mm = np.asarray(obb.extent, dtype=np.float64) * 1000.0
            order = np.argsort(ext_mm)
            sorted_ext = ext_mm[order]
            info['extent_mm'] = [round(float(v), 1) for v in sorted_ext]
            info['grasp_width_mm'] = round(float(sorted_ext[1]), 1)
            thick_axis = np.asarray(obb.R, dtype=np.float64)[:, int(order[0])]
            dot = float(np.clip(abs(np.dot(thick_axis, plane[:3])), 0.0, 1.0))
            info['tilt_deg'] = round(float(np.rad2deg(np.arccos(dot))), 1)
        except RuntimeError:
            aabb = cluster_pcd.get_axis_aligned_bounding_box()
            sorted_ext = sorted(float(v) * 1000.0 for v in aabb.get_extent())
            info['extent_mm'] = [round(v, 1) for v in sorted_ext]
            info['grasp_width_mm'] = round(float(sorted_ext[1]), 1)
        results.append(info)

    results.sort(key=lambda d: d['points'], reverse=True)
    return results


def snap_rotated_rect_to_bbox(
    cx_px: float,
    cy_px: float,
    rw: float,
    rh: float,
    angle_deg: float,
    bbox: list[int],
) -> tuple[float, float, float, float]:
    """Open3D 회전 사각형(rw, rh, angle_deg)을 YOLO AABB[x1, y1, x2, y2]의 4변에 내접하도록 스냅한다."""
    if rw <= 1.0 or rh <= 1.0 or len(bbox) < 4:
        return cx_px, cy_px, rw, rh

    x1, y1, x2, y2 = [float(v) for v in bbox[:4]]
    bw, bh = x2 - x1, y2 - y1
    if bw <= 2.0 or bh <= 2.0:
        return cx_px, cy_px, rw, rh

    rad = np.deg2rad(float(angle_deg))
    c = abs(float(np.cos(rad)))
    s = abs(float(np.sin(rad)))
    det = c * c - s * s

    w_fit = h_fit = 0.0
    if abs(det) >= 0.15:
        w_cand = (bw * c - bh * s) / det
        h_cand = (bh * c - bw * s) / det
        if w_cand > 4.0 and h_cand > 4.0:
            w_fit, h_fit = w_cand, h_cand

    if w_fit <= 0.0 or h_fit <= 0.0:
        cur_bw = rw * c + rh * s
        cur_bh = rw * s + rh * c
        if cur_bw > 1e-3 and cur_bh > 1e-3:
            scale = min(bw / cur_bw, bh / cur_bh)
            w_fit, h_fit = rw * scale, rh * scale
        else:
            w_fit, h_fit = rw, rh

    # 인접 물체로 YOLO 박스가 과도하게 큰 경우 비정상 팽창을 방지한다.
    w_fit = float(np.clip(w_fit, 0.85 * rw, 1.35 * rw))
    h_fit = float(np.clip(h_fit, 0.85 * rh, 1.35 * rh))

    half_bw = 0.5 * (w_fit * c + h_fit * s)
    half_bh = 0.5 * (w_fit * s + h_fit * c)
    cx_out = float(np.clip(cx_px, x1 + min(half_bw, 0.5 * bw), x2 - min(half_bw, 0.5 * bw)))
    cy_out = float(np.clip(cy_px, y1 + min(half_bh, 0.5 * bh), y2 - min(half_bh, 0.5 * bh)))
    return cx_out, cy_out, w_fit, h_fit


def refine_fg_edges_with_rgb(
    fg_mask: np.ndarray,
    roi_bgr: np.ndarray,
    border_mask: np.ndarray,
    box_pts_roi: np.ndarray,
    *,
    band_px: int = 8,
) -> np.ndarray:
    """녹색 회전 박스 모서리·테두리 주변(band_px)에서만 배경과 다른 RGB 픽셀을 탐지해 전경 마스크를 보강한다."""
    import cv2

    if fg_mask is None or roi_bgr is None or roi_bgr.shape[:2] != fg_mask.shape[:2]:
        return fg_mask
    if np.count_nonzero(border_mask) < 30:
        return fg_mask

    h, w = fg_mask.shape[:2]
    box_fill = np.zeros((h, w), dtype=np.uint8)
    cv2.fillPoly(box_fill, [box_pts_roi.astype(np.int32)], 255)
    k = cv2.getStructuringElement(cv2.MORPH_RECT, (2 * band_px + 1, 2 * band_px + 1))
    outer = cv2.dilate(box_fill, k, iterations=1)
    inner_core = cv2.erode(box_fill, k, iterations=1)
    edge_band = cv2.subtract(outer, inner_core) > 0

    roi_lab = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
    bg_med = np.median(roi_lab[border_mask], axis=0)
    d_ab = np.hypot(roi_lab[:, :, 1] - bg_med[1], roi_lab[:, :, 2] - bg_med[2])
    # 볼트 구멍(무채색 검정)은 제외하고, 어두운 남색 포장선(L 감소 + 파랑 b* 이동)과 색도(a, b) 차이만 잡는다.
    bg_ab_p75 = float(np.percentile(d_ab[border_mask], 75))
    bright_white = (roi_lab[:, :, 0] - bg_med[0]) > 35.0
    dark_blue = ((bg_med[0] - roi_lab[:, :, 0]) > 35.0) & ((bg_med[2] - roi_lab[:, :, 2]) > 6.0)
    rgb_fg = (d_ab > max(12.0, bg_ab_p75 + 6.0)) | bright_white | dark_blue

    near_fg = cv2.dilate(fg_mask, np.ones((9, 9), dtype=np.uint8), iterations=1) > 0
    edge_add = (edge_band & near_fg & rgb_fg).astype(np.uint8) * 255
    edge_add = cv2.morphologyEx(edge_add, cv2.MORPH_OPEN, np.ones((3, 3), dtype=np.uint8))

    merged = cv2.bitwise_or(fg_mask, edge_add)
    merged = cv2.morphologyEx(merged, cv2.MORPH_CLOSE, np.ones((5, 5), dtype=np.uint8))
    return merged
