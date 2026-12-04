"""Multi-view RGB-D 3D world model builder in robot base coordinates."""

from __future__ import annotations

from copy import deepcopy
from datetime import datetime, timezone
from math import atan2, degrees
from pathlib import Path
from threading import RLock
from typing import Any, Optional

import numpy as np
from scipy.spatial import cKDTree


def _voxel_downsample(
    points_xyz: np.ndarray,
    colors_rgb: np.ndarray,
    voxel_size_mm: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Downsample 3D points and RGB colors by averaging inside each voxel."""
    if len(points_xyz) == 0:
        return points_xyz, colors_rgb
    voxel = max(float(voxel_size_mm), 1.0)
    keys = np.floor(points_xyz / voxel).astype(np.int64)
    _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    n_voxels = len(counts)

    out_xyz = np.zeros((n_voxels, 3), dtype=np.float64)
    out_rgb = np.zeros((n_voxels, 3), dtype=np.float64)
    np.add.at(out_xyz, inverse, points_xyz)
    np.add.at(out_rgb, inverse, colors_rgb)
    counts_col = counts[:, None]
    out_xyz /= counts_col
    out_rgb = np.clip(np.round(out_rgb / counts_col), 0, 255).astype(np.uint8)
    return out_xyz, out_rgb


def _remove_isolated_outliers(
    points_xyz: np.ndarray,
    colors_rgb: np.ndarray,
    radius_mm: float,
    min_neighbors: int = 2,
) -> tuple[np.ndarray, np.ndarray]:
    """Remove isolated flying pixels using KD-tree neighbor count."""
    if len(points_xyz) <= 30:
        return points_xyz, colors_rgb
    tree = cKDTree(points_xyz)
    neighbor_counts = tree.query_ball_point(points_xyz, r=radius_mm, return_length=True)
    keep = neighbor_counts >= (min_neighbors + 1)
    if not np.any(keep):
        return points_xyz, colors_rgb
    return points_xyz[keep], colors_rgb[keep]


def _fill_masked_depth_holes(
    xs: np.ndarray,
    ys: np.ndarray,
    d_vals: np.ndarray,
    max_depth_mm: float,
    radius_px: float = 8.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Fill missing/zero depth holes inside an object mask using nearest valid neighbors."""
    valid = np.isfinite(d_vals) & (d_vals > 50.0) & (d_vals <= float(max_depth_mm))
    n_valid = int(np.count_nonzero(valid))
    if n_valid < 8 or n_valid == len(d_vals):
        return xs[valid], ys[valid], d_vals[valid]

    valid_xy = np.stack((xs[valid], ys[valid]), axis=1).astype(np.float64)
    valid_d = d_vals[valid]
    missing = ~valid
    miss_xy = np.stack((xs[missing], ys[missing]), axis=1).astype(np.float64)

    tree = cKDTree(valid_xy)
    dists, idxs = tree.query(miss_xy, k=min(4, n_valid), distance_upper_bound=radius_px)
    if idxs.ndim == 1:
        dists = dists[:, None]
        idxs = idxs[:, None]

    filled_xs, filled_ys, filled_ds = [], [], []
    miss_xs, miss_ys = xs[missing], ys[missing]
    for i in range(len(miss_xy)):
        ok = np.isfinite(dists[i]) & (idxs[i] < n_valid)
        if np.any(ok):
            filled_xs.append(miss_xs[i])
            filled_ys.append(miss_ys[i])
            filled_ds.append(float(np.median(valid_d[idxs[i][ok]])))

    if not filled_ds:
        return xs[valid], ys[valid], d_vals[valid]

    out_x = np.concatenate((xs[valid], np.asarray(filled_xs, dtype=xs.dtype)))
    out_y = np.concatenate((ys[valid], np.asarray(filled_ys, dtype=ys.dtype)))
    out_d = np.concatenate((valid_d, np.asarray(filled_ds, dtype=d_vals.dtype)))
    return out_x, out_y, out_d


def _bounded_icp(
    src_xyz: np.ndarray,
    dst_xyz: np.ndarray,
    *,
    max_corr_mm: float = 22.0,
    max_trans_mm: float = 15.0,
    max_rot_deg: float = 3.0,
    iterations: int = 5,
) -> np.ndarray:
    """Refine multi-view alignment with bounded point-to-point ICP to prevent divergence."""
    if len(src_xyz) < 40 or len(dst_xyz) < 40:
        return src_xyz
    src_sub = src_xyz[::max(1, len(src_xyz) // 600)]
    dst_sub = dst_xyz[::max(1, len(dst_xyz) // 1200)]
    tree = cKDTree(dst_sub)

    cur = src_sub.copy()
    total_r = np.eye(3, dtype=np.float64)
    total_t = np.zeros(3, dtype=np.float64)

    for _ in range(iterations):
        dists, idxs = tree.query(cur, distance_upper_bound=max_corr_mm)
        mask = np.isfinite(dists) & (idxs < len(dst_sub))
        if np.count_nonzero(mask) < 25:
            break
        p = cur[mask]
        q = dst_sub[idxs[mask]]
        pm = np.mean(p, axis=0)
        qm = np.mean(q, axis=0)
        H = (p - pm).T @ (q - qm)
        u, _, vt = np.linalg.svd(H)
        r = vt.T @ u.T
        if np.linalg.det(r) < 0:
            vt[-1, :] *= -1
            r = vt.T @ u.T
        t = qm - r @ pm

        cand_r = r @ total_r
        cand_t = r @ total_t + t
        trace_val = np.clip((np.trace(cand_r) - 1.0) * 0.5, -1.0, 1.0)
        rot_deg = float(np.rad2deg(np.arccos(trace_val)))
        if np.linalg.norm(cand_t) > max_trans_mm or rot_deg > max_rot_deg:
            break
        total_r, total_t = cand_r, cand_t
        cur = (r @ cur.T).T + t

    return (total_r @ src_xyz.T).T + total_t


def _estimate_object_geometry(points_xyz: np.ndarray) -> dict[str, Any]:
    """Estimate 3D center, AABB extent, and XY principal-axis yaw from object points."""
    center = np.mean(points_xyz, axis=0)
    mins = np.min(points_xyz, axis=0)
    maxs = np.max(points_xyz, axis=0)
    extent = np.maximum(maxs - mins, 1.0)

    yaw_deg = 0.0
    if len(points_xyz) >= 6:
        xy = points_xyz[:, :2] - center[:2]
        cov = np.cov(xy.T)
        if cov.shape == (2, 2) and np.all(np.isfinite(cov)):
            eigvals, eigvecs = np.linalg.eigh(cov)
            major = eigvecs[:, int(np.argmax(eigvals))]
            yaw_deg = round(float(degrees(atan2(major[1], major[0]))), 1)

    return {
        "center": [round(float(v), 1) for v in center],
        "min": [round(float(v), 1) for v in mins],
        "max": [round(float(v), 1) for v in maxs],
        "extent": [round(float(v), 1) for v in extent],
        "yaw_deg": yaw_deg,
        "point_count": int(len(points_xyz)),
    }


class World3DModel:
    """Thread-safe accumulator and state store for multi-view RGB-D 3D world modeling."""

    def __init__(self, max_views: int = 16, voxel_size_mm: float = 6.0) -> None:
        self._lock = RLock()
        self._max_views = max(1, int(max_views))
        self._default_voxel_mm = float(voxel_size_mm)
        self._version = 0

        self._pending_zone = "all"
        self._pending_xyz: list[np.ndarray] = []
        self._pending_rgb: list[np.ndarray] = []
        self._pending_cameras: list[dict[str, Any]] = []
        self._pending_objects: list[dict[str, Any]] = []

        self._world_xyz = np.empty((0, 3), dtype=np.float64)
        self._world_rgb = np.empty((0, 3), dtype=np.uint8)
        self._world_objects: list[dict[str, Any]] = []
        self._world_object_clouds: dict[str, np.ndarray] = {}

        self._snapshot: dict[str, Any] = {
            "version": 0,
            "timestamp": "",
            "zone": "all",
            "view_count": 0,
            "total_points": 0,
            "points": [],
            "camera_poses": [],
            "objects": [],
        }

    def begin_multiview(self, zone: str = "all") -> None:
        """Start a fresh multi-view accumulation session."""
        with self._lock:
            self._pending_zone = str(zone or "all")
            self._pending_xyz.clear()
            self._pending_rgb.clear()
            self._pending_cameras.clear()
            self._pending_objects.clear()

    def add_view(
        self,
        depth_mm: np.ndarray,
        color_bgr: Optional[np.ndarray],
        intrinsics: tuple[float, float, float, float],
        t_base2gripper: np.ndarray,
        t_gripper2camera: np.ndarray,
        detections: Optional[list[dict[str, Any]]] = None,
        *,
        stride: int = 3,
        max_depth_mm: float = 1500.0,
        workspace_bounds: Optional[dict[str, float]] = None,
    ) -> int:
        """Back-project one RGB-D view into robot base coordinates and accumulate it."""
        if depth_mm is None or depth_mm.size == 0:
            return 0
        depth = np.asarray(depth_mm, dtype=np.float64)
        h, w = depth.shape[:2]
        fx, fy, cx, cy = [float(v) for v in intrinsics]
        if fx <= 0 or fy <= 0:
            raise ValueError("Camera focal lengths fx and fy must be positive.")

        t_b2g = np.asarray(t_base2gripper, dtype=np.float64)
        t_g2c = np.asarray(t_gripper2camera, dtype=np.float64)
        t_b2c = t_b2g @ t_g2c

        step = max(1, int(stride))
        v_grid, u_grid = np.mgrid[0:h:step, 0:w:step]
        d_sub = depth[0:h:step, 0:w:step]
        valid = np.isfinite(d_sub) & (d_sub > 50.0) & (d_sub <= float(max_depth_mm))

        if not np.any(valid):
            return 0

        u_v = u_grid[valid].astype(np.float64)
        v_v = v_grid[valid].astype(np.float64)
        d_v = d_sub[valid]

        x_cam = (u_v - cx) * d_v / fx
        y_cam = (v_v - cy) * d_v / fy
        ones = np.ones_like(d_v)
        pts_cam_h = np.stack((x_cam, y_cam, d_v, ones), axis=1)
        pts_base = (t_b2c @ pts_cam_h.T).T[:, :3]

        if color_bgr is not None and color_bgr.shape[:2] == (h, w):
            c_sub = color_bgr[0:h:step, 0:w:step]
            rgb = c_sub[valid][:, ::-1].astype(np.uint8)
        else:
            rgb = np.full((len(pts_base), 3), 180, dtype=np.uint8)

        if workspace_bounds:
            keep = np.ones(len(pts_base), dtype=bool)
            if "x_min" in workspace_bounds:
                keep &= pts_base[:, 0] >= float(workspace_bounds["x_min"]) - 150.0
            if "x_max" in workspace_bounds:
                keep &= pts_base[:, 0] <= float(workspace_bounds["x_max"]) + 150.0
            if "y_min" in workspace_bounds:
                keep &= pts_base[:, 1] >= float(workspace_bounds["y_min"]) - 150.0
            if "y_max" in workspace_bounds:
                keep &= pts_base[:, 1] <= float(workspace_bounds["y_max"]) + 150.0
            if "z_max" in workspace_bounds:
                keep &= pts_base[:, 2] <= float(workspace_bounds["z_max"]) + 120.0
            pts_base = pts_base[keep]
            rgb = rgb[keep]

        cam_origin = [round(float(v), 1) for v in t_b2c[:3, 3]]
        cam_forward = [round(float(v), 3) for v in t_b2c[:3, 2]]

        extracted_objs = self._extract_object_clusters(
            depth, intrinsics, t_b2c, detections or [], max_depth_mm=max_depth_mm,
        )

        with self._lock:
            if len(self._pending_cameras) >= self._max_views:
                self._pending_xyz.pop(0)
                self._pending_rgb.pop(0)
                self._pending_cameras.pop(0)
            if self._pending_xyz:
                ref_xyz = np.vstack(self._pending_xyz[-2:])
                pts_base = _bounded_icp(pts_base, ref_xyz)
            self._pending_xyz.append(pts_base)
            self._pending_rgb.append(rgb)
            self._pending_cameras.append({"position": cam_origin, "forward": cam_forward})
            self._pending_objects.extend(extracted_objs)

        return int(len(pts_base))

    def _extract_object_clusters(
        self,
        depth: np.ndarray,
        intrinsics: tuple[float, float, float, float],
        t_b2c: np.ndarray,
        detections: list[dict[str, Any]],
        *,
        max_depth_mm: float,
    ) -> list[dict[str, Any]]:
        """Project 2D object masks or bounding boxes into filtered 3D clusters."""
        h, w = depth.shape[:2]
        fx, fy, cx, cy = [float(v) for v in intrinsics]
        clusters: list[dict[str, Any]] = []

        for det in detections:
            if not isinstance(det, dict):
                continue
            label = str(det.get("class_name") or det.get("yolo_class") or det.get("product_name") or "").strip()
            if not label or label.lower() in ("vest", "fluorescent_vest"):
                continue

            mask = det.get("mask")
            if isinstance(mask, np.ndarray) and mask.shape[:2] == (h, w):
                ys, xs = np.where(mask.astype(bool))
            else:
                bbox = det.get("bbox_px")
                if not isinstance(bbox, (list, tuple)) or len(bbox) != 4:
                    continue
                x1, y1, x2, y2 = [int(round(float(v))) for v in bbox]
                x1 = max(0, min(w - 1, x1))
                x2 = max(x1 + 1, min(w, x2))
                y1 = max(0, min(h - 1, y1))
                y2 = max(y1 + 1, min(h, y2))
                ys_g, xs_g = np.mgrid[y1:y2:2, x1:x2:2]
                ys, xs = ys_g.ravel(), xs_g.ravel()

            if len(xs) == 0:
                continue
            if len(xs) > 2500:
                sel = np.linspace(0, len(xs) - 1, 2500, dtype=int)
                xs, ys = xs[sel], ys[sel]

            d_vals = depth[ys, xs]
            xs, ys, d_vals = _fill_masked_depth_holes(xs, ys, d_vals, max_depth_mm)
            if len(d_vals) < 8:
                continue

            q25, q75 = np.percentile(d_vals, [25.0, 75.0])
            iqr = max(q75 - q25, 10.0)
            inlier = (d_vals >= q25 - 1.5 * iqr) & (d_vals <= q75 + 1.5 * iqr)
            if np.count_nonzero(inlier) < 6:
                continue

            xs, ys, d_vals = xs[inlier], ys[inlier], d_vals[inlier]
            x_cam = (xs.astype(np.float64) - cx) * d_vals / fx
            y_cam = (ys.astype(np.float64) - cy) * d_vals / fy
            pts_cam_h = np.stack((x_cam, y_cam, d_vals, np.ones_like(d_vals)), axis=1)
            pts_base = (t_b2c @ pts_cam_h.T).T[:, :3]
            fwd_xy = det.get("forward_xy")
            fwd_inl = int(det.get("forward_inliers", 0) or 0)
            clusters.append({
                "label": label,
                "depth_layer": int(det.get("depth_layer", 1) or 1),
                "points": pts_base,
                "forward_xy": [round(float(fwd_xy[0]), 4), round(float(fwd_xy[1]), 4)] if isinstance(fwd_xy, (list, tuple)) and len(fwd_xy) >= 2 else None,
                "forward_inliers": fwd_inl,
            })

        return clusters

    def _merge_object_clusters(self, raw_clusters: list[dict[str, Any]]) -> list[dict[str, Any]]:
        """Merge object observations from multiple views by class label and centroid proximity."""
        merged: list[dict[str, Any]] = []
        for cluster in raw_clusters:
            pts = cluster["points"]
            centroid = np.mean(pts, axis=0)
            matched = None
            best_dist = float("inf")
            for existing in merged:
                ex_centroid = np.mean(existing["points"], axis=0)
                dist_mm = float(np.linalg.norm(centroid - ex_centroid))
                same_label = existing["label"] == cluster["label"]
                # 동일 라벨은 90mm 이내, 다른 라벨이라도 3D 중심이 45mm 이내면 동일 물리 객체로 병합
                if (same_label and dist_mm <= 90.0) or dist_mm <= 45.0:
                    if dist_mm < best_dist:
                        best_dist = dist_mm
                        matched = existing
            if matched is not None:
                matched["points"] = np.vstack((matched["points"], pts))
                matched["depth_layer"] = max(matched["depth_layer"], cluster["depth_layer"])
                votes = matched.setdefault("label_votes", {matched["label"]: 1})
                votes[cluster["label"]] = votes.get(cluster["label"], 0) + 1
                # 다수결 우선 채택, 동률일 때만 범용 product_back보다 구체적인 상품 라벨 우선
                matched["label"] = max(
                    votes.items(),
                    key=lambda kv: (kv[1], 0 if kv[0].lower() == "product_back" else 1),
                )[0]
                if cluster.get("forward_xy") is not None and int(cluster.get("forward_inliers", 0)) > int(matched.get("forward_inliers", 0)):
                    matched["forward_xy"] = cluster["forward_xy"]
                    matched["forward_inliers"] = int(cluster["forward_inliers"])
            else:
                merged.append({
                    "label": cluster["label"],
                    "label_votes": {cluster["label"]: 1},
                    "depth_layer": cluster["depth_layer"],
                    "points": pts,
                    "forward_xy": cluster.get("forward_xy"),
                    "forward_inliers": int(cluster.get("forward_inliers", 0)),
                })

        objects_out: list[dict[str, Any]] = []
        for idx, item in enumerate(merged):
            geom = _estimate_object_geometry(item["points"])
            obj_dict = {
                "id": f"obj_{idx}",
                "label": item["label"],
                "depth_layer": item["depth_layer"],
                **geom,
                "_points": item["points"],
            }
            if item.get("forward_xy") is not None:
                obj_dict["forward_xy"] = item["forward_xy"]
                obj_dict["forward_inliers"] = int(item.get("forward_inliers", 0))
            objects_out.append(obj_dict)
        return objects_out

    def finalize_multiview(
        self,
        voxel_size_mm: Optional[float] = None,
        zone_bounds: Optional[dict[str, Any]] = None,
    ) -> dict[str, Any]:
        """Fuse accumulated views into the persistent 3D world (full or zone-partial update)."""
        voxel = self._default_voxel_mm if voxel_size_mm is None else float(voxel_size_mm)
        with self._lock:
            if self._pending_xyz:
                all_xyz = np.vstack(self._pending_xyz)
                all_rgb = np.vstack(self._pending_rgb)
                ds_xyz, ds_rgb = _voxel_downsample(all_xyz, all_rgb, voxel)
                ds_xyz, ds_rgb = _remove_isolated_outliers(ds_xyz, ds_rgb, radius_mm=max(voxel * 3.5, 18.0))
                new_objects = self._merge_object_clusters(self._pending_objects)
            else:
                ds_xyz = np.empty((0, 3), dtype=np.float64)
                ds_rgb = np.empty((0, 3), dtype=np.uint8)
                new_objects = []

            is_partial = (
                zone_bounds is not None
                and len(self._world_xyz) > 0
                and self._pending_zone not in ("all", "global", "multiview")
                and "x_range" in zone_bounds
                and "y_range" in zone_bounds
            )
            if is_partial:
                x0, x1 = float(zone_bounds["x_range"][0]) - 20.0, float(zone_bounds["x_range"][1]) + 20.0
                y0, y1 = float(zone_bounds["y_range"][0]) - 20.0, float(zone_bounds["y_range"][1]) + 20.0
                outside_mask = ~(
                    (self._world_xyz[:, 0] >= x0) & (self._world_xyz[:, 0] <= x1)
                    & (self._world_xyz[:, 1] >= y0) & (self._world_xyz[:, 1] <= y1)
                )
                kept_xyz = self._world_xyz[outside_mask]
                kept_rgb = self._world_rgb[outside_mask]
                if len(ds_xyz) > 0 and len(kept_xyz) > 0:
                    merged_xyz = np.vstack((kept_xyz, ds_xyz))
                    merged_rgb = np.vstack((kept_rgb, ds_rgb))
                elif len(ds_xyz) > 0:
                    merged_xyz, merged_rgb = ds_xyz, ds_rgb
                else:
                    merged_xyz, merged_rgb = kept_xyz, kept_rgb

                kept_objs = []
                for obj in self._world_objects:
                    if not (x0 <= obj["center"][0] <= x1 and y0 <= obj["center"][1] <= y1):
                        obj_copy = deepcopy(obj)
                        if obj["id"] in self._world_object_clouds:
                            obj_copy["_points"] = self._world_object_clouds[obj["id"]]
                        kept_objs.append(obj_copy)
                objects = kept_objs + new_objects
                for idx, obj in enumerate(objects):
                    obj["id"] = f"obj_{idx}"
            else:
                merged_xyz, merged_rgb = ds_xyz, ds_rgb
                objects = new_objects

            # 3D 중심 높이(center[2]) 기준으로 층별 depth_layer(1, 2, ...) 자동 할당 (20mm 단차)
            if objects:
                sorted_by_z = sorted(objects, key=lambda o: float(o["center"][2]))
                cur_layer = 1
                base_z = float(sorted_by_z[0]["center"][2])
                for o in sorted_by_z:
                    cz_o = float(o["center"][2])
                    if cz_o - base_z >= 20.0:
                        cur_layer += 1
                        base_z = cz_o
                    o["depth_layer"] = max(int(o.get("depth_layer", 1)), cur_layer)

            self._world_xyz = merged_xyz
            self._world_rgb = merged_rgb
            self._world_object_clouds = {
                obj["id"]: obj.pop("_points")
                for obj in objects
                if "_points" in obj
            }
            self._world_objects = objects

            points_combined = [
                [
                    round(float(x), 1),
                    round(float(y), 1),
                    round(float(z), 1),
                    int(r),
                    int(g),
                    int(b),
                ]
                for (x, y, z), (r, g, b) in zip(merged_xyz, merged_rgb)
            ]

            self._version += 1
            self._snapshot = {
                "version": self._version,
                "timestamp": datetime.now(timezone.utc).isoformat(),
                "zone": self._pending_zone,
                "view_count": len(self._pending_cameras),
                "total_points": len(points_combined),
                "points": points_combined,
                "camera_poses": deepcopy(self._pending_cameras),
                "objects": objects,
            }
            self._auto_backup_snapshot()
            return deepcopy(self._snapshot)

    def _auto_backup_snapshot(self) -> None:
        """Save latest 3D world and per-object clouds to data/scans/ for offline grasp testing."""
        import os
        if len(self._world_xyz) == 0 or "PYTEST_CURRENT_TEST" in os.environ:
            return
        try:
            scans_dir = Path(__file__).resolve().parents[4] / "data" / "scans"
            if not scans_dir.parent.exists():
                return
            scans_dir.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(
                scans_dir / "latest_world3d.npz",
                world_xyz=self._world_xyz,
                world_rgb=self._world_rgb,
                **{f"obj_{k}": v for k, v in self._world_object_clouds.items()},
            )
            import json
            meta_snap = {k: v for k, v in self._snapshot.items() if k != "points"}
            (scans_dir / "latest_world3d_meta.json").write_text(
                json.dumps(meta_snap, allow_nan=False, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
        except Exception:
            pass

    def update_single_view(
        self,
        depth_mm: np.ndarray,
        color_bgr: Optional[np.ndarray],
        intrinsics: tuple[float, float, float, float],
        t_base2gripper: np.ndarray,
        t_gripper2camera: np.ndarray,
        detections: Optional[list[dict[str, Any]]] = None,
        zone: str = "all",
        voxel_size_mm: Optional[float] = None,
    ) -> dict[str, Any]:
        """Convenience helper to update the 3D world from a single RGB-D scan."""
        self.begin_multiview(zone=zone)
        self.add_view(
            depth_mm, color_bgr, intrinsics, t_base2gripper, t_gripper2camera,
            detections=detections,
        )
        return self.finalize_multiview(voxel_size_mm=voxel_size_mm)

    def to_web_payload(self, max_points: int = 10000) -> dict[str, Any]:
        """Return a JSON-serializable 3D world snapshot capped at max_points."""
        with self._lock:
            snap = deepcopy(self._snapshot)
        pts = snap.get("points", [])
        if max_points > 0 and len(pts) > max_points:
            step = max(1, len(pts) // max_points)
            snap["points"] = pts[::step][:max_points]
        return snap

    def latest_meta(self) -> dict[str, Any]:
        """Return lightweight metadata for WebSocket state sync."""
        with self._lock:
            return {
                "version": self._snapshot["version"],
                "timestamp": self._snapshot["timestamp"],
                "zone": self._snapshot["zone"],
                "view_count": self._snapshot["view_count"],
                "total_points": self._snapshot["total_points"],
                "object_count": len(self._snapshot["objects"]),
            }

    def refine_target_view(
        self,
        depth_mm: np.ndarray,
        color_bgr: Optional[np.ndarray],
        intrinsics: tuple[float, float, float, float],
        t_base2gripper: np.ndarray,
        t_gripper2camera: np.ndarray,
        detections: Optional[list[dict[str, Any]]] = None,
        *,
        target_xy_mm: Optional[tuple[float, float]] = None,
        search_radius_mm: float = 130.0,
    ) -> list[dict[str, Any]]:
        """Refine target object 3D cluster(s) from a close-up RGB-D frame without overwriting the whole world."""
        if depth_mm is None or depth_mm.size == 0:
            return []
        depth = np.asarray(depth_mm, dtype=np.float64)
        t_b2c = np.asarray(t_base2gripper, dtype=np.float64) @ np.asarray(t_gripper2camera, dtype=np.float64)
        clusters = self._extract_object_clusters(
            depth, intrinsics, t_b2c, detections or [], max_depth_mm=1200.0,
        )
        if not clusters:
            return []

        refined_out: list[dict[str, Any]] = []
        with self._lock:
            for cl in clusters:
                pts = cl["points"]
                centroid = np.mean(pts, axis=0)
                if target_xy_mm is not None:
                    if np.hypot(centroid[0] - target_xy_mm[0], centroid[1] - target_xy_mm[1]) > search_radius_mm:
                        continue
                geom = _estimate_object_geometry(pts)
                matched_idx = None
                best_dist = search_radius_mm
                for idx, obj in enumerate(self._world_objects):
                    d = float(np.hypot(obj["center"][0] - centroid[0], obj["center"][1] - centroid[1]))
                    if d <= best_dist:
                        best_dist = d
                        matched_idx = idx

                if matched_idx is not None:
                    prev_obj = self._world_objects[matched_idx]
                    oid = prev_obj["id"]
                    updated = {
                        "id": oid,
                        "label": cl["label"],
                        "depth_layer": max(prev_obj.get("depth_layer", 1), cl["depth_layer"]),
                        **geom,
                    }
                    prev_inl = int(prev_obj.get("forward_inliers", 0))
                    new_inl = int(cl.get("forward_inliers", 0))
                    if cl.get("forward_xy") is not None and new_inl >= prev_inl:
                        updated["forward_xy"] = cl["forward_xy"]
                        updated["forward_inliers"] = new_inl
                    elif prev_obj.get("forward_xy") is not None:
                        updated["forward_xy"] = prev_obj["forward_xy"]
                        updated["forward_inliers"] = prev_inl
                    self._world_objects[matched_idx] = updated
                    self._world_object_clouds[oid] = pts
                else:
                    oid = f"obj_{len(self._world_objects)}"
                    updated = {"id": oid, "label": cl["label"], "depth_layer": cl["depth_layer"], **geom}
                    if cl.get("forward_xy") is not None:
                        updated["forward_xy"] = cl["forward_xy"]
                        updated["forward_inliers"] = int(cl.get("forward_inliers", 0))
                    self._world_objects.append(updated)
                    self._world_object_clouds[oid] = pts
                refined_out.append(updated)

            if refined_out:
                self._version += 1
                self._snapshot["version"] = self._version
                self._snapshot["timestamp"] = datetime.now(timezone.utc).isoformat()
                self._snapshot["objects"] = deepcopy(self._world_objects)
        return refined_out

    def get_world_clouds(self) -> tuple[np.ndarray, dict[str, np.ndarray], list[dict[str, Any]]]:
        """Return world point cloud, per-object 3D clouds, and object metadata for grasp planning."""
        with self._lock:
            return (
                self._world_xyz.copy(),
                {k: v.copy() for k, v in getattr(self, "_world_object_clouds", {}).items()},
                deepcopy(self._world_objects),
            )
