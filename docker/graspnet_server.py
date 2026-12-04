"""Lightweight FastAPI server wrapping GraspNet-baseline + ModelFreeCollisionDetector."""

from __future__ import annotations

import os
import sys
from pathlib import Path

import numpy as np
import open3d as o3d
import torch
import uvicorn
from fastapi import FastAPI, HTTPException
from pydantic import BaseModel

ROOT = Path("/opt/graspnet-baseline")
sys.path.insert(0, str(ROOT / "models"))
sys.path.insert(0, str(ROOT / "dataset"))
sys.path.insert(0, str(ROOT / "utils"))

from collision_detector import ModelFreeCollisionDetector  # noqa: E402
from graspnet import GraspNet, pred_decode  # noqa: E402

CHECKPOINT_PATH = os.environ.get("GRASPNET_CHECKPOINT", "/config/weights/checkpoint-rs.tar")
NUM_POINT = int(os.environ.get("GRASPNET_NUM_POINT", "20000"))

app = FastAPI()
_MODEL = None
_DEVICE = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")


def get_model():
    global _MODEL
    if _MODEL is None:
        if not Path(CHECKPOINT_PATH).is_file():
            raise RuntimeError(f"Checkpoint not found: {CHECKPOINT_PATH}")
        net = GraspNet(
            input_feature_dim=0,
            num_view=300,
            num_angle=12,
            num_depth=4,
            cylinder_radius=0.05,
            hmin=-0.02,
            hmax_list=[0.01, 0.02, 0.03, 0.04],
            is_training=False,
        )
        net.to(_DEVICE)
        ckpt = torch.load(CHECKPOINT_PATH, map_location=_DEVICE)
        net.load_state_dict(ckpt["model_state_dict"])
        net.eval()
        _MODEL = net
    return _MODEL


class PredictRequest(BaseModel):
    points_m: list[list[float]]  # Nx3 in meters (camera or world frame)
    voxel_size_m: float = 0.01
    collision_thresh: float = 0.01
    max_width_m: float = 0.11
    top_k: int = 30


@app.get("/health")
def health():
    return {
        "ok": True,
        "cuda": torch.cuda.is_available(),
        "checkpoint_exists": Path(CHECKPOINT_PATH).is_file(),
    }


@app.post("/predict")
def predict(req: PredictRequest):
    pts = np.asarray(req.points_m, dtype=np.float32)
    if pts.ndim != 2 or pts.shape[1] != 3 or len(pts) < 100:
        raise HTTPException(400, "points_m must be Nx3 with at least 100 points.")

    net = get_model()
    if len(pts) >= NUM_POINT:
        idxs = np.random.choice(len(pts), NUM_POINT, replace=False)
        cloud_sampled = pts[idxs]
    else:
        idxs1 = np.arange(len(pts))
        idxs2 = np.random.choice(len(pts), NUM_POINT - len(pts), replace=True)
        idxs = np.concatenate([idxs1, idxs2])
        cloud_sampled = pts[idxs].copy()
        # Add small surface jitter (4 mm) to duplicated points so PointNet2 local
        # ball-query neighborhoods do not collapse on sparse scans.
        jitter = np.random.default_rng(42).normal(0.0, 0.004, size=(len(idxs2), 3)).astype(np.float32)
        cloud_sampled[len(pts):] += jitter

    end_points = {
        "point_clouds": torch.from_numpy(cloud_sampled[np.newaxis, ...]).to(_DEVICE),
        "cloud_colors": torch.ones((1, NUM_POINT, 3), dtype=torch.float32, device=_DEVICE),
    }

    with torch.no_grad():
        end_points = net(end_points)
        grasp_preds = pred_decode(end_points)

    from graspnetAPI import GraspGroup
    gg = GraspGroup(grasp_preds[0].detach().cpu().numpy())

    if req.collision_thresh > 0:
        cloud_o3d = o3d.geometry.PointCloud()
        cloud_o3d.points = o3d.utility.Vector3dVector(pts.astype(np.float64))
        mfcdetector = ModelFreeCollisionDetector(np.asarray(cloud_o3d.points), voxel_size=req.voxel_size_m)
        collision_mask = mfcdetector.detect(gg, approach_dist=0.05, collision_thresh=req.collision_thresh)
        gg = gg[~collision_mask]

    gg.sort_by_score()

    grasps = []
    selected_centers = []
    for g in gg:
        if g.width > req.max_width_m:
            continue
        t_vec = np.asarray(g.translation, dtype=np.float32)
        if any(np.linalg.norm(t_vec - c) < 0.015 for c in selected_centers):
            continue
        selected_centers.append(t_vec)
        grasps.append({
            "score": round(float(g.score), 4),
            "width_m": round(float(g.width), 4),
            "depth_m": round(float(g.depth), 4),
            "translation_m": [round(float(v), 5) for v in g.translation],
            "rotation_matrix": [[round(float(x), 5) for x in row] for row in g.rotation_matrix],
        })
        if len(grasps) >= req.top_k:
            break

    return {"count": len(grasps), "grasps": grasps}


if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8091, log_level="info")
