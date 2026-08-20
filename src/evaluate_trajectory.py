#!/usr/bin/env python3
"""Align COLMAP camera centers to Blender ground truth with a Sim(3).

Inputs remain geometrically distinct:

* Blender poses.csv stores T_world_camera. Its translation is the camera center
  in the right-handed Blender world frame, in meters.
* COLMAP images.txt stores T_camera_world: x_camera = R * x_world + t. Its
  camera center in COLMAP reconstruction-world coordinates is -R.T @ t.
* COLMAP's world has arbitrary rotation, translation, and scale. Umeyama
  alignment estimates p_blender ~= scale * R_sim3 * p_colmap + t_sim3.

This script evaluates positions only. It does not compare camera orientations
or modify either reconstruction or ground-truth inputs.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ground-truth", required=True, type=Path, metavar="POSES_CSV")
    parser.add_argument("--colmap-images", required=True, type=Path, metavar="IMAGES_TXT")
    parser.add_argument("--output-dir", required=True, type=Path)
    return parser.parse_args()


def quaternion_to_rotation(qvec: np.ndarray) -> np.ndarray:
    """Return R_camera_world from a COLMAP Hamilton quaternion (w,x,y,z)."""
    norm = np.linalg.norm(qvec)
    if not np.isfinite(norm) or norm == 0.0:
        raise ValueError("invalid COLMAP quaternion")
    w, x, y, z = qvec / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


def read_ground_truth(path: Path) -> dict[str, np.ndarray]:
    centers = {}
    with path.open(newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            frame_id = int(row["frame_id"])
            name = f"{frame_id:06d}.png"
            center = np.array(
                [
                    float(row["position_x_m"]),
                    float(row["position_y_m"]),
                    float(row["position_z_m"]),
                ]
            )
            if not np.all(np.isfinite(center)):
                raise ValueError(f"non-finite Blender center for {name}")
            if name in centers:
                raise ValueError(f"duplicate Blender frame: {name}")
            centers[name] = center
    if not centers:
        raise ValueError(f"no ground-truth poses found in {path}")
    return centers


def read_colmap_centers(path: Path) -> dict[str, np.ndarray]:
    """Read the first line of each two-line image record in images.txt."""
    lines = [
        line.strip()
        for line in path.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    if len(lines) % 2 != 0:
        raise ValueError("COLMAP images.txt must contain two data lines per image")

    centers = {}
    for index in range(0, len(lines), 2):
        fields = lines[index].split(maxsplit=9)
        if len(fields) != 10:
            raise ValueError(f"invalid COLMAP image record: {lines[index]}")
        qvec = np.array([float(value) for value in fields[1:5]])
        tvec = np.array([float(value) for value in fields[5:8]])
        name = fields[9]
        rotation_camera_world = quaternion_to_rotation(qvec)
        # COLMAP stores x_camera = R_camera_world*x_world + t. Inverting this
        # rigid transform gives the camera origin in reconstruction world.
        center = -rotation_camera_world.T @ tvec
        if not np.all(np.isfinite(center)):
            raise ValueError(f"non-finite COLMAP center for {name}")
        if name in centers:
            raise ValueError(f"duplicate COLMAP image: {name}")
        centers[name] = center
    if not centers:
        raise ValueError(f"no registered images found in {path}")
    return centers


def align_sim3(source: np.ndarray, target: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
    """Fit target ~= scale * rotation * source + translation (Umeyama)."""
    if source.shape != target.shape or source.ndim != 2 or source.shape[1] != 3:
        raise ValueError("source and target must be corresponding Nx3 arrays")
    if source.shape[0] < 3 or np.linalg.matrix_rank(source - source.mean(axis=0)) < 2:
        raise ValueError("at least three non-collinear camera centers are required")

    source_mean = source.mean(axis=0)
    target_mean = target.mean(axis=0)
    source_centered = source - source_mean
    target_centered = target - target_mean
    covariance = target_centered.T @ source_centered / source.shape[0]
    u, singular_values, vt = np.linalg.svd(covariance)

    signs = np.ones(3)
    if np.linalg.det(u @ vt) < 0.0:
        signs[-1] = -1.0
    rotation = u @ np.diag(signs) @ vt
    source_variance = np.sum(source_centered * source_centered) / source.shape[0]
    scale = float(np.sum(singular_values * signs) / source_variance)
    translation = target_mean - scale * (rotation @ source_mean)

    if scale <= 0.0 or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-8):
        raise ValueError("Sim(3) fit did not produce a positive scale and proper rotation")
    return scale, rotation, translation


def evaluate(ground_truth_path: Path, colmap_path: Path, output_dir: Path) -> None:
    ground_truth = read_ground_truth(ground_truth_path)
    colmap = read_colmap_centers(colmap_path)
    ground_truth_names = set(ground_truth)
    colmap_names = set(colmap)
    if ground_truth_names != colmap_names:
        missing = sorted(ground_truth_names - colmap_names)
        unexpected = sorted(colmap_names - ground_truth_names)
        raise ValueError(
            f"image sets differ; missing from COLMAP={missing}, absent from ground truth={unexpected}"
        )

    names = sorted(ground_truth_names)
    estimated = np.stack([colmap[name] for name in names])
    target = np.stack([ground_truth[name] for name in names])
    scale, rotation, translation = align_sim3(estimated, target)
    aligned = scale * (rotation @ estimated.T).T + translation
    residuals = aligned - target
    errors = np.linalg.norm(residuals, axis=1)

    metrics = {
        "num_cameras": len(names),
        "position_rmse_m": float(math.sqrt(np.mean(errors * errors))),
        "position_mean_m": float(np.mean(errors)),
        "position_median_m": float(np.median(errors)),
        "position_max_m": float(np.max(errors)),
    }
    alignment = {
        "equation": "p_blender = scale * rotation_colmap_to_blender * p_colmap + translation_blender_m",
        "source_frame": "COLMAP reconstruction world (arbitrary scale)",
        "target_frame": "Blender world (meters)",
        "scale": scale,
        "rotation_colmap_to_blender": rotation.tolist(),
        "translation_blender_m": translation.tolist(),
        "rotation_determinant": float(np.linalg.det(rotation)),
        "metrics": metrics,
    }

    output_dir.mkdir(parents=True, exist_ok=True)
    alignment_path = output_dir / "alignment.json"
    centers_path = output_dir / "aligned_camera_centers.csv"
    if alignment_path.exists() or centers_path.exists():
        raise SystemExit(f"refusing to overwrite existing evaluation in {output_dir}")
    alignment_path.write_text(json.dumps(alignment, indent=2) + "\n", encoding="utf-8")
    with centers_path.open("w", newline="", encoding="utf-8") as handle:
        fieldnames = [
            "image_name",
            "gt_x_m", "gt_y_m", "gt_z_m",
            "colmap_x", "colmap_y", "colmap_z",
            "aligned_x_m", "aligned_y_m", "aligned_z_m",
            "error_x_m", "error_y_m", "error_z_m", "position_error_m",
        ]
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for name, gt, raw, fit, residual, error in zip(
            names, target, estimated, aligned, residuals, errors
        ):
            values = [*gt, *raw, *fit, *residual, error]
            writer.writerow(dict(zip(fieldnames, [name, *[f"{value:.12g}" for value in values]])))

    print(f"Matched cameras: {metrics['num_cameras']}")
    print(f"Sim(3) scale (COLMAP -> meters): {scale:.12g}")
    print(f"Rotation determinant: {np.linalg.det(rotation):.12g}")
    print(f"Position RMSE:   {metrics['position_rmse_m']:.9f} m")
    print(f"Position mean:   {metrics['position_mean_m']:.9f} m")
    print(f"Position median: {metrics['position_median_m']:.9f} m")
    print(f"Position max:    {metrics['position_max_m']:.9f} m")
    print(f"Wrote {alignment_path}")
    print(f"Wrote {centers_path}")


def main() -> None:
    args = parse_args()
    evaluate(args.ground_truth, args.colmap_images, args.output_dir)


if __name__ == "__main__":
    main()
