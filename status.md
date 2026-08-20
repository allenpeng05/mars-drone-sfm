# Project status

## Goal and boundaries

Build a small learning pipeline:

```text
Blender RGB + known K -> COLMAP sparse SfM -> Sim(3)-aligned evaluation
-> later terrain hazards and landing-site selection
```

- Favor direct, measurable experiments over infrastructure or abstraction.
- The user runs all terminal and Git commands; agents only provide commands.
- `REVIEW.md` is user-maintained and must not be edited.
- Do not add ROS, PX4, SLAM, VIO, dense reconstruction, neural networks,
  flight dynamics, real-time processing, or hazard analysis yet.

## Data and geometry contract

The verified baseline is `data/run_001`: 48 RGB images at 640x480 from a
6x8 raster, with 1.5 m steps, 12 m altitude, and a fixed 5-degree off-nadir
tilt. Depth is disabled and deferred.

```text
data/run_001/
├── sfm_input/
│   ├── images/                  # permitted COLMAP input
│   └── camera_intrinsics.json   # permitted COLMAP input
└── ground_truth/                # evaluation only; never pass to COLMAP
    ├── poses.csv
    ├── metadata.json
    └── terrain_mesh.ply
```

Current pinhole calibration:

```text
K = [[622.2222222222, 0,              320],
     [0,              622.2222222222, 240],
     [0,              0,                1]]
```

- Blender world: right-handed, +X/+Y horizontal, +Z up, meters.
- Blender camera: right-handed, +X right, +Y up, optical axis -Z.
- Ground-truth poses are native `T_world_camera` camera-to-world transforms;
  quaternions are `(w,x,y,z)`. No pose conversion has been applied.
- COLMAP uses a +X-right, +Y-down, +Z-forward camera frame and estimates
  world-to-camera poses in an arbitrary reconstruction frame.
- Monocular output must later be aligned to ground truth with Sim(3) before
  comparing trajectories. Do not perform that evaluation yet.

## Completed

- Milestone 1 synthetic collection and validation are complete.
- The 48-frame baseline passed numerical validation and representative first,
  middle, and last images were visually approved.
- SfM inputs and evaluation-only ground truth are separated.
- The intentionally simple terrain is the controlled baseline. Change it only
  if reconstruction evidence shows inadequate features or geometry.

## Milestone 2 result: sparse SfM complete

The full V1 reconstruction at
`results/colmap_run_002_texture_v1/sparse/0` is one coherent model:

- 48/48 registered images
- 3,221 sparse points and 34,918 observations
- mean track length 10.8407 and 727.46 observations/image
- mean reprojection error 0.0876 px
- visually correct 6x8 camera raster and coherent terrain cloud

V1 appearance solved the measured baseline bottleneck of approximately 0--2
SIFT features/image. Sparse SfM now works end to end.

## Current milestone: Sim(3)-aligned trajectory evaluation

Extract camera centers from COLMAP's text `images.txt`, where poses are
world-to-camera and centers are `-R^T t`. Match them by filename to Blender
camera centers from `T_world_camera` translations. Fit
`p_GT ~= s R p_COLMAP + t`, then report aligned position errors in meters.

Use `src/evaluate_trajectory.py`; it reads ground truth only after reconstruction
and never modifies or feeds it into COLMAP.

## Immediate acceptance criteria

- All 48 filenames correspond between COLMAP and Blender.
- The fitted scale is positive and the fitted rotation has determinant +1.
- Save the Sim(3), aligned centers, per-camera errors, and position RMSE.

Stop after inspecting trajectory metrics. Do not start dense reconstruction.

## Deferred TODO

- Restore Blender 5.2-compatible depth export, verify its geometric meaning
  with a controlled test, and keep it evaluation-only.
- Evaluate the sparse reconstruction against Blender ground truth after Sim(3)
  alignment.
- Consider controlled terrain improvements only if baseline SfM struggles.
