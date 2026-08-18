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

## Current milestone: COLMAP sparse SfM

Use only `sfm_input/images` plus the exact known `PINHOLE` intrinsics.

1. Extract CPU SIFT features into a fresh COLMAP database, sharing one fixed
   camera across all images.
2. Exhaustively match all 48 images. This small all-pairs baseline includes
   overlapping views across raster rows.
3. Run incremental mapping with focal length, principal point, and distortion
   refinement disabled so the supplied calibration remains fixed.
4. Run `model_analyzer` on the largest/output model and inspect registered
   images, sparse points, observations, track length, and reprojection error.

Generated reconstruction workspace: `results/colmap_run_001/` (Git-ignored).
Do not expose `ground_truth/` to any reconstruction command.

## Immediate acceptance criteria

- A sparse model directory such as `sparse/0` is produced.
- Ideally all 48 cameras register; record the actual count and fraction.
- Record sparse 3D point count and mean reprojection error.
- Inspect failures before changing SIFT, matching, mapper, or terrain settings.

Stop after sparse SfM works. Sim(3) alignment and trajectory evaluation are the
next milestone and require an explicit coordinate-convention review first.

## Deferred TODO

- Restore Blender 5.2-compatible depth export, verify its geometric meaning
  with a controlled test, and keep it evaluation-only.
- Evaluate the sparse reconstruction against Blender ground truth after Sim(3)
  alignment.
- Consider controlled terrain improvements only if baseline SfM struggles.
