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

## Current milestone: full V1 sparse SfM

Baseline COLMAP SIFT extraction measured only approximately 0--2 features per
image across the original 48-frame dataset. This confirmed terrain appearance,
rather than matching or mapping, as the bottleneck.

The controlled V1 appearance adds high-contrast coarse/fine noise plus irregular
fine-scale boundaries. Its three-frame smoke test rendered and validated
successfully, and the user approved proceeding. Geometry, lighting, camera,
intrinsics, altitude, trajectory, and COLMAP settings remain fixed.

Preserve `data/run_001` as the V0 baseline. Generate the full V1 dataset with
`config/trajectory_v1.yaml` under `data/run_002_texture_v1`, validate all 48
frames, then reconstruct under `results/colmap_run_002_texture_v1/`.

## Immediate acceptance criteria

- All 48 V1 RGB frames render and pass collection validation.
- CPU SIFT produces useful feature counts throughout the full sequence.
- Exhaustive matching completes without using ground truth.
- Incremental mapping produces a sparse model.
- Record registered cameras, sparse points, observations/track length, and mean
  reprojection error from `model_analyzer`.

Stop after inspecting the sparse reconstruction statistics. Sim(3) alignment
and trajectory evaluation remain the next milestone.

## Deferred TODO

- Restore Blender 5.2-compatible depth export, verify its geometric meaning
  with a controlled test, and keep it evaluation-only.
- Evaluate the sparse reconstruction against Blender ground truth after Sim(3)
  alignment.
- Consider controlled terrain improvements only if baseline SfM struggles.
