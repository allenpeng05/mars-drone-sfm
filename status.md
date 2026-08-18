# Project status

## Goal

Build a small, understandable experimental pipeline for vision-based aerial
terrain reconstruction and, later, landing-site selection:

```text
synthetic nadir RGB sequence + known intrinsics
    -> COLMAP sparse SfM
    -> estimated camera trajectory + sparse structure
    -> Sim(3) alignment with simulator ground truth
    -> reconstruction/trajectory evaluation
    -> later: terrain slope, roughness, hazards, and landing candidates
```

This is a 3--4 day learning project, not a complete autonomous-drone stack.
Optimize for geometric understanding, measurable experiments, and minimal
infrastructure.

## Scope rules

- Work incrementally and stop at the current checkpoint until the user confirms
  the result.
- Before adding a geometric transformation, explain its source/destination
  frames, handedness, axes, units, pose direction, and quaternion ordering.
- Keep simulator ground truth strictly separate from SfM inputs.
- COLMAP may receive only RGB images and known camera intrinsics.
- COLMAP must not receive Blender poses, depth, or the terrain mesh; those are
  evaluation-only ground truth.
- Do not add ROS, PX4, flight control, SLAM, VIO, neural networks, real-time
  processing, Docker, CI, or photorealistic terrain infrastructure.
- Do not redesign the terrain unless reconstruction evidence shows that it is
  limiting SfM.
- `REVIEW.md` is user-maintained. Do not edit it.
- The user runs all terminal and Git commands manually. Provide exact commands,
  but do not execute them.

## Current implementation

- Simulator/data generator: Blender 5.2 LTS on Apple Silicon macOS, invoked
  headlessly.
- Collector: `src/collect_data.py`.
- Main configuration: `config/trajectory.yaml`.
- Smoke-test configuration: `config/smoke_test.yaml`.
- Collection and validation use no pip dependencies.
- The collector creates a deterministic, textured, non-planar terrain; moves a
  calibrated camera through a raster; renders RGB; records
  poses and intrinsics; exports the ground-truth terrain mesh; and validates the
  resulting run.
- The repository is under Git version control. Generated runs under
  `data/run_*/` are ignored.

## Dataset contract

Each run has this separation:

```text
data/run_XXX/
├── sfm_input/
│   ├── images/                  # only RGB images for COLMAP
│   └── camera_intrinsics.json   # exact 3x3 K and camera model
└── ground_truth/
    ├── depth/                   # evaluation only; optional EXR files
    ├── poses.csv                # evaluation only
    ├── metadata.json            # conventions and run parameters
    └── terrain_mesh.ply         # evaluation only
```

The calibrated pinhole matrix for the current 640x480 camera is:

```text
K = [[622.2222222222,   0,              320],
     [0,                622.2222222222, 240],
     [0,                0,                1]]
```

It comes from a 35 mm focal length, 36 mm horizontal sensor width, square
pixels, zero lens shift, and a centered principal point. Pixel coordinates use
+X right and +Y down.

## Ground-truth geometry conventions

- Blender world frame: right-handed; +X and +Y are horizontal, +Z is up; one
  Blender unit is treated as one meter.
- Native Blender camera frame: right-handed; +X right, +Y up, optical axis -Z.
- `poses.csv` stores `T_world_camera`, a camera-to-world pose. Translation is
  the camera center in Blender-world meters. Rotation maps camera-frame vectors
  into the Blender world frame.
- Quaternions are scalar-first `(w, x, y, z)`.
- No NED/ENU, OpenCV, COLMAP, or world-to-camera conversion is applied to saved
  ground truth.
- The pinhole projection frame uses +X right, +Y down, +Z forward. For a native
  Blender camera point, `(X_p, Y_p, Z_p) = (X_b, -Y_b, -Z_b)`. This basis
  relation is documented with `K` but is not applied to saved poses.
- Depth is deferred and disabled for the current baseline because it is not an
  SfM input. When restored, Blender depth must remain evaluation-only and its
  exact geometric meaning must be verified and documented.

COLMAP will later provide world-to-camera poses in its own reconstruction frame.
Monocular reconstruction has arbitrary global scale, rotation, and translation,
so estimated and Blender trajectories must be aligned with a Sim(3) transform
before metric comparison.

## Experiment configuration

The fixed baseline terrain is intentionally simple. It has adequate overlap,
viewpoint motion, nonuniform texture, and height variation for an initial SfM
test, but it is smooth and somewhat repetitive. Do not improve it preemptively;
first determine whether classical SfM succeeds.

Main run:

- Raster: 6 rows x 8 columns = 48 frames
- Horizontal step: 1.5 m between every consecutive frame
- Altitude: constant 12 m in Blender world coordinates
- Camera: fixed 5-degree X-axis tilt from nadir
- Resolution: 640x480
- Focal length: 35 mm
- Depth: disabled and deferred; it is not required by sparse SfM

## Completed and verified

- Minimal repository, documentation, configuration, collector, and validator
  are in place.
- SfM input and ground truth are physically separated in every run.
- A three-frame RGB-only smoke test completed successfully.
- Smoke-test validation confirmed correct frame count and dimensions, finite
  unit-quaternion camera-to-world poses, constant altitude, correct raster
  spacing, consistent `K`, disabled depth, and correct directory separation.
- The three smoke-test images were manually inspected: the camera views the
  terrain correctly, adjacent images strongly overlap, lateral motion is
  visible, and the images are usable as a controlled baseline.

## Current checkpoint: full baseline collection

The full 48-frame run has not yet been confirmed. The next action is for the
user to generate a fresh dataset using `config/trajectory.yaml`:

```bash
/Applications/Blender.app/Contents/MacOS/Blender \
  --background \
  --factory-startup \
  --python src/collect_data.py \
  -- \
  --config config/trajectory.yaml \
  --output data/run_001
```

`data/run_001` must be absent or empty because the collector refuses to mix or
overwrite runs.

Before proceeding, verify:

1. The automatic validator reports success.
2. Exactly 48 RGB PNGs exist; depth is disabled for this baseline.
3. The first, middle, and last RGB frames (`000000`, `000024`, `000047`) are
   visually sharp, show terrain, and overlap consistently with neighboring
   views.
4. `poses.csv` contains 48 valid poses and the explicit intrinsic matrix is
   unchanged.

Do not begin COLMAP until the user confirms this checkpoint.

## TODO

- [ ] Generate and validate the full 48-frame RGB baseline in `data/run_001`.
- [ ] Visually inspect frames `000000`, `000024`, and `000047` and confirm the
  complete image count.
- [ ] After user approval, introduce the minimal COLMAP sparse-SfM workflow.
- [ ] Record registered-camera count/fraction, sparse-point count, and
  reprojection error.
- [ ] Add explicit pose-convention conversion and Sim(3) trajectory alignment
  only after inspecting the sparse reconstruction.
- [ ] Return to Blender depth later. Restore a Blender 5.2-compatible depth
  export path, verify whether its values are viewing-ray range or optical-axis
  depth with a controlled geometric test, and keep it evaluation-only.
- [ ] Consider terrain texture or geometry improvements only if baseline SfM
  results show that the current terrain is limiting reconstruction.

## Work after full-dataset approval

Introduce the smallest useful COLMAP sparse-SfM pipeline incrementally:

1. Explain and run feature extraction using RGB and the known pinhole
   intrinsics.
2. Explain and run feature matching appropriate for the ordered raster.
3. Explain and run sparse mapping without exposing ground truth to COLMAP.
4. Inspect the sparse reconstruction before building evaluation machinery.
5. Measure registered-camera count/fraction, sparse-point count, and
   reprojection error.
6. Only then add explicit pose-convention conversion and Sim(3) trajectory
   alignment against Blender ground truth.

At each step, state the inputs, outputs, purpose, and coordinate frames. Keep
scripts direct and small; do not build a general pipeline framework.
