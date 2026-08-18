# Mars landing SfM experiment

## Goal

Use simulator ground truth to experimentally study monocular Structure from
Motion (SfM), and later use reconstructed terrain for landing-site selection.

## Initial pipeline

Simulator -> RGB sequence -> COLMAP -> estimated camera poses + reconstruction
-> Sim(3) alignment to simulator ground truth -> trajectory/reconstruction
evaluation -> terrain hazard analysis

## Current milestone

The 48-frame synthetic baseline has been collected and validated. The current
milestone is sparse SfM with COLMAP, using only RGB images and known intrinsics.

## V0 architecture and simulator choice

Classic Microsoft AirSim is not a practical V0 on the current Apple Silicon
Mac. AirSim has no prebuilt macOS environment; its documented macOS route
requires building Unreal Engine 4.27 and AirSim, and Apple Silicon is not an
officially supported path. That setup is too large and uncertain for this
3--4 day experiment.

V0 therefore uses Blender as a deterministic sensor-data generator:

1. `src/collect_data.py` creates a textured, non-planar terrain scene.
2. A calibrated pinhole camera follows the raster in
   `config/trajectory.yaml` without simulating a vehicle or controller.
3. Blender renders one RGB image per pose and, when enabled, a metric range
   EXR image.
4. SfM inputs and simulator ground truth are written to separate directories.

The config is deliberately JSON syntax inside a `.yaml` file. JSON is valid
YAML, and this lets Blender's bundled Python read it without PyYAML.

## Coordinate and pose conventions

No frame conversion is performed in V0; native Blender ground truth is saved.

- **World frame (`blender_world`)**: right-handed, +X right/east on the terrain,
  +Y forward/north, +Z up. Distances are meters because the scene uses one
  Blender unit per meter.
- **Camera frame (`blender_camera`)**: local +X is image-right, local +Y is
  image-up, and the optical/look direction is local -Z. The configured camera
  is rotated 5 degrees about its local/world-aligned X axis from exact nadir;
  that makes its optical axis point slightly toward world +Y.
- **Saved pose**: `ground_truth/poses.csv` stores `T_world_camera`, the
  camera-to-world pose.
  Its translation is the camera center expressed in `blender_world`; its
  rotation maps vectors from `blender_camera` into `blender_world`.
- **Quaternion ordering**: scalar-first `(w, x, y, z)`, matching Blender's
  `mathutils.Quaternion` attributes.
- **Handedness**: both saved world and camera frames use Blender's native
  right-handed convention. There is no NED/ENU conversion.
- **Depth**: `ground_truth/depth/*.exr` contains Blender's Z pass in scene units
  (meters). Despite the pass name, each value is **Euclidean range along the
  pixel's viewing ray** from the camera center to the nearest visible surface,
  not the surface's optical-axis coordinate. Away from the principal point,
  Euclidean range is larger than optical-axis depth. Background pixels may be
  infinite. No depth conversion is performed.

COLMAP will later report a **world-to-camera** transform, conventionally
`x_camera = R * x_world + t`, rather than the camera-to-world pose saved here.
It also uses an image convention with +X right, +Y down, +Z forward. We do not
convert anything yet: retaining native truth makes the eventual conversion and
Sim(3) alignment explicit and testable. Monocular SfM has arbitrary global
translation, rotation, and scale, so direct meter-for-meter pose subtraction
would be invalid before that alignment.

The intrinsic matrix uses normal raster/pinhole coordinates: pixel +X is right,
pixel +Y is down, and projection depth is positive forward. If a point has
native Blender camera coordinates `(X_b, Y_b, Z_b)`, the coordinates used only
in the pinhole projection equation are `(X_p, Y_p, Z_p) = (X_b, -Y_b, -Z_b)`.
Thus `[u, v, 1]^T ~ K [X_p/Z_p, Y_p/Z_p, 1]^T`. This fixed basis relation is
recorded with `K`; it is **not** applied to `ground_truth/poses.csv`.

## Install Blender

Download the Apple Silicon build of Blender 4.5 LTS from
<https://www.blender.org/download/> and move `Blender.app` to `/Applications`.
No Python packages are required for collection.

## Run

From the repository root:

```bash
/Applications/Blender.app/Contents/MacOS/Blender \
  --background --factory-startup \
  --python src/collect_data.py -- \
  --config config/trajectory.yaml --output data/run_001
```

For a quick first check, temporarily set `"rows": 2`, `"columns": 3`, and
`"save_depth": false` in the config. A full default run produces 48 frames.
Re-running against a non-empty output directory stops rather than mixing runs.

## Verify the collection

Run the built-in validator with system Python (Blender is not needed):

```bash
python3 src/collect_data.py --validate data/run_001
```

It checks image numbering and dimensions, pose count and frame IDs, finite
values, unit quaternions, constant altitude, expected raster step lengths, and
depth-file presence. Then visually inspect a few images:

```bash
open data/run_001/sfm_input/images/000000.png \
     data/run_001/sfm_input/images/000024.png \
     data/run_001/sfm_input/images/000047.png
```

The separation is deliberate:

```text
data/run_001/
├── sfm_input/
│   ├── images/000000.png ... 000047.png
│   └── camera_intrinsics.json
└── ground_truth/
    ├── depth/000000.exr ... 000047.exr
    ├── poses.csv
    ├── metadata.json
    └── terrain_mesh.ply
```

Only `sfm_input/images/` and the known calibration in
`sfm_input/camera_intrinsics.json` are future COLMAP inputs. Ground-truth poses,
depth, and mesh are evaluation-only and must never be supplied as reconstruction
inputs. The intrinsics file records the exact numeric matrix
`K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]`, with pixel +X right and +Y down.
Do not proceed to COLMAP until the validator passes and the images show sharp,
overlapping views of the terrain.

## Out of scope for now

- SLAM
- VIO
- ROS
- PX4
- flight control
- neural networks
- real-time onboard processing
- reconstruction evaluation
- landing-site detection

## COLMAP sparse SfM baseline

COLMAP receives only `data/run_001/sfm_input/images` and the known `PINHOLE`
calibration. Blender poses and mesh remain evaluation-only. Generated COLMAP
artifacts go under `results/colmap_run_001/`.

The baseline uses CPU SIFT, exhaustive matching, and incremental mapping with
the exact intrinsics held fixed. See `status.md` for the current checkpoint and
run the commands supplied with that milestone one at a time.

## Questions / Things I Need To Understand

- How does the simulator define camera pose?
- What coordinate convention does COLMAP use?
- Why is monocular SfM only recoverable up to a similarity transform?
- How much image overlap is required for reliable feature matching?
- How does camera baseline affect triangulation?
- How do I invert a camera-to-world pose into COLMAP's world-to-camera form?
- Why are optical-axis depth and Euclidean range different away from the image
  center?
