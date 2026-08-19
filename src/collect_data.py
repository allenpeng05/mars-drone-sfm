#!/usr/bin/env python3
"""Generate or validate a small nadir-camera SfM dataset.

Collection must run inside Blender because it imports ``bpy``. Validation uses
only the standard library and can run with ordinary Python.

Geometry saved by this script is deliberately native Blender geometry:

* world: right-handed, +X/+Y horizontal, +Z up, one unit = one meter;
* camera: local +X right, +Y up, optical axis -Z;
* pose: T_world_camera (camera-to-world), quaternion ordered w,x,y,z.

No NED, ENU, OpenCV, or COLMAP frame conversion happens here.
"""


from __future__ import annotations

import argparse
import csv
import json
import math
import os
from pathlib import Path
import struct
import sys


POSE_FIELDS = (
    "frame_id",
    "timestamp_s",
    "position_x_m",
    "position_y_m",
    "position_z_m",
    "quaternion_w",
    "quaternion_x",
    "quaternion_y",
    "quaternion_z",
)


def parse_args() -> argparse.Namespace:
    # Blender passes its own flags before "--". Ordinary Python does not.
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else sys.argv[1:]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config/trajectory.yaml"))
    parser.add_argument("--output", type=Path, default=Path("data/run_001"))
    parser.add_argument("--validate", type=Path, metavar="RUN_DIR")
    return parser.parse_args(argv)


def load_config(path: Path) -> dict:
    # JSON is a strict subset of YAML. Keeping the YAML file JSON-compatible
    # avoids adding PyYAML to Blender's isolated Python environment.
    with path.open(encoding="utf-8") as handle:
        return json.load(handle)


def raster_positions(config: dict) -> list[tuple[float, float, float]]:
    trajectory = config["trajectory"]
    rows = int(trajectory["rows"])
    columns = int(trajectory["columns"])
    dx = float(trajectory["spacing_x_m"])
    dy = float(trajectory["spacing_y_m"])
    z = float(trajectory["altitude_m"])
    if rows < 1 or columns < 1 or dx <= 0 or dy <= 0 or z <= 0:
        raise ValueError("rows/columns must be positive and spacing/altitude > 0")

    # Center the raster at the world origin. Alternate X direction on each row
    # (a boustrophedon path) so there are no long jumps between rows.
    x0 = -0.5 * (columns - 1) * dx
    y0 = -0.5 * (rows - 1) * dy
    positions = []
    for row in range(rows):
        column_order = range(columns) if row % 2 == 0 else range(columns - 1, -1, -1)
        for column in column_order:
            positions.append((x0 + column * dx, y0 + row * dy, z))
    return positions


def png_dimensions(path: Path) -> tuple[int, int]:
    with path.open("rb") as handle:
        header = handle.read(24)
    if len(header) != 24 or header[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError(f"not a valid PNG: {path}")
    return struct.unpack(">II", header[16:24])


def validate_run(run_dir: Path) -> None:
    metadata_path = run_dir / "ground_truth" / "metadata.json"
    poses_path = run_dir / "ground_truth" / "poses.csv"
    intrinsics_path = run_dir / "sfm_input" / "camera_intrinsics.json"
    if not metadata_path.is_file() or not poses_path.is_file() or not intrinsics_path.is_file():
        raise ValueError("run is missing ground truth or camera_intrinsics.json")
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    intrinsics = json.loads(intrinsics_path.read_text(encoding="utf-8"))
    expected_count = int(metadata["frame_count"])
    expected_size = (int(intrinsics["width_px"]), int(intrinsics["height_px"]))

    k = intrinsics["K"]
    if len(k) != 3 or any(len(row) != 3 for row in k):
        raise ValueError("K must be an explicit 3x3 matrix")
    if (
        k[0][0] != intrinsics["fx_px"]
        or k[1][1] != intrinsics["fy_px"]
        or k[0][1] != 0.0
        or k[1][0] != 0.0
        or k[0][2] != intrinsics["cx_px"]
        or k[1][2] != intrinsics["cy_px"]
        or k[2] != [0.0, 0.0, 1.0]
    ):
        raise ValueError("K entries do not match the named pinhole intrinsic values")

    images = sorted((run_dir / "sfm_input" / "images").glob("*.png"))
    expected_names = [f"{index:06d}.png" for index in range(expected_count)]
    if [path.name for path in images] != expected_names:
        raise ValueError("RGB files are missing, extra, or not consecutively numbered")
    sizes = {png_dimensions(path) for path in images}
    if sizes != {expected_size}:
        raise ValueError(f"unexpected RGB dimensions: {sorted(sizes)}")

    with poses_path.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        if tuple(reader.fieldnames or ()) != POSE_FIELDS:
            raise ValueError(f"unexpected poses.csv fields: {reader.fieldnames}")
        rows = list(reader)
    if len(rows) != expected_count:
        raise ValueError(f"expected {expected_count} poses, found {len(rows)}")

    xyz = []
    for index, row in enumerate(rows):
        if int(row["frame_id"]) != index:
            raise ValueError(f"unexpected frame ID at CSV row {index + 2}")
        values = [float(row[field]) for field in POSE_FIELDS[1:]]
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f"non-finite pose value in frame {index}")
        q = values[4:8]
        q_norm = math.sqrt(sum(value * value for value in q))
        if abs(q_norm - 1.0) > 1e-5:
            raise ValueError(f"quaternion in frame {index} has norm {q_norm}")
        xyz.append(tuple(values[1:4]))

    z_values = [point[2] for point in xyz]
    if max(z_values) - min(z_values) > 1e-6:
        raise ValueError("expected a constant-altitude trajectory")
    steps = [math.dist(a, b) for a, b in zip(xyz, xyz[1:])]
    expected_steps = {
        float(metadata["trajectory"]["spacing_x_m"]),
        float(metadata["trajectory"]["spacing_y_m"]),
    }
    for index, step in enumerate(steps):
        if not any(abs(step - expected) < 1e-6 for expected in expected_steps):
            raise ValueError(f"unexpected step {step:.6f} m after frame {index}")

    if metadata["depth"]["enabled"]:
        depth = sorted((run_dir / "ground_truth" / "depth").glob("*.exr"))
        expected_depth = [f"{index:06d}.exr" for index in range(expected_count)]
        if [path.name for path in depth] != expected_depth:
            raise ValueError("depth files are missing, extra, or not consecutively numbered")

    print(f"PASS: {expected_count} RGB frames at {expected_size[0]}x{expected_size[1]}")
    print(f"PASS: {len(rows)} finite, unit-quaternion camera-to-world poses")
    print(f"PASS: constant altitude {z_values[0]:.3f} m; raster steps are as configured")
    print("PASS: explicit 3x3 K is internally consistent")
    print(f"PASS: depth {'present' if metadata['depth']['enabled'] else 'disabled by config'}")
    if not (run_dir / "ground_truth" / "terrain_mesh.ply").is_file():
        raise ValueError("ground-truth terrain_mesh.ply is missing")
    print("PASS: SfM inputs and evaluation-only ground truth are separated")


def terrain_height(x: float, y: float) -> float:
    """A deterministic smooth height field in meters."""
    return (
        0.45 * math.sin(0.31 * x) * math.cos(0.27 * y)
        + 0.18 * math.sin(0.83 * x + 0.47 * y)
        + 0.08 * math.cos(1.71 * x - 1.13 * y)
    )


def create_scene(config: dict, positions: list[tuple[float, float, float]]):
    import bpy

    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    for datablocks in (bpy.data.meshes, bpy.data.curves, bpy.data.materials, bpy.data.cameras, bpy.data.lights):
        # Only remove orphaned defaults; objects created below own their blocks.
        for block in list(datablocks):
            if block.users == 0:
                datablocks.remove(block)

    trajectory = config["trajectory"]
    margin = 10.0
    half_x = 0.5 * (int(trajectory["columns"]) - 1) * float(trajectory["spacing_x_m"]) + margin
    half_y = 0.5 * (int(trajectory["rows"]) - 1) * float(trajectory["spacing_y_m"]) + margin
    grid_n = 81
    vertices = []
    faces = []
    for iy in range(grid_n):
        y = -half_y + 2.0 * half_y * iy / (grid_n - 1)
        for ix in range(grid_n):
            x = -half_x + 2.0 * half_x * ix / (grid_n - 1)
            vertices.append((x, y, terrain_height(x, y)))
    for iy in range(grid_n - 1):
        for ix in range(grid_n - 1):
            a = iy * grid_n + ix
            faces.append((a, a + 1, a + grid_n + 1, a + grid_n))
    mesh = bpy.data.meshes.new("terrain_mesh")
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    terrain = bpy.data.objects.new("terrain", mesh)
    bpy.context.collection.objects.link(terrain)

    material = bpy.data.materials.new("terrain_material")
    material.use_nodes = True
    nodes = material.node_tree.nodes
    links = material.node_tree.links
    for node in list(nodes):
        nodes.remove(node)
    output = nodes.new("ShaderNodeOutputMaterial")
    shader = nodes.new("ShaderNodeBsdfPrincipled")
    coordinates = nodes.new("ShaderNodeTexCoord")
    shader.inputs["Roughness"].default_value = 0.9

    appearance = config.get("appearance", {"type": "baseline"})
    appearance_type = appearance.get("type", "baseline")
    if appearance_type == "baseline":
        noise = nodes.new("ShaderNodeTexNoise")
        ramp = nodes.new("ShaderNodeValToRGB")
        noise.inputs["Scale"].default_value = 24.0
        noise.inputs["Detail"].default_value = 7.0
        noise.inputs["Roughness"].default_value = 0.75
        ramp.color_ramp.elements[0].color = (0.035, 0.012, 0.006, 1.0)
        ramp.color_ramp.elements[1].color = (0.42, 0.10, 0.025, 1.0)
        middle = ramp.color_ramp.elements.new(0.53)
        middle.color = (0.14, 0.035, 0.012, 1.0)
        links.new(coordinates.outputs["Generated"], noise.inputs["Vector"])
        links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
        links.new(ramp.outputs["Color"], shader.inputs["Base Color"])
    elif appearance_type == "multiscale_v1":
        # Generated coordinates are fixed to the terrain, so these patterns are
        # stable across views. Coarse noise preserves large-scale variation;
        # fine noise creates local gradients at SIFT-relevant image scales.
        coarse = nodes.new("ShaderNodeTexNoise")
        coarse.inputs["Scale"].default_value = float(appearance["coarse_scale"])
        coarse.inputs["Detail"].default_value = 5.0
        coarse.inputs["Roughness"].default_value = 0.7
        fine = nodes.new("ShaderNodeTexNoise")
        fine.inputs["Scale"].default_value = float(appearance["fine_scale"])
        fine.inputs["Detail"].default_value = 2.0
        fine.inputs["Roughness"].default_value = 0.65
        mix_noise = nodes.new("ShaderNodeMixRGB")
        mix_noise.blend_type = "MULTIPLY"
        mix_noise.inputs[0].default_value = 0.72

        ramp = nodes.new("ShaderNodeValToRGB")
        ramp.color_ramp.elements[0].position = 0.20
        ramp.color_ramp.elements[0].color = (0.012, 0.004, 0.002, 1.0)
        ramp.color_ramp.elements[1].position = 0.68
        ramp.color_ramp.elements[1].color = (0.62, 0.20, 0.045, 1.0)
        middle = ramp.color_ramp.elements.new(0.43)
        middle.color = (0.11, 0.022, 0.006, 1.0)

        # Irregular Voronoi boundaries add sharp, non-periodic junctions. These
        # are appearance-only albedo marks; terrain geometry is unchanged.
        voronoi = nodes.new("ShaderNodeTexVoronoi")
        voronoi.distance = "EUCLIDEAN"
        voronoi.feature = "DISTANCE_TO_EDGE"
        voronoi.inputs["Scale"].default_value = float(appearance["edge_scale"])
        edge_mask = nodes.new("ShaderNodeMath")
        edge_mask.operation = "LESS_THAN"
        edge_mask.inputs[1].default_value = float(appearance["edge_width"])
        edge_mix = nodes.new("ShaderNodeMixRGB")
        edge_mix.blend_type = "MIX"
        edge_mix.inputs[2].default_value = (0.006, 0.002, 0.001, 1.0)

        links.new(coordinates.outputs["Generated"], coarse.inputs["Vector"])
        links.new(coordinates.outputs["Generated"], fine.inputs["Vector"])
        links.new(coarse.outputs["Fac"], mix_noise.inputs[1])
        links.new(fine.outputs["Fac"], mix_noise.inputs[2])
        links.new(mix_noise.outputs["Color"], ramp.inputs["Fac"])
        links.new(coordinates.outputs["Generated"], voronoi.inputs["Vector"])
        links.new(voronoi.outputs["Distance"], edge_mask.inputs[0])
        links.new(edge_mask.outputs[0], edge_mix.inputs[0])
        links.new(ramp.outputs["Color"], edge_mix.inputs[1])
        links.new(edge_mix.outputs["Color"], shader.inputs["Base Color"])
    else:
        raise ValueError(f"unknown appearance type: {appearance_type}")

    links.new(shader.outputs["BSDF"], output.inputs["Surface"])
    terrain.data.materials.append(material)

    light_data = bpy.data.lights.new("sun", type="SUN")
    light_data.energy = 3.0
    light = bpy.data.objects.new("sun", light_data)
    bpy.context.collection.objects.link(light)
    light.rotation_euler = (math.radians(25), math.radians(-20), math.radians(25))

    camera_config = config["camera"]
    camera_data = bpy.data.cameras.new("nadir_camera")
    camera_data.type = "PERSP"
    camera_data.lens = float(camera_config["focal_length_mm"])
    camera_data.sensor_width = float(camera_config["sensor_width_mm"])
    camera_data.sensor_fit = "HORIZONTAL"
    camera_data.shift_x = 0.0
    camera_data.shift_y = 0.0
    camera_data.clip_start = float(camera_config["clip_start_m"])
    camera_data.clip_end = float(camera_config["clip_end_m"])
    camera = bpy.data.objects.new("nadir_camera", camera_data)
    bpy.context.collection.objects.link(camera)
    # A Blender camera looks along local -Z. Rotation about X by +tilt moves the
    # optical axis slightly toward world +Y while retaining a mostly nadir view.
    # This is T_world_camera rotation, not a world-to-camera rotation.
    camera.rotation_mode = "QUATERNION"
    tilt_x_rad = math.radians(float(trajectory["tilt_x_deg"]))
    camera.rotation_quaternion = (
        math.cos(tilt_x_rad / 2.0),
        math.sin(tilt_x_rad / 2.0),
        0.0,
        0.0,
    )
    camera.location = positions[0]
    bpy.context.scene.camera = camera

    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.length_unit = "METERS"
    scene.unit_settings.scale_length = 1.0
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x = int(camera_config["width_px"])
    scene.render.resolution_y = int(camera_config["height_px"])
    scene.render.resolution_percentage = 100
    scene.render.pixel_aspect_x = 1.0
    scene.render.pixel_aspect_y = 1.0
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.film_transparent = False
    scene.render.image_settings.color_depth = "8"
    scene.render.resolution_percentage = 100
    scene.world.color = (0.025, 0.018, 0.015)
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.use_file_extension = True
    return scene, camera


def configure_depth(scene, depth_dir: Path):
    import bpy

    scene.view_layers[0].use_pass_z = True
    scene.use_nodes = True
    nodes = scene.node_tree.nodes
    links = scene.node_tree.links
    nodes.clear()
    render_layers = nodes.new("CompositorNodeRLayers")
    output = nodes.new("CompositorNodeOutputFile")
    output.name = "metric_depth_output"
    output.base_path = str(depth_dir.resolve())
    output.format.file_format = "OPEN_EXR"
    output.format.color_mode = "BW"
    output.format.color_depth = "32"
    links.new(render_layers.outputs["Depth"], output.inputs[0])
    return output


def write_intrinsics(sfm_dir: Path, scene, camera) -> None:
    """Save K computed from the actual Blender camera and render settings.

    This V0 deliberately enforces horizontal sensor fit, square pixels, zero
    lens shift, and 100% resolution. Under those conditions fx == fy and the
    principal point is the image center. Refuse other settings rather than
    silently applying a more general calibration formula.
    """
    camera_data = camera.data
    render = scene.render
    if (
        camera_data.sensor_fit != "HORIZONTAL"
        or camera_data.shift_x != 0.0
        or camera_data.shift_y != 0.0
        or render.pixel_aspect_x != render.pixel_aspect_y
        or render.resolution_percentage != 100
    ):
        raise ValueError("V0 K calculation requires horizontal fit, square pixels, zero shift, and 100% scale")
    width = int(render.resolution_x)
    height = int(render.resolution_y)
    fx = float(camera_data.lens) / float(camera_data.sensor_width) * width
    # Square pixels and horizontal sensor fit imply fx == fy.
    cx = width / 2.0
    cy = height / 2.0
    intrinsics = {
        "format_version": 1,
        "model": "PINHOLE",
        "width_px": width,
        "height_px": height,
        "K": [[fx, 0.0, cx], [0.0, fx, cy], [0.0, 0.0, 1.0]],
        "fx_px": fx,
        "fy_px": fx,
        "cx_px": cx,
        "cy_px": cy,
        "skew": 0.0,
        "distortion": "none",
        "pixel_coordinates": "+X right, +Y down, origin at top-left image corner",
        "projection_equation": "[u,v,1]^T ~ K [X_p/Z_p,Y_p/Z_p,1]^T",
        "projection_camera_frame": "right-handed: +X right, +Y down, +Z forward",
        "projection_from_blender_camera": "(X_p,Y_p,Z_p)=(X_b,-Y_b,-Z_b); poses remain unconverted",
        "colmap_camera_params_order": "fx,fy,cx,cy",
        "source_blender_settings": {
            "focal_length_mm": float(camera_data.lens),
            "sensor_width_mm": float(camera_data.sensor_width),
            "sensor_fit": camera_data.sensor_fit,
            "shift_x": float(camera_data.shift_x),
            "shift_y": float(camera_data.shift_y),
            "resolution_percentage": int(render.resolution_percentage),
            "pixel_aspect_x": float(render.pixel_aspect_x),
            "pixel_aspect_y": float(render.pixel_aspect_y),
        },
    }
    (sfm_dir / "camera_intrinsics.json").write_text(
        json.dumps(intrinsics, indent=2) + "\n", encoding="utf-8"
    )


def write_ground_truth_metadata(ground_truth_dir: Path, config: dict, frame_count: int) -> None:
    metadata = {
        "format_version": 1,
        "generator": "Blender",
        "frame_count": frame_count,
        "pose": {
            "transform": "T_world_camera (camera-to-world)",
            "world_frame": "Blender native, right-handed: +X horizontal, +Y horizontal, +Z up",
            "camera_frame": "Blender native, right-handed: +X right, +Y up, optical axis -Z",
            "translation_units": "meters (one Blender unit is treated as one meter)",
            "quaternion_order": "w,x,y,z",
            "conversion_applied": "none",
        },
        "trajectory": config["trajectory"],
        "appearance": config.get("appearance", {"type": "baseline"}),
        "depth": {
            "enabled": bool(config["render"]["save_depth"]),
            "quantity": "euclidean_range_along_viewing_ray",
            "not_quantity": "optical_axis_depth",
            "format": "32-bit OpenEXR Blender Z pass",
            "units": "meters",
            "conversion_applied": "none",
            "background": "may be +infinity when no surface is visible",
        },
    }
    (ground_truth_dir / "metadata.json").write_text(
        json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
    )


def write_terrain_ply(path: Path, terrain) -> None:
    """Write the native Blender-world terrain mesh as an ASCII PLY file."""
    mesh = terrain.data
    with path.open("w", encoding="ascii", newline="\n") as handle:
        handle.write("ply\nformat ascii 1.0\n")
        handle.write("comment coordinates: native Blender world, meters, right-handed +Z up\n")
        handle.write(f"element vertex {len(mesh.vertices)}\n")
        handle.write("property float x\nproperty float y\nproperty float z\n")
        handle.write(f"element face {len(mesh.polygons)}\n")
        handle.write("property list uchar int vertex_indices\nend_header\n")
        for vertex in mesh.vertices:
            world_vertex = terrain.matrix_world @ vertex.co
            handle.write(f"{world_vertex.x:.9f} {world_vertex.y:.9f} {world_vertex.z:.9f}\n")
        for polygon in mesh.polygons:
            indices = " ".join(str(index) for index in polygon.vertices)
            handle.write(f"{len(polygon.vertices)} {indices}\n")


def collect(config_path: Path, run_dir: Path) -> None:
    try:
        import bpy
    except ImportError as error:
        raise SystemExit(
            "Collection must run inside Blender. See the exact command in README.md."
        ) from error

    config = load_config(config_path)
    positions = raster_positions(config)
    if run_dir.exists() and any(run_dir.iterdir()):
        raise SystemExit(f"Refusing to mix data into non-empty directory: {run_dir}")
    sfm_dir = run_dir / "sfm_input"
    ground_truth_dir = run_dir / "ground_truth"
    image_dir = sfm_dir / "images"
    depth_dir = ground_truth_dir / "depth"
    image_dir.mkdir(parents=True, exist_ok=True)
    ground_truth_dir.mkdir(parents=True, exist_ok=True)
    save_depth = bool(config["render"]["save_depth"])
    if save_depth:
        depth_dir.mkdir(parents=True, exist_ok=True)

    scene, camera = create_scene(config, positions)
    depth_output = configure_depth(scene, depth_dir) if save_depth else None
    write_intrinsics(sfm_dir, scene, camera)
    write_ground_truth_metadata(ground_truth_dir, config, len(positions))
    write_terrain_ply(ground_truth_dir / "terrain_mesh.ply", bpy.data.objects["terrain"])
    capture_hz = float(config["trajectory"]["capture_hz"])
    if capture_hz <= 0:
        raise ValueError("capture_hz must be positive")

    with (ground_truth_dir / "poses.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=POSE_FIELDS)
        writer.writeheader()
        for frame_id, position in enumerate(positions):
            scene.frame_set(frame_id + 1)
            camera.location = position
            bpy.context.view_layer.update()
            scene.render.filepath = str((image_dir / f"{frame_id:06d}.png").resolve())
            if depth_output is not None:
                depth_output.file_slots[0].path = f"frame_{frame_id:06d}_"
            bpy.ops.render.render(write_still=True)

            if depth_output is not None:
                candidates = list(depth_dir.glob(f"frame_{frame_id:06d}_*.exr"))
                if len(candidates) != 1:
                    raise RuntimeError(f"expected one depth render for frame {frame_id}, got {candidates}")
                os.replace(candidates[0], depth_dir / f"{frame_id:06d}.exr")

            # matrix_world is T_world_camera. Decomposing it yields the camera
            # center in world meters and rotation camera->world. We save the
            # native scalar-first quaternion; there is no hidden inversion.
            translation, quaternion, _ = camera.matrix_world.decompose()
            writer.writerow(
                {
                    "frame_id": frame_id,
                    "timestamp_s": f"{frame_id / capture_hz:.9f}",
                    "position_x_m": f"{translation.x:.9f}",
                    "position_y_m": f"{translation.y:.9f}",
                    "position_z_m": f"{translation.z:.9f}",
                    "quaternion_w": f"{quaternion.w:.12f}",
                    "quaternion_x": f"{quaternion.x:.12f}",
                    "quaternion_y": f"{quaternion.y:.12f}",
                    "quaternion_z": f"{quaternion.z:.12f}",
                }
            )
            handle.flush()
            print(f"[{frame_id + 1:02d}/{len(positions):02d}] {scene.render.filepath}")

    print(f"Collection complete: {run_dir.resolve()}")
    validate_run(run_dir)


def main() -> None:
    args = parse_args()
    if args.validate is not None:
        validate_run(args.validate)
    else:
        collect(args.config, args.output)


if __name__ == "__main__":
    main()
