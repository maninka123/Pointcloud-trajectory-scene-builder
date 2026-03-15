import json
from pathlib import Path

import numpy as np
import open3d as o3d
import plotly.graph_objects as go
from PIL import Image, ImageDraw


ROOT = Path(__file__).resolve().parent
DEFAULT_CONFIG_PATH = ROOT / "scene_layout_example.json"
STATIC_IMAGE_SIZE = (1800, 1300)
TRAJECTORY_BINS = 900
TRAJECTORY_SMOOTHING_WINDOW = 17
TRAJECTORY_MAJOR_SEGMENT_RATIO = 0.5


def load_json(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def load_point_cloud_points(path: Path) -> np.ndarray:
    cloud = o3d.io.read_point_cloud(str(path))
    points = np.asarray(cloud.points)
    if points.size:
        return points.astype(np.float64)

    mesh = o3d.io.read_triangle_mesh(str(path))
    points = np.asarray(mesh.vertices)
    if points.size == 0:
        raise ValueError(f"No point or mesh vertices found in {path}")
    return points.astype(np.float64)


def load_trajectory(path: Path) -> np.ndarray:
    rows = []
    with path.open("r", encoding="utf-8") as handle:
        for line in handle:
            stripped = line.strip()
            if not stripped or stripped.startswith("%"):
                continue
            parts = stripped.split()
            if len(parts) < 4:
                continue
            rows.append((float(parts[1]), float(parts[2]), float(parts[3])))
    trajectory = np.asarray(rows, dtype=np.float64)
    if trajectory.size == 0:
        raise ValueError(f"No trajectory samples were loaded from {path}")
    return trajectory


def downsample_points(points: np.ndarray, max_points: int) -> np.ndarray:
    if len(points) <= max_points:
        return points
    step = max(1, len(points) // max_points)
    return points[::step]


def moving_average(values: np.ndarray, window: int) -> np.ndarray:
    if len(values) == 0 or window <= 1:
        return values
    if window % 2 == 0:
        window += 1
    pad = window // 2
    padded = np.pad(values, (pad, pad), mode="edge")
    kernel = np.ones(window, dtype=np.float64) / window
    return np.convolve(padded, kernel, mode="valid")


def split_trajectory_passes(
    trajectory: np.ndarray,
    major_segment_ratio: float = TRAJECTORY_MAJOR_SEGMENT_RATIO,
) -> tuple[list[np.ndarray], list[np.ndarray], np.ndarray, np.ndarray]:
    center = trajectory.mean(axis=0)
    centered = trajectory - center
    _, _, vt = np.linalg.svd(centered, full_matrices=False)
    local = centered @ vt.T
    axis_0 = local[:, 0]
    diff = np.diff(axis_0)
    kernel_size = 21
    kernel = np.ones(kernel_size, dtype=np.float64) / kernel_size
    smooth_diff = np.convolve(
        np.pad(diff, (kernel_size // 2, kernel_size // 2), mode="edge"),
        kernel,
        mode="valid",
    )
    direction = np.sign(smooth_diff)
    if len(direction) == 0:
        raise ValueError("Trajectory is too short to split into passes")
    for i in range(1, len(direction)):
        if direction[i] == 0:
            direction[i] = direction[i - 1]
    if direction[0] == 0:
        direction[0] = 1

    change_points = np.where(direction[1:] != direction[:-1])[0] + 1
    segments = np.split(np.arange(len(axis_0)), change_points)
    full_span = axis_0.max() - axis_0.min()
    min_major_span = full_span * major_segment_ratio

    upward_passes = []
    downward_passes = []
    for segment in segments:
        start = segment[0]
        end = segment[-1]
        segment_local = local[segment]
        span = abs(axis_0[end] - axis_0[start])
        if span < min_major_span:
            continue
        if axis_0[end] > axis_0[start]:
            upward_passes.append(segment_local)
        else:
            downward_passes.append(segment_local[::-1])

    if not upward_passes or not downward_passes:
        raise ValueError("Could not identify both upward and downward trajectory passes")
    return upward_passes, downward_passes, vt, center


def average_passes(
    passes: list[np.ndarray],
    vt: np.ndarray,
    center: np.ndarray,
    num_bins: int = TRAJECTORY_BINS,
    smoothing_window: int = TRAJECTORY_SMOOTHING_WINDOW,
) -> np.ndarray:
    stacked = np.vstack(passes)
    axis_0 = stacked[:, 0]
    bins = np.linspace(axis_0.min(), axis_0.max(), num_bins + 1)

    centers = []
    for i in range(num_bins):
        samples = []
        left = bins[i]
        right = bins[i + 1]
        for segment in passes:
            mask = (segment[:, 0] >= left) & (segment[:, 0] < right if i < num_bins - 1 else segment[:, 0] <= right)
            selected = segment[mask]
            if len(selected) == 0:
                continue
            samples.append(np.median(selected, axis=0))
        if not samples:
            continue
        centers.append(np.median(np.vstack(samples), axis=0))

    averaged_local = np.asarray(centers, dtype=np.float64)
    if len(averaged_local) == 0:
        raise ValueError("Could not average trajectory passes")

    for axis in range(3):
        averaged_local[:, axis] = moving_average(averaged_local[:, axis], smoothing_window)
    return averaged_local @ vt + center


def euler_rotation_matrix(rotation_deg: dict) -> np.ndarray:
    yaw = np.deg2rad(rotation_deg.get("yaw", 0.0))
    pitch = np.deg2rad(rotation_deg.get("pitch", 0.0))
    roll = np.deg2rad(rotation_deg.get("roll", 0.0))

    rz = np.array(
        [
            [np.cos(yaw), -np.sin(yaw), 0.0],
            [np.sin(yaw), np.cos(yaw), 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    ry = np.array(
        [
            [np.cos(pitch), 0.0, np.sin(pitch)],
            [0.0, 1.0, 0.0],
            [-np.sin(pitch), 0.0, np.cos(pitch)],
        ]
    )
    rx = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, np.cos(roll), -np.sin(roll)],
            [0.0, np.sin(roll), np.cos(roll)],
        ]
    )
    return rz @ ry @ rx


def build_uniform_colors(count: int, rgb: list[int]) -> np.ndarray:
    color = np.asarray(rgb, dtype=np.float64) / 255.0
    return np.repeat(color[None, :], count, axis=0)


def base_cloud_colors(count: int) -> np.ndarray:
    return build_uniform_colors(count, [226, 230, 224])


def prepare_object_points(points: np.ndarray, object_config: dict) -> np.ndarray:
    scale = float(object_config.get("scale", 1.0))
    scaled = points * scale
    base_rotation = euler_rotation_matrix(object_config.get("base_rotation_deg", {}))
    rotated = scaled @ base_rotation.T

    pivot_mode = object_config.get("pivot_mode", "bottom_center")
    if pivot_mode == "bottom_center":
        mins = rotated.min(axis=0)
        maxs = rotated.max(axis=0)
        pivot = np.array([(mins[0] + maxs[0]) / 2.0, (mins[1] + maxs[1]) / 2.0, mins[2]])
    elif pivot_mode == "center":
        pivot = rotated.mean(axis=0)
    else:
        raise ValueError(f"Unsupported pivot_mode: {pivot_mode}")

    return rotated - pivot


def clamp_index(index: int, length: int) -> int:
    return max(0, min(length - 1, index))


def resolve_anchor_index(anchor: str, fraction: float, trajectory_length: int) -> int:
    if anchor == "trajectory_start":
        return 0
    if anchor == "trajectory_end":
        return trajectory_length - 1
    if anchor == "trajectory_fraction":
        return clamp_index(int(round(fraction * (trajectory_length - 1))), trajectory_length)
    raise ValueError(f"Unsupported anchor: {anchor}")


def resolve_anchor_point(placement: dict, trajectory: np.ndarray) -> tuple[np.ndarray, int]:
    anchor = placement.get("anchor", "explicit")
    if anchor == "explicit":
        position = np.asarray(placement.get("position", [0.0, 0.0, 0.0]), dtype=np.float64)
        return position, -1

    index = resolve_anchor_index(anchor, float(placement.get("fraction", 0.0)), len(trajectory))
    position = trajectory[index].copy()
    offset = np.asarray(placement.get("offset", [0.0, 0.0, 0.0]), dtype=np.float64)
    return position + offset, index


def trajectory_tangent(trajectory: np.ndarray, index: int) -> np.ndarray:
    if index < 0:
        return np.array([1.0, 0.0, 0.0], dtype=np.float64)
    left = max(0, index - 8)
    right = min(len(trajectory) - 1, index + 8)
    tangent = trajectory[right] - trajectory[left]
    norm = np.linalg.norm(tangent)
    if norm < 1e-9:
        return np.array([1.0, 0.0, 0.0], dtype=np.float64)
    return tangent / norm


def direction_to_rotation_deg(direction: np.ndarray) -> dict:
    horizontal = np.hypot(direction[0], direction[1])
    yaw = np.rad2deg(np.arctan2(direction[1], direction[0]))
    pitch = np.rad2deg(np.arctan2(direction[2], max(horizontal, 1e-9)))
    return {"yaw": float(yaw), "pitch": float(pitch), "roll": 0.0}


def combine_rotations(primary: dict, secondary: dict) -> np.ndarray:
    return euler_rotation_matrix(primary) @ euler_rotation_matrix(secondary)


def estimate_ground_z(
    base_points: np.ndarray,
    xy_position: np.ndarray,
    radius: float,
    percentile: float,
) -> float:
    delta_xy = base_points[:, :2] - xy_position[:2]
    distances = np.hypot(delta_xy[:, 0], delta_xy[:, 1])
    nearby = base_points[distances <= radius]
    if len(nearby) == 0:
        return float(base_points[np.argmin(distances), 2])
    return float(np.percentile(nearby[:, 2], percentile))


def transform_object(
    object_points: np.ndarray,
    object_config: dict,
    trajectory: np.ndarray,
    base_points: np.ndarray,
    rng: np.random.Generator,
) -> tuple[np.ndarray, dict]:
    placement = object_config.get("placement", {})
    target_position, anchor_index = resolve_anchor_point(placement, trajectory)

    if placement.get("snap_to_ground", False):
        target_position[2] = estimate_ground_z(
            base_points=base_points,
            xy_position=target_position,
            radius=float(placement.get("ground_search_radius", 1.2)),
            percentile=float(placement.get("ground_percentile", 5.0)),
        ) + float(placement.get("ground_offset", 0.0))

    primary_rotation = {"yaw": 0.0, "pitch": 0.0, "roll": 0.0}
    if "look_at" in placement:
        look_at = np.asarray(placement["look_at"], dtype=np.float64)
        direction = look_at - target_position
        if np.linalg.norm(direction) > 1e-9:
            primary_rotation = direction_to_rotation_deg(direction / np.linalg.norm(direction))
    elif placement.get("align_to_trajectory", False) and anchor_index >= 0:
        primary_rotation = direction_to_rotation_deg(trajectory_tangent(trajectory, anchor_index))

    manual_rotation = placement.get("rotation_deg", {})
    rotation_matrix = combine_rotations(primary_rotation, manual_rotation)
    transformed = object_points @ rotation_matrix.T
    transformed += target_position

    noise_std = float(object_config.get("noise_std", 0.0))
    if noise_std > 0.0:
        transformed += rng.normal(0.0, noise_std, size=transformed.shape)

    metadata = {
        "name": object_config["name"],
        "source": object_config["source"],
        "resolved_position": target_position.tolist(),
        "primary_rotation_deg": primary_rotation,
        "manual_rotation_deg": manual_rotation,
        "anchor_index": anchor_index,
        "noise_std": noise_std,
    }
    return transformed, metadata


def compute_plot_limits(point_sets: list[np.ndarray]) -> tuple[tuple[float, float], ...]:
    combined = np.vstack(point_sets)
    mins = combined.min(axis=0)
    maxs = combined.max(axis=0)
    center = (mins + maxs) / 2.0
    radius = (maxs - mins).max() / 2.0
    radius += max(radius * 0.05, 1.0)
    return tuple((center[i] - radius, center[i] + radius) for i in range(3))


def rotation_matrix(elev_deg: float, azim_deg: float) -> np.ndarray:
    elev = np.deg2rad(elev_deg)
    azim = np.deg2rad(azim_deg)
    rot_z = np.array(
        [
            [np.cos(azim), -np.sin(azim), 0.0],
            [np.sin(azim), np.cos(azim), 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    rot_x = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, np.cos(elev), -np.sin(elev)],
            [0.0, np.sin(elev), np.cos(elev)],
        ]
    )
    return rot_x @ rot_z


def project_points(points: np.ndarray, elev_deg: float = 24.0, azim_deg: float = 132.0) -> tuple[np.ndarray, np.ndarray]:
    centered = points - points.mean(axis=0)
    rotated = centered @ rotation_matrix(elev_deg, azim_deg).T
    return rotated[:, :2], rotated[:, 2]


def normalize_to_canvas(projected: np.ndarray, image_size: tuple[int, int], padding: int = 90) -> np.ndarray:
    width, height = image_size
    mins = projected.min(axis=0)
    maxs = projected.max(axis=0)
    span = np.maximum(maxs - mins, 1e-6)
    scale = min((width - 2 * padding) / span[0], (height - 2 * padding) / span[1])
    coords = (projected - mins) * scale
    coords[:, 0] += padding
    coords[:, 1] += padding
    coords[:, 1] = height - coords[:, 1]
    return coords


def create_preview_png(
    output_path: Path,
    base_points: np.ndarray,
    base_colors: np.ndarray,
    object_entries: list[dict],
    trajectory_entries: list[dict],
    preview_max_points: int,
) -> None:
    sampled_base = downsample_points(base_points, preview_max_points)
    sampled_base_colors = downsample_points(base_colors, preview_max_points)

    all_points = [sampled_base]
    all_colors = [sampled_base_colors]
    trajectory_lengths = []
    for entry in object_entries:
        sampled = downsample_points(entry["points"], int(entry["preview_max_points"]))
        colors = downsample_points(entry["colors"], int(entry["preview_max_points"]))
        all_points.append(sampled)
        all_colors.append(colors)
    for entry in trajectory_entries:
        all_points.append(entry["points"])
        all_colors.append(entry["colors"])
        trajectory_lengths.append(len(entry["points"]))

    stacked_points = np.vstack(all_points)
    projected, depth = project_points(stacked_points)
    canvas = normalize_to_canvas(projected, STATIC_IMAGE_SIZE)
    stacked_colors = np.vstack(all_colors)

    width, height = STATIC_IMAGE_SIZE
    image = np.full((height, width, 3), fill_value=[243, 239, 230], dtype=np.uint8)

    order = np.argsort(depth)
    coords = np.rint(canvas[order]).astype(int)
    colors = np.rint(stacked_colors[order] * 255.0).astype(np.uint8)
    valid = (
        (coords[:, 0] >= 0)
        & (coords[:, 0] < width)
        & (coords[:, 1] >= 0)
        & (coords[:, 1] < height)
    )
    coords = coords[valid]
    colors = colors[valid]
    image[coords[:, 1], coords[:, 0]] = colors

    result = Image.fromarray(image, mode="RGB")
    draw = ImageDraw.Draw(result)
    offset = len(sampled_base)
    for entry in object_entries:
        offset += len(downsample_points(entry["points"], int(entry["preview_max_points"])))
    for entry, length in zip(trajectory_entries, trajectory_lengths):
        traj_canvas = canvas[offset : offset + length]
        traj_xy = [tuple(row) for row in np.rint(traj_canvas).astype(int)]
        draw.line(traj_xy, fill=entry["hex_color"], width=6)
        offset += length
    draw.rectangle((35, 35, 640, 170), fill="#fbf8f1")
    draw.text((55, 52), "Combined Reconstruction with Inserted Objects", fill="#25313c")
    draw.text((55, 92), "Base cloud, inserted PLY assets, and averaged two-direction trajectory", fill="#51606d")
    draw.text((55, 128), "Red path = upward trajectory, blue path = downward trajectory", fill="#51606d")
    result.save(output_path)


def write_point_cloud(path: Path, points: np.ndarray, colors: np.ndarray) -> None:
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(points)
    cloud.colors = o3d.utility.Vector3dVector(colors)
    if not o3d.io.write_point_cloud(str(path), cloud):
        raise RuntimeError(f"Failed to write point cloud to {path}")


def create_preview_html(
    output_path: Path,
    base_points: np.ndarray,
    base_colors: np.ndarray,
    object_entries: list[dict],
    trajectory_entries: list[dict],
    preview_max_points: int,
) -> None:
    point_sets = [base_points] + [entry["points"] for entry in object_entries] + [entry["points"] for entry in trajectory_entries]
    limits = compute_plot_limits(point_sets)

    fig = go.Figure()

    preview_base = downsample_points(base_points, preview_max_points)
    preview_base_colors = downsample_points(base_colors, preview_max_points)
    fig.add_trace(
        go.Scatter3d(
            x=preview_base[:, 0],
            y=preview_base[:, 1],
            z=preview_base[:, 2],
            mode="markers",
            name="Base cloud",
            marker=dict(
                size=1.2,
                color=[f"rgb({int(r*255)},{int(g*255)},{int(b*255)})" for r, g, b in preview_base_colors],
                opacity=0.28,
            ),
        )
    )

    for entry in object_entries:
        preview_object = downsample_points(entry["points"], int(entry["preview_max_points"]))
        fig.add_trace(
            go.Scatter3d(
                x=preview_object[:, 0],
                y=preview_object[:, 1],
                z=preview_object[:, 2],
                mode="markers",
                name=entry["name"],
                marker=dict(size=2.1, color=entry["plot_color"], opacity=0.95),
            )
        )

    for entry in trajectory_entries:
        fig.add_trace(
            go.Scatter3d(
                x=entry["points"][:, 0],
                y=entry["points"][:, 1],
                z=entry["points"][:, 2],
                mode="lines",
                name=entry["name"],
                line=dict(color=entry["plot_color"], width=7),
            )
        )

    fig.update_layout(
        title="Combined Reconstruction with Inserted Objects and Trajectory",
        template="plotly_white",
        paper_bgcolor="#f3efe6",
        margin=dict(l=0, r=0, b=0, t=48),
        scene=dict(
            xaxis=dict(title="X", range=list(limits[0]), backgroundcolor="#fbf8f1"),
            yaxis=dict(title="Y", range=list(limits[1]), backgroundcolor="#fbf8f1"),
            zaxis=dict(title="Z", range=list(limits[2]), backgroundcolor="#fbf8f1"),
            aspectmode="cube",
        ),
    )
    fig.write_html(output_path, include_plotlyjs="cdn")


def main() -> None:
    config = load_json(DEFAULT_CONFIG_PATH)
    output_dir = ROOT / config.get("output_dir", "Scene Outputs")
    output_dir.mkdir(parents=True, exist_ok=True)

    base_cloud_path = ROOT / config["base_point_cloud"]
    trajectory_path = ROOT / config["trajectory_file"]
    base_points = load_point_cloud_points(base_cloud_path)
    trajectory = load_trajectory(trajectory_path)
    base_colors = base_cloud_colors(len(base_points))
    upward_passes, downward_passes, vt, center = split_trajectory_passes(trajectory)
    upward_trajectory = average_passes(upward_passes, vt, center)
    downward_trajectory = average_passes(downward_passes, vt, center)[::-1]
    trajectory_entries = [
        {
            "name": "Upward trajectory",
            "points": upward_trajectory,
            "colors": build_uniform_colors(len(upward_trajectory), [0, 0, 0]),
            "plot_color": "rgb(0,0,0)",
            "hex_color": "#000000",
        },
        {
            "name": "Downward trajectory",
            "points": downward_trajectory,
            "colors": build_uniform_colors(len(downward_trajectory), [0, 0, 0]),
            "plot_color": "rgb(0,0,0)",
            "hex_color": "#000000",
        },
    ]

    rng = np.random.default_rng(int(config.get("random_seed", 7)))
    object_entries = []
    combined_points = [base_points]
    combined_colors = [base_colors]
    metadata = {"objects": []}

    for object_config in config["objects"]:
        source_path = ROOT / object_config["source"]
        raw_points = load_point_cloud_points(source_path)
        prepared_points = prepare_object_points(raw_points, object_config)
        transformed_points, object_metadata = transform_object(
            object_points=prepared_points,
            object_config=object_config,
            trajectory=trajectory,
            base_points=base_points,
            rng=rng,
        )

        object_color = object_config.get("color", [214, 95, 72])
        colors = build_uniform_colors(len(transformed_points), object_color)
        preview_limit = int(object_config.get("preview_max_points", 60_000))

        object_entries.append(
            {
                "name": object_config["name"],
                "points": transformed_points,
                "colors": colors,
                "plot_color": f"rgb({object_color[0]},{object_color[1]},{object_color[2]})",
                "preview_max_points": preview_limit,
            }
        )
        combined_points.append(transformed_points)
        combined_colors.append(colors)
        metadata["objects"].append(object_metadata)

    for entry in trajectory_entries:
        combined_points.append(entry["points"])
        combined_colors.append(entry["colors"])

    combined_points_array = np.vstack(combined_points)
    combined_colors_array = np.vstack(combined_colors)

    combined_ply_path = output_dir / "combined_reconstruction.ply"
    combined_pcd_path = output_dir / "combined_reconstruction.pcd"
    preview_html_path = output_dir / "combined_reconstruction_preview.html"
    preview_png_path = output_dir / "combined_reconstruction_preview.png"
    metadata_path = output_dir / "combined_scene_metadata.json"

    write_point_cloud(combined_ply_path, combined_points_array, combined_colors_array)
    write_point_cloud(combined_pcd_path, combined_points_array, combined_colors_array)
    create_preview_html(
        output_path=preview_html_path,
        base_points=base_points,
        base_colors=base_colors,
        object_entries=object_entries,
        trajectory_entries=trajectory_entries,
        preview_max_points=int(config.get("preview_max_points", 250_000)),
    )
    create_preview_png(
        output_path=preview_png_path,
        base_points=base_points,
        base_colors=base_colors,
        object_entries=object_entries,
        trajectory_entries=trajectory_entries,
        preview_max_points=int(config.get("preview_max_points", 250_000)),
    )

    metadata.update(
        {
            "base_point_cloud": str(base_cloud_path),
            "trajectory_file": str(trajectory_path),
            "upward_trajectory_points": int(len(upward_trajectory)),
            "downward_trajectory_points": int(len(downward_trajectory)),
            "combined_points": int(len(combined_points_array)),
            "output_ply": str(combined_ply_path),
            "output_pcd": str(combined_pcd_path),
            "preview_html": str(preview_html_path),
            "preview_png": str(preview_png_path),
        }
    )
    metadata_path.write_text(json.dumps(metadata, indent=2), encoding="utf-8")

    print(f"Base cloud points: {len(base_points):,}")
    print(f"Trajectory samples: {len(trajectory):,}")
    print(f"Inserted objects: {len(object_entries)}")
    print(f"Combined reconstruction written to: {combined_ply_path}")
    print(f"Combined reconstruction written to: {combined_pcd_path}")
    print(f"Interactive preview written to: {preview_html_path}")
    print(f"Static preview written to: {preview_png_path}")
    print(f"Scene metadata written to: {metadata_path}")


if __name__ == "__main__":
    main()
