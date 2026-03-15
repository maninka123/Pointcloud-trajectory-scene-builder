from pathlib import Path

import numpy as np
import open3d as o3d
import plotly.graph_objects as go
from PIL import Image, ImageDraw


ROOT = Path(__file__).resolve().parent
DATA_DIR = ROOT / "PointCloud And trajectory"
PCD_PATH = DATA_DIR / "2018-08-13_14-14-42_Cleaned.pcd"
TRAJ_PATH = DATA_DIR / "2018-08-13_14-14-42_traj.txt"
PNG_PATH = DATA_DIR / "pointcloud_trajectory_preview.png"
HTML_PATH = DATA_DIR / "pointcloud_trajectory_interactive.html"

MAX_POINTS = 400_000
POINT_SIZE_3D = 0.3
TRAJ_LINE_WIDTH = 6
IMAGE_SIZE = (1600, 1200)
TRAJECTORY_BINS = 900
SMOOTHING_WINDOW = 17
MAJOR_SEGMENT_RATIO = 0.5


def load_point_cloud(path: Path) -> np.ndarray:
    point_cloud = o3d.io.read_point_cloud(str(path))
    points = np.asarray(point_cloud.points)
    if points.size == 0:
        raise ValueError(f"No points were loaded from {path}")
    return points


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
    major_segment_ratio: float = MAJOR_SEGMENT_RATIO,
) -> tuple[list[np.ndarray], list[np.ndarray]]:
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
    smoothing_window: int = SMOOTHING_WINDOW,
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


def compute_plot_limits(points: np.ndarray, trajectory: np.ndarray) -> tuple[tuple[float, float], ...]:
    combined = np.vstack([points, trajectory])
    mins = combined.min(axis=0)
    maxs = combined.max(axis=0)
    center = (mins + maxs) / 2.0
    radius = (maxs - mins).max() / 2.0
    pad = max(radius * 0.05, 1.0)
    radius += pad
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


def project_points(points: np.ndarray, elev_deg: float = 26.0, azim_deg: float = 128.0) -> tuple[np.ndarray, np.ndarray]:
    centered = points - points.mean(axis=0)
    rotated = centered @ rotation_matrix(elev_deg, azim_deg).T
    return rotated[:, :2], rotated[:, 2]


def normalize_to_canvas(projected: np.ndarray, image_size: tuple[int, int], padding: int = 80) -> np.ndarray:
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


def height_to_rgb(values: np.ndarray) -> np.ndarray:
    scaled = values.astype(np.float64)
    scaled = (scaled - scaled.min()) / max(np.ptp(scaled), 1e-9)
    low = np.array([35, 62, 102], dtype=np.float64)
    mid = np.array([82, 146, 176], dtype=np.float64)
    high = np.array([232, 201, 92], dtype=np.float64)

    colors = np.empty((len(scaled), 3), dtype=np.float64)
    lower = scaled <= 0.5
    upper = ~lower
    colors[lower] = low + (mid - low) * (scaled[lower, None] / 0.5)
    colors[upper] = mid + (high - mid) * ((scaled[upper, None] - 0.5) / 0.5)
    return colors.clip(0, 255).astype(np.uint8)


def create_static_plot(points: np.ndarray, trajectories: list[tuple[str, np.ndarray, str]], output_path: Path) -> None:
    all_trajectories = [traj for _, traj, _ in trajectories]
    all_points = np.vstack([points, *all_trajectories])
    projected_all, _ = project_points(all_points)
    canvas_all = normalize_to_canvas(projected_all, IMAGE_SIZE)
    point_canvas = canvas_all[: len(points)]
    trajectory_canvases = []
    offset = len(points)
    for _, traj, _ in trajectories:
        trajectory_canvases.append(canvas_all[offset : offset + len(traj)])
        offset += len(traj)

    _, point_depth = project_points(points)
    point_colors = height_to_rgb(points[:, 2])

    width, height = IMAGE_SIZE
    image = np.full((height, width, 3), fill_value=[244, 241, 234], dtype=np.uint8)

    order = np.argsort(point_depth)
    coords = np.rint(point_canvas[order]).astype(int)
    colors = point_colors[order]
    valid = (
        (coords[:, 0] >= 0)
        & (coords[:, 0] < width)
        & (coords[:, 1] >= 0)
        & (coords[:, 1] < height)
    )
    coords = coords[valid]
    colors = colors[valid]
    image[coords[:, 1], coords[:, 0]] = colors

    pil_image = Image.fromarray(image, mode="RGB")
    draw = ImageDraw.Draw(pil_image)
    for (label, _, color), traj_canvas in zip(trajectories, trajectory_canvases):
        traj_xy = [tuple(row) for row in np.rint(traj_canvas).astype(int)]
        draw.line(traj_xy, fill=color, width=5)
        start_x, start_y = traj_xy[0]
        end_x, end_y = traj_xy[-1]
        draw.ellipse((start_x - 8, start_y - 8, start_x + 8, start_y + 8), fill=color)
        draw.ellipse((end_x - 8, end_y - 8, end_x + 8, end_y + 8), outline=color, width=3)

    draw.rectangle((30, 30, 560, 160), fill="#fdfaf3")
    draw.text((50, 45), "Trajectory Overlaid on Point Cloud", fill="#1f2933")
    draw.text((50, 82), "Red: upward path  |  Blue: downward path", fill="#44505c")
    draw.text((50, 119), "Filled marker = start, outlined marker = end", fill="#44505c")

    pil_image.save(output_path)


def create_interactive_plot(points: np.ndarray, trajectories: list[tuple[str, np.ndarray, str]], output_path: Path) -> None:
    limits = compute_plot_limits(points, np.vstack([traj for _, traj, _ in trajectories]))

    fig = go.Figure()
    fig.add_trace(
        go.Scatter3d(
            x=points[:, 0],
            y=points[:, 1],
            z=points[:, 2],
            mode="markers",
            name="Point cloud",
            marker=dict(
                size=POINT_SIZE_3D,
                color=points[:, 2],
                colorscale="Cividis",
                opacity=0.35,
                colorbar=dict(title="Z"),
            ),
        )
    )
    for label, trajectory, color in trajectories:
        fig.add_trace(
            go.Scatter3d(
                x=trajectory[:, 0],
                y=trajectory[:, 1],
                z=trajectory[:, 2],
                mode="lines",
                name=label,
                line=dict(color=color, width=TRAJ_LINE_WIDTH),
            )
        )
        fig.add_trace(
            go.Scatter3d(
                x=[trajectory[0, 0], trajectory[-1, 0]],
                y=[trajectory[0, 1], trajectory[-1, 1]],
                z=[trajectory[0, 2], trajectory[-1, 2]],
                mode="markers",
                name=f"{label} endpoints",
                marker=dict(size=5, color=[color, color], symbol=["circle", "diamond"]),
                showlegend=False,
            )
        )

    fig.update_layout(
        title="Trajectory Overlaid on Point Cloud",
        template="plotly_white",
        scene=dict(
            xaxis=dict(title="X", range=list(limits[0]), backgroundcolor="#fbf8f0"),
            yaxis=dict(title="Y", range=list(limits[1]), backgroundcolor="#fbf8f0"),
            zaxis=dict(title="Z", range=list(limits[2]), backgroundcolor="#fbf8f0"),
            aspectmode="cube",
        ),
        paper_bgcolor="#f4f1ea",
        margin=dict(l=0, r=0, b=0, t=50),
    )

    fig.write_html(output_path, include_plotlyjs="cdn")


def main() -> None:
    points = load_point_cloud(PCD_PATH)
    trajectory = load_trajectory(TRAJ_PATH)
    upward_passes, downward_passes, vt, center = split_trajectory_passes(trajectory)
    upward_trajectory = average_passes(upward_passes, vt, center)
    downward_trajectory = average_passes(downward_passes, vt, center)[::-1]
    sampled_points = downsample_points(points, MAX_POINTS)
    trajectories = [
        ("Upward path", upward_trajectory, "#d1495b"),
        ("Downward path", downward_trajectory, "#2b59c3"),
    ]

    create_static_plot(sampled_points, trajectories, PNG_PATH)
    create_interactive_plot(sampled_points, trajectories, HTML_PATH)

    print(f"Loaded {len(points):,} point-cloud samples from {PCD_PATH.name}")
    print(f"Plotted {len(sampled_points):,} downsampled points for display")
    print(f"Loaded {len(trajectory):,} raw trajectory samples from {TRAJ_PATH.name}")
    print(f"Found {len(upward_passes)} major upward passes and {len(downward_passes)} major downward passes")
    print(f"Reduced each direction to {len(upward_trajectory):,} averaged samples")
    print(f"Static preview saved to: {PNG_PATH}")
    print(f"Interactive plot saved to: {HTML_PATH}")


if __name__ == "__main__":
    main()
