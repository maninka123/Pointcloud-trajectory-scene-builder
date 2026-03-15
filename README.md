# Roadway and People Scene Composition

Python utilities for building a synthetic 3D roadside workscene by combining a measured point cloud, a repeated vehicle trajectory, and inserted `.PLY` assets such as trucks, workers, and conveyors.

![Example composed scene](Figure.png)

## Overview

This repository contains two main workflows:

- `plot_pointcloud_trajectory.py` loads a base point cloud and raw trajectory, separates repeated motion into upward and downward passes, averages each direction, and exports static and interactive visualisations.
- `compose_scene_objects.py` inserts reusable 3D assets into the reconstructed environment, aligns them to trajectory anchors or explicit coordinates, optionally snaps them to the local ground surface, and exports a combined scene.

The full workflow uses:

- A base roadside point cloud (`.pcd`)
- A recorded trajectory text file
- Reusable object assets in `.PLY` format
- A JSON layout file that controls placement, scaling, rotation, colour, and preview density

Large point-cloud files, generated outputs, and raw source assets are intentionally not required to live in the GitHub repository.

## Repository Structure

```text
.
├── compose_scene_objects.py
├── plot_pointcloud_trajectory.py
├── scene_layout_example.json
├── Figure.png
├── PLY_Objects/                    # optional local asset folder
├── PointCloud And trajectory/      # optional local input/output data
├── Scene Outputs/                  # generated locally
└── Raw_Solidwork Objects/          # optional raw source assets
```

## Key Features

- Loads point clouds from `.pcd` and object geometry from `.ply`
- Falls back to mesh vertices when an input file contains a triangle mesh instead of point samples
- Splits oscillating trajectory data into major forward and return passes
- Builds smoothed representative trajectories for each direction
- Places inserted assets using explicit coordinates, trajectory start/end anchors, or a fractional trajectory position
- Supports orientation from `look_at` targets or local trajectory tangent
- Supports automatic ground snapping using nearby base-cloud elevations
- Exports combined coloured scenes in both `.ply` and `.pcd`
- Generates static PNG and interactive Plotly HTML previews
- Writes scene metadata for reproducibility

## Requirements

- Python 3.10+
- `numpy`
- `open3d`
- `plotly`
- `Pillow`

Install dependencies with:

```bash
pip install numpy open3d plotly Pillow
```

## Expected Local Data

To run the full example scene, place your local data in these folders:

- `PLY_Objects/` for object assets such as trucks, workers, and conveyors
- `PointCloud And trajectory/` for the base point cloud and trajectory text file
- `Scene Outputs/` for generated previews and exported reconstructions

These folders may exist locally without being committed to GitHub.

## Usage

### 1. Visualise the base point cloud and trajectory

```bash
python plot_pointcloud_trajectory.py
```

Outputs:

- `PointCloud And trajectory/pointcloud_trajectory_preview.png`
- `PointCloud And trajectory/pointcloud_trajectory_interactive.html`

### 2. Build the composed scene

```bash
python compose_scene_objects.py
```

Outputs:

- `Scene Outputs/combined_reconstruction.ply`
- `Scene Outputs/combined_reconstruction.pcd`
- `Scene Outputs/combined_reconstruction_preview.png`
- `Scene Outputs/combined_reconstruction_preview.html`
- `Scene Outputs/combined_scene_metadata.json`

## Scene Configuration

`scene_layout_example.json` is the main control file for scene composition.

Each object entry can define:

- `source`: input `.PLY` asset
- `scale`: global scale factor
- `base_rotation_deg`: initial asset alignment
- `pivot_mode`: currently `bottom_center` or `center`
- `color`: RGB display colour
- `noise_std`: optional positional noise
- `preview_max_points`: display downsampling limit
- `placement.anchor`: `explicit`, `trajectory_start`, `trajectory_end`, or `trajectory_fraction`
- `placement.offset`: translation after anchor resolution
- `placement.look_at`: orientation target
- `placement.align_to_trajectory`: align yaw/pitch to local trajectory direction
- `placement.snap_to_ground`: project object base to nearby terrain height

## Output Files

Running the scripts generates preview and reconstruction files for inspection and reuse:

- Static PNG previews for quick review
- Interactive Plotly HTML views for scene exploration
- Combined `.ply` and `.pcd` scene exports
- A JSON metadata file describing inserted objects and output paths
