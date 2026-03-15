# Scene Layout Parameter Guide

This file explains the parameters accepted by `compose_scene_objects.py` and shows what each field expects.

## Top-Level Parameters

### `base_point_cloud`

- Type: `string`
- Meaning: path to the base point cloud file
- Expected value: a relative path such as `PointCloud And trajectory/example_site.pcd`
- Required: yes

### `trajectory_file`

- Type: `string`
- Meaning: path to the trajectory text file
- Expected value: a relative path such as `PointCloud And trajectory/example_traj.txt`
- Required: yes

### `output_dir`

- Type: `string`
- Meaning: folder where outputs will be written
- Expected value: a folder name or relative path such as `Scene Outputs`
- Required: no
- Default: `Scene Outputs`

### `random_seed`

- Type: `integer`
- Meaning: controls repeatable random noise when `noise_std` is used
- Expected value: any integer such as `7` or `11`
- Required: no
- Default: `7`

### `preview_max_points`

- Type: `integer`
- Meaning: max number of base-cloud points used in previews
- Expected value: positive integer such as `200000`
- Required: no
- Default: `250000`

### `objects`

- Type: `array`
- Meaning: list of scene objects to insert
- Expected value: one or more object definitions
- Required: yes

## Object Parameters

Each object inside `objects` uses the same parameter structure, whether it is a worker, truck, or conveyor.

### `name`

- Type: `string`
- Meaning: object label used in metadata and previews
- Example: `worker_observer`
- Required: yes

### `source`

- Type: `string`
- Meaning: path to the object asset file
- Example: `PLY_Objects/Worker_1.PLY`
- Required: yes

### `scale`

- Type: `number`
- Meaning: multiplies the object size
- Example values: `1.0`, `0.001`, `0.0004`
- Required: no
- Default: `1.0`

### `base_rotation_deg`

- Type: `object`
- Meaning: initial object orientation before placement
- Expected keys: `yaw`, `pitch`, `roll`
- Example:

```json
{
  "yaw": 0,
  "pitch": 180,
  "roll": -90
}
```

- Required: no
- Default: all zeros

### `pivot_mode`

- Type: `string`
- Meaning: point used as the object pivot before moving it into the scene
- Allowed values:
  - `bottom_center`
  - `center`
- Required: no
- Default: `bottom_center`

### `noise_std`

- Type: `number`
- Meaning: standard deviation of random position noise added to the object points
- Example values: `0.0`, `0.003`, `0.01`
- Required: no
- Default: `0.0`

### `color`

- Type: `array[3]`
- Meaning: RGB color for the object in previews and outputs
- Expected value: three integers between `0` and `255`
- Example: `[255, 189, 66]`
- Required: no
- Default: `[214, 95, 72]`

### `preview_max_points`

- Type: `integer`
- Meaning: max number of points used to display this object in previews
- Example values: `50000`, `120000`, `200000`
- Required: no
- Default: `60000`

### `placement`

- Type: `object`
- Meaning: controls where and how the object is inserted
- Required: no, but usually needed

## Placement Parameters

### `placement.anchor`

- Type: `string`
- Meaning: how the object position is chosen
- Allowed values:
  - `explicit`
  - `trajectory_start`
  - `trajectory_end`
  - `trajectory_fraction`
- Required: no
- Default: `explicit`

### `placement.position`

- Type: `array[3]`
- Meaning: direct XYZ position used when `anchor` is `explicit`
- Example: `[14.0, -8.0, 0.0]`
- Required: only for `anchor: "explicit"`

### `placement.fraction`

- Type: `number`
- Meaning: fraction along the trajectory used when `anchor` is `trajectory_fraction`
- Expected value: normally between `0.0` and `1.0`
- Example: `0.35`
- Required: only for `anchor: "trajectory_fraction"`

### `placement.offset`

- Type: `array[3]`
- Meaning: XYZ offset added after the anchor position is resolved
- Example: `[3.0, 1.2, 0.0]`
- Required: no
- Default: `[0.0, 0.0, 0.0]`

### `placement.look_at`

- Type: `array[3]`
- Meaning: target XYZ point the object should face
- Example: `[25.0, -8.0, 0.5]`
- Required: no
- Notes: works for any object type, not only people

### `placement.align_to_trajectory`

- Type: `boolean`
- Meaning: rotate the object to follow the local trajectory direction
- Allowed values: `true`, `false`
- Required: no
- Default: `false`
- Notes: only meaningful for trajectory-based anchors

### `placement.rotation_deg`

- Type: `object`
- Meaning: manual extra rotation applied after automatic orientation
- Expected keys: `yaw`, `pitch`, `roll`
- Example:

```json
{
  "yaw": -45,
  "pitch": 0,
  "roll": 0
}
```

- Required: no
- Default: all zeros

### `placement.snap_to_ground`

- Type: `boolean`
- Meaning: sets the object height using nearby base-cloud ground points
- Allowed values: `true`, `false`
- Required: no
- Default: `false`

### `placement.ground_search_radius`

- Type: `number`
- Meaning: XY radius used to find nearby ground points
- Example values: `0.8`, `1.2`, `2.0`
- Required: no
- Default: `1.2`

### `placement.ground_percentile`

- Type: `number`
- Meaning: percentile of nearby Z values used as the ground estimate
- Example values: `5.0`, `8.0`
- Required: no
- Default: `5.0`

### `placement.ground_offset`

- Type: `number`
- Meaning: extra height added after snapping to ground
- Example values: `0.0`, `0.05`
- Required: no
- Default: `0.0`

## Important Rules

- `look_at` takes priority over `align_to_trajectory`.
- `rotation_deg` is an extra manual adjustment, not the main orientation source.
- `position` is only used when `anchor` is `explicit`.
- `fraction` is only used when `anchor` is `trajectory_fraction`.
- The script uses the same schema for trucks, workers, and conveyors. Only the values change.

## Recommended Starting Patterns

### Worker

- `pivot_mode`: `bottom_center`
- `scale`: often `0.001` or `1.0`, depending on the asset units
- `look_at`: useful when the worker should face a point of interest
- `snap_to_ground`: usually `true`

### Truck

- `pivot_mode`: `bottom_center`
- `align_to_trajectory`: often `true`
- `base_rotation_deg`: usually needs tuning to match the vehicle forward direction
- `snap_to_ground`: usually `true`

### Conveyor or Fixed Equipment

- `anchor`: often `explicit`
- `rotation_deg`: usually manually tuned
- `snap_to_ground`: usually `true`

See `scene_layout_sample.json` for a complete example with sample values.
