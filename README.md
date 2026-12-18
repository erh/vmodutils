# vmodutils Module

<p align="center">
  <a href="https://pkg.go.dev/github.com/erh/vmodutils"><img src="https://pkg.go.dev/badge/github.com/erh/vmodutils" alt="PkgGoDev"></a>
</p>

The `erh:vmodutils` module bundles a few utility models for arm-based automation, point-cloud processing, and data-capture orchestration:

1. **`erh:vmodutils:pc-crop-camera`** — A camera that crops a source point cloud to an axis-aligned world-frame box, with optional RGB color filtering.
2. **`erh:vmodutils:pc-detect-crop-camera`** — A camera that crops a point cloud to the 2D bounding boxes returned by a vision service's detections.
3. **`erh:vmodutils:pc-merge`** — A camera that fetches point clouds from a list of source cameras and merges them into one.
4. **`erh:vmodutils:pc-look-at-crop-camera`** — A camera that isolates the cluster of points closest to the camera centerline (with optional center-color matching).
5. **`erh:vmodutils:pc-multiple-arm-poses`** — A camera that drives a list of arm-position switches through their saved poses, captures a point cloud at each, and merges them in the world frame.
6. **`erh:vmodutils:pc-cluster`** — A vision service that segments a camera's point cloud into spatial clusters and returns them as `ObjectPointClouds`.
7. **`erh:vmodutils:arm-position-saver`** — A switch that records the current arm pose into module config and later moves the arm back to it.
8. **`erh:vmodutils:multi-arm-position-switch`** — A switch that moves an arm between a configured list of joint positions, one per switch index.
9. **`erh:vmodutils:base-approach`** — A task that drives a base toward a detected object (e.g. a table) until it is as close as it can safely get, watching a set of lidars and cameras for obstacles.
10. **`erh:vmodutils:camera-aim`** — A task that moves chosen joints (e.g. head and waist) so a detected object lands at a chosen spot in a camera's image.
11. **`erh:vmodutils:motion-with-obstacles`** — A motion service that wraps another (default `builtin`) and, on every `Move`, adds what its cameras currently see as obstacles, minus the robot itself and the spot being picked from or placed on.
12. **`erh:vmodutils:obstacle`** — A gripper that doesn't grip — it just publishes a set of static `Geometries` so the motion service can avoid them.
13. **`erh:vmodutils:obstacle-open-box`** — A gripper that publishes the five faces of an open-top box as obstacle geometries, and can drive an arm to the box opening.
14. **`erh:vmodutils:calibration-checker`** — A sensor that compares world-frame positions of a shared AprilTag across two or more pose trackers to detect arm/camera drift.
15. **`erh:vmodutils:session-capture`** — A sensor wired into the data manager's `capture_control_sensor` that toggles capture on/off for a list of components and tags clips with a session id.

It also ships one **Viam application**:

- **`arm-control`** — A browser app that lets you jog an arm with video-game controls expressed in the frame of an arm-mounted camera. See [Application: `arm-control`](#application-arm-control).

---

## Model: `erh:vmodutils:pc-crop-camera`

**API:** `rdk:component:camera`

Wraps a source camera and crops its point cloud to an axis-aligned bounding box. By default the box is specified in the **world frame**; set `crop_in_local_frame` to apply it in the source camera's local frame instead. Optionally filters points by RGB color similarity.

### Configuration

```json
{
  "src": "<string>",
  "src_frame": "<string>",
  "min": { "X": 0, "Y": 0, "Z": 0 },
  "max": { "X": 100, "Y": 100, "Z": 100 },
  "good_colors": [
    { "Color": { "R": 255, "G": 0, "B": 0, "A": 255 }, "Distance": 50 }
  ],
  "transform_back_to_source_frame": false,
  "forward_source_images": false,
  "crop_in_local_frame": false
}
```

| Name                             | Type   | Required | Description                                                                                                                                                                                                            |
| -------------------------------- | ------ | -------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `src`                            | string | Yes      | Name of the source camera.                                                                                                                                                                                             |
| `src_frame`                      | string | No       | Frame the source point cloud is in. Defaults to the source camera's name. Points are transformed from this to `world`.                                                                                                 |
| `min`                            | vector | No       | Lower-bound `(X, Y, Z)` of the crop box, in the world frame (or the source camera's local frame when `crop_in_local_frame` is `true`).                                                                                  |
| `max`                            | vector | No       | Upper-bound `(X, Y, Z)` of the crop box, in the world frame (or the source camera's local frame when `crop_in_local_frame` is `true`).                                                                                  |
| `good_colors`                    | array  | No       | RGB color filters. A point is kept only if its color is within `Distance` (Euclidean RGB) of every listed `Color`.                                                                                                     |
| `transform_back_to_source_frame` | bool   | No       | If `true`, after cropping in world coordinates the point cloud is transformed back into `src_frame`, and `Properties` forwards the source camera's `IntrinsicParams` / `DistortionParams`. Defaults to `false`.        |
| `forward_source_images`          | bool   | No       | If `true`, `Images` appends the source camera's `NamedImage`s after the `cropped` image so downstream consumers expecting `color` / `depth` still get them. Defaults to `false`.                                       |
| `crop_in_local_frame`            | bool   | No       | If `true`, the `min`/`max` box is applied in the source camera's local frame and the `world` transform is skipped; `Properties` forwards the source camera's `IntrinsicParams` / `DistortionParams`. Cannot be combined with `transform_back_to_source_frame`. Defaults to `false`. |

The cropped point cloud is exposed via `NextPointCloud`. `Images` returns the cropped 2D PNG as the first `NamedImage` (named `cropped`); when `forward_source_images` is `true` it is followed by whatever the source camera's `Images` call returns.

---

## Model: `erh:vmodutils:pc-detect-crop-camera`

**API:** `rdk:component:camera`

Runs a vision service's detector against the source camera, then crops the source point cloud to the union of the detection bounding boxes by projecting points back into the image plane. The source camera **must** publish `IntrinsicParams`.

### Configuration

```json
{
  "src": "<string>",
  "service": "<string>"
}
```

| Name      | Type   | Required | Description                                               |
| --------- | ------ | -------- | --------------------------------------------------------- |
| `src`     | string | Yes      | Name of the source camera. Must expose camera intrinsics. |
| `service` | string | Yes      | Name of the vision service used for detections.           |

---

## Model: `erh:vmodutils:merge-all-objects-pointclouds`

**API:** `rdk:component:camera`

Calls `GetObjectPointClouds` on a list of vision services **in parallel**, optionally filters by label, merges the resulting per-object point clouds into one, and runs an opt-out cleaning pipeline (statistical outlier removal → largest connected component → radius crop) to drop ground-plane halo and stray noise. Exposes the cleaned cloud via `NextPointCloud` and a 2D projection via `Images`.

### Configuration

```json
{
  "vision_services": [
    { "name": "<vision service 1>", "min_objects": 1 },
    { "name": "<vision service 2>", "min_objects": 1 }
  ],
  "label": "<optional label filter>",

  "outlier_mean_k": 50,
  "outlier_std_dev_thresh": 2.0,
  "cluster_max_distance": 10,
  "cluster_min_points_per_segment": 5,
  "cluster_min_points_per_cluster": 50,
  "max_radius_from_center": 250,
  "disable_cleaning": false
}
```

A legacy string list (`["svc1","svc2"]`) is still accepted and treats every source as optional (`min_objects: 0`), matching the previous soft-fail behavior.

| Name | Type | Required | Default | Description |
| ---- | ---- | -------- | ------- | ----------- |
| `vision_services` | list of strings or `{name, min_objects}` objects | Yes | — | Source vision services. Each must implement `GetObjectPointClouds`. Object form: `min_objects` is the minimum number of label-matching non-empty objects required from that source on each `NextPointCloud` (errors count as 0). `0` keeps soft-fail / skip. If any required source is short, the whole call fails. |
| `label` | string | No | "" | If set, only objects whose `Geometry.Label()` equals this string are merged. |
| `outlier_mean_k` | int | No | 50 | `meanK` for the statistical outlier filter. Set `<= 0` to disable this stage. |
| `outlier_std_dev_thresh` | float | No | 2.0 | StdDev multiplier for the outlier filter — points whose mean kNN distance exceeds `mean + this * stddev` are dropped. |
| `cluster_max_distance` | float (mm) | No | 10 | Voxel cell size for the largest-connected-component step. Two voxels with `>= cluster_min_points_per_segment` points are connected if they are 26-grid-neighbors. Set `<= 0` to disable this stage. |
| `cluster_min_points_per_segment` | int | No | 5 | Voxels with fewer points are dropped before connectivity, so sparse noise can't bridge clusters. |
| `cluster_min_points_per_cluster` | int | No | 50 | Minimum size of the largest component. If no component meets this, the input is passed through unchanged (avoids returning an empty cloud for sparse-but-valid scenes). |
| `max_radius_from_center` | float (mm) | No | 250 | Final radius crop around the centroid of the surviving cloud. Set `<= 0` to disable this stage. |
| `disable_cleaning` | bool | No | false | If `true`, bypass all three cleaning stages and return the raw merged cloud. |

Defaults are tuned conservatively for cup/bottle-sized objects on a tabletop. Set any numeric knob to a negative value (e.g. `-1`) to explicitly disable that stage; setting it to `0` re-applies the default.

---

## Model: `erh:vmodutils:pc-merge`

**API:** `rdk:component:camera`

Wraps a list of source cameras, calls `NextPointCloud` on each, and returns the union as a single point cloud. No cleaning or transformation is applied — points are emitted in whatever frame each source camera publishes them in. Exposes the merged cloud via `NextPointCloud` and a 2D projection via `Images`.

### Configuration

```json
{
  "cameras": ["<camera1>", "<camera2>"]
}
```

| Name      | Type        | Required | Description                                                 |
| --------- | ----------- | -------- | ----------------------------------------------------------- |
| `cameras` | string list | Yes      | One or more source camera names. Must contain at least one. |

---

## Model: `erh:vmodutils:pc-look-at-crop-camera`

**API:** `rdk:component:camera`

Finds the point in the source point cloud closest to the camera's centerline (smallest `(X² + Y²)` with `Z > 20`), then grows a connected cluster of nearby points around it using a coarse spatial bucketing. Useful for isolating "the thing in front of the camera" without configuring an explicit crop box.

### Configuration

```json
{
  "src": "<string>",
  "use_color": false
}
```

| Name        | Type   | Required | Description                                                                                                                                                 |
| ----------- | ------ | -------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `src`       | string | Yes      | Name of the source camera. Must expose camera intrinsics when `use_color` is `true`.                                                                        |
| `use_color` | bool   | No       | If `true`, also flood-fills a region in the 2D image around the center pixel by HSV bucket and restricts the point cloud to those pixels before clustering. |

---

## Model: `erh:vmodutils:pc-multiple-arm-poses`

**API:** `rdk:component:camera`

Iterates over a list of switch components (typically `arm-position-saver` or `multi-arm-position-switch`), drives each to its "go to" position, captures a point cloud from the source camera at each pose, transforms each into the world frame, and merges them.

For every switch in `positions`, the model calls `SetPosition(2, ...)` (the "go to" position on `arm-position-saver`) — so any switch wired in must accept index `2` as a "move to saved pose" command.

### Configuration

```json
{
  "src": "<string>",
  "sleep_seconds": 1.0,
  "positions": ["<switch1>", "<switch2>"]
}
```

| Name            | Type     | Required | Description                                                                                                   |
| --------------- | -------- | -------- | ------------------------------------------------------------------------------------------------------------- |
| `src`           | string   | Yes      | Source camera. The point cloud captured here will be transformed into the world frame using the frame system. |
| `sleep_seconds` | float    | No       | Seconds to wait after each move before capturing, to let vibrations settle. Defaults to `1`.                  |
| `positions`     | string[] | Yes      | Names of switch components to drive. At least one is required.                                                |

`Images` is **not** supported; only `NextPointCloud`.

---

## Model: `erh:vmodutils:pc-cluster`

**API:** `rdk:service:vision`

Vision service that segments a camera's point cloud into spatial clusters: points are bucketed into a 3D grid of `max-distance` cells, each non-empty bucket becomes a segment, and segments whose closest pair of points are within `max-distance` are iteratively merged. Only `GetObjectPointClouds` is implemented — the other vision methods return errors.

### Configuration

```json
{
  "camera": "<string>",
  "max-distance": 20.0,
  "min-points-per-segment": 5,
  "min-points-per-cluster": 50
}
```

| Name                     | Type   | Required | Description                                                                     |
| ------------------------ | ------ | -------- | ------------------------------------------------------------------------------- |
| `camera`                 | string | Yes      | Source camera providing the point cloud.                                        |
| `max-distance`           | float  | Yes      | Both the bucket size and the merge threshold (must be `> 0`).                   |
| `min-points-per-segment` | int    | Yes      | Minimum points a bucket must contain to be considered a candidate segment.      |
| `min-points-per-cluster` | int    | Yes      | Minimum points a final merged cluster must contain to be returned as an object. |

---

## Model: `erh:vmodutils:arm-position-saver`

**API:** `rdk:component:switch`

A 3-position switch that records and replays the pose of one arm, or of several arms together. The "saved" pose is stored directly in the component's cloud config — so it persists across reboots — and is replayed via the motion service or directly via the arm.

The switch has three positions:

| Index | Name            | Effect                                                                                                                                            |
| ----- | --------------- | ------------------------------------------------------------------------------------------------------------------------------------------------- |
| 0     | `idle`          | No-op.                                                                                                                                            |
| 1     | `update config` | Reads the current arm state and writes it back to this component's cloud config (`joints` if `motion` is unset, otherwise `point`+`orientation`). |
| 2     | `go to`         | Moves the arm to the saved pose. Returns the switch to `idle` on completion.                                                                      |

Replay strategy:
- If `joints` is set and `motion` is configured → `motion.Move` with joint goals.
- If `joints` is set and `motion` is unset → `arm.MoveToJointPositions`.
- If `point`/`orientation` are set and `motion` is configured → cartesian `motion.Move`.

#### Multiple arms

`arm` may also be a list, e.g. `"arm": ["arm-left", "arm-right"]`. A plain string (or a one-element list) works exactly as before. With more than one arm, the saved pose goes in per-arm maps instead of `joints` / `point` / `orientation`:

- "update config" writes `joints_by_arm` (no `motion`) or `poses_by_arm` (with `motion`).
- "go to" with `joints_by_arm` and `motion` → one `motion.Move` whose joint goal covers every arm; without `motion` → each arm's `MoveToJointPositions` runs at the same time, or one after another in the order listed in `arm` if `"sequential": true`.
- "go to" with `poses_by_arm` and `motion` → one `motion.Move` with a `goal_state` holding every arm's pose.

```json
{
  "arm": ["arm-left", "arm-right"],
  "joints_by_arm": { "arm-left": [0, 0, 0, 0, 0, 0, 0], "arm-right": [0, 0, 0, 0, 0, 0, 0] },
  "poses_by_arm": {
    "arm-left": { "point": { "X": 0, "Y": 300, "Z": 500 }, "orientation": { "x": 0, "y": 0, "z": 1, "th": 0 } }
  }
}
```

### Configuration

```json
{
  "arm": "<string>",
  "motion": "<string>",
  "joints": [0, 0, 0, 0, 0, 0],
  "point": { "X": 0, "Y": 0, "Z": 500 },
  "orientation": { "x": 0, "y": 0, "z": 1, "th": 0 },
  "vision_services": ["<string>"],
  "extra": { },
  "constraints": { }
}
```

| Name              | Type     | Required | Description                                                                                                      |
| ----------------- | -------- | -------- | ---------------------------------------------------------------------------------------------------------------- |
| `arm`             | string or string[] | Yes | Name of the arm to record and move, or a list of arms to record and move together.                     |
| `motion`          | string   | No       | Motion service name (typically `"builtin"`). When unset, the switch uses `arm.MoveToJointPositions` directly.    |
| `joints`          | float[]  | No       | Saved joint positions (radians). Populated automatically by the "update config" position when `motion` is unset. |
| `point`           | vector   | No       | Saved cartesian point (mm). Populated automatically by "update config" when `motion` is set.                     |
| `orientation`     | object   | No       | Saved orientation as an `OrientationVectorDegrees` (`x`, `y`, `z`, `th`).                                        |
| `vision_services` | string[] | No       | Vision services whose `GetObjectPointClouds` results are added to the world state passed to the motion service.  |
| `extra`           | object   | No       | Arbitrary `extra` map forwarded to `motion.Move` / `arm.MoveToJointPositions`. May not contain `goal_state`.     |
| `constraints`     | object   | No       | Motion constraints forwarded to `motion.Move` (only used when `motion` is set).                                  |
| `joints_by_arm`   | object   | No       | Multi-arm only: saved joint positions per arm name. Populated by "update config" when `motion` is unset.         |
| `poses_by_arm`    | object   | No       | Multi-arm only: saved `{point, orientation}` per arm name. Populated by "update config" when `motion` is set.    |
| `sequential`      | bool     | No       | Multi-arm, no `motion`: move the arms one at a time in the order listed in `arm` instead of all at once.         |

### DoCommand

**`cfg`** — Return the saved configuration.

```json
{ "cfg": true }
```

Returns:

```json
{
  "joints": [0, 0, 0, 0, 0, 0],
  "point": { "X": 0, "Y": 0, "Z": 500 },
  "orientation": { "x": 0, "y": 0, "z": 1, "th": 0 },
  "as_json": "<full config as JSON string>"
}
```

---

## Model: `erh:vmodutils:multi-arm-position-switch`

**API:** `rdk:component:switch`

A switch with one position per pre-configured joint goal. `SetPosition(i)` moves the arm to `joints_list[i]`. Only one move can be in flight at a time — concurrent calls return an error.

When `write_files_to_capture_directory` is enabled, every move writes the config, goal, and final joint positions to the data-manager capture directory. If both `capture_sub_dir_metadata_key` and `capture_sub_dir_format_string` are set and a matching value is propagated through the request metadata, files are placed under a subdirectory named by formatting that value (e.g. `tag=<value>`).

### Configuration

```json
{
  "arm": "<string>",
  "motion": "<string>",
  "joints_list": [[0, 0, 0, 0, 0, 0], [1.57, 0, 0, 0, 0, 0]],
  "vision_services": ["<string>"],
  "extra": { },
  "constraints": { },
  "write_files_to_capture_directory": false,
  "capture_sub_dir_metadata_key": "<string>",
  "capture_sub_dir_format_string": "tag=%s"
}
```

| Name                               | Type      | Required | Description                                                                                                              |
| ---------------------------------- | --------- | -------- | ------------------------------------------------------------------------------------------------------------------------ |
| `arm`                              | string    | Yes      | Name of the arm to move.                                                                                                 |
| `joints_list`                      | float[][] | Yes      | Ordered list of joint goals. The switch exposes `len(joints_list)` positions named `"go to 0"`, `"go to 1"`, …           |
| `motion`                           | string    | No       | Motion service name (typically `"builtin"`). When unset, uses `arm.MoveToJointPositions`.                                |
| `vision_services`                  | string[]  | No       | Vision services whose `GetObjectPointClouds` results are added to the world state passed to the motion service.          |
| `extra`                            | object    | No       | Arbitrary `extra` map forwarded to motion. May not contain `goal_state`.                                                 |
| `constraints`                      | object    | No       | Motion constraints forwarded to `motion.Move` (only used when `motion` is set).                                          |
| `write_files_to_capture_directory` | bool      | No       | When `true`, persists config, goal, and actual joint values to the capture directory on every move. Defaults to `false`. |
| `capture_sub_dir_metadata_key`     | string    | No       | Request-metadata key whose value names a capture subdirectory. When unset (or absent from the request), files are written at the top level of the capture directory. |
| `capture_sub_dir_format_string`    | string    | No       | Format string (e.g. `"tag=%s"`) applied to the metadata value to produce the subdirectory name. Required alongside `capture_sub_dir_metadata_key` for a subdirectory to be created. |

`DoCommand` is not implemented.

---

## Model: `erh:vmodutils:base-approach`

**API:** `rdk:service:task`

Drives a base toward an object a vision service finds (for example a table) and stops when it is as close as it can safely get. Each iteration it:

1. Finds the target: points of objects labeled `label` (or all objects if `label` is empty) from the vision service's `GetObjectPointClouds` on `camera`, or, if that returns nothing, the camera's point cloud cropped to the 2D detections labeled `label` (needs camera intrinsics).
2. Reads a point cloud from every `safety_lidars` and `safety_cameras` entry, and transforms everything into the base frame using the frame system. Points below `min_obstacle_height_mm` (the floor) or above `max_obstacle_height_mm`, points inside the base's own footprint, and points within `self_margin_mm` of the robot's other geometries (arms, grippers) are ignored.
3. If the target is more than `align_tolerance_deg` off center, spins to face it, but only when nothing is within the base's spin radius plus `side_margin_mm`.
4. Otherwise measures the free distance ahead in the corridor the base sweeps (footprint width plus `side_margin_mm` per side) and moves forward `min(free - stop_distance_mm, max_step_mm)`. Within 400 mm of the stop point it takes steps of at most 80 mm at no more than 40 mm/s instead, since a base coasts a little after it stops, and looks again after each. By default the footprint counts as a column reaching all the way up. With `body_profile`, each obstacle is only checked against the parts of the robot at its height: the base up to its top, and each of the robot's other frame-system geometries (torso, arms, grippers, head) where it currently is. That lets the base slide under a table top while the arms and torso keep `stop_distance_mm` from its edge. Points above the base and inside its outline still count as the robot itself, except in the strip the base front has driven into during this approach, where they can be the table top it slid under.
5. Stops when the next step would be shorter than `min_step_mm`, when it would need to spin more than `max_unaligned_deg` but can't safely, or after `max_iterations`.

The target's own points count as obstacles, so the base ends up `stop_distance_mm` from the nearest thing in front of it, normally the target. Every safety sensor and the camera must have a frame connected to the base in the frame system.

`Run` does one whole approach and returns when it ends; `GetTaskStatus` shows the current step while it runs, and `Stop` (or cancelling `Run`) stops the base. Outcomes:

- `done` — it got as close as it safely can. `reason` says what limited it.
- `no_target` — the target was never seen, so the base didn't move.
- `max_iterations` — `max_iterations` steps ran out first.
- `cancelled` — stopped; the base is stopped.

The output has the last step's details (as for `plan` below) plus `moved_mm`, `spun_deg` and `seconds`. Other failures (a sensor erroring, say) end with an error.

### Configuration

```json
{
  "base": "base",
  "camera": "camera-forehead",
  "vision_service": "table-detector",
  "label": "table",
  "safety_lidars": ["lidar-front", "lidar-back"],
  "safety_cameras": ["camera-forehead"],
  "forward_axis": "+y",
  "stop_distance_mm": 150
}
```

| Name                     | Type     | Required | Description |
| ------------------------ | -------- | -------- | ----------- |
| `base`                   | string   | Yes      | Base to drive. |
| `camera`                 | string   | Yes      | Camera used to find the target. |
| `vision_service`         | string   | Yes      | Vision service that finds the target on `camera`. |
| `label`                  | string   | No       | Label of the target (case-insensitive). Empty means every object the vision service returns, e.g. all the squares from a chess `piece-finder`. |
| `safety_lidars`          | []string | *        | Lidars (camera API, point clouds) used to check for obstacles. |
| `safety_cameras`         | []string | *        | Depth cameras used to check for obstacles. *At least one safety sensor is required. |
| `target_frame`           | string   | No       | Frame the vision service's object point clouds are in (e.g. `world`). Defaults to the camera's frame. |
| `forward_axis`           | string   | No       | Which base-frame axis points forward: `+y` (Viam default), `+x`, `-y`, `-x`. |
| `footprint`              | object   | No       | `{"front", "back", "left", "right", "top"}` in mm from the base origin (back/right negative; `top` is the base's height, used by `body_profile`). Defaults to the bounding box of the base's frame geometry. |
| `body_profile`           | bool     | No       | Check obstacles against the robot's shape at their height instead of treating the footprint as full height (see step 4). Needs every part of the robot above the base to have a frame geometry, or it can drive those parts into things. Default false. |
| `height_margin_mm`       | number   | No       | With `body_profile`, how far above or below a body part an obstacle still counts against it. Default 50. |
| `self_margin_mm`         | number   | No       | Safety-sensor points within this distance of the robot's own frame-system geometries (arms, grippers, ...) are ignored. Default 50; negative turns the self filter off. |
| `stop_distance_mm`       | number   | No       | Gap to leave between the footprint front and the nearest obstacle. Default 150. |
| `side_margin_mm`         | number   | No       | Extra width on each side of the drive corridor, and extra radius for spin checks. Default 75. |
| `min_obstacle_height_mm` | number   | No       | Points lower than this (base frame z) are floor. Default 50. |
| `max_obstacle_height_mm` | number   | No       | Points higher than this are ignored. Default 2000. |
| `target_max_height_mm`   | number   | No       | Target points higher than this are dropped, e.g. the robot's own arms inside a table's detection box. Defaults to `max_obstacle_height_mm`. |
| `max_step_mm`            | number   | No       | Longest single forward move before looking again. Default 300. |
| `min_step_mm`            | number   | No       | Stop when the allowed step is shorter than this. Default 20. |
| `speed_mm_per_sec`       | number   | No       | Forward speed. Default 100. |
| `spin_degs_per_sec`      | number   | No       | Spin speed. Default 20. |
| `align_tolerance_deg`    | number   | No       | Spin to face the target when it is further off center than this. Default 3. |
| `max_unaligned_deg`      | number   | No       | Give up if the target is further off than this and spinning isn't safe. Default 10. |
| `min_target_points`      | number   | No       | Fewest target points that count as seeing it. Default 20. |
| `max_iterations`         | number   | No       | Most look/move cycles per approach. Default 40. |

### DoCommand

- `{"plan": true}` — look once and return what the next step would be (bearing, clearance, spin/move), plus the target centroid, nearest obstacle, which body part it limits (`limited_by`), the body slabs used (`body`), and clearance per sensor in base (forward, left, up) coordinates, without moving.

---

## Model: `erh:vmodutils:camera-aim`

**API:** `rdk:service:task`

A task that moves some joints (for example a robot's head, and its waist if needed) so that an object a vision service detects lands at a chosen spot in a camera's image, optionally at a chosen distance from the camera. `Run` aims and returns when it ends; `Stop` (or cancelling `Run`) stops the arms. Outcomes:

- `done` — on target.
- `out_of_reach` — the joints can't get the view any closer within their limits.
- `unsafe` — the only helpful move would put a `keep_clear` frame too close to the target, so nothing moved.
- `no_target` — no detection, or too few 3D points in it.
- `max_iterations` — `max_iterations` rounds ran out first.
- `cancelled` — stopped; the arms are stopped.

The output has `reason` and `steps` (each round's plan, as for `plan` below).

How it works:

1. Takes the highest-scoring 2D detection labeled `label` from `vision_service` on `camera`, crops the camera's point cloud to its box, and takes the per-axis median as the target's 3D center (needs camera intrinsics).
2. Solves for the joint values numerically through the frame system: only the listed joints of the listed arms change, within their limits, minimizing the angle between the target and the ray through `image_point`, plus the distance error when `distance_mm` is set, plus a small cost per degree of joint motion (`weight`). Nothing about the robot is hard-coded; joint directions come from the kinematics.
3. Moves each arm that changes with `MoveToJointPositions`, in the order listed, then looks again. Repeats up to `max_iterations` times, stopping when within `tolerance_deg` or when the joint limits don't allow a better view.

### Configuration

```json
{
  "camera": "camera-forehead",
  "vision_service": "chess-board-finder",
  "label": "chess-board",
  "arms": [
    {"name": "body", "joints": [2], "weight": 0.01},
    {"name": "head", "joints": [0, 2]}
  ],
  "image_point": [0.5, 0.5]
}
```

| Name                     | Type     | Required | Description |
|--------------------------|----------|----------|-------------|
| `camera`                 | string   | Yes      | Camera to aim. Must be in the frame system, downstream of the arms. |
| `vision_service`         | string   | Yes      | Vision service returning 2D detections on `camera` (or `target_camera`). |
| `target_camera`          | string   | No       | Camera that finds the target, if not `camera`; e.g. the head camera finds the board and a hand camera is aimed at it. |
| `label`                  | string   | No       | Detection label to aim at. Empty means the highest-scoring detection. |
| `arms`                   | object[] | Yes      | Arms the aim may move, in move order. `name`; `joints` = joint indexes it may change (all if empty); `weight` = cost of 1° of motion in squared degrees of aim error (default 0.001; raise it to keep an arm still unless needed). |
| `image_point`            | [x, y]   | No       | Where the target's center should land, as fractions of image width and height. Default [0.5, 0.5]. |
| `distance_mm`            | number   | No       | Wanted camera-to-target distance. Unset means don't care. |
| `distance_weight`        | number   | No       | Cost of 10 mm of distance error, in squared degrees. Default 1. |
| `view_direction`         | [x, y, z] | No      | Wanted direction of the camera's optical axis in the world frame, e.g. [0, 0, -1] to look straight down. |
| `view_weight`            | number   | No       | Cost of 1° of view direction error, in squared degrees. Default 1. |
| `keep_clear`             | string[] | No       | Frames (e.g. grippers) that must stay `clearance_mm` above, or beside, the target's 3D box (its detection's points, which include anything sitting on it). The solver steers away from breaking it, and the aim refuses to move if the plan still breaks it. |
| `clearance_mm`           | number   | No       | Clearance for `keep_clear`. Default 100. |
| `tolerance_deg`          | number   | No       | Done when the target is within this of `image_point`. Default 2. |
| `joint_limit_margin_deg` | number   | No       | Stay this far inside joint limits. Default 1. |
| `max_iterations`         | number   | No       | Most look/move rounds per aim. Default 3. |
| `min_target_points`      | number   | No       | Fewest 3D points in the box that count as seeing it. Default 20. |
| `max_target_distance_mm` | number   | No       | Ignore box points farther than this from the camera. Default 3000. |

### DoCommand

- `{"plan": true}` — look once and return the target's world position, the current and planned aim error and distance, keep-clear clearance (`planned_clearance_mm`, `closest_frame`, `safe`), and current and planned joints (degrees), without moving.

---

## Model: `erh:vmodutils:motion-with-obstacles`

A motion service that forwards everything to another motion service, and on each `Move` adds what its cameras see right now to the request's world state. Callers use it by name instead of `builtin`.

Each move:

1. Reads a point cloud from every camera and puts it in the world frame.
2. Drops points below `min_z_mm` (the floor), farther than `max_distance_mm` from the moving component, within `self_margin_mm` of any robot geometry in the frame system (arms, grippers, held parts), and inside a vertical column of radius `keep_out_radius_mm` around where the component is now and where it's going (so the piece being grabbed and the square under it aren't obstacles).
3. Bins what's left into `voxel_mm` cells. Each cell becomes a box `voxel_mm` across and only as tall as its points (plus 15 mm each way), so a flat table or board is a thin slab. A cell needs `min_points` points; past `max_obstacles` the ones nearest the moving component are kept, current and remembered alike.
4. If the machine has a world state store named `world_state_store` (the default name of the builtin `rdk:service:world_state_store`), writes the voxels it sees to it and adds the stored ones it can't see now: the camera turned away, or something is in front of them. A stored voxel is removed once a camera sees well past it (it's gone). Everything else in the store with a shape (a table someone added, say) is an obstacle too. The store's world frame is fixed to the base, so after the base drives the stored voxels are off until the cameras look again. Without a store, only what the cameras see now counts.
5. Adds the boxes as world-frame box obstacles next to any the caller passed, and plans the move with the wrapped service's `plan` DoCommand.
6. Runs the plan through the wrapped service's `execute` DoCommand. When the plan moves more than one component (say a body and an arm), it is cut into sub-steps of at most 5° per joint, and each sub-step moves every component at the same time, waiting for all before the next. Builtin motion's own execute moves the components of a step one after another, which leaves the path the planner checked (an arm can reach over a table before the body has leaned, and hit it).

Pass extra `{"camera_obstacles": false}` to skip it for one move.

```json
{
  "name": "motion-safe",
  "api": "rdk:service:motion",
  "model": "erh:vmodutils:motion-with-obstacles",
  "attributes": {
    "cameras": ["camera-forehead"],
    "voxel_mm": 40,
    "keep_out_radius_mm": 50
  }
}
```

| Attribute | Default | Description |
|---|---|---|
| `motion` | `builtin` | Motion service that does the planning. |
| `cameras` | required | Point cloud cameras. |
| `voxel_mm` | 40 | Obstacle box width. |
| `min_points` | 5 | Points a cell needs to count. |
| `min_z_mm` | 30 | Points below this world z are ignored. |
| `self_margin_mm` | 50 | Points this close to the robot's own geometry are ignored. |
| `keep_out_radius_mm` | 50 | Radius of the columns at the start and goal. |
| `max_distance_mm` | 1200 | Points farther than this from the moving component are ignored. |
| `max_obstacles` | 400 | Most boxes added per move. |
| `obstacle_shape` | `voxels` | `voxels`: one box per voxel. `segments`: one box per object (below). |
| `plane_distance_mm` | 10 | With `segments`: points this close to the table plane count as the table. Raise it for a noisy or warped table. |

With `"obstacle_shape": "segments"`, each move first splits off a large horizontal plane in reach (the table), then boxes each connected group of voxels: a thin slab per table area, one box per object. The planner gets a handful of boxes instead of hundreds.

- A group's box is the smaller of its grid box and a box turned about the vertical that holds its points with 15 mm to spare, so a long object lying diagonally gets a box along it. Either way the box spans the whole object, so an L-shaped or hollow object is filled in, and the side the camera can't see is covered too.
- A group that reaches a keep-out column stays one box per voxel, so the spot being touched and the piece being grabbed stay clear.
- Remembered voxels stay voxels. Segment boxes count first toward `max_obstacles`; voxels (column groups and memory) get what's left, nearest the moving component first.
- Picking the plane is rdk's RANSAC, and it isn't always the largest plane. If it picks an object's top, that slice becomes a slab and the rest of the object still gets its own box. If table points stray more than `plane_distance_mm` from the plane, they can join objects into one bigger box; raise `plane_distance_mm`.

DoCommand `{"obstacles": "<component>"}` returns what a move of that component would avoid right now (keep-out column at its current spot only): counts of dropped points by reason, `count`, and the box `centers` in world mm. Other DoCommands go to the wrapped service.

## Model: `erh:vmodutils:obstacle`

**API:** `rdk:component:gripper`

Publishes a configurable set of static `spatialmath.Geometry` objects so the motion service treats them as obstacles. Configure this component with a `frame` to position the obstacles in the world. `Grab` and `Open` always return errors — this gripper does not move.

### Configuration

```json
{
  "geometries": [
    { "type": "box", "x": 100, "y": 100, "z": 100 },
    { "type": "sphere", "r": 100 }
  ]
}
```

| Name         | Type  | Required | Description                                                                                  |
| ------------ | ----- | -------- | -------------------------------------------------------------------------------------------- |
| `geometries` | array | Yes      | One or more `spatialmath.GeometryConfig` entries. See the RDK `spatialmath` docs for fields. |

---

## Model: `erh:vmodutils:obstacle-open-box`

**API:** `rdk:component:gripper`

A specialised obstacle gripper that publishes the **five faces of an open-top box** (floor, front, back, left, right) as obstacle geometries. Configure with a `frame` to place the box in the world. Optionally drives a target component (e.g. a real gripper or item) to the box opening via `Grab`.

### Configuration

```json
{
  "length": 200,
  "width": 200,
  "height": 150,
  "thickness": 1,
  "to_move": "<string>",
  "motion": "<string>",
  "offset": 50
}
```

| Name        | Type   | Required | Description                                                                                                                         |
| ----------- | ------ | -------- | ----------------------------------------------------------------------------------------------------------------------------------- |
| `length`    | float  | Yes      | Box length along the X axis (mm).                                                                                                   |
| `width`     | float  | Yes      | Box width along the Y axis (mm).                                                                                                    |
| `height`    | float  | Yes      | Box height along the Z axis (mm).                                                                                                   |
| `thickness` | float  | No       | Wall thickness (mm). Defaults to `1`.                                                                                               |
| `to_move`   | string | No       | Name of the component to drive into the box opening when `Grab` is called.                                                          |
| `motion`    | string | No       | Motion service used by `Grab`. Required if `to_move` is set; defaults to `"builtin"`.                                               |
| `offset`    | float  | No       | Vertical offset (mm) added to the box's world-frame origin when computing the destination of `to_move` in `Grab`. Defaults to `50`. |

`Grab` moves `to_move` to a pose `offset` mm above the box origin, with `OZ = -1` and `Theta` copied from `to_move`'s current orientation, under a 180° orientation constraint. It always returns `false` for "did grab" (the box doesn't actually pick anything up).

---

## Model: `erh:vmodutils:calibration-checker`

**API:** `rdk:component:sensor`

Asks two or more `posetracker` components for the same AprilTag, transforms each tracker's reported tag pose into the world frame using the frame system, and computes the maximum pairwise distance between the resulting points. If the distance exceeds `tolerance_mm`, the reading flags a calibration failure.

Useful for detecting arm or camera drift: if multiple cameras observe the same fiducial, all transforms should agree on its world-frame position.

### Configuration

```json
{
  "pose_trackers": ["<tracker1>", "<tracker2>"],
  "tag_id": "0",
  "tolerance_mm": 10
}
```

| Name            | Type     | Required | Description                                                                                           |
| --------------- | -------- | -------- | ----------------------------------------------------------------------------------------------------- |
| `pose_trackers` | string[] | Yes      | At least **two** pose-tracker component names that should all see the same tag.                       |
| `tag_id`        | string   | No       | Tag identifier to look up in each tracker's `Poses` result. Defaults to `"0"`.                        |
| `tolerance_mm`  | float    | No       | Maximum allowed pairwise distance (mm) between trackers' world-frame tag positions. Defaults to `10`. |

### Readings

`Readings` (and `DoCommand` with any payload) returns a flat map containing, for each tracker:

- `<tracker>_visible`: bool — whether the tag was reported.
- `<tracker>_frame`: string — parent frame of the reported tag pose.
- `<tracker>_x` / `_y` / `_z`: float — world-frame coordinates (mm).
- `<tracker>_error` / `<tracker>_transform_error`: string — error message if the tracker call or frame-system transform failed.

Plus the aggregate fields:

```json
{
  "max_distance_mm": 7.3,
  "tolerance_mm": 10,
  "calibration_ok": true
}
```

When `calibration_ok` is `false`, an `error` field is included describing which two trackers diverged the most. When fewer than two trackers see the tag, `calibration_ok` is `true` and a `reason` field explains the skip.

---

## Model: `erh:vmodutils:session-capture`

**API:** `rdk:component:sensor`

A "session control" sensor designed to be wired into the data manager's `capture_control_sensor`. When inactive, `Readings` returns just `{"active": false}` and the data manager applies no overrides — capture is effectively off. When active, `Readings` publishes an `overrides` array (one entry per configured component) telling the data manager to capture each at its configured frequency, tagged with the current session id.

Session ids are generated from the local clock at start time as `<tag_prefix><YYYYMMDD_HHMMSS.mmm>`.

### Configuration

```json
{
  "components": [
    { "resource_name": "my-cam", "method": "ReadImage", "capture_frequency_hz": 5 },
    { "resource_name": "my-arm", "method": "EndPosition" }
  ],
  "tag_prefix": "session_"
}
```

| Name         | Type   | Required | Description                                                                                                          |
| ------------ | ------ | -------- | -------------------------------------------------------------------------------------------------------------------- |
| `components` | array  | Yes      | One or more capture targets. Each entry needs `resource_name` and `method`; `capture_frequency_hz` defaults to `10`. |
| `tag_prefix` | string | No       | Prefix prepended to the timestamped session id. Defaults to empty.                                                   |

Each entry in `components`:

| Name                   | Type   | Required | Description                                                               |
| ---------------------- | ------ | -------- | ------------------------------------------------------------------------- |
| `resource_name`        | string | Yes      | Name of the component to capture from.                                    |
| `method`               | string | Yes      | Capture method (e.g. `"ReadImage"`, `"NextPointCloud"`, `"EndPosition"`). |
| `capture_frequency_hz` | float  | No       | Capture frequency override. Defaults to `10`.                             |

### Readings

When inactive:

```json
{ "active": false }
```

When active:

```json
{
  "active": true,
  "overrides": [
    {
      "resource_name": "my-cam",
      "method": "ReadImage",
      "capture_frequency_hz": 5,
      "tags": ["session_20260501_120000.000"]
    }
  ]
}
```

### DoCommand

**`start`** — Begin a new capture session. Stamps a fresh `<tag_prefix><timestamp>` tag and flips `active` to `true`.

```json
{ "start": true }
```

Returns:

```json
{ "status": "capturing", "tags": ["session_20260501_120000.000"] }
```

**`stop`** — End the current session. Flips `active` to `false` and clears the tag list, so subsequent `Readings` calls return only `{"active": false}`.

```json
{ "stop": true }
```

Returns:

```json
{ "status": "stopped" }
```

---

## Application: `arm-control`

A self-contained browser app (`app-arm-control/index.html`) for driving an arm through a camera mounted on it — think video-game controls, but every motion is expressed in the **camera's own frame**. You pick the arm-mounted camera; pressing a control moves the arm so the camera translates or re-aims accordingly.

### How it works

There is no pose math in the app. For each control it sends a single `Move` request to the machine's motion service (default `builtin`) where:

- the **component** being moved is the camera, and
- the **destination** is a `PoseInFrame` whose `reference_frame` is the camera itself and whose pose is a small delta.

Because the reference frame is the camera's current frame, "move forward 10 mm" is simply `pose = {z: 10}` — the motion service resolves the inverse kinematics and (collision-aware) planning to move whatever arm carries the camera. The camera must be part of the machine's frame system (i.e. rigidly attached to the arm), and a motion service must be configured.

### Camera-frame convention

Translations use the Viam camera convention: **+Z forward** (out of the lens), **+X right**, **+Y down**. If a particular camera's `+Z` points *into* the lens, tick **"invert forward axis."** Twist is a roll about the view axis; "look up/down" and "yaw" re-aim the view direction. Step sizes (translation mm, rotation degrees) are adjustable live.

### Controls

| Action | Button | Key |
| ------ | ------ | --- |
| Forward / Back | Forward / Back | `W` / `S` |
| Strafe left / right | Strafe ◀ / ▶ | `A` / `D` |
| Up / Down | Up / Down | `R` / `F` |
| Twist (roll) ↺ / ↻ | Twist ↺ / ↻ | `Q` / `E` |
| Look up / down (pitch) | Look up / down | `↑` / `↓` |
| Yaw left / right | Yaw ◀ / ▶ | `←` / `→` |

### Hand-tracking mode

Optionally drive the arm with your **webcam** instead of buttons. Enable **Hand tracking**, grant camera access (this loads Google's MediaPipe hand model from a CDN), and a preview with hand landmarks appears.

It uses **rate control** with a **hold-to-engage deadman**: press and hold the **HOLD TO DRIVE** button (or **Space**) to set a neutral point at your hand's current position, then move your hand — its offset from neutral sets the direction and speed of a camera-frame move:

- left / right / up / down → strafe & up/down,
- toward / away from the webcam → forward / back,
- **pinch** (thumb + index) → close the gripper, open hand → open it (if a gripper is on the arm).

Release the button/Space to stop immediately. Sliders tune max step (mm), dead-zone, and depth gain; per-axis invert checkboxes handle webcam/mount orientation. Motion reuses the same camera-frame path (and the same joint-limit safeguards) as the manual controls.

### Running it

When deployed as a Viam application, open the hosted app for your machine — the platform injects the machine host and API key, so it connects automatically.

For local testing, open `app-arm-control/index.html` directly in a browser and either fill in the connection form or pass credentials as query params:

```
app-arm-control/index.html?host=<machine-address>.viam.cloud&api-key-id=<id>&api-key=<key>
```

The app loads the [Viam TypeScript SDK](https://ts.viam.dev) from a pinned ESM CDN, so an internet connection is required.
