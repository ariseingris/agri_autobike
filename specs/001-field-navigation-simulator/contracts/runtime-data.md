# Runtime Data Contracts

These are in-process Python contracts shared by the CV workbench and Webots adapter. They are not a network API. All timestamps are monotonic seconds; distances use metres, angles use radians, wheel speeds use rad/s, and camera pixels use BGR order at the perception boundary.

## Frame Input

| Field | Type | Meaning |
|---|---|---|
| `sequence` | `int` | Increasing frame identifier per source |
| `timestamp_s` | `float` | Capture time from monotonic clock |
| `image_bgr` | `uint8[height,width,3]` | Normalized BGR image |
| `camera_pose` | `CameraPose` | Current map/world-to-camera transform for this frame |
| `source_id` | `str` | `webcam:<index>`, `video:<path>`, or `webots:<device>` |

Sources must signal end-of-file, disconnection, and invalid frames distinctly; a stale frame must not be presented as a new observation.

## Perception Output

| Field | Type | Meaning |
|---|---|---|
| `frame_sequence` | `int` | Input frame processed |
| `status` | enum | `detected`, `not_detected`, `invalid_frame` |
| `line_pixels` | list[(float,float)] | Detected line/field geometry in image pixels |
| `lateral_error_norm` | `float?` | Normalized image-relative offset in [-1, 1] |
| `heading_error_rad` | `float?` | Local path heading estimate when available |
| `local_path_pixels` | list[(float,float)] | Optional local guidance overlay in image pixels |
| `processing_ms` | `float` | Per-frame perception time |

Missing detections use `null` values and a non-detected status; they must not reuse the previous frame's geometry.

## Sensor Snapshot

| Field | Type | Meaning |
|---|---|---|
| `timestamp_s` | `float` | Sample time |
| `wheel_angle_left_rad`, `wheel_angle_right_rad` | `float` | Cumulative wheel encoder angles |
| `wheel_speed_left_rad_s`, `wheel_speed_right_rad_s` | `float` | Current measured/estimated wheel speeds |
| `ranges_m` | mapping[str, `RangeReading`] | Exactly `front`, `rear`, `left`, `right` |
| `estimated_pose` | `Pose2D` | Odometry estimate only; not Supervisor truth |

Each `RangeReading` contains `distance_m`, `valid`, and `max_range_m`. Invalid readings cannot be interpreted as either clear space or an obstacle without an explicit configured policy.

## Mission and Route

`MissionState` contains the ordered furrow IDs, per-row state, current target, `out` goal, and mission status. `RoutePlan` contains a monotonically increasing revision, ordered map-frame waypoints, target ID, and status. A replanned route increments the revision; the UI discards obsolete route overlays.

## Drive Command

| Field | Type | Meaning |
|---|---|---|
| `created_at_s` | `float` | Monotonic creation time |
| `route_revision` | `int` | Route this command follows |
| `left_wheel_target_rad_s`, `right_wheel_target_rad_s` | `float` | Differential wheel speed targets |
| `mode` | enum | `follow`, `turn`, `stop`, `fault` |
| `reason` | `str?` | Human-readable stop/fault/replan reason |

Safety constraints: invalid/old sensor data, stale route revisions, or camera disconnection must not cause a new forward command. A stop command sets both wheel targets to zero.

## Ground Truth Boundary

Supervisor truth is a separate scoring record and is never a field in `SensorSnapshot`, `PerceptionOutput`, or `DriveCommand`. The visualization may join truth and estimated pose to show estimation error after or alongside a run, clearly labeled as ground truth.
