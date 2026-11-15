# Data Model: Field Navigation Simulator

## Coordinate and unit conventions

Map positions are `(x, y)` in metres from the southwest field corner; x points east and y north. Heading is radians counter-clockwise from +x. The vehicle's forward axis is local +x. Camera pixels originate at the top-left with u right and v down; perception receives uint8 BGR images. Time is seconds. Invalid sensor measurements are represented explicitly and are never silently interpreted as metres.

## Entities

### FieldMap

- `width_m`, `height_m`: positive dimensions; initial estimates 12.0 × 10.5 m.
- `furrows`: exactly four configured furrow centerlines and traversal endpoints.
- `start_pose`, `out_pose`: configured map poses at the entry and exit doors.
- `obstacles`: repeatable static footprints associated with a scenario.
- `resolution_m`: positive occupancy-grid cell size; initial estimate 0.05 m.

### VehicleConfig

- `length_m`, `width_m`, `wheel_radius_m`, `track_width_m`: positive SI geometry; provisional body 0.65 × 0.45 m.
- `encoder_ticks_per_revolution`: positive integer when encoder conversion is configured.
- `clearance_m`, `max_linear_speed_m_s`, `max_angular_speed_rad_s`: nonnegative clearance and positive limits.

### Frame

- `image_bgr`: uint8 H×W×3 array.
- `timestamp_s`: monotonic capture time in seconds.
- `sequence`: increasing frame index.
- `source_id`: source label for webcam/video/simulator.

### LineDetection

- `status`: `detected`, `unavailable`, or `source_error`.
- `overlay_bgr`: current frame annotated only with current detections.
- `centerline_px`: optional current-frame polyline in image coordinates.
- `confidence`: optional normalized score in [0, 1].
- No-detection results contain no stale geometry.

### VehicleState and SensorReadings

- `pose_map`: estimated `(x_m, y_m, yaw_rad)` from encoder odometry.
- `left_wheel_angle_rad`, `right_wheel_angle_rad`: cumulative encoder-derived angles.
- `front_m`, `rear_m`, `left_m`, `right_m`: optional finite nonnegative distances in metres, plus validity status.
- `camera_pose`: configured or measured gimbal position/orientation for projection.

### RouteRun

- `scenario_id`, start time, elapsed seconds, ordered mission goals, current target, completed furrows, and outcome (`running`, `completed`, `collision`, `aborted`).
- `route`: ordered map-frame waypoints in metres.
- `run_id`: stable identifier shared by the controller telemetry record and Supervisor scoring record.
- `metrics`: route length, minimum obstacle clearance, perception FPS, and replanning count; values are marked unavailable when not measured. Supervisor ground-truth scores are kept in a separate record and joined only for evaluation.

## Relationships and state transitions

Each RouteRun uses one FieldMap and VehicleConfig, references one obstacle scenario, and consumes sensor/odometry samples. Furrow mission states move `pending → active → complete`; a blocked active furrow may move back to `pending` while another safe furrow is completed. The route run ends in one terminal outcome. Frame and LineDetection are paired by sequence/timestamp, never reused across later frames.
