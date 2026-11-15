# Research: Field Navigation Simulator

**Feature**: `001-field-navigation-simulator`
**Date**: 2026-11-16

## Decisions

### 1. Simulator: Webots R2025a stable release

- **Decision**: Use Webots as the 3D robot simulator, as selected by the user. Target the latest stable release identified in official releases (R2025a), not a nightly build.
- **Rationale**: Webots already models robot cameras, distance sensors, rotational motors, position sensors/encoders, supervisor control, and Python controllers. That maps directly to this vehicle and avoids writing a physics/sensor simulator from scratch.
- **Alternatives considered**: Godot is flexible for custom scenes, but would require project-owned vehicle physics and sensor behavior. It is not selected because robot sensor models and controller APIs are the immediate need.
- **Sources**: [Webots releases](https://github.com/cyberbotics/webots/releases); [Webots sensor guide](https://www.cyberbotics.com/doc/guide/sensors?version=master); [Webots Python controller guide](https://github.com/cyberbotics/webots/blob/master/docs/guide/using-python.md).

### 2. Camera-to-OpenCV adapter

- **Decision**: Use one frame-source interface. The PC-only CV stage reads a webcam or video; the later Webots adapter reads the simulated camera. Both return the same BGR frame shape and timestamp/sequence metadata to perception.
- **Rationale**: Webots exposes the camera image through `getImage()` as a BGRA buffer; `getImageArray()` is documented as slower. Convert the buffer once at the adapter boundary before calling the OpenCV pipeline.
- **Display decision**: Start with one OpenCV HighGUI composite window showing a camera panel and a top-down panel. The standalone stage can display the supplied map and route preview; the Webots stage adds live vehicle pose, completed furrows, obstacle readings, and current route. Keep Webots' 3D scene visible for a second, spatial view. This avoids a separate GUI stack during the first CV milestone.
- **Alternative considered**: A custom Webots Robot Window could host a dashboard, but adds a browser UI and controller/UI data-transfer layer. Defer it unless the composite window proves insufficient.
- **Sources**: [Webots Camera reference](https://github.com/cyberbotics/webots/blob/master/docs/reference/camera.md); [Webots UI guide](https://github.com/cyberbotics/webots/blob/master/docs/guide/the-user-interface.md); [Robot Window samples](https://github.com/cyberbotics/webots/blob/master/docs/guide/samples-howto.md).

### 3. Vehicle, encoders, gimbal, and four range sensors

- **Decision**: Model the two drive wheels as rotational motors with wheel position sensors; derive encoder odometry from angle deltas and configured wheel radius/track width. Use a movable camera mount with actuated pitch/yaw and a height joint if height changes during a run.
- **Distance sensors**: Use four independently configured directional sensors as the initial front/rear/left/right layout. Normalize each device's configured response into metres in the sensor adapter. A Webots `DistanceSensor` output is defined by its lookup table and must not be assumed to equal metres by default.
- **Roadblock detectability**: Four fixed directional range readings are sparse near-field observations, not a full map. Each test roadblock must intersect a sensor's visible beam before the vehicle reaches its stopping/turning boundary. Repeated measurements are placed into the local map using the estimated vehicle pose. Avoid test layouts where the only bypass requires detecting an obstacle behind the vehicle or outside all sensor beams.
- **Supervisor boundary**: Use a Webots Supervisor for world reset, roadblock placement, and ground-truth scoring only. The vehicle behavior receives camera and distance sensor readings plus its own encoder odometry; it does not read the Supervisor's obstacle positions or vehicle ground truth.
- **Sources**: [Webots motor reference](https://github.com/cyberbotics/webots/blob/master/docs/reference/motor.md); [Webots position sensor reference](https://github.com/cyberbotics/webots/blob/master/docs/reference/positionsensor.md); [Webots distance sensor reference](https://github.com/cyberbotics/webots/blob/master/docs/reference/distancesensor.md); [Supervisor programming](https://github.com/cyberbotics/webots/blob/master/docs/guide/supervisor-programming.md); [Webots encoder sample](https://github.com/cyberbotics/webots/blob/master/docs/guide/samples-devices.md).

### 4. Four-furrow coverage and roadblock detours

- **Decision**: Separate mission coverage from point-to-point path search. The mission layer tracks four furrows as pending/in-progress/complete and uses a serpentine baseline order. A* finds safe transit paths between furrow endpoints and around roadblocks. If a furrow is temporarily blocked, defer it, use another available lane/furrow, then return and complete it before `out`.
- **Grid**: Start with a configurable 0.05 m occupancy grid for the provisional 12 m × 10.5 m map (about 240 × 210 cells). Inflate occupied cells by the vehicle footprint plus clearance. Use 8-connected A* with diagonal corner-cut prevention, then smooth the path before tracking. Grid spacing and clearance are configuration values, not final physical specifications.
- **Why not A* alone**: Point-to-point A* does not guarantee that every furrow is covered in the required order and does not itself encode wheel/turn constraints. The coverage layer owns the goals; A* connects them.
- **Path tracking**: Pure Pursuit follows the smoothed route. Convert requested curvature to yaw rate and differential wheel speeds using the configured track width and wheel radius. Tune lookahead and speed at row ends; too short a lookahead can oscillate and too long can cut corners.
- **Roadblock scope**: Static, repeatable placements only; every in-scope placement must leave at least one safe route that completes all four furrows and reaches `out`. Fully blocked routes are out of scope. Sensor detections, not world ground truth, update the vehicle's local obstacle knowledge.
- **Sources**: [Coulter, Pure Pursuit implementation report](https://publications.ri.cmu.edu/storage/publications/pub_files/pub3/coulter_r_craig_1992_1/coulter_r_craig_1992_1.pdf); [Choset, coverage of known spaces](https://doi.org/10.1023/A:1008958800904); [A* original paper](https://ai.stanford.edu/~nilsson/OnlinePubs-Nils/PublishedPapers/astar.pdf); [Nav2 robot footprint guidance](https://docs.nav2.org/rolling/configuration_and_development/first_time_robot_setup_guide/footprint/setup_footprint/); [Nav2 inflation layer](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/costmap_2d/inflation/).

### 5. Provisional field geometry and turning room

- **Decision**: Retain the previously proposed simulator dimensions as configurable starting values: field 12 m × 10.5 m; furrows approximately 1.05 m wide × 6.3 m long; clear inter-furrow lanes approximately 1.8 m; 2.1 m headlands; 1.2 m doors; and an assumed 0.65 m × 0.45 m vehicle.
- **Image-ratio calculation**: The field outline in `topview_map_simulation.png` is approximately 670 × 521 pixels. Scaling its 670 px width to 12 m gives about 0.0179 m/px: furrow width 60 px ≈ 1.07 m, gap 100 px ≈ 1.79 m, furrow length 350 px ≈ 6.27 m, and side margins 60–70 px ≈ 1.07–1.25 m. The drawn top/bottom headlands are only about 1.4–1.6 m at that scale; they were increased to 2.1 m each to allow a smoother U-turn.
- **Turn estimate**: Adjacent furrow-center paths are about 1.05 + 1.8 = 2.85 m apart, giving an approximate 1.43 m radius for a semicircle between them. Adding half the assumed vehicle width (0.225 m) and 0.15 m clearance gives about 1.80 m swept depth; a 2.1 m headland leaves roughly 0.30 m margin. This must be recomputed when the actual vehicle footprint is known.
- **Agronomy caveat**: These values are for simulator geometry and route clearance, not crop-spacing recommendations. Appropriate crop row/bed spacing depends on crop and equipment; [University of Vermont Extension](https://www.uvm.edu/vtvegandberry/factsheets/rowspacing.html) describes that dependence.
- **Source asset**: [Top-view map](../../documents/topview_map_simulation.png).

### 6. Performance and environment

- **Decision**: Keep Python 3.12 and the existing `.venv`; Webots' current Python controller guide states support from Python 3.8, so the project version is within the documented range. Configure Webots controllers to use `.venv/bin/python` so OpenCV and project modules are available.
- **Initial performance target**: At least 15 displayed camera frames per second for 60 seconds at configured default resolution; use 640×480 as the initial benchmark resolution. Report measured frame rate and latency, and revise only with user agreement or benchmark evidence.
- **Compute**: Use CPU OpenCV first; the user reports RTX 5060 16 GB and Intel i7 (model reported as “256K”). GPU acceleration is not required for line geometry. The exact CPU model, system RAM, and host OS still need confirmation for a reproducible performance statement.
- **Dependencies**: Existing project deps (NumPy, OpenCV, PyYAML, pytest, Ruff); add no deep-learning framework or ROS for MVP. Use YAML for field/vehicle/scenario configuration and JSONL for per-run telemetry.
- **Sources**: [Webots Python guide](https://github.com/cyberbotics/webots/blob/master/docs/guide/using-python.md); [Webots R2025a release](https://github.com/cyberbotics/webots/releases/tag/R2025a).

## Resolved assumptions versus open calibration inputs

The simulator engine, first route sequence, obstacle policy, and display-first phase order are now resolved. The following values remain configurable inputs rather than blockers for the first plan: actual vehicle length/width, wheel radius and track width, encoder counts per revolution, range-sensor model/range/aperture/noise, camera FOV/resolution, and gimbal limits. The first implementation can use the documented provisional values, then recalculate route clearances after the user supplies measurements.
