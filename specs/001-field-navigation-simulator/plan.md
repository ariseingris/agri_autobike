# Implementation Plan: Field Navigation Simulator

**Branch**: `001-field-navigation-simulator` | **Date**: 2026-11-16 | **Spec**: [spec.md](spec.md)

**Input**: [Feature specification](spec.md)

## Summary

Build a PC-only Computer Vision workbench first, then connect the same perception pipeline to a Webots field simulation. The baseline mission starts at `start`, covers all four furrows in alternating directions, and exits at `out`. A mission/coverage layer preserves furrow completion; A* connects row goals and makes roadblock detours; Pure Pursuit follows the active path for the differential-drive vehicle. Roadblock tests are repeatable and must leave a complete safe route. The display combines a camera/line-overlay panel with a top-down route/status panel while Webots provides the 3D scene.

## Technical Context

**Language/Version**: Python 3.12 (project `.venv`); Webots R2025a Python controller API.

**Primary Dependencies**: NumPy, OpenCV, PyYAML; Webots R2025a for the simulator. pytest and Ruff are development tools. No ROS or deep-learning framework in the MVP.

**Storage**: YAML for field, vehicle, camera, and scenario configuration; JSONL for per-run event/telemetry records. No database.

**Testing**: pytest unit tests for image geometry, map transforms, wheel odometry, A*, coverage state, route tracking and sensor adapters; deterministic Webots integration scenarios for baseline and roadblocks; manually review camera and top-view overlays. This plan does not claim any implementation or test has run.

**Target Platform**: Linux desktop in the current workspace; user reports NVIDIA RTX 5060 16 GB and Intel i7 (“256K”, exact model unclear). System RAM and end-user OS need confirmation before final benchmark reports.

**Project Type**: Python desktop workbench plus Webots robot simulation.

**Performance Goals**: Perception display ≥15 FPS over a 60-second run at an initial 640×480 resolution. Record frame rate and camera-to-overlay latency; do not infer performance from GPU specifications. Real-time simulation factor is measured during integration rather than assumed.

**Constraints**: OpenCV-first; simulator ground truth is for view/scoring only. Four furrows must be completed before `out`. Base route alternates direction by furrow. Static roadblocks only and every in-scope scenario must retain at least one safe complete route. Fully blocked routes and moving roadblocks are out of scope. Use SI units. Dimensions are provisional and configurable.

**Scale/Scope**: One field map, four furrows, `start` and `out` doors, a differential-drive vehicle, two wheel encoders, four directional range sensors, one camera on a movable gimbal, and repeatable static roadblock scenarios. Initial map assumption: 12.0 × 10.5 m, furrows 1.05 × 6.3 m, 1.8 m clear lanes, 2.1 m headlands, 1.2 m doors, vehicle 0.65 × 0.45 m.

## Constitution Check

### Pre-design gate

- **Simulation first / ground-truth isolation**: PASS. Controller decisions use declared camera/range/encoder inputs; Supervisor is limited to resets, scenario placement, and offline scoring.
- **Modular interfaces / explicit geometry**: PASS. Frame source, perception, mission coverage, global planning, tracking, Webots adapter, and visualization are separate boundaries in SI units.
- **OpenCV-first**: PASS. CV workbench comes first; DL is excluded unless a later measurable use case requires it.
- **Planning vs tracking**: PASS. Coverage sequencing owns mandatory furrow goals, A* connects/replans segments, and Pure Pursuit tracks paths.
- **Observable/evidence-based**: PASS. Camera overlay, top view, sensor values and run records are included; all dimensions/performance targets are labeled provisional until measured.

No constitution violations identified.

## Architecture and Implementation Phases

1. **CV workbench, no vehicle simulation yet**: frame sources for webcam/video; line/lane geometry; composited camera and map view; display detection loss; measure FPS/latency. This is the first demonstrable milestone.
2. **Webots field and vehicle**: field geometry, start/out gates, four furrows, differential-drive body, two motor/position-sensor pairs, four range sensors, and gimballed camera. Add a thin Webots adapter that feeds existing perception and vehicle interfaces.
3. **Coverage and navigation**: serpentine coverage mission; A* route segments; detour/defer/resume behavior for blocked furrows; Pure Pursuit path tracking; sensor-driven local obstacle observations.
4. **Evaluation scenarios**: unobstructed baseline plus deterministic roadblock layouts, all with a safe complete path. Record furrows completed, exit reached, collision count, clearance, route length, replans, cross-track error, FPS and latency.

## Design Decisions

- Use Webots R2025a stable, not nightly builds; details and official references are in [research.md](research.md).
- Keep project logic in `src/agri_autobike`; Webots worlds/controllers live under `webots/` and call the package through the configured Python environment.
- Use one OpenCV HighGUI composite window for the camera/perception and map/status panels. Keep the Webots 3D view available separately. Defer a custom Webots Robot Window until the initial viewer demonstrates a need.
- For the provisional 12 × 10.5 m field, start with a configurable 0.05 m occupancy grid (~240 × 210 cells). Inflate obstacles by the configured vehicle footprint plus a clearance margin; prevent diagonal corner cutting and smooth A* paths before tracking.
- Maintain a row-task state for each furrow (`pending`, `in_progress`, `deferred`, `complete`). A furrow is complete only after traversing its full configured centerline within tolerance. Baseline order: furrow 1 top→bottom, 2 bottom→top, 3 top→bottom, 4 bottom→top, then connect to `out` along the right side. If blocked, use an available lane/other furrow, return to finish the deferred furrow, then exit.
- Treat scenario roadblocks as hidden from vehicle planning. The Supervisor places them; four range readings update the vehicle's local obstacle evidence. A* must account for obstacle inflation based on body dimensions.
- Four directional range sensors provide sparse observations, not a complete scan. Place in-scope roadblocks so a sensor can detect them before the vehicle reaches the obstacle; log the measured range and replan from estimated odometry. Do not claim general obstacle mapping from only four fixed beams.
- Use initial 640×480 camera resolution and 15 FPS target only as a measurable prototype criterion. Camera FOV, sensor range/noise, wheel geometry, encoder resolution and gimbal bounds remain configuration inputs pending hardware values.

## Project Structure

```text
config/
├── default_field.yaml
└── scenarios.yaml
src/agri_autobike/
├── camera/
│   ├── source.py
│   └── opencv_source.py
├── perception/
│   ├── models.py
│   └── field_lines.py
├── field/
│   ├── config.py
│   └── mission.py
├── planning/
│   ├── grid.py
│   ├── astar.py
│   └── path_smoothing.py
├── control/
│   ├── odometry.py
│   └── pure_pursuit.py
├── sensors/
│   └── webots_adapter.py
├── visualization/
│   ├── camera_view.py
│   └── map_view.py
├── logging/
│   └── run_log.py
└── cli/
    ├── perception.py
    └── simulate.py
webots/
├── worlds/four_furrow.wbt
├── worlds/protos/AgriAutobike.proto
└── controllers/
    ├── agri_autobike/agri_autobike.py
    └── scenario_supervisor/scenario_supervisor.py
tests/
├── unit/
├── integration/
└── scenarios/
```

**Structure Decision**: One Python package is shared by the PC CV workbench and Webots controller. Webots-specific world files and controller entrypoints stay under `webots/`; reusable perception/planning/control logic stays inside `src/agri_autobike`. The module tree matches the dependency-ordered implementation tasks. Test hierarchy mirrors unit logic, simulator adapters, and repeatable route scenarios.

## Post-design Constitution Check

- **Ground-truth isolation**: PASS; world truth is limited to Supervisor setup and scoring.
- **Modularity / SI geometry**: PASS; coordinate conversion is isolated at the Webots adapter, and entity/units are documented in [data-model.md](data-model.md).
- **OpenCV-first**: PASS; no DL dependency or model training in the MVP.
- **Planner/controller separation**: PASS; mission coverage, A* route generation, path smoothing, and Pure Pursuit tracking are distinct modules.
- **Observability/evidence**: PASS; visualization and JSONL run records expose expected status and measured outcomes.

## Complexity Tracking

No constitution violations or unnecessary architectural projects are proposed.
