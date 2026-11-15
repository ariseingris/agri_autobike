# Tasks: Field Navigation Simulator

**Input**: Design documents from `specs/001-field-navigation-simulator/`

**Prerequisites**: `plan.md`, `spec.md`, `research.md`, `data-model.md`, `contracts/frame-source.md`, `quickstart.md`

## Phase 1: Setup

**Purpose**: No additional project setup is needed; Python package, dependencies, and virtual environment already exist.

## Phase 2: Foundational

**Purpose**: Shared boundaries required before story implementation.

- [X] T001 [P] Create package module boundaries for camera, perception, field, planning, control, sensors, visualization, and logging under `src/agri_autobike/`
- [X] T002 Document map, vehicle, camera-image, and sensor unit conventions in `src/agri_autobike/__init__.py`

## Phase 3: User Story 1 - Inspect Camera Perception (Priority: P1) 🎯 MVP

**Goal**: Display live or recorded BGR frames with current OpenCV field-line geometry and explicit unavailable status.

**Independent Test**: Run on a readable webcam/video and observe frame plus overlay; use a frame with no usable line and confirm status is unavailable with no stale line; verify source closes on exit.

- [X] T003 [P] [US1] Define `Frame` and `FrameSource` protocol, including BGR shape, monotonic timestamp, sequence, source id, end-of-stream, and error behavior in `src/agri_autobike/camera/source.py`
- [X] T004 [US1] Implement OpenCV webcam and video sources with explicit frame conversion and cleanup in `src/agri_autobike/camera/opencv_source.py`
- [X] T005 [P] [US1] Define current-frame line detection result and unavailable status without stale geometry in `src/agri_autobike/perception/models.py`
- [X] T006 [US1] Implement explainable ROI/Canny/Hough field-line detection in `src/agri_autobike/perception/field_lines.py`
- [X] T007 [US1] Add a CLI to select webcam index or video path and run frame acquisition plus perception in `src/agri_autobike/cli/perception.py`
- [X] T008 [US1] Display the current camera frame, detected geometry, and detection status with OpenCV HighGUI in `src/agri_autobike/visualization/camera_view.py`
- [X] T009 [US1] Add a `perceive` console entry point and CLI argument metadata in `pyproject.toml`

**Checkpoint**: The user can inspect supported camera/video frames with current line overlay and explicit loss-of-detection state.

## Phase 4: User Story 2 - Run the Four-Furrow Route (Priority: P2)

**Goal**: Configure field and vehicle geometry, run a serpentine four-furrow mission in Webots, and inspect progress and declared sensor readings.

**Independent Test**: On the baseline world, reach all four alternating furrow endpoints and the `out` pose without collision; inspect route, progress, pose estimate, encoders, and four range readings.

- [X] T010 [P] [US2] Define validated SI field, furrow, door, vehicle, and sensor configuration models in `src/agri_autobike/field/config.py`
- [X] T011 [P] [US2] Create the initial configurable field and vehicle YAML with values labeled provisional in `config/default_field.yaml`
- [X] T012 [US2] Build serpentine furrow goals and pending/active/complete mission transitions in `src/agri_autobike/field/mission.py`
- [X] T013 [US2] Create the four-furrow Webots world, start/out doors, vehicle footprint, headlands, and camera view in `webots/worlds/four_furrow.wbt`
- [X] T014 [US2] Add differential-drive wheel motors, encoder devices, movable camera gimbal, and four directional distance sensors in `webots/worlds/protos/AgriAutobike.proto`
- [X] T015 [US2] Convert Webots camera BGRA frames and device readings into project frame/sensor contracts in `src/agri_autobike/sensors/webots_adapter.py`
- [X] T016 [US2] Derive differential-drive odometry from wheel-angle deltas and configured wheel geometry in `src/agri_autobike/control/odometry.py`
- [X] T017 [US2] Add Webots controller startup, reset, sensor polling, and safe motor stop behavior in `webots/controllers/agri_autobike/agri_autobike.py`
- [X] T018 [US2] Render field, full mission route, vehicle estimate, furrow progress, goal, and four sensor values in `src/agri_autobike/visualization/map_view.py`

**Checkpoint**: The unobstructed route completes all furrows and exits while its state and declared sensor inputs are inspectable.

## Phase 5: User Story 3 - Test Roadblock Avoidance (Priority: P3)

**Goal**: Run repeatable static roadblock scenarios, detour safely, return to deferred furrows, and record outcomes.

**Independent Test**: Run every configured scenario with a complete safe route; verify no collision, all furrows complete, `out` reached, and required metrics are present in the run record.

- [X] T019 [P] [US3] Define named static roadblock scenarios and validate placements against field bounds in `config/scenarios.yaml`
- [X] T020 [US3] Implement occupancy grid construction and footprint/clearance inflation in `src/agri_autobike/planning/grid.py`
- [X] T021 [US3] Implement 8-connected A* with diagonal corner-cut prevention and path smoothing in `src/agri_autobike/planning/astar.py`
- [X] T022 [US3] Replan from vehicle sensor knowledge and defer/requeue blocked furrows in `src/agri_autobike/field/mission.py`
- [X] T023 [US3] Implement Pure Pursuit waypoint tracking and differential wheel-speed conversion in `src/agri_autobike/control/pure_pursuit.py`
- [X] T024 [US3] Keep Supervisor ground truth isolated to world reset, visualization, and scoring in `webots/controllers/scenario_supervisor/scenario_supervisor.py`
- [X] T025 [US3] Record controller telemetry and Supervisor-only scoring with a shared run ID as JSONL in `src/agri_autobike/logging/run_log.py`
- [X] T026 [US3] Add scenario selection and baseline/roadblock run controls in `src/agri_autobike/cli/simulate.py`
- [X] T027 [US3] Extend the composite view to show camera projection only when calibration and current gimbal pose are available in `src/agri_autobike/visualization/camera_view.py`

**Checkpoint**: Repeatable safe detours preserve complete furrow coverage and produce comparable run records.

## Phase 6: Polish and Cross-Cutting Concerns

- [X] T028 [P] Document installation, CLI use, simulator launch, provisional settings, and limitations in `README.md`
- [X] T029 [P] Document Webots interpreter and world setup in `specs/001-field-navigation-simulator/quickstart.md`
- [ ] T030 Measure and record perception display FPS and latency on the target PC in `specs/001-field-navigation-simulator/performance-results.md` (requires Webots R2025a, unavailable in the current environment)

## Dependencies & Execution Order

### Phase Dependencies

- Setup has no work remaining.
- Foundational tasks precede user story implementation.
- User stories proceed by priority. US2 consumes the frame/sensor contracts from US1 and adds Webots; US3 depends on US2's world, vehicle, and mission state.
- Polish depends on the user stories being completed.

### Parallel Opportunities

- T001 and T002 can be done in parallel if package documentation is kept separate from module creation.
- In US1, T003 and T005 are independent; source adapter, perception algorithm, and visualization can be developed on separate modules after their contracts are agreed.
- In US2, configuration models and YAML (T010–T011) can proceed alongside world asset work (T013–T014).
- In US3, scenario schema and grid/A* work are independent until mission replanning integration.

### Implementation Strategy

Deliver US1 as the MVP first: source contract, webcam/video adapters, OpenCV line detection, and explicit display status. Then integrate the same frame contract into the Webots camera and add baseline route execution before obstacle scenarios. Performance and route success remain unclaimed until recorded runs exist.
