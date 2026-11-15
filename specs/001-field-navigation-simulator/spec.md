# Feature Specification: Field Navigation Simulator

**Feature Branch**: `001-field-navigation-simulator`

**Created**: 2026-11-16

**Status**: Draft

**Input**: User description: "Develop computer vision and its visualization first on PC; then run the vehicle in a simulation. The vehicle should travel through all four furrows in a zigzag pattern, then exit through out. Add roadblocks to test finding a route around them. Use Webots for the simulation."

## User Scenarios & Testing

### User Story 1 - Inspect Camera Perception (Priority: P1)

As the project developer, I can view a live or recorded camera feed with detected field lines and the locally intended travel line drawn on it, so I can assess and debug perception before integrating vehicle motion.

**Why this priority**: The user explicitly wants computer vision and its visualization to be the first development milestone.

**Independent Test**: Open a supported camera or recording, run perception, and confirm that the source image and its detection/path overlays are visible together.

**Acceptance Scenarios**:

1. **Given** a readable camera or recording source, **When** perception is started, **Then** the camera view displays incoming frames and the detected line/field geometry.
2. **Given** a frame where no usable field line is visible, **When** perception processes it, **Then** the view indicates that detection is unavailable instead of presenting a stale line as current.
3. **Given** map-relative local guidance is overlaid on the camera image, **When** the camera gimbal changes pose, **Then** the overlay updates to match the current view.

---

### User Story 2 - Run the Four-Furrow Route (Priority: P2)

As the project developer, I can start the vehicle at the marked start, have it traverse all four furrows in alternating zigzag order, and finish at the marked out door, while seeing its route and progress.

**Why this priority**: It demonstrates the intended agricultural route and the full start-to-exit journey on the supplied map.

**Independent Test**: Run the vehicle in the unobstructed environment and confirm that it enters from start, completes every furrow in a zigzag sequence, and reaches the out goal.

**Acceptance Scenarios**:

1. **Given** the configured map with no roadblocks, **When** the user starts a route, **Then** the vehicle visits each of the four furrows in alternating directions and proceeds to out.
2. **Given** an active route, **When** the user observes the visualization, **Then** the full route, vehicle position, completed furrows, current target, and exit goal are distinguishable on the map view.
3. **Given** an active simulation, **When** the user inspects the status panel, **Then** all four distance readings and both wheel-motion estimates are visible.

---

### User Story 3 - Test Roadblock Avoidance (Priority: P3)

As the project developer, I can place roadblocks in repeatable locations and observe whether the vehicle can find a safe route while preserving the furrow-coverage goal.

**Why this priority**: Roadblocks are needed to exercise path finding and replanning beyond the unobstructed baseline.

**Independent Test**: Run a scenario with a roadblock on a traversable route and verify that the vehicle avoids collision, continues the required route, and reaches out.

**Acceptance Scenarios**:

1. **Given** a roadblock blocks the current furrow but other safe lanes remain, **When** the vehicle detects it, **Then** it leaves the blocked furrow, routes through available lanes, returns to complete that furrow, and continues without collision.
2. **Given** a completed route run, **When** the user reviews its record, **Then** the outcome and route/perception timing measures are available for comparison.

---

### Edge Cases

- The camera source disconnects or stops producing frames during perception.
- Field lines are temporarily lost, obscured, or outside the camera view.
- A distance sensor returns an invalid, missing, or out-of-range reading.
- A roadblock makes the current route through a furrow unsafe; the vehicle can use another available lane and return later to complete it.
- The vehicle reaches the furrow end with insufficient space to turn safely.
- The camera gimbal changes height or angle while overlays are visible.

## Requirements

### Functional Requirements

- **FR-001**: The user MUST be able to select a live camera or recorded image source for the initial perception workflow.
- **FR-002**: The perception view MUST display incoming frames and visibly distinguish detected field lines, local travel guidance, and unavailable detection.
- **FR-003**: The environment MUST represent the supplied field map with four furrows, a marked start, and an out door goal.
- **FR-004**: The user MUST be able to start and reset a route run and observe the vehicle, route, progress, current target, and goal on a top-down map view.
- **FR-005**: On an unobstructed map, the vehicle MUST traverse all four furrows in alternating directions and then reach the out goal.
- **FR-006**: The environment MUST support configurable roadblock placements for repeatable route-avoidance scenarios.
- **FR-007**: When a roadblock blocks the current furrow but other safe lanes remain, the vehicle MUST leave the blocked furrow, route through available lanes, return to complete it, and then continue toward the exit.
- **FR-008**: The user MUST be able to inspect the four directional distance readings and the vehicle's wheel-motion estimates during a simulation run.
- **FR-009**: The displayed camera overlay MUST account for the current camera position and orientation when projecting map-relative guidance into the image.
- **FR-010**: The system MUST record run outcomes and timing data sufficient to compare baseline and roadblock scenarios.

### Key Entities

- **Field Map**: The field boundary, four furrows, traversable lanes, start, exit door, and configured obstacle locations.
- **Vehicle**: A differential-drive vehicle with a body footprint, wheel-motion estimates, position, and heading.
- **Camera View**: A sequence of frames associated with the camera's current position and orientation.
- **Distance Reading**: A directional measurement from one of the vehicle's four range sensors.
- **Route Run**: A selected start, ordered furrow goals, exit goal, obstacle scenario, progress state, and outcome.
- **Roadblock**: A configured obstacle with a position, footprint, and active state in a scenario.

## Success Criteria

### Measurable Outcomes

- **SC-001**: On the target PC, the perception view sustains at least 15 displayed frames per second for a 60-second run at the configured default camera resolution.
- **SC-002**: In the unobstructed baseline scenario, one run covers all four furrows in alternating directions and reaches the out goal without collision.
- **SC-003**: In every defined roadblock scenario with a safe complete route, the vehicle avoids collision, completes the required furrow sequence, and reaches out.
- **SC-004**: During a run, a user can distinguish the live/recorded image, detected line, local guidance, global route, vehicle pose, furrow progress, and exit goal in their respective views.
- **SC-005**: Each run records completion status, elapsed time, route length, minimum obstacle clearance, perception frame rate, and route-replanning count.

## Assumptions

- The source top-view sketch defines start at the `start` arrow, exit goal at `out`, and four furrows between them.
- The proposed field and vehicle dimensions are provisional and configurable until a measured scale reference and vehicle dimensions are provided.
- The baseline route is an alternating serpentine traversal of all four furrows followed by travel to out.
- Roadblocks are static and repeatably placed for the first avoidance scenarios; moving obstacles are outside the initial scope.
- The vehicle MUST preserve the requirement to complete every furrow: when a furrow is temporarily blocked, it detours through other available lanes and returns to complete it.
- Roadblock test scenarios are configured to leave at least one safe route that completes all furrows and reaches out.
- A 15-frame-per-second perception display target is an initial acceptance assumption and may be revised after the first PC benchmark.
- The initial camera feed may come from a PC camera or recording; simulator camera input is added when vehicle simulation is integrated.
- Simulator and algorithm ground truth are kept separate: ground truth is for visualization and scoring, while behavior is driven by declared sensor inputs.

## Out of Scope

- Scenarios where roadblocks, a blocked exit, or other failures eliminate every safe route through all remaining furrows to out. The initial roadblock suite tests detours only when at least one complete safe route exists.
- Moving roadblocks and multi-vehicle coordination.
