<!--
Sync Impact Report
- Version change: template placeholders -> 1.0.0 (initial project constitution)
- Modified principles: none; five project principles established
- Added sections: Technical Constraints; Development Workflow
- Removed sections: none
- Follow-up TODOs: choose simulator engine and replace provisional map/vehicle/sensor values with measured inputs when available
-->
# Agri Autobike Simulation Constitution

## Core Principles

### I. Simulation First, Ground Truth Isolated

Develop and evaluate the initial perception, planning, and control pipeline in the PC simulator. Algorithms MUST consume only declared sensor interfaces during evaluation. Simulator ground truth MAY be used for visualization, debugging, and error metrics, but MUST NOT leak into algorithm inputs; otherwise simulation scores do not represent sensor-driven behavior.

### II. Modular Interfaces and Explicit Geometry

Keep world simulation, vehicle motion, sensor adapters, perception, planning/control, and visualization behind separate interfaces. Use SI units internally and document coordinate frames, origins, axes, and sign conventions at module boundaries. This keeps algorithms reusable across simulator, video, webcam, and future hardware sources.

### III. OpenCV-First Perception

Start line/lane perception with explainable OpenCV methods such as ROI, thresholding, contours, and geometric fitting. Deep Learning is optional and MUST be introduced only for a defined perception need with representative data and measurable acceptance criteria. YOLO MUST NOT be added solely because it is available or popular.

### IV. Separate Route Planning from Path Tracking

Use A* (or a documented alternative) for global route planning over a map representation. Use Pure Pursuit (or a documented alternative) to track waypoints and produce motion commands. Camera line/lane geometry provides local perception and MUST remain a distinct input from the global route. Differential-drive kinematics and encoder odometry MUST use documented wheel geometry and encoder conventions.

### V. Observable and Evidence-Based Results

The simulator UI MUST make the camera frame and perception overlay observable alongside a top-down map showing vehicle pose, start, door goal, obstacles, and route. Sensor readings and relevant state must be inspectable during debugging. Provisional dimensions and unmeasured FPS, accuracy, or latency MUST be labeled as estimates; completion claims require recorded validation evidence.

## Technical Constraints

- The initial development environment is PC-based Python 3.12 with NumPy, OpenCV, and PyYAML. Keep simulator/UI dependencies out of the core until an engine is selected.
- Preserve camera-source independence so simulated frames, video, webcam, and future physical camera can feed the same perception interface.
- The target vehicle has differential drive, wheel encoders, four directional range sensors, and a camera on a movable gimbal. Physical models and calibration values remain configurable until confirmed.
- The current map and suggested dimensions in `documents/tom_tat_simulator_cv_3d.md` are design inputs, not measured ground truth. Start is the `start` arrow and the initial door goal is `out` in the top-view sketch.
- Hardware deployment to Raspberry Pi 5 and ESP32-S3 follows PC simulation and must be validated separately on the physical system.

## Development Workflow

- For substantial changes, use the Spec Kit flow: specify, plan, tasks, implement, and converge. Keep specifications and plans aligned with `AGENTS.md` and project documents.
- Define observable acceptance criteria before implementation. Keep changes focused and preserve user-provided maps and documentation.
- Add or update focused checks with code changes and run the checks appropriate to the change before reporting results. Never claim a check, benchmark, or hardware validation that was not performed.
- Any change to simulator dimensions, sensor behavior, coordinate frames, or control assumptions must be reflected in the relevant documentation and visualization.

## Governance

This constitution guides project specifications, plans, implementation, and review. A proposed amendment must state its rationale and affected principles, update the semantic version, and update this document's last-amended date. MAJOR changes redefine or remove a principle; MINOR changes add a principle or materially expand governance; PATCH changes clarify wording without changing obligations. Changes to assumptions that affect user requirements require user confirmation. Review each substantial change for compliance with these principles and document any approved exception in its specification.

**Version**: 1.0.0 | **Ratified**: 2026-11-16 | **Last Amended**: 2026-11-16
