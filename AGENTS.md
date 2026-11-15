# Project instructions

## Project goal

Build a PC-based 3D simulator and visualization environment for the Agri Autobike, then develop and evaluate its computer-vision, route-planning, and motion-control pipeline before hardware deployment.

Current project requirements and provisional dimensions are summarized in [`documents/tom_tat_simulator_cv_3d.md`](documents/tom_tat_simulator_cv_3d.md). The source top-view sketch is [`documents/topview_map_simulation.png`](documents/topview_map_simulation.png). Treat estimated dimensions as provisional until the user provides a real-world scale reference.

## Engineering principles

- Keep the simulator, sensor adapters, perception, planning/control, and visualization as separate modules.
- Use SI units (meters, seconds, radians) internally. Document coordinate frames and sign conventions at module boundaries.
- Keep simulator ground truth out of algorithm inputs during evaluation; use it only for display, debugging, and error metrics.
- Use OpenCV-first perception. Make Deep Learning optional and add it only for a defined use case with measurable criteria.
- Use A* for global route planning and Pure Pursuit for tracking route waypoints; do not conflate these with camera line/lane detection.
- Account for the differential-drive vehicle, wheel encoders, four directional range sensors, and the camera's movable gimbal.
- Keep camera frames behind a replaceable source interface so simulated camera, video, webcam, and later physical camera can share the perception pipeline.
- Do not present provisional dimensions, FPS, accuracy, or simulation results as measured facts.
- For substantial features, use the installed Spec Kit workflow: specify, plan, tasks, then implement. Preserve existing user documents and assets.

## Development environment

- Use the repository virtual environment at `.venv` with Python 3.12, as pinned by `.python-version`.
- Recreate/sync project and development dependencies with `uv sync --extra dev --locked`.
- Keep runtime dependencies in `pyproject.toml`; avoid adding a simulator/UI framework until the simulator engine is selected.
- Do not commit `.venv`, generated simulation outputs, caches, or local secrets.

## Reporting

- State what changed and which checks were actually run.
- Do not claim tests, benchmarks, or hardware validation without recorded evidence.
- Record known limitations and distinguish simulation behavior from real-vehicle behavior.

## General working principles

- State assumptions before coding. If a requirement is unclear, ask or list the available choices instead of guessing. Point out a simpler approach when one fits.
- Keep changes minimal. Modify only what directly supports the request, follow the existing style, and avoid unrelated refactoring or cleanup.
- Define observable pass/fail criteria for the task and verify them with actual command output. For bugs, inspect the relevant code and reproduce the problem before changing it.
- Read existing code and history before relying on APIs, paths, or behavior. Do not invent names or claim causes without evidence.
- Prefer checks that exercise the actual user workflow when practical. Report only checks that were run and their results.
- For substantial work, explore and propose a short plan before implementation. Preserve user documents and assets.
- Keep code self-explanatory. Do not add `#` comments to code; when a brief note is necessary, include only the essential explanation.
- Keep responses concise and direct. At task completion, summarize changes, verification, and remaining risks in one to three lines.
