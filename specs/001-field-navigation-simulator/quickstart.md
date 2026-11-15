# Quickstart and Validation Guide

## Prerequisites

- Python 3.12 and the repository `.venv`.
- Dependencies synchronized with `uv sync --extra dev --locked`.
- Webots R2025a installed and available on `PATH` for simulation.
- Webots controller interpreter set to `.venv/bin/python`.

## Stage 1: PC perception

```bash
.venv/bin/perceive 0
.venv/bin/perceive /path/to/field-test.mp4
```

Expected: the current frame and current OpenCV line segments display together with `detected` or `unavailable`. `q` or Escape closes the window and releases the source. This generic edge/line baseline has not been validated against real crop footage. The FPS target remains unmeasured.

## Stage 2: Webots baseline and roadblocks

```bash
.venv/bin/simulate --scenario baseline
.venv/bin/simulate --scenario center_block
.venv/bin/simulate --scenario side_block
```

Expected: Webots opens the four-furrow world, and the composite display shows camera lines, conditionally projected current route, top-down route/pose/progress, and four distance readings. The baseline controller follows alternating furrow endpoints, then the `out` pose. Roadblock scenarios place repeatable static blocks through the Supervisor; vehicle replanning receives obstacles estimated from range readings.

Match records by `run_id`: `outputs/runs.jsonl` contains the vehicle controller's odometry outcome, elapsed simulation time, route length, perception display FPS, and replanning count; `outputs/scoring.jsonl` contains Supervisor-only furrow completion, ground-truth route length, minimum clearance, and collision outcome. Confirm all four furrow endpoints were reached, `out` was reached, and the ground-truth score reports no collision before treating the scenario as passing.

## Limits

Webots world geometry and `config/default_field.yaml` contain provisional values. The generic OpenCV detector, range-based obstacle position estimate, differential-drive simulation, and camera projection are development approximations. No Webots run, PC FPS benchmark, physical calibration, or hardware validation is reported by this guide; record those results after running on the target environment. Ground truth is used by the Supervisor only to place scenario obstacles and score clearance/collision.
