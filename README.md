# Agri Autobike PC Simulator and Computer Vision

Python 3.12 development environment for OpenCV camera/video perception and a Webots R2025a field-navigation prototype. Field dimensions, vehicle geometry, and sensor ranges in `config/default_field.yaml` are provisional estimates, not measurements of the real vehicle or field.

## Setup

```bash
uv sync --extra dev --locked
```

## PC camera/video perception

```bash
.venv/bin/perceive 0
.venv/bin/perceive path/to/recording.mp4
```

Press `q` or Escape to close. The view draws current Hough line segments and reports `detected` or `unavailable`. This initial detector is a generic edge/line baseline; it is not yet calibrated to the crop/soil appearance of a real field.

## Webots four-furrow world

Install Webots R2025a, then run:

```bash
.venv/bin/simulate --scenario baseline
.venv/bin/simulate --scenario center_block
.venv/bin/simulate --scenario side_block
```

The CLI launches `webots/worlds/four_furrow.wbt`; the vehicle controller uses encoder odometry, range sensors, OpenCV perception, A* and Pure Pursuit. Supervisor ground truth is restricted to scenario obstacle placement and clearance/collision scoring. The vehicle estimates local obstacles from its range readings. Use `.venv/bin/python` as Webots' controller interpreter so the installed package and OpenCV are available.

Vehicle odometry/perception records are appended to `outputs/runs.jsonl`; Supervisor ground-truth clearance and collision scores are appended separately to `outputs/scoring.jsonl`. Both include the same run ID so scoring data remains outside algorithm inputs. Route dimensions, wheel geometry, sensor behavior, and camera intrinsics are provisional simulation settings. Webots runs, FPS, route success, and hardware behavior are not claimed until measured and recorded.

See `specs/001-field-navigation-simulator/quickstart.md` for the staged run guide and limitations.
