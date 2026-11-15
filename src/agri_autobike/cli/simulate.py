import argparse
import os
import shutil
import subprocess
import uuid
from pathlib import Path

from agri_autobike.field.config import load_field_config
from agri_autobike.field.scenarios import load_scenarios


def main() -> int:
    parser = argparse.ArgumentParser(description="Launch an Agri Autobike Webots scenario")
    parser.add_argument("--scenario", default="baseline", help="scenario id from config/scenarios.yaml")
    parser.add_argument("--world", type=Path, help="optional Webots world path")
    args = parser.parse_args()

    root = Path(__file__).resolve().parents[3]
    field = load_field_config(root / "config/default_field.yaml")
    scenarios = load_scenarios(root / "config/scenarios.yaml", field)
    if args.scenario not in scenarios:
        parser.error(f"unknown scenario {args.scenario!r}; choose from {', '.join(scenarios)}")
    executable = shutil.which("webots")
    if executable is None:
        parser.error("Webots was not found on PATH; install Webots R2025a and retry")
    world = args.world or root / "webots/worlds/four_furrow.wbt"
    environment = os.environ.copy()
    environment["AGRI_SCENARIO"] = args.scenario
    environment["AGRI_RUN_ID"] = uuid.uuid4().hex
    return subprocess.run([executable, str(world)], cwd=root, env=environment, check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())
