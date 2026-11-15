from dataclasses import dataclass
from math import isfinite
from pathlib import Path

import yaml

from agri_autobike.field.config import FieldConfig
from agri_autobike.planning.grid import RectObstacle


@dataclass(frozen=True, slots=True)
class Scenario:
    scenario_id: str
    obstacles: tuple[RectObstacle, ...]
    node_names: tuple[str, ...]


def load_scenarios(path: str | Path, field: FieldConfig) -> dict[str, Scenario]:
    with Path(path).open(encoding="utf-8") as source:
        data = yaml.safe_load(source)
    scenarios = {}
    for scenario_id, definition in data["scenarios"].items():
        obstacle_definitions = definition.get("obstacles", [])
        obstacles = tuple(
            RectObstacle(
                float(item["x_m"]),
                float(item["y_m"]),
                float(item["width_m"]),
                float(item["height_m"]),
            )
            for item in obstacle_definitions
        )
        node_names = tuple(item["id"].upper() for item in obstacle_definitions)
        for obstacle in obstacles:
            if (
                not all(
                    isfinite(value)
                    for value in (
                        obstacle.center_x_m,
                        obstacle.center_y_m,
                        obstacle.width_m,
                        obstacle.height_m,
                    )
                )
                or obstacle.width_m <= 0
                or obstacle.height_m <= 0
            ):
                raise ValueError(f"scenario {scenario_id}: obstacle dimensions must be positive")
            if not (
                obstacle.width_m / 2 <= obstacle.center_x_m <= field.width_m - obstacle.width_m / 2
                and obstacle.height_m / 2 <= obstacle.center_y_m <= field.height_m - obstacle.height_m / 2
            ):
                raise ValueError(f"scenario {scenario_id}: obstacle lies outside field bounds")
        scenarios[scenario_id] = Scenario(scenario_id, obstacles, node_names)
    if not scenarios:
        raise ValueError("at least one scenario must be configured")
    return scenarios
