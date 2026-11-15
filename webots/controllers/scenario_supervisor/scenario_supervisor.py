import math
import os
from pathlib import Path

from agri_autobike.field.config import load_field_config
from agri_autobike.field.scenarios import load_scenarios
from agri_autobike.logging.run_log import ScoringRecord, append_scoring_record


def main() -> None:
    from controller import Supervisor

    root = Path(__file__).resolve().parents[3]
    field = load_field_config(root / "config/default_field.yaml")
    scenarios = load_scenarios(root / "config/scenarios.yaml", field)
    supervisor = Supervisor()
    scenario_id = os.environ.get("AGRI_SCENARIO", supervisor.getCustomData() or "baseline")
    run_id = os.environ.get("AGRI_RUN_ID", "webots-run")
    if scenario_id not in scenarios:
        raise ValueError(f"unknown scenario: {scenario_id}")
    selected = scenarios[scenario_id]
    node_names = ("BLOCK_FURROW_2", "BLOCK_FURROW_3")
    for node_name in node_names:
        node = supervisor.getFromDef(node_name)
        node.getField("translation").setSFVec3f([0, 0, -20])
    for obstacle, node_name in zip(selected.obstacles, selected.node_names, strict=True):
        node = supervisor.getFromDef(node_name)
        node.getField("translation").setSFVec3f([obstacle.center_x_m, obstacle.center_y_m, 0.25])

    vehicle = supervisor.getFromDef("AGRI_AUTOBIKE")
    clearance = float("inf")
    vehicle_radius = math.hypot(field.vehicle_length_m / 2, field.vehicle_width_m / 2)
    timestep = int(supervisor.getBasicTimeStep())
    start_time = supervisor.getTime()
    previous_position = vehicle.getPosition()
    route_length = 0.0
    reached_endpoints: set[tuple[int, str]] = set()
    while supervisor.step(timestep) != -1:
        position = vehicle.getPosition()
        route_length += math.hypot(position[0] - previous_position[0], position[1] - previous_position[1])
        previous_position = position
        for furrow in field.furrows:
            if math.hypot(position[0] - furrow.center_x_m, position[1] - furrow.start_y_m) <= 0.2:
                reached_endpoints.add((furrow.furrow_id, "start"))
            if math.hypot(position[0] - furrow.center_x_m, position[1] - furrow.end_y_m) <= 0.2:
                reached_endpoints.add((furrow.furrow_id, "end"))
        collision = False
        for obstacle in selected.obstacles:
            obstacle_radius = math.hypot(obstacle.width_m / 2, obstacle.height_m / 2)
            distance = math.hypot(position[0] - obstacle.center_x_m, position[1] - obstacle.center_y_m)
            clearance = min(clearance, distance - vehicle_radius - obstacle_radius)
            collision = collision or distance < vehicle_radius + obstacle_radius
        if collision:
            append_scoring_record(
                root / "outputs/scoring.jsonl",
                ScoringRecord.create(
                    scenario_id,
                    "collision",
                    supervisor.getTime() - start_time,
                    route_length,
                    max(0.0, clearance),
                    len(reached_endpoints),
                    run_id,
                ),
            )
            break
        at_out = math.hypot(position[0] - field.out_pose.x_m, position[1] - field.out_pose.y_m) <= 0.25
        if at_out and len(reached_endpoints) == 2 * len(field.furrows):
            append_scoring_record(
                root / "outputs/scoring.jsonl",
                ScoringRecord.create(
                    scenario_id,
                    "completed",
                    supervisor.getTime() - start_time,
                    route_length,
                    max(0.0, clearance) if math.isfinite(clearance) else None,
                    len(reached_endpoints),
                    run_id,
                ),
            )
            break


if __name__ == "__main__":
    main()
