import json
from dataclasses import asdict, dataclass
from datetime import UTC, datetime
from pathlib import Path


@dataclass(frozen=True, slots=True)
class RunRecord:
    run_id: str
    scenario_id: str
    outcome: str
    elapsed_s: float | None
    route_length_m: float | None
    minimum_clearance_m: float | None
    perception_fps: float | None
    replanning_count: int
    recorded_at: str

    @classmethod
    def create(
        cls,
        scenario_id: str,
        outcome: str,
        run_id: str,
        **metrics: float | None,
    ) -> "RunRecord":
        return cls(
            run_id=run_id,
            scenario_id=scenario_id,
            outcome=outcome,
            elapsed_s=metrics.get("elapsed_s"),
            route_length_m=metrics.get("route_length_m"),
            minimum_clearance_m=metrics.get("minimum_clearance_m"),
            perception_fps=metrics.get("perception_fps"),
            replanning_count=int(metrics.get("replanning_count") or 0),
            recorded_at=datetime.now(UTC).isoformat(),
        )


@dataclass(frozen=True, slots=True)
class ScoringRecord:
    run_id: str
    scenario_id: str
    outcome: str
    elapsed_s_ground_truth: float
    route_length_m_ground_truth: float
    minimum_clearance_m_ground_truth: float | None
    furrow_endpoints_reached: int
    recorded_at: str

    @classmethod
    def create(
        cls,
        scenario_id: str,
        outcome: str,
        elapsed_s: float,
        route_length_m: float,
        minimum_clearance_m: float | None,
        furrow_endpoints_reached: int,
        run_id: str,
    ) -> "ScoringRecord":
        return cls(
            run_id,
            scenario_id,
            outcome,
            elapsed_s,
            route_length_m,
            minimum_clearance_m,
            furrow_endpoints_reached,
            datetime.now(UTC).isoformat(),
        )


def append_run_record(path: str | Path, record: RunRecord) -> None:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    with target.open("a", encoding="utf-8") as output:
        output.write(json.dumps(asdict(record), separators=(",", ":")) + "\n")


def append_scoring_record(path: str | Path, record: ScoringRecord) -> None:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    with target.open("a", encoding="utf-8") as output:
        output.write(json.dumps(asdict(record), separators=(",", ":")) + "\n")
