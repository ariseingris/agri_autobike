from dataclasses import dataclass
from enum import StrEnum

from agri_autobike.field.config import FieldConfig, Pose2D
from agri_autobike.planning.astar import astar_path
from agri_autobike.planning.grid import OccupancyGrid


class FurrowStatus(StrEnum):
    PENDING = "pending"
    ACTIVE = "active"
    COMPLETE = "complete"


@dataclass(slots=True)
class FurrowProgress:
    furrow_id: int
    entry: Pose2D
    exit: Pose2D
    status: FurrowStatus = FurrowStatus.PENDING


class FurrowMission:
    def __init__(self, field: FieldConfig):
        self.field = field
        self.furrows = [
            FurrowProgress(
                furrow.furrow_id,
                Pose2D(furrow.center_x_m, furrow.end_y_m, -1.570796),
                Pose2D(furrow.center_x_m, furrow.start_y_m, -1.570796),
            )
            if furrow.furrow_id % 2
            else FurrowProgress(
                furrow.furrow_id,
                Pose2D(furrow.center_x_m, furrow.start_y_m, 1.570796),
                Pose2D(furrow.center_x_m, furrow.end_y_m, 1.570796),
            )
            for furrow in field.furrows
        ]
        self._deferred: set[int] = set()
        self._deferred_once: set[int] = set()
        self._activate_next()
        self.finished = False

    @property
    def current(self) -> FurrowProgress | None:
        return next((item for item in self.furrows if item.status is FurrowStatus.ACTIVE), None)

    @property
    def entered(self) -> bool:
        return self._entered

    @property
    def target(self) -> Pose2D:
        active = self.current
        if active is not None:
            return active.exit if getattr(self, "_entered", False) else active.entry
        return self.field.out_pose

    def route_preview(self) -> list[tuple[float, float]]:
        points = [(self.field.start_pose.x_m, self.field.start_pose.y_m)]
        for furrow in self.furrows:
            points.extend(
                ((furrow.entry.x_m, furrow.entry.y_m), (furrow.exit.x_m, furrow.exit.y_m))
            )
        points.append((self.field.out_pose.x_m, self.field.out_pose.y_m))
        return points

    def mark_entered(self) -> None:
        if self.current is None:
            raise RuntimeError("no active furrow")
        self._entered = True

    def complete_current(self) -> None:
        active = self.current
        if active is None or not getattr(self, "_entered", False):
            raise RuntimeError("furrow must be entered before it can be completed")
        active.status = FurrowStatus.COMPLETE
        self._entered = False
        self._activate_next()

    def defer_current(self) -> None:
        active = self.current
        if active is None:
            return
        active.status = FurrowStatus.PENDING
        self._deferred.add(active.furrow_id)
        self._deferred_once.add(active.furrow_id)
        self._entered = False
        self._activate_next()

    def was_deferred(self, furrow_id: int) -> bool:
        return furrow_id in self._deferred_once

    def plan_to_current_target(self, grid: OccupancyGrid, from_position_m: tuple[float, float]):
        target = self.target
        route = astar_path(grid, from_position_m, (target.x_m, target.y_m))
        if route is None and self.current is not None:
            self.defer_current()
            target = self.target
            route = astar_path(grid, from_position_m, (target.x_m, target.y_m))
        return route

    def _activate_next(self) -> None:
        self._entered = False
        pending = next(
            (
                item
                for item in self.furrows
                if item.status is FurrowStatus.PENDING and item.furrow_id not in self._deferred
            ),
            None,
        )
        if pending is None and self._deferred:
            self._deferred.clear()
            pending = next((item for item in self.furrows if item.status is FurrowStatus.PENDING), None)
        if pending is None:
            self.finished = True
            return
        pending.status = FurrowStatus.ACTIVE
