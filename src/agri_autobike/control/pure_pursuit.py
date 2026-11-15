from dataclasses import dataclass
from math import cos, hypot, sin

from agri_autobike.control.odometry import PoseEstimate


@dataclass(frozen=True, slots=True)
class WheelCommand:
    left_rad_s: float
    right_rad_s: float


class PurePursuitController:
    def __init__(
        self,
        wheel_radius_m: float,
        track_width_m: float,
        lookahead_m: float,
        speed_m_s: float,
        max_angular_speed_rad_s: float,
        goal_tolerance_m: float = 0.15,
    ):
        if min(wheel_radius_m, track_width_m, lookahead_m, speed_m_s, max_angular_speed_rad_s) <= 0:
            raise ValueError("controller dimensions and limits must be positive")
        self.wheel_radius_m = wheel_radius_m
        self.track_width_m = track_width_m
        self.lookahead_m = lookahead_m
        self.speed_m_s = speed_m_s
        self.max_angular_speed_rad_s = max_angular_speed_rad_s
        self.goal_tolerance_m = goal_tolerance_m

    def command(self, pose: PoseEstimate, path: list[tuple[float, float]]) -> WheelCommand:
        if not path:
            return WheelCommand(0.0, 0.0)
        if hypot(path[-1][0] - pose.x_m, path[-1][1] - pose.y_m) <= self.goal_tolerance_m:
            return WheelCommand(0.0, 0.0)

        nearest_index = min(
            range(len(path)),
            key=lambda index: hypot(path[index][0] - pose.x_m, path[index][1] - pose.y_m),
        )
        target = path[-1]
        for point in path[nearest_index:]:
            if hypot(point[0] - pose.x_m, point[1] - pose.y_m) >= self.lookahead_m:
                target = point
                break
        dx, dy = target[0] - pose.x_m, target[1] - pose.y_m
        local_y = -sin(pose.yaw_rad) * dx + cos(pose.yaw_rad) * dy
        distance_squared = max(dx * dx + dy * dy, 1e-9)
        curvature = 2 * local_y / distance_squared
        angular = max(
            -self.max_angular_speed_rad_s,
            min(self.max_angular_speed_rad_s, self.speed_m_s * curvature),
        )
        left_linear = self.speed_m_s - angular * self.track_width_m / 2
        right_linear = self.speed_m_s + angular * self.track_width_m / 2
        return WheelCommand(left_linear / self.wheel_radius_m, right_linear / self.wheel_radius_m)
