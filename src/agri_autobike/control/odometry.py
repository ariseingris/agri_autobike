from dataclasses import dataclass
from math import cos, pi, sin


@dataclass(frozen=True, slots=True)
class PoseEstimate:
    x_m: float
    y_m: float
    yaw_rad: float


class DifferentialDriveOdometry:
    def __init__(self, wheel_radius_m: float, track_width_m: float, initial_pose: PoseEstimate):
        if wheel_radius_m <= 0 or track_width_m <= 0:
            raise ValueError("wheel radius and track width must be positive")
        self.wheel_radius_m = wheel_radius_m
        self.track_width_m = track_width_m
        self.pose = initial_pose
        self.left_angle_rad: float | None = None
        self.right_angle_rad: float | None = None

    def update(self, left_angle_rad: float, right_angle_rad: float) -> PoseEstimate:
        if self.left_angle_rad is None or self.right_angle_rad is None:
            self.left_angle_rad = left_angle_rad
            self.right_angle_rad = right_angle_rad
            return self.pose

        left_delta = left_angle_rad - self.left_angle_rad
        right_delta = right_angle_rad - self.right_angle_rad
        self.left_angle_rad = left_angle_rad
        self.right_angle_rad = right_angle_rad
        left_distance = left_delta * self.wheel_radius_m
        right_distance = right_delta * self.wheel_radius_m
        distance = (left_distance + right_distance) / 2
        yaw_delta = (right_distance - left_distance) / self.track_width_m
        mid_yaw = self.pose.yaw_rad + yaw_delta / 2
        yaw = (self.pose.yaw_rad + yaw_delta + pi) % (2 * pi) - pi
        self.pose = PoseEstimate(
            self.pose.x_m + distance * cos(mid_yaw),
            self.pose.y_m + distance * sin(mid_yaw),
            yaw,
        )
        return self.pose
