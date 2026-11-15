from dataclasses import dataclass
from math import cos, sin

from agri_autobike.control.odometry import PoseEstimate
from agri_autobike.sensors.webots_adapter import GimbalPose


@dataclass(frozen=True, slots=True)
class CameraCalibration:
    fx_px: float
    fy_px: float
    cx_px: float
    cy_px: float

    def __post_init__(self) -> None:
        if self.fx_px <= 0 or self.fy_px <= 0:
            raise ValueError("camera focal lengths must be positive")


def project_map_points(
    points_map_m: list[tuple[float, float]],
    vehicle_pose: PoseEstimate | None,
    gimbal_pose: GimbalPose | None,
    calibration: CameraCalibration | None,
) -> list[tuple[int, int]] | None:
    if vehicle_pose is None or gimbal_pose is None or calibration is None:
        return None

    camera_heading = vehicle_pose.yaw_rad + gimbal_pose.yaw_rad
    forward_x, forward_y = cos(camera_heading), sin(camera_heading)
    right_x, right_y = sin(camera_heading), -cos(camera_heading)
    pitch = gimbal_pose.pitch_rad
    projected = []
    for x_m, y_m in points_map_m:
        dx, dy = x_m - vehicle_pose.x_m, y_m - vehicle_pose.y_m
        horizontal_forward = dx * forward_x + dy * forward_y
        horizontal_right = dx * right_x + dy * right_y
        depth = horizontal_forward * cos(pitch) + gimbal_pose.height_m * sin(pitch)
        vertical_down = horizontal_forward * sin(pitch) + gimbal_pose.height_m * cos(pitch)
        if depth <= 1e-6:
            continue
        u = calibration.fx_px * horizontal_right / depth + calibration.cx_px
        v = calibration.fy_px * vertical_down / depth + calibration.cy_px
        projected.append((round(u), round(v)))
    return projected
