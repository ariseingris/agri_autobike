import math

import cv2
import numpy as np

from agri_autobike.control.odometry import PoseEstimate
from agri_autobike.field.config import FieldConfig
from agri_autobike.field.mission import FurrowMission, FurrowStatus
from agri_autobike.planning.grid import RectObstacle
from agri_autobike.sensors.webots_adapter import RangeReadings


def render_top_down(
    field: FieldConfig,
    pose: PoseEstimate | None = None,
    route: list[tuple[float, float]] | None = None,
    mission: FurrowMission | None = None,
    obstacles: tuple[RectObstacle, ...] = (),
    ranges: RangeReadings | None = None,
    wheel_angles_rad: tuple[float, float] | None = None,
    pixels_per_m: int = 60,
) -> np.ndarray:
    margin = 48
    width = round(field.width_m * pixels_per_m) + margin * 2
    height = round(field.height_m * pixels_per_m) + margin * 2 + 70
    image = np.full((height, width, 3), (244, 244, 238), dtype=np.uint8)
    origin_x = margin
    origin_y = margin + round(field.height_m * pixels_per_m)

    def pixel(x_m: float, y_m: float) -> tuple[int, int]:
        return origin_x + round(x_m * pixels_per_m), origin_y - round(y_m * pixels_per_m)

    top_left = pixel(0, field.height_m)
    bottom_right = pixel(field.width_m, 0)
    cv2.rectangle(image, top_left, bottom_right, (72, 76, 68), 3)
    for furrow in field.furrows:
        color = (102, 150, 92)
        if mission:
            progress = next(item for item in mission.furrows if item.furrow_id == furrow.furrow_id)
            color = {
                FurrowStatus.PENDING: (102, 150, 92),
                FurrowStatus.ACTIVE: (40, 170, 240),
                FurrowStatus.COMPLETE: (80, 190, 80),
            }[progress.status]
        a = pixel(furrow.center_x_m - furrow.width_m / 2, furrow.end_y_m)
        b = pixel(furrow.center_x_m + furrow.width_m / 2, furrow.start_y_m)
        cv2.rectangle(image, a, b, color, -1)
        cv2.putText(image, f"{furrow.furrow_id}", pixel(furrow.center_x_m, (furrow.start_y_m + furrow.end_y_m) / 2), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (20, 20, 20), 1)

    for obstacle in obstacles:
        a = pixel(obstacle.center_x_m - obstacle.width_m / 2, obstacle.center_y_m + obstacle.height_m / 2)
        b = pixel(obstacle.center_x_m + obstacle.width_m / 2, obstacle.center_y_m - obstacle.height_m / 2)
        cv2.rectangle(image, a, b, (30, 30, 220), -1)

    for label, goal, color in (("start", field.start_pose, (255, 120, 20)), ("out", field.out_pose, (20, 50, 230))):
        p = pixel(goal.x_m, goal.y_m)
        cv2.circle(image, p, 9, color, -1)
        cv2.putText(image, label, (p[0] + 8, p[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

    if route:
        points = np.asarray([pixel(x, y) for x, y in route], dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(image, [points], False, (240, 100, 30), 2, cv2.LINE_AA)

    if pose:
        p = pixel(pose.x_m, pose.y_m)
        direction = pixel(pose.x_m + 0.45 * math.cos(pose.yaw_rad), pose.y_m + 0.45 * math.sin(pose.yaw_rad))
        cv2.circle(image, p, 10, (40, 40, 210), -1)
        cv2.arrowedLine(image, p, direction, (40, 40, 210), 3, tipLength=0.35)

    if mission:
        completed = sum(item.status is FurrowStatus.COMPLETE for item in mission.furrows)
        target = mission.target
        status = f"Furrows {completed}/4  Target ({target.x_m:.1f}, {target.y_m:.1f}) m"
        cv2.putText(image, status, (margin, height - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (30, 30, 30), 2)
    if ranges:
        sensor_status = "Range m  " + "  ".join(
            f"{name}:{value:.2f}" if value is not None else f"{name}:--"
            for name, value in (("F", ranges.front_m), ("R", ranges.rear_m), ("L", ranges.left_m), ("Rt", ranges.right_m))
        )
        cv2.putText(image, sensor_status, (margin, height - 48), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (30, 30, 30), 1)
    if wheel_angles_rad:
        encoder_status = f"Encoder angles rad  left:{wheel_angles_rad[0]:.2f}  right:{wheel_angles_rad[1]:.2f}"
        cv2.putText(image, encoder_status, (margin, height - 76), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (30, 30, 30), 1)
    return image
