from dataclasses import dataclass
from math import cos, isfinite, sin
from time import perf_counter

import cv2
import numpy as np

from agri_autobike.camera.source import Frame
from agri_autobike.control.odometry import PoseEstimate
from agri_autobike.planning.grid import RectObstacle


@dataclass(frozen=True, slots=True)
class RangeReadings:
    front_m: float | None
    rear_m: float | None
    left_m: float | None
    right_m: float | None


@dataclass(frozen=True, slots=True)
class GimbalPose:
    height_m: float
    yaw_rad: float
    pitch_rad: float


class WebotsCameraAdapter:
    def __init__(self, source_id: str = "webots-camera"):
        self.source_id = source_id
        self.sequence = 0

    def frame_from_bgra(self, bgra: bytes, width: int, height: int) -> Frame:
        expected = width * height * 4
        pixels = np.frombuffer(bgra, dtype=np.uint8)
        if pixels.size != expected:
            raise ValueError(f"camera buffer has {pixels.size} bytes; expected {expected}")
        image_bgra = pixels.reshape((height, width, 4))
        image_bgr = cv2.cvtColor(image_bgra, cv2.COLOR_BGRA2BGR)
        frame = Frame(image_bgr, perf_counter(), self.sequence, self.source_id)
        self.sequence += 1
        return frame


def normalize_range_readings(
    values: dict[str, float],
    max_range_m: float,
) -> RangeReadings:
    def normalize(direction: str) -> float | None:
        value = values.get(direction)
        if value is None or not isfinite(value) or value < 0 or value > max_range_m:
            return None
        return float(value)

    return RangeReadings(
        normalize("front"),
        normalize("rear"),
        normalize("left"),
        normalize("right"),
    )


def read_range_devices(devices: dict[str, object], max_range_m: float) -> RangeReadings:
    values = {direction: device.getValue() for direction, device in devices.items()}
    return normalize_range_readings(values, max_range_m)


def read_gimbal_pose(
    devices: dict[str, object],
    fixed_height_m: float = 0.78,
    fixed_pitch_rad: float = 0.25,
) -> GimbalPose:
    return GimbalPose(
        height_m=fixed_height_m + float(devices["height"].getValue()),
        yaw_rad=float(devices["yaw"].getValue()),
        pitch_rad=fixed_pitch_rad + float(devices["pitch"].getValue()),
    )


def estimate_obstacles_from_ranges(
    pose: PoseEstimate,
    readings: RangeReadings,
    known: list[RectObstacle],
    detection_limit_m: float = 3.8,
) -> bool:
    changed = False
    for direction, reading in (
        ("front", readings.front_m),
        ("rear", readings.rear_m),
        ("left", readings.left_m),
        ("right", readings.right_m),
    ):
        if reading is None or reading >= detection_limit_m:
            continue
        bearing_offset = {"front": 0.0, "rear": 3.141593, "left": 1.570796, "right": -1.570796}[direction]
        bearing = pose.yaw_rad + bearing_offset
        sensor_offset = {"front": 0.34, "rear": -0.34, "left": 0.25, "right": -0.25}[direction]
        lateral_offset = {"left": 0.25, "right": -0.25}.get(direction, 0.0)
        sensor_x = pose.x_m + sensor_offset * cos(pose.yaw_rad) - lateral_offset * sin(pose.yaw_rad)
        sensor_y = pose.y_m + sensor_offset * sin(pose.yaw_rad) + lateral_offset * cos(pose.yaw_rad)
        center_x = sensor_x + (reading + 0.3) * cos(bearing)
        center_y = sensor_y + (reading + 0.3) * sin(bearing)
        if any((item.center_x_m - center_x) ** 2 + (item.center_y_m - center_y) ** 2 < 0.45**2 for item in known):
            continue
        known.append(RectObstacle(center_x, center_y, 0.9, 0.9))
        changed = True
    return changed
