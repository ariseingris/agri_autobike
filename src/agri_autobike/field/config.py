from dataclasses import dataclass
from math import isfinite
from pathlib import Path
from typing import Any

import yaml


@dataclass(frozen=True, slots=True)
class Pose2D:
    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True, slots=True)
class FurrowConfig:
    furrow_id: int
    center_x_m: float
    start_y_m: float
    end_y_m: float
    width_m: float


@dataclass(frozen=True, slots=True)
class RangeSensorConfig:
    direction: str
    max_range_m: float
    aperture_rad: float


@dataclass(frozen=True, slots=True)
class FieldConfig:
    width_m: float
    height_m: float
    resolution_m: float
    start_pose: Pose2D
    out_pose: Pose2D
    furrows: tuple[FurrowConfig, ...]
    vehicle_length_m: float
    vehicle_width_m: float
    wheel_radius_m: float
    track_width_m: float
    encoder_ticks_per_revolution: int
    clearance_m: float
    max_linear_speed_m_s: float
    max_angular_speed_rad_s: float
    range_sensors: tuple[RangeSensorConfig, ...]
    provisional: bool


def _positive(data: dict[str, Any], key: str) -> float:
    value = float(data[key])
    if not isfinite(value) or value <= 0:
        raise ValueError(f"{key} must be positive")
    return value


def _pose(data: dict[str, Any]) -> Pose2D:
    pose = Pose2D(float(data["x_m"]), float(data["y_m"]), float(data["yaw_rad"]))
    if not all(isfinite(value) for value in (pose.x_m, pose.y_m, pose.yaw_rad)):
        raise ValueError("pose values must be finite")
    return pose


def field_config_from_dict(data: dict[str, Any]) -> FieldConfig:
    field_data = data["field"]
    vehicle_data = data["vehicle"]
    furrows = tuple(
        FurrowConfig(
            int(item["id"]),
            float(item["center_x_m"]),
            float(item["start_y_m"]),
            float(item["end_y_m"]),
            _positive(item, "width_m"),
        )
        for item in data["furrows"]
    )
    if len(furrows) != 4 or {item.furrow_id for item in furrows} != {1, 2, 3, 4}:
        raise ValueError("exactly furrows 1, 2, 3, and 4 are required")
    if any(
        not all(isfinite(value) for value in (item.center_x_m, item.start_y_m, item.end_y_m))
        or item.start_y_m < 0
        or item.start_y_m >= item.end_y_m
        for item in furrows
    ):
        raise ValueError("each furrow start_y_m must be below end_y_m")

    sensors = tuple(
        RangeSensorConfig(item["direction"], _positive(item, "max_range_m"), float(item["aperture_rad"]))
        for item in data["range_sensors"]
    )
    if {sensor.direction for sensor in sensors} != {"front", "rear", "left", "right"}:
        raise ValueError("range sensors must define front, rear, left, and right")

    config = FieldConfig(
        width_m=_positive(field_data, "width_m"),
        height_m=_positive(field_data, "height_m"),
        resolution_m=_positive(field_data, "resolution_m"),
        start_pose=_pose(data["start"]),
        out_pose=_pose(data["out"]),
        furrows=tuple(sorted(furrows, key=lambda item: item.furrow_id)),
        vehicle_length_m=_positive(vehicle_data, "length_m"),
        vehicle_width_m=_positive(vehicle_data, "width_m"),
        wheel_radius_m=_positive(vehicle_data, "wheel_radius_m"),
        track_width_m=_positive(vehicle_data, "track_width_m"),
        encoder_ticks_per_revolution=int(vehicle_data["encoder_ticks_per_revolution"]),
        clearance_m=float(vehicle_data["clearance_m"]),
        max_linear_speed_m_s=_positive(vehicle_data, "max_linear_speed_m_s"),
        max_angular_speed_rad_s=_positive(vehicle_data, "max_angular_speed_rad_s"),
        range_sensors=sensors,
        provisional=bool(data.get("provisional", True)),
    )
    if (
        config.encoder_ticks_per_revolution < 1
        or not isfinite(config.clearance_m)
        or config.clearance_m < 0
    ):
        raise ValueError("encoder resolution must be positive and clearance nonnegative")
    if any(not isfinite(sensor.aperture_rad) or sensor.aperture_rad <= 0 for sensor in sensors):
        raise ValueError("sensor apertures must be finite and positive")
    for pose in (config.start_pose, config.out_pose):
        if not 0 <= pose.x_m <= config.width_m or not 0 <= pose.y_m <= config.height_m:
            raise ValueError("door poses must lie within field bounds")
    for furrow in config.furrows:
        if (
            furrow.center_x_m - furrow.width_m / 2 < 0
            or furrow.center_x_m + furrow.width_m / 2 > config.width_m
            or furrow.end_y_m > config.height_m
        ):
            raise ValueError("furrows must lie within field bounds")
    return config


def load_field_config(path: str | Path) -> FieldConfig:
    with Path(path).open(encoding="utf-8") as source:
        data = yaml.safe_load(source)
    if not isinstance(data, dict):
        raise TypeError("field configuration must be a YAML mapping")
    return field_config_from_dict(data)
