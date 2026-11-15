import os
from math import hypot, tan
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from agri_autobike.control.odometry import DifferentialDriveOdometry, PoseEstimate
from agri_autobike.control.pure_pursuit import PurePursuitController
from agri_autobike.field.config import load_field_config
from agri_autobike.field.mission import FurrowMission
from agri_autobike.logging.run_log import RunRecord, append_run_record
from agri_autobike.perception.field_lines import FieldLineDetector
from agri_autobike.perception.projection import CameraCalibration, project_map_points
from agri_autobike.planning.grid import build_occupancy_grid
from agri_autobike.sensors.webots_adapter import (
    WebotsCameraAdapter,
    estimate_obstacles_from_ranges,
    read_gimbal_pose,
    read_range_devices,
)
from agri_autobike.visualization.map_view import render_top_down


def main() -> None:
    from controller import Robot

    root = Path(__file__).resolve().parents[3]
    field = load_field_config(root / "config/default_field.yaml")
    scenario_id = os.environ.get("AGRI_SCENARIO", "baseline")
    run_id = os.environ.get("AGRI_RUN_ID", "webots-run")
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())

    left_motor = robot.getDevice("left wheel motor")
    right_motor = robot.getDevice("right wheel motor")
    left_encoder = robot.getDevice("left wheel encoder")
    right_encoder = robot.getDevice("right wheel encoder")
    left_encoder.enable(timestep)
    right_encoder.enable(timestep)
    left_motor.setPosition(float("inf"))
    right_motor.setPosition(float("inf"))
    left_motor.setVelocity(0)
    right_motor.setVelocity(0)

    range_devices = {
        name: robot.getDevice(f"{name} range")
        for name in ("front", "rear", "left", "right")
    }
    for sensor in range_devices.values():
        sensor.enable(timestep)
    camera = robot.getDevice("field camera")
    camera.enable(timestep)
    focal_px = camera.getWidth() / (2 * tan(camera.getFov() / 2))
    calibration = CameraCalibration(
        focal_px,
        focal_px,
        camera.getWidth() / 2,
        camera.getHeight() / 2,
    )
    for name in ("height", "yaw", "pitch"):
        robot.getDevice(f"camera {name} sensor").enable(timestep)

    gimbal_motors = {
        name: robot.getDevice(f"camera {name} motor")
        for name in ("height", "yaw", "pitch")
    }
    gimbal_motors["height"].setPosition(0.2)
    gimbal_motors["yaw"].setPosition(0.0)
    gimbal_motors["pitch"].setPosition(0.0)

    initial = PoseEstimate(field.start_pose.x_m, field.start_pose.y_m, field.start_pose.yaw_rad)
    odometry = DifferentialDriveOdometry(field.wheel_radius_m, field.track_width_m, initial)
    mission = FurrowMission(field)
    grid = build_occupancy_grid(field)
    known_obstacles = []
    tracker = PurePursuitController(
        field.wheel_radius_m,
        field.track_width_m,
        lookahead_m=0.55,
        speed_m_s=min(0.35, field.max_linear_speed_m_s),
        max_angular_speed_rad_s=field.max_angular_speed_rad_s,
    )
    camera_adapter = WebotsCameraAdapter()
    detector = FieldLineDetector()
    start_time = robot.getTime()
    wall_start = perf_counter()
    route_length_m = 0.0
    replanning_count = 0
    perception_frame_count = 0
    last_pose = initial
    cv2.namedWindow("Agri Autobike | Camera + Map", cv2.WINDOW_NORMAL)

    try:
        while robot.step(timestep) != -1:
            pose = odometry.update(left_encoder.getValue(), right_encoder.getValue())
            route_length_m += hypot(pose.x_m - last_pose.x_m, pose.y_m - last_pose.y_m)
            last_pose = pose
            range_readings = read_range_devices(range_devices, 4.0)
            if estimate_obstacles_from_ranges(pose, range_readings, known_obstacles):
                grid = build_occupancy_grid(field, tuple(known_obstacles))
                replanning_count += 1

            active = mission.current
            if active is not None and not mission.entered:
                furrow = field.furrows[active.furrow_id - 1]
                blocked = any(
                    abs(obstacle.center_x_m - furrow.center_x_m)
                    <= obstacle.width_m / 2 + field.vehicle_width_m / 2
                    and obstacle.center_y_m + obstacle.height_m / 2 >= furrow.start_y_m
                    and obstacle.center_y_m - obstacle.height_m / 2 <= furrow.end_y_m
                    for obstacle in known_obstacles
                )
                if blocked and not mission.was_deferred(active.furrow_id):
                    mission.defer_current()
                elif hypot(pose.x_m - active.entry.x_m, pose.y_m - active.entry.y_m) <= 0.16:
                    mission.mark_entered()
            elif active is not None and hypot(pose.x_m - active.exit.x_m, pose.y_m - active.exit.y_m) <= 0.16:
                mission.complete_current()

            local_route = mission.plan_to_current_target(grid, (pose.x_m, pose.y_m)) or []
            command = tracker.command(pose, local_route)
            left_motor.setVelocity(command.left_rad_s)
            right_motor.setVelocity(command.right_rad_s)

            gimbal = read_gimbal_pose(
                {name: robot.getDevice(f"camera {name} sensor") for name in ("height", "yaw", "pitch")}
            )
            _ = gimbal
            image = camera.getImage()
            if image is not None:
                frame = camera_adapter.frame_from_bgra(image, camera.getWidth(), camera.getHeight())
                perception_frame_count += 1
                detection = detector.process(frame)
                camera_panel = detection.overlay_bgr.copy()
                guidance_px = project_map_points(local_route, pose, gimbal, calibration)
                if guidance_px and len(guidance_px) > 1:
                    cv2.polylines(
                        camera_panel,
                        [np.asarray(guidance_px, dtype="int32").reshape((-1, 1, 2))],
                        False,
                        (255, 180, 0),
                        2,
                        cv2.LINE_AA,
                    )
                cv2.putText(
                    camera_panel,
                    f"{detection.status.value} | gimbal h={gimbal.height_m:.2f}m p={gimbal.pitch_rad:.2f}rad",
                    (12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (40, 240, 40) if detection.segments_px else (0, 0, 255),
                    2,
                )
                map_panel = render_top_down(
                    field,
                    pose,
                    mission.route_preview(),
                    mission,
                    obstacles=tuple(known_obstacles),
                    ranges=range_readings,
                    wheel_angles_rad=(left_encoder.getValue(), right_encoder.getValue()),
                )
                map_panel = cv2.resize(map_panel, (640, 480))
                camera_panel = cv2.resize(camera_panel, (640, 480))
                cv2.imshow("Agri Autobike | Camera + Map", cv2.hconcat([camera_panel, map_panel]))
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    break

            if mission.finished and hypot(pose.x_m - field.out_pose.x_m, pose.y_m - field.out_pose.y_m) <= 0.16:
                left_motor.setVelocity(0)
                right_motor.setVelocity(0)
                append_run_record(
                    root / "outputs/runs.jsonl",
                    RunRecord.create(
                        scenario_id,
                        "completed",
                        run_id=run_id,
                        elapsed_s=robot.getTime() - start_time,
                        route_length_m=route_length_m,
                        perception_fps=perception_frame_count / max(perf_counter() - wall_start, 1e-6),
                        replanning_count=replanning_count,
                    ),
                )
                break
    except ValueError:
        left_motor.setVelocity(0)
        right_motor.setVelocity(0)
        raise
    finally:
        left_motor.setVelocity(0)
        right_motor.setVelocity(0)
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
