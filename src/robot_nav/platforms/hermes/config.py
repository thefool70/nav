"""Hermes 的设备、相机安装和运动参数，角度使用弧度。"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Optional

from robot_nav.interfaces.types import CameraExtrinsics
from robot_nav.platforms.realsense.d435i_camera import D435iConfig


@dataclass(frozen=True)
class HermesConfig:
    """Hermes REST、可选 D435i 和同步 Action 执行配置。"""

    base_url: str = "http://192.168.11.1:1448"
    camera: Optional[D435iConfig] = field(default_factory=D435iConfig)
    camera_extrinsics_in_robot: CameraExtrinsics = field(
        default_factory=CameraExtrinsics
    )
    request_timeout_s: float = 5.0
    action_timeout_s: float = 120.0
    action_poll_interval_s: float = 0.2
    action_progress_interval_s: float = 2.0
    action_stall_timeout_s: float = 1.0
    action_stall_translation_m: float = 0.02
    action_stall_rotation_rad: float = math.radians(1.0)
    # 到位后的提前收尾，与是否需要下发微小平移的 position_tolerance_m 分开。
    action_arrival_position_m: float = 0.3
    action_arrival_hold_s: float = 0.001
    max_unknown_path_m: float = 1.5
    motion_frame_interval_s: float = 0.5
    front_blockage_distance_m: float = 0.5
    blocked_pose_radius_m: float = 0.25
    blocked_pose_duration_s: float = 3.0
    minimum_localization_quality: int = 1
    position_tolerance_m: float = 0.03
    # 与导航的扫描朝向容差一致，避免为已经可接受的微小误差再创建 Action。
    yaw_tolerance_rad: float = math.radians(5.0)


def validate_hermes_config(config: HermesConfig) -> None:
    if not isinstance(config, HermesConfig):
        raise ValueError("config 必须为 HermesConfig")
    if config.camera is not None and not isinstance(config.camera, D435iConfig):
        raise ValueError("camera 必须为 D435iConfig 或 None")
    if not isinstance(
        config.camera_extrinsics_in_robot, CameraExtrinsics
    ) or not all(
        is_finite_number(value)
        for value in (
            config.camera_extrinsics_in_robot.forward_m,
            config.camera_extrinsics_in_robot.left_m,
            config.camera_extrinsics_in_robot.height_m,
            config.camera_extrinsics_in_robot.yaw_rad,
            config.camera_extrinsics_in_robot.pitch_down_rad,
            config.camera_extrinsics_in_robot.roll_rad,
        )
    ):
        raise ValueError(
            "camera_extrinsics_in_robot 必须为有限 CameraExtrinsics"
        )
    for name in (
        "request_timeout_s",
        "action_timeout_s",
        "action_poll_interval_s",
        "action_progress_interval_s",
        "action_stall_timeout_s",
        "action_stall_translation_m",
        "action_stall_rotation_rad",
        "action_arrival_position_m",
        "action_arrival_hold_s",
        "motion_frame_interval_s",
        "front_blockage_distance_m",
        "blocked_pose_radius_m",
        "blocked_pose_duration_s",
        "position_tolerance_m",
        "yaw_tolerance_rad",
    ):
        value = getattr(config, name)
        if not is_finite_number(value) or float(value) <= 0.0:
            raise ValueError(f"{name} 必须为正有限数")
    quality = config.minimum_localization_quality
    if not is_finite_number(config.max_unknown_path_m) or config.max_unknown_path_m < 0.0:
        raise ValueError("max_unknown_path_m 必须为非负有限米数")
    if (
        isinstance(quality, bool)
        or not isinstance(quality, int)
        or not 0 <= quality <= 100
    ):
        raise ValueError("minimum_localization_quality 必须为 0 到 100 的整数")


def is_finite_number(value: Any) -> bool:
    return (
        not isinstance(value, bool)
        and isinstance(value, (int, float))
        and math.isfinite(value)
    )
