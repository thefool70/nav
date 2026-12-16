"""Hermes 的设备、相机安装和运动参数，角度使用弧度。"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Optional

from robot_nav.interfaces.types import CameraExtrinsics
from robot_nav.platforms.realsense import D435iConfig


@dataclass(frozen=True)
class HermesConfig:
    """启动层传入合并配置后的实际值。默认值统一保存在 configs/。"""

    base_url: str
    request_timeout_s: float
    camera: Optional[D435iConfig]
    camera_extrinsics_in_robot: CameraExtrinsics
    motion_frame_interval_s: float
    minimum_localization_quality: int

    # 动作下发、轮询和进展判断。
    position_tolerance_m: float
    yaw_tolerance_rad: float
    action_timeout_s: float
    action_poll_interval_s: float
    action_progress_interval_s: float
    action_stall_timeout_s: float
    action_stall_translation_m: float
    action_stall_rotation_rad: float
    # 到位交接容差与决定是否下发平移的 position_tolerance_m 分开。
    action_arrival_position_m: float
    action_arrival_hold_s: float

    # 剩余路径约束和受阻检测。
    max_unknown_path_m: float
    front_blockage_distance_m: float
    blocked_pose_radius_m: float
    blocked_pose_duration_s: float


def validate_hermes_config(config: HermesConfig) -> None:
    if not isinstance(config, HermesConfig):
        raise ValueError("config 必须为 HermesConfig")
    if config.camera is not None and not isinstance(config.camera, D435iConfig):
        raise ValueError("camera 必须为 D435iConfig 或 None")
    mount = config.camera_extrinsics_in_robot
    if not isinstance(mount, CameraExtrinsics) or not all(
        is_finite_number(value)
        for value in (
            mount.forward_m, mount.left_m, mount.height_m,
            mount.yaw_rad, mount.pitch_down_rad, mount.roll_rad,
        )
    ):
        raise ValueError("camera_extrinsics_in_robot 必须为有限 CameraExtrinsics")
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
        if not is_finite_number(value) or value <= 0.0:
            raise ValueError(f"{name} 必须为正有限数")
    if not is_finite_number(config.max_unknown_path_m) or config.max_unknown_path_m < 0.0:
        raise ValueError("max_unknown_path_m 必须为非负有限米数")
    quality = config.minimum_localization_quality
    if isinstance(quality, bool) or not isinstance(quality, int) or not 0 <= quality <= 100:
        raise ValueError("minimum_localization_quality 必须为 0 到 100 的整数")


def is_finite_number(value: Any) -> bool:
    return (
        not isinstance(value, bool)
        and isinstance(value, (int, float))
        and math.isfinite(value)
    )
