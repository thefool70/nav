"""环境创建与准备：只处理设备差异，不装配感知或导航算法。"""

from __future__ import annotations

import argparse
import math
import threading
from pathlib import Path
from typing import Optional

from robot_nav.interfaces.chassis import MotionStalledError, RecoverableMotionError
from robot_nav.interfaces.types import CameraExtrinsics, RelativePoseCommand
from robot_nav.platforms.habitat import HabitatChassisAdapter, HabitatConfig
from robot_nav.platforms.hermes import HermesAdapter, HermesConfig, load_camera_extrinsics
from robot_nav.platforms.hermes.remote.protocol import validate_camera_subscription
from robot_nav.platforms.realsense import D435iCamera, D435iConfig


def validate_environment(args) -> None:
    """在打开设备前检查环境参数；运动授权只适用于真机。"""
    if args.adapter == "habitat":
        return
    if args.base_only and not args.preflight_only:
        raise ValueError("--base-only 只用于 --preflight-only，不可启动导航")
    if args.camera_source == "remote":
        if args.camera_serial:
            raise ValueError("远程相机序列号请在相机服务启动时指定")
        # 正式导航先清图再开启相机，连接参数必须在创建设备前检查。
        if not args.base_only:
            validate_camera_subscription(args.camera_endpoint, args.camera_topic, args.camera_timeout_s)
            if not _has_fixed_extrinsics(args):
                raise ValueError(
                    "远程相机缺少六项完整的安装外参。请核对 hermes.local.json，"
                    "或连接已标定的发布器后运行 python deployment/hermes/fetch_camera_extrinsics.py"
                )
    if args.preflight_only:
        return
    if args.camera_height_m is None and not Path(args.camera_calibration).is_file():
        raise ValueError(
            "缺少本套设备的相机外参：提供 --camera-calibration，"
            "或至少提供 --camera-height-m；D435i 不可沿用其他相机安装外参"
        )
    if not args.enable_motion:
        raise ValueError("真机导航必须显式提供 --enable-motion")


def create_chassis(
    args,
    *,
    on_motion_frame=None,
    on_motion_plan=None,
    on_action_progress=print,
    on_chassis_status=None,
    on_rgbd_frame=None,
    stop_requested: Optional[threading.Event] = None,
):
    """将环境参数与公共回调接到具体 Adapter；采样时机由设备实现决定。"""
    if args.adapter == "habitat":
        return HabitatChassisAdapter(
            HabitatConfig(
                scene_path=args.scene,
                seed=args.seed,
                gpu_device_id=args.gpu_device_id,
                max_unknown_path_m=args.max_unknown_path_m,
            ),
            on_motion_frame=on_motion_frame,
            on_motion_plan=on_motion_plan,
            on_rgbd_frame=on_rgbd_frame,
            stop_requested=stop_requested,
        )
    if args.adapter != "hermes":
        raise ValueError(f"未知 Adapter：{args.adapter}")
    camera = None
    if not args.base_only:
        camera = (D435iConfig(wait_timeout_s=args.camera_timeout_s) if args.camera_source == "remote"
                  else D435iConfig(serial_number=args.camera_serial))
    config = HermesConfig(
        base_url=args.base_url,
        request_timeout_s=args.request_timeout_s,
        camera=camera,
        camera_extrinsics_in_robot=_hermes_extrinsics_from_args(args),
        fill_laser_gaps=args.fill_laser_gaps,
        motion_frame_interval_s=args.motion_frame_interval_s,
        minimum_localization_quality=args.min_localization_quality,
        position_tolerance_m=args.position_tolerance_m,
        yaw_tolerance_rad=math.radians(args.yaw_tolerance_deg),
        action_timeout_s=args.action_timeout_s,
        action_poll_interval_s=args.action_poll_interval_s,
        action_progress_interval_s=args.action_progress_interval_s,
        action_stall_timeout_s=args.action_stall_timeout_s,
        action_stall_translation_m=args.action_stall_translation_m,
        action_stall_rotation_rad=math.radians(args.action_stall_rotation_deg),
        action_arrival_position_m=args.action_arrival_position_m,
        action_arrival_hold_s=args.action_arrival_hold_s,
        max_unknown_path_m=args.max_unknown_path_m,
        blocked_pose_radius_m=args.blocked_pose_radius_m,
        blocked_pose_duration_s=args.blocked_pose_duration_s,
    )
    return HermesAdapter(
        config,
        # 较低频率的导航帧供可视化，感知单独接收相机的每个 RGB-D 包。
        on_continuous_frame=on_motion_frame,
        camera_factory=_camera_factory(args),
        on_action_progress=on_action_progress,
        on_motion_plan=on_motion_plan,
        on_chassis_status=on_chassis_status,
        on_rgbd_frame=on_rgbd_frame,
        stop_requested=stop_requested,
        reset_maps=not args.preflight_only,
    )


def prepare_navigation(args, chassis) -> None:
    """真机专属启动前移；仿真直接进入公共导航。"""
    if args.adapter == "hermes":
        _move_hermes_forward_on_start(chassis, args.startup_forward_m)


def run_preflight(args) -> int:
    """只读真机预检，不创建导航感知、日志或启动动作。"""
    try:
        with create_chassis(args) as chassis:
            _print_hermes_preflight(chassis)
    except RuntimeError as exc:
        print(f"Hermes 导航停止：{exc}")
        return 1
    return 0


def _camera_factory(args):
    """返回供 Adapter 调用的本地或远程 RGB-D 相机构造函数。"""
    if args.camera_source == "local":
        return D435iCamera
    from robot_nav.platforms.hermes.remote.camera_client import RemoteD435iCamera

    def remote_camera(config, *, on_capture=None):
        return RemoteD435iCamera(
            args.camera_endpoint,
            topic=args.camera_topic,
            timeout_s=config.wait_timeout_s,
            on_capture=on_capture,
        )

    return remote_camera


def _print_hermes_preflight(chassis: HermesAdapter) -> None:
    """只读设备状态和一帧数据，输出底盘健康、地图尺寸与相机连接摘要。"""
    info, slam_state, health = chassis.read_preflight_status()
    frame = chassis.read_frame()
    height = len(frame.obstacle_map.occupancy)
    width = len(frame.obstacle_map.occupancy[0]) if height else 0
    print(
        "Hermes/相机 预检读取完成："
        f"model={info.get('modelName', 'unknown')}，"
        f"firmware={info.get('softwareVersion', 'unknown')}，"
        f"pose=({frame.pose.x_m:.2f}, {frame.pose.y_m:.2f}, "
        f"{frame.pose.yaw_rad:.2f})，"
        f"mode={slam_state.mode}，"
        f"quality={slam_state.localization_quality}，"
        f"health={health.level}，"
        f"map={width}×{height}，"
        f"相机={'已启用' if frame.rgb is not None else '未启用'}。"
    )


def _move_hermes_forward_on_start(chassis: HermesAdapter, distance_m: float) -> None:
    """Hermes 正式导航启动后先沿当前底盘朝向规划前移一段固定距离。"""
    if distance_m == 0:
        return
    print(f"Hermes 启动时计划沿当前朝向前移 {distance_m:.1f} m，途中持续检测目标。")
    try:
        chassis.send_relative_pose(RelativePoseCommand(forward_m=distance_m))
    except (MotionStalledError, RecoverableMotionError) as exc:
        print(f"启动前移未完成，动作已结束，从实际位置开始搜索：{exc}", flush=True)


def _has_fixed_extrinsics(args: argparse.Namespace) -> bool:
    return all(value is not None for value in (
        args.camera_height_m, args.camera_forward_m, args.camera_left_m,
        args.camera_yaw_deg, args.camera_pitch_down_deg, args.camera_roll_deg,
    ))


def _hermes_extrinsics_from_args(args: argparse.Namespace) -> CameraExtrinsics:
    """启动时读取固定外参。USB 直连时可用标定文件补齐缺项。"""
    if args.base_only:
        return CameraExtrinsics()
    calibration_path = Path(args.camera_calibration)
    calibrated = (
        load_camera_extrinsics(calibration_path)
        if not _has_fixed_extrinsics(args) and calibration_path.is_file()
        else CameraExtrinsics()
    )
    return CameraExtrinsics(
        height_m=_override(args.camera_height_m, calibrated.height_m),
        forward_m=_override(args.camera_forward_m, calibrated.forward_m),
        left_m=_override(args.camera_left_m, calibrated.left_m),
        yaw_rad=_angle_override(args.camera_yaw_deg, calibrated.yaw_rad),
        pitch_down_rad=_angle_override(args.camera_pitch_down_deg, calibrated.pitch_down_rad),
        roll_rad=_angle_override(args.camera_roll_deg, calibrated.roll_rad),
    )


def _override(value, default):
    return default if value is None else value


def _angle_override(degrees, default_rad):
    """CLI 角度用度，外参与算法使用弧度；未覆盖时保留标定值。"""
    return default_rad if degrees is None else math.radians(degrees)
