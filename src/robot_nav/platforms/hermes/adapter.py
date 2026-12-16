"""Hermes 设备准备、同步取帧与相对运动入口。单个 Action 的生命周期由 motion_executor 管理。"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import replace
from typing import Any, Callable, Mapping, Optional, Protocol, Tuple

from robot_nav.interfaces.geometry import (
    WorldPoint, horizontal_camera_slopes, robot_point_to_world, wrap_angle,
)
from robot_nav.interfaces.types import (
    CameraExtrinsics,
    NavigationFrame,
    ObstacleMap,
    Pose2D,
    RelativePoseCommand,
)
from robot_nav.platforms.hermes.config import HermesConfig, is_finite_number, validate_hermes_config
from robot_nav.platforms.hermes.laser_map import HermesLaserMap
from robot_nav.platforms.hermes.motion_blockage import FrontObstruction
from robot_nav.platforms.hermes.motion_executor import HermesMotionExecutor, MotionPlanCallback
from robot_nav.platforms.hermes.remote.protocol import RgbdPoseCapture
from robot_nav.platforms.hermes.rest_client import (
    HermesRestClient,
    HermesRobotHealth,
    HermesSlamState,
)
from robot_nav.platforms.hermes.virtual_walls import VirtualWalls
from robot_nav.platforms.realsense import D435iCapture
from robot_nav.platforms.realsense.d435i_camera import D435iCamera
from robot_nav.recording.timing import measure_stage


MotionFrameCallback = Callable[[NavigationFrame], None]
ActionProgressCallback = Callable[[str], None]


class RgbdCamera(Protocol):
    """Hermes 组帧只要求采集与关闭，允许本地 USB 或远程 RGB-D 来源。"""

    def capture(self, *, after_s: float = 0.0) -> D435iCapture:
        ...

    def close(self) -> None:
        ...


class HermesAdapter:
    """由 Hermes 提供地图/位姿/规划控制，由外接 D435i 提供 RGB-D。"""

    def __init__(
        self,
        config: HermesConfig,
        on_continuous_frame: Optional[MotionFrameCallback] = None,
        on_action_progress: Optional[ActionProgressCallback] = None,
        on_motion_plan: Optional[MotionPlanCallback] = None,
        *,
        camera_factory: Callable[..., RgbdCamera] = D435iCamera,
        on_chassis_status: Optional[Callable[[str, Mapping[str, Any]], None]] = None,
        on_rgbd_frame=None,
        reset_maps: bool = False,
    ) -> None:
        validate_hermes_config(config)
        self.config = config
        self._on_continuous_frame = on_continuous_frame
        self._on_action_progress = on_action_progress
        self._on_chassis_status = on_chassis_status
        self._on_rgbd_frame = on_rgbd_frame
        self._frame_build_lock = threading.Lock()
        self._map_condition = threading.Condition()
        # 地图线程发布实时激光历史图；相机与激光独立更新，不宣称同时采集。
        self._latest_map = None
        self._camera_slopes: Optional[Tuple[float, float]] = None
        self._map_updated_s = 0.0
        self._map_thread = None
        self._camera_after_s = 0.0
        self._continuous_frame_stop = threading.Event()
        self._continuous_frame_thread = None
        self._continuous_frame_error = None
        self._client = HermesRestClient(
            config.base_url, config.request_timeout_s, on_status=on_chassis_status
        )
        self._camera: Optional[RgbdCamera] = None
        self._walls = VirtualWalls()
        self._motion = HermesMotionExecutor(
            config, self._client,
            check_frame_error=self._raise_continuous_frame_error,
            first_wall_crossing=self._first_wall_crossing,
            add_wall=self._add_wall,
            report_progress=self._report_action_progress,
            on_motion_plan=on_motion_plan,
        )
        try:
            if reset_maps:
                self._reset_mapping()
            if config.camera is not None:
                self._camera = camera_factory(
                    config.camera,
                    on_capture=self._observe_camera_capture if on_rgbd_frame is not None else None,
                )
            self._map_thread = threading.Thread(target=self._map_loop, name="hermes-map", daemon=True)
            self._map_thread.start()
            # 前向挡路检测依赖运动期间连续 RGB-D；是否开启 Rerun 不改变检测行为。
            if self._camera is not None:
                self._continuous_frame_thread = threading.Thread(
                    target=self._continuous_frame_loop, name="hermes-frames", daemon=True)
                self._continuous_frame_thread.start()
        except Exception:
            self.close()
            raise

    @property
    def has_camera(self) -> bool:
        """当前 Adapter 是否启用了外接 D435i。"""
        return self._camera is not None

    def get_robot_info(self) -> Mapping[str, Any]:
        """读取底盘型号与固件信息，供预检输出。"""
        return self._client.get_robot_info()

    def get_slam_state(self) -> HermesSlamState:
        """读取建图/定位模式及其质量。"""
        return self._client.get_slam_state()

    def get_robot_health(self) -> HermesRobotHealth:
        """读取底盘健康摘要。"""
        return self._client.get_robot_health()

    def read_frame(self) -> NavigationFrame:
        """合并激光地图快照和相机帧，远程 RGB-D 使用同包的同步位姿。"""
        self._raise_continuous_frame_error()
        return self._capture_frame()

    def stop(self) -> None:
        """没有下一动作或需要原地处理时，取消残留 Action 并确认终态。"""
        if self._motion.action_pending:
            try:
                self._motion.cancel_active_action()
            finally:
                self._camera_after_s = time.monotonic()

    def send_relative_pose(self, command: RelativePoseCommand) -> None:
        """执行普通运动，用于启动、标定、转向和相对位姿运动。"""
        try:
            self._send_relative_pose(command)
        finally:
            self._camera_after_s = time.monotonic()

    def send_relative_pose_in_known_space(
        self, command: RelativePoseCommand, obstacle_map: ObstacleMap,
        *, reference_pose: Pose2D,
    ) -> None:
        """按决策位姿固定世界目标，用同帧地图约束实际路径。"""
        try:
            self._send_relative_pose(
                command, known_space_map=obstacle_map, reference_pose=reference_pose,
            )
        finally:
            self._camera_after_s = time.monotonic()

    def close(self) -> None:
        """退出先取消遗留动作，再关闭采集；取消失败仍显式上报。"""
        cancellation_error = None
        try:
            self._motion.cancel_active_action()
        except RuntimeError as exc:
            cancellation_error = exc
        self._continuous_frame_stop.set()
        with self._map_condition:
            self._map_condition.notify_all()
        frame_thread = self._continuous_frame_thread
        self._continuous_frame_thread = None
        if frame_thread is not None and frame_thread is not threading.current_thread():
            camera_timeout_s = (
                self.config.camera.wait_timeout_s
                if self.config.camera is not None
                else 0.0
            )
            frame_thread.join(
                timeout=min(
                    30.0,
                    2.0 * self.config.request_timeout_s
                    + camera_timeout_s
                    + 2.0,
                )
            )
        if self._map_thread is not None:
            self._map_thread.join()
            self._map_thread = None
        self._on_continuous_frame = None
        camera = self._camera
        self._camera = None
        if camera is not None:
            camera.close()
        if cancellation_error is not None:
            raise RuntimeError(f"退出时取消 Hermes Action 失败：{cancellation_error}") from cancellation_error

    def __enter__(self) -> "HermesAdapter":
        return self

    def __exit__(self, exc_type: Any, exc_value: Any, traceback: Any) -> None:
        self.close()

    def _reset_mapping(self) -> None:
        """仅正式导航使用。激光接口可用且原动作确认终止后才允许清图。"""
        self._client.get_laser_scan()
        current = self._client.get_current_action()
        if current:
            action_id = current.get("action_id")
            if isinstance(action_id, bool) or not isinstance(action_id, int):
                raise RuntimeError("清图前无法确认当前 Hermes Action ID")
            self._client.abort_current_action()
            self._client.wait_for_action(
                action_id, self.config.request_timeout_s,
                self.config.action_poll_interval_s, require_success=False,
            )
        self._client.clear_maps_and_start_mapping()
        self._report_action_progress("Hermes 底盘地图已清空；项目地图从本次实时激光重新累积。")

    def _observe_camera_capture(self, capture) -> None:
        """逐个 RGB-D 包交给感知；远程包使用拍摄时同步位姿，不重读当前底盘位姿。"""
        pose = capture.pose if isinstance(capture, RgbdPoseCapture) else self._client.get_pose()
        self._on_rgbd_frame(rgb=capture.rgb, depth_m=capture.depth_m, intrinsics=capture.camera_intrinsics,
            pose=pose, timestamp_s=capture.timestamp_s, extrinsics=self.config.camera_extrinsics_in_robot,
            map_frame_id="slamtec_map")

    def _capture_frame(self) -> NavigationFrame:
        """读取相机包和激光快照，在组帧锁内叠加本轮人工墙。"""
        timings = []
        waiting = time.monotonic()
        with self._frame_build_lock:
            acquired = time.monotonic()
            timings.append({"stage": "frame.build_lock_wait", "started_monotonic_s": waiting,
                            "ended_monotonic_s": acquired, "duration_s": acquired - waiting,
                            "completed": True})
            with measure_stage(timings, "frame.camera_capture"):
                capture = (
                    self._camera.capture(after_s=self._camera_after_s)
                    if self._camera is not None
                    else None
                )
            if capture is not None:
                # 等首张地图前先交付视场。地图线程不持有组帧锁，也不用图像时刻的位姿。
                slopes = horizontal_camera_slopes(capture.camera_intrinsics, capture.rgb.shape[1])
                with self._map_condition:
                    if self._camera_slopes != slopes:
                        self._camera_slopes = slopes
                        self._map_condition.notify_all()
            if isinstance(capture, RgbdPoseCapture):
                pose = capture.pose
            else:
                with measure_stage(timings, "frame.get_pose"):
                    pose = self._client.get_pose()
            with measure_stage(timings, "frame.map_snapshot"):
                with self._map_condition:
                    self._map_condition.wait_for(lambda: (
                        self._latest_map is not None or self._continuous_frame_error is not None
                        or self._continuous_frame_stop.is_set()
                    ))
                    self._raise_continuous_frame_error()
                    if self._continuous_frame_stop.is_set():
                        raise RuntimeError("Hermes 数据采集已关闭")
                    if time.monotonic() - self._map_updated_s > (
                        self.config.request_timeout_s + self.config.motion_frame_interval_s
                    ):
                        raise RuntimeError("Hermes 地图更新超时")
                    laser_snapshot = self._latest_map
                    map_age_s = time.monotonic() - self._map_updated_s
            timings[-1]["map_age_s"] = map_age_s
            with measure_stage(timings, "frame.virtual_walls"):
                obstacle_map = self._walls.apply(laser_snapshot)
            timestamp_s = capture.timestamp_s if isinstance(capture, RgbdPoseCapture) else time.monotonic()
        # 相机包和地图快照已固定；RGB-D 转换不改历史图，无需继续占用采集锁。
        with measure_stage(timings, "frame.build"):
            frame = _build_navigation_frame(
                timestamp_s=timestamp_s,
                pose=pose,
                obstacle_map=obstacle_map,
                capture=capture,
                camera_extrinsics=self.config.camera_extrinsics_in_robot,
                timings=timings,
            )
        return replace(frame, acquisition_timings=tuple(timings))

    def _map_loop(self) -> None:
        """首次取得相机视场后独立积累激光图。无相机预检仅检查接口，跳过占用更新。"""
        laser_map = HermesLaserMap(self.config.camera_extrinsics_in_robot)
        while not self._continuous_frame_stop.is_set():
            with self._map_condition:
                self._map_condition.wait_for(lambda: (
                    self._camera_slopes is not None or self._camera is None
                    or self._continuous_frame_error is not None or self._continuous_frame_stop.is_set()
                ))
                if self._continuous_frame_error is not None or self._continuous_frame_stop.is_set():
                    return
                slopes = self._camera_slopes
            try:
                geometry = self._client.get_explore_map()
                scan = self._client.get_laser_scan()
                laser_snapshot = laser_map.update(geometry, scan, slopes)
                with self._map_condition:
                    self._latest_map = laser_snapshot
                    self._map_updated_s = time.monotonic()
                    self._map_condition.notify_all()
            except BaseException as exc:
                with self._map_condition:
                    self._continuous_frame_error = exc
                    self._map_condition.notify_all()
                return
            self._continuous_frame_stop.wait(self.config.motion_frame_interval_s)

    def _continuous_frame_loop(self) -> None:
        """持续组帧供挡路检测使用，并在启用时同时交给可视化。"""
        callback = self._on_continuous_frame
        while not self._continuous_frame_stop.is_set():
            try:
                if self._on_chassis_status is not None:
                    try:
                        self._client.get_robot_health()
                    except RuntimeError as exc:
                        self._on_chassis_status("health", {"read_error": str(exc)})
                frame = self._capture_frame()
                self._motion.observe_frame(frame)
                if callback is not None:
                    callback(frame)
            except BaseException as exc:
                with self._map_condition:
                    self._continuous_frame_error = exc
                    self._map_condition.notify_all()
                self._report_action_progress(
                    f"Hermes/D435i 连续视觉帧停止：{str(exc) or type(exc).__name__}"
                )
                return
            self._continuous_frame_stop.wait(self.config.motion_frame_interval_s)

    def _raise_continuous_frame_error(self) -> None:
        """把后台设备错误带回主循环，而不是静默停止采样。"""
        error = self._continuous_frame_error
        if error is None:
            return
        raise RuntimeError(
            "Hermes/D435i 数据采集失败："
            f"{str(error) or type(error).__name__}"
        ) from error

    def _send_relative_pose(
        self,
        command: RelativePoseCommand,
        known_space_map: Optional[ObstacleMap] = None,
        reference_pose: Optional[Pose2D] = None,
    ) -> None:
        """把机器人局部相对位姿转换为 Hermes 的全局规划与原地转向。"""
        _validate_command(command)
        dispatch_timings = []
        with measure_stage(dispatch_timings, "motion.ready_check"):
            self._require_motion_ready()
        with measure_stage(dispatch_timings, "motion.start_pose"):
            start_pose = self._client.get_pose()
        # 相对命令基于决策帧，不能再用运动后的朝向旋转一次，否则世界目标会漂移。
        reference_pose = reference_pose if reference_pose is not None else start_pose
        target_xy = robot_point_to_world((command.forward_m, command.left_m), reference_pose)
        target_yaw = wrap_angle(reference_pose.yaw_rad + command.yaw_rad)
        translation = math.hypot(target_xy[0] - start_pose.x_m, target_xy[1] - start_pose.y_m)
        self._report_action_progress(
            "Hermes command: "
            f"start_pose=({start_pose.x_m:.3f}, {start_pose.y_m:.3f}, "
            f"{math.degrees(start_pose.yaw_rad):.2f}°), "
            f"reference_pose=({reference_pose.x_m:.3f}, {reference_pose.y_m:.3f}, "
            f"{math.degrees(reference_pose.yaw_rad):.2f}°), "
            f"relative=({command.forward_m:.3f}, "
            f"{command.left_m:.3f}, "
            f"{math.degrees(command.yaw_rad):.2f}°), "
            f"translation={translation:.3f} m, "
            f"target=({target_xy[0]:.3f}, {target_xy[1]:.3f}, "
            f"{math.degrees(target_yaw):.2f}°)"
        )

        sent_action = False
        if translation > self.config.position_tolerance_m:
            self._motion.move_to(target_xy, known_space_map, dispatch_timings)
            sent_action = True
            dispatch_timings = []

        # 平移后总要复核最终朝向，即使原相对指令不含转向。
        if sent_action or abs(command.yaw_rad) > self.config.yaw_tolerance_rad:
            current_pose = self._client.get_pose()
            yaw_error = abs(wrap_angle(target_yaw - current_pose.yaw_rad))
            if yaw_error > self.config.yaw_tolerance_rad:
                self._motion.rotate_to(target_yaw, dispatch_timings)
                sent_action = True
        if not sent_action:
            self.stop()  # 零位移命令没有新 Action 可替换旧任务。

    def _require_motion_ready(self) -> None:
        """建图时接受 quality=0；纯定位时才应用质量阈值。"""
        health = self._client.get_robot_health()
        if health.has_fatal or health.has_error:
            level = "fatal" if health.has_fatal else "error"
            raise RuntimeError(f"Hermes 健康状态为 {level}，拒绝运动")

        state = self._client.get_slam_state()
        if state.mapping_enabled:
            return
        if not state.localization_enabled:
            raise RuntimeError("Hermes 未启用建图或定位，拒绝运动")
        if (
            state.localization_quality
            < self.config.minimum_localization_quality
        ):
            raise RuntimeError(
                "Hermes 定位质量不足，拒绝运动："
                f"{state.localization_quality} < "
                f"{self.config.minimum_localization_quality}"
            )

    def _first_wall_crossing(self, path_world_xy: Tuple[WorldPoint, ...]) -> Optional[WorldPoint]:
        with self._frame_build_lock:
            return self._walls.first_artificial_wall_crossing(path_world_xy)

    def _add_wall(self, obstruction: FrontObstruction, stopped_pose: Pose2D) -> int:
        """动作终止后重新组帧，在同一把组帧锁下写入人工墙。"""
        frame = self._capture_frame()
        with self._frame_build_lock:
            return self._walls.add_permanent_wall(
                frame.obstacle_map,
                obstruction.center_world_xy, obstruction.heading_world_rad, stopped_pose)

    def _report_action_progress(self, message: str) -> None:
        """向入口报告底盘 Action 进度；不参与运动控制。"""
        if self._on_action_progress is not None:
            self._on_action_progress(message)


def _build_navigation_frame(
    timestamp_s: float,
    pose: Pose2D,
    obstacle_map: ObstacleMap,
    capture: Optional[D435iCapture],
    camera_extrinsics: CameraExtrinsics,
    *, timings=None,
) -> NavigationFrame:
    """在同一地图坐标系内把相机和底盘数据冻结为只读导航帧。"""
    depth = rgb = None
    if capture is not None:
        with measure_stage(timings, "frame.convert_depth"):
            depth = _convert_depth(capture.depth_m)
        with measure_stage(timings, "frame.convert_rgb"):
            rgb = _convert_rgb(capture.rgb)
    return NavigationFrame(
        timestamp_s=timestamp_s,
        pose=pose,
        obstacle_map=obstacle_map,
        depth=depth,
        rgb=rgb,
        camera_intrinsics=capture.camera_intrinsics if capture is not None else None,
        camera_extrinsics_in_robot=camera_extrinsics,
    )


def _convert_rgb(image: Any):
    """相机边界已统一为 H×W×3 uint8 数组；转成核心使用的只读行序列。"""
    return tuple(tuple(map(tuple, row)) for row in image.tolist())


def _convert_depth(image: Any):
    """相机输出米制浮点数组；传感器无效深度在此转成 None。"""
    import numpy as np

    values = image.astype(object)
    values[~(np.isfinite(image) & (image > 0.0))] = None
    return tuple(map(tuple, values.tolist()))


def _validate_command(command: RelativePoseCommand) -> None:
    if not isinstance(command, RelativePoseCommand) or not all(
        is_finite_number(value)
        for value in (command.forward_m, command.left_m, command.yaw_rad)
    ):
        raise ValueError("command 必须为有限 RelativePoseCommand")


__all__ = ["HermesAdapter"]
