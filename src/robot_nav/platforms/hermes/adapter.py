"""Hermes 设备准备、同步取帧与相对运动入口。单个 Action 的生命周期由 motion_executor 管理。"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field, replace
from typing import Any, Callable, Mapping, Optional, Protocol, Tuple

from robot_nav.interfaces.geometry import (
    WorldPoint, horizontal_camera_slopes, robot_point_to_world, wrap_angle,
)
from robot_nav.interfaces.types import (
    CameraExtrinsics,
    CameraSample,
    NavigationFrame,
    ObstacleMap,
    Pose2D,
    RelativePoseCommand,
)
from robot_nav.platforms.hermes.config import HermesConfig, is_finite_number, validate_hermes_config
from robot_nav.platforms.hermes.laser_map import HermesLaserMap, LaserSnapshot
from robot_nav.platforms.hermes.motion_executor import (
    HermesMotionExecutor, MotionPlanCallback, UnconfirmedObstacleStall,
)
from robot_nav.platforms.hermes.remote.protocol import RgbdPoseCapture
from robot_nav.platforms.hermes.rest_client import (
    HermesRestClient,
    HermesRobotHealth,
    HermesSlamState,
)
from robot_nav.platforms.hermes.virtual_walls import VirtualWalls
from robot_nav.platforms.realsense import D435iCapture
from robot_nav.platforms.rgbd import depth_rows, rgb_rows
from robot_nav.recording.timing import TimingSpans, measure_stage


MotionFrameCallback = Callable[[NavigationFrame], None]
ActionProgressCallback = Callable[[str], None]


@dataclass
class _CameraBurst:
    """导航线程临时登记一次连拍，相机线程只向当前请求交付新包。"""

    count: int
    started_s: float = field(default_factory=time.monotonic)
    samples: list[CameraSample] = field(default_factory=list)


class RgbdCamera(Protocol):
    """Hermes 组帧只要求采集与关闭，允许本地 USB 或远程 RGB-D 来源。"""

    def capture(self, *, after_s: float = 0.0) -> D435iCapture:
        ...

    def close(self) -> None:
        ...


class HermesAdapter:
    """从 Hermes 读取位姿和激光，累积占用图并与 D435i 组帧，运动交由底盘执行。"""

    def __init__(
        self,
        config: HermesConfig,
        on_continuous_frame: Optional[MotionFrameCallback] = None,
        on_action_progress: Optional[ActionProgressCallback] = None,
        on_motion_plan: Optional[MotionPlanCallback] = None,
        *,
        camera_factory: Callable[..., RgbdCamera],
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
        # 地图与连拍共用采集状态通知，任一后台错误或关闭都唤醒等待方。
        self._map_condition = threading.Condition()
        self._camera_burst: Optional[_CameraBurst] = None
        self._last_capture_s = -math.inf
        # 地图线程发布实时激光历史图；相机与激光独立更新，不宣称同时采集。
        self._latest_laser: Optional[LaserSnapshot] = None
        self._camera_slopes: Optional[Tuple[float, float]] = None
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
            read_laser=self._read_laser_snapshot,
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
            # 首帧提供建图视场。运动期间即使关闭 Rerun，也要持续检查采集故障。
            if self._camera is not None:
                self._continuous_frame_thread = threading.Thread(
                    target=self._continuous_frame_loop, name="hermes-frames", daemon=True)
                self._continuous_frame_thread.start()
        except Exception:
            self.close()
            raise

    def read_preflight_status(self) -> Tuple[Mapping[str, Any], HermesSlamState, HermesRobotHealth]:
        """按预检顺序读取设备信息、定位状态和健康状态。"""
        return self._client.get_robot_info(), self._client.get_slam_state(), self._client.get_robot_health()

    def read_frame(self) -> NavigationFrame:
        """合并激光地图快照和相机帧，远程 RGB-D 使用同包的同步位姿。"""
        self._raise_continuous_frame_error()
        return self._capture_frame()

    def read_camera_burst(self, count: int) -> Tuple[CameraSample, ...]:
        """停稳后从相机回调收集一组新包，不读地图，不把同一包再交给视频检测。"""
        if type(count) is not int or count < 1:
            raise ValueError("连拍帧数必须为正整数")
        if self.config.camera is None or self._on_rgbd_frame is None:
            raise RuntimeError("停稳连拍需要启用导航相机采集")
        # USB 直连还需读取位姿。整组共用一个等待上限，重复包不会续期。
        timeout_s = self.config.camera.wait_timeout_s + self.config.request_timeout_s
        with self._map_condition:
            if self._camera_burst is not None:
                raise RuntimeError("已有相机连拍请求正在等待")
            burst = _CameraBurst(count)
            try:
                self._camera_burst = burst
                ready = self._map_condition.wait_for(lambda: (
                    len(burst.samples) == count or self._continuous_frame_error is not None
                    or self._continuous_frame_stop.is_set()
                ), timeout=timeout_s)
                self._raise_continuous_frame_error()
                if self._continuous_frame_stop.is_set():
                    raise RuntimeError("Hermes 数据采集已关闭")
                if not ready:
                    raise RuntimeError(f"等待停稳连拍超时，只收到 {len(burst.samples)}/{count} 个新帧")
                return tuple(burst.samples)
            finally:
                self._camera_burst = None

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

    def _observe_camera_capture(self, capture: D435iCapture) -> None:
        """单个相机线程按源时间去重，每个新包只交给连拍或普通视频其中一方。"""
        if capture.timestamp_s <= self._last_capture_s:
            return
        self._last_capture_s = capture.timestamp_s
        remote = isinstance(capture, RgbdPoseCapture)
        # 远程包用本机接收时刻判断是否赶上连拍，不能把源端 Unix 秒与单调时钟比较。
        # USB 包已有本机单调时间，读位姿时新登记的连拍不能接收此前采集的包。
        received_s = time.monotonic() if remote else capture.timestamp_s
        try:
            pose = capture.pose if remote else self._client.get_pose()
            capture.rgb.setflags(write=False)
            capture.depth_m.setflags(write=False)
            sample = CameraSample(
                rgb=capture.rgb, depth_m=capture.depth_m, intrinsics=capture.camera_intrinsics,
                pose=pose, timestamp_s=capture.timestamp_s,
                extrinsics=self.config.camera_extrinsics_in_robot, map_frame_id="slamtec_map",
            )
            with self._map_condition:
                burst = self._camera_burst
                if burst is not None and received_s >= burst.started_s and len(burst.samples) < burst.count:
                    burst.samples.append(sample)
                    if len(burst.samples) == burst.count:
                        self._map_condition.notify_all()
                    return
            self._on_rgbd_frame(sample)
        except BaseException as exc:
            # 直接通知连拍等待者，不必等连续组帧线程下一次读取相机。
            with self._map_condition:
                self._continuous_frame_error = exc
                self._map_condition.notify_all()
            raise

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
                laser = self._read_laser_snapshot()
            timings[-1]["map_age_s"] = time.monotonic() - laser.received_s
            with measure_stage(timings, "frame.virtual_walls"):
                obstacle_map = self._walls.apply(laser.obstacle_map)
            timestamp_s = capture.timestamp_s if capture is not None else time.monotonic()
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

    def _read_laser_snapshot(self, after_s: Optional[float] = None) -> LaserSnapshot:
        """复核时只接受指定时刻之后发起的激光请求，排除停车前已在途的帧。"""
        max_age_s = self.config.request_timeout_s + self.config.motion_frame_interval_s
        with self._map_condition:
            ready = self._map_condition.wait_for(
                lambda: (
                    self._continuous_frame_error is not None or self._continuous_frame_stop.is_set()
                    or (self._latest_laser is not None
                        and (after_s is None or self._latest_laser.requested_s > after_s))
                ),
                timeout=max_age_s if after_s is not None else None,
            )
            self._raise_continuous_frame_error()
            laser = self._latest_laser
            if self._continuous_frame_stop.is_set():
                raise RuntimeError("Hermes 数据采集已关闭")
            if not ready or laser is None or time.monotonic() - laser.received_s > max_age_s:
                raise RuntimeError("Hermes 地图更新超时")
            return laser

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
                requested_s = time.monotonic()
                scan = self._client.get_laser_scan()
                laser = laser_map.update(geometry, scan, slopes, requested_s=requested_s, received_s=time.monotonic())
                with self._map_condition:
                    self._latest_laser = laser
                    self._map_condition.notify_all()
            except BaseException as exc:
                with self._map_condition:
                    self._continuous_frame_error = exc
                    self._map_condition.notify_all()
                return
            self._continuous_frame_stop.wait(self.config.motion_frame_interval_s)

    def _continuous_frame_loop(self) -> None:
        """持续检查采集是否正常，并在启用时将运动帧交给可视化。"""
        callback = self._on_continuous_frame
        while not self._continuous_frame_stop.is_set():
            try:
                if self._on_chassis_status is not None:
                    try:
                        self._client.get_robot_health()
                    except RuntimeError as exc:
                        self._on_chassis_status("health", {"read_error": str(exc)})
                frame = self._capture_frame()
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
        start_pose = self._read_motion_start(dispatch_timings)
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
            # 首次下发前固定建墙用的只读占用图。启动前移没有选点图，也要等到首张激光图。
            departure_map = self._read_laser_snapshot().obstacle_map
            try:
                self._motion.move_to(target_xy, known_space_map, dispatch_timings, departure_map=departure_map)
            except UnconfirmedObstacleStall:
                # 上一 Action 已终止。只重发一次，重新检查采集状态，保留首次出发快照。
                retry_timings = []
                stopped_pose = self._read_motion_start(retry_timings)
                remaining_m = math.dist(target_xy, (stopped_pose.x_m, stopped_pose.y_m))
                if remaining_m > self.config.position_tolerance_m:
                    self._read_laser_snapshot()
                    self._report_action_progress(
                        "平移停滞，原 Action 已终止，重发一次原目标 "
                        f"({target_xy[0]:.3f}, {target_xy[1]:.3f})，剩余 {remaining_m:.3f} m。"
                    )
                    self._motion.move_to(target_xy, known_space_map, retry_timings, departure_map=departure_map)
                else:
                    self._report_action_progress("原 Action 已终止，当前位置已在目标容差内，跳过重发。")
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

    def _read_motion_start(self, timings: TimingSpans) -> Pose2D:
        """首次下发与重发都要重新确认底盘可动，并以最新位姿判断剩余距离。"""
        with measure_stage(timings, "motion.ready_check"):
            self._require_motion_ready()
        with measure_stage(timings, "motion.start_pose"):
            return self._client.get_pose()

    def _require_motion_ready(self) -> None:
        """建图时接受 quality=0；纯定位时才应用质量阈值。"""
        health = self._client.get_robot_health()
        if health.has_fatal or health.has_error:
            raise RuntimeError(f"Hermes 健康状态为 {health.level}，拒绝运动")

        state = self._client.get_slam_state()
        if state.mapping_enabled:
            return
        if not state.localization_enabled:
            raise RuntimeError("Hermes 未启用建图或定位，拒绝运动")
        if state.localization_quality < self.config.minimum_localization_quality:
            raise RuntimeError(
                "Hermes 定位质量不足，拒绝运动："
                f"{state.localization_quality} < "
                f"{self.config.minimum_localization_quality}"
            )

    def _first_wall_crossing(self, path_world_xy: Tuple[WorldPoint, ...]) -> Optional[WorldPoint]:
        with self._frame_build_lock:
            return self._walls.first_artificial_wall_crossing(path_world_xy)

    def _add_wall(
        self, wall_at: Pose2D, stopped_pose: Pose2D, laser_map: ObstacleMap, departure_map: ObstacleMap,
    ) -> Optional[int]:
        """在当前格网叠加已有墙，沿首次出发时的自由格延伸新墙。"""
        with self._frame_build_lock:
            return self._walls.add_permanent_wall(
                self._walls.apply(laser_map), wall_at, stopped_pose, departure_map=departure_map,
            )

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
    *, timings,
) -> NavigationFrame:
    """在同一地图坐标系内把相机和底盘数据冻结为只读导航帧。"""
    depth = rgb = None
    if capture is not None:
        with measure_stage(timings, "frame.convert_depth"):
            depth = depth_rows(capture.depth_m)
        with measure_stage(timings, "frame.convert_rgb"):
            rgb = rgb_rows(capture.rgb)
    return NavigationFrame(
        timestamp_s=timestamp_s,
        pose=pose,
        obstacle_map=obstacle_map,
        depth=depth,
        rgb=rgb,
        camera_intrinsics=capture.camera_intrinsics if capture is not None else None,
        camera_extrinsics_in_robot=camera_extrinsics,
    )


def _validate_command(command: RelativePoseCommand) -> None:
    if not isinstance(command, RelativePoseCommand) or not all(
        is_finite_number(value)
        for value in (command.forward_m, command.left_m, command.yaw_rad)
    ):
        raise ValueError("command 必须为有限 RelativePoseCommand")
