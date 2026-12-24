"""Hermes 运动执行。轮询 Action、位姿和路径，确认任务终止后才写入人工墙。"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Mapping, Optional, Tuple

from robot_nav.interfaces.chassis import (
    MotionPathUnknownError,
    MotionBlockedError,
    MotionStalledError,
    RecoverableMotionError,
)
from robot_nav.interfaces.geometry import (
    UnknownPathMeasurement, WorldPoint, measure_unknown_path_length, wrap_angle,
)
from robot_nav.interfaces.types import ObstacleMap, Pose2D
from robot_nav.platforms.hermes.config import HermesConfig, is_finite_number
from robot_nav.platforms.hermes.motion_blockage import (
    ObstacleState, PathObstacle, TranslationMonitor, obstacle_state,
)
from robot_nav.platforms.hermes.rest_client import (
    HermesActionError, HermesLaserScan, HermesRestClient, HermesStopRequested, resolve_action_name,
)
from robot_nav.recording.timing import TimingSpans, measure_stage


INITIAL_TURN_LIMIT_S = 5.0
OBSTACLE_CONFIRMATION_S = 3.0
MAX_CONFIRMATION_GAP_S = 1.0

MotionPlanCallback = Callable[[Optional[WorldPoint], Tuple[WorldPoint, ...]], None]


@dataclass
class _ActionMonitorState:
    started_s: float
    last_sample_s: float
    last_motion_s: float
    last_motion_pose: Pose2D
    arrival_since_s: Optional[float] = None
    arrival_pose: Optional[Pose2D] = None


class _ActionArrivedError(RuntimeError):
    """位姿已到达且稳定，交回控制权，由下一 Action 替换当前任务。"""


class _ActionStalledError(RuntimeError):
    """活跃 Hermes Action 长时间没有产生有效位姿变化。"""


class _NewObstacle(RuntimeError):
    """将触发停车的位置和路段交给取消后的复核流程。"""

    def __init__(self, action_id: int, obstacle: PathObstacle):
        x, y = obstacle.center
        super().__init__(
            f"Hermes Action #{action_id} 原路径新增障碍 ({x:.3f}, {y:.3f})，"
            f"沿路径前方 {obstacle.ahead_m:.3f} m，距路径 {obstacle.offset_m:.3f} m"
        )
        self.obstacle = obstacle


class ObstacleCleared(RecoverableMotionError):
    """已停稳并确认临时障碍消失，允许适配器重发尚未到达的原目标。"""


class HermesMotionExecutor:
    """管理正在执行或等待交接的 Action，停止确认后才允许建墙。"""

    def __init__(
        self, config: HermesConfig, client: HermesRestClient, *,
        check_frame_error: Callable[[], None],
        first_wall_crossing: Callable[[Tuple[WorldPoint, ...]], Optional[WorldPoint]],
        add_wall: Callable[[Pose2D, Pose2D, ObstacleMap], Optional[int]],
        report_progress: Callable[[str], None],
        on_motion_plan: Optional[MotionPlanCallback],
        stop_requested: Optional[threading.Event] = None,
    ) -> None:
        self.config = config
        self._client = client
        self._check_frame_error = check_frame_error
        self._first_wall_crossing = first_wall_crossing
        self._add_wall = add_wall
        self._report_action_progress = report_progress
        self._on_motion_plan = on_motion_plan
        self._stop_requested = stop_requested
        # 启动时和每次下发后都未核验停稳。任务终态不能替代实测，确认后无需重复等待。
        self._needs_stop_check = True
        # POST 未返回 ID 也可能已被受理，保留待取消标志直到终态或取消确认。
        self.action_pending = False
        self._active_action_id: Optional[int] = None
        action_names = client.get_action_names()
        self._move_to_action = resolve_action_name(action_names, "MoveToAction")
        self._rotate_to_action = resolve_action_name(action_names, "RotateToAction")

    def move_to(
        self,
        target_world_xy: WorldPoint,
        known_space_map: Optional[ObstacleMap],
        dispatch_timings: TimingSpans,
        *,
        departure_map: ObstacleMap,
    ) -> None:
        """执行一次平移。重发时重新记录净位移和本次规划路径。"""
        x_m, y_m = target_world_xy
        self._execute_monitored_action(
            self._move_to_action, {"target": {"x": x_m, "y": y_m, "z": 0.0}},
            move=TranslationMonitor(target_world_xy, known_space_map, departure_map),
            dispatch_timings=dispatch_timings,
        )

    def rotate_to(self, target_yaw: float, dispatch_timings: TimingSpans) -> None:
        """仅检查转向进展和到位，不启动平移停滞检测。"""
        self._execute_monitored_action(
            self._rotate_to_action, {"angle": target_yaw}, dispatch_timings=dispatch_timings,
        )

    def check_stop_requested(self) -> None:
        """仅导航线程调用。统一退出当前整条命令，跳过重发和末尾转向。"""
        if self._stop_requested is not None and self._stop_requested.is_set():
            raise HermesStopRequested

    def stop(self) -> bool:
        """中断时确认任务终态与实际停稳。返回是否执行了取消或停稳检查。"""
        pending = self.action_pending
        self.cancel_active_action()
        if self._needs_stop_check and self._stop_requested is not None and self._stop_requested.is_set():
            self._wait_for_stopped_pose()
            self._report_action_progress("Hermes 已响应停止请求，确认底盘停稳。")
            return True
        return pending

    def cancel_active_action(self) -> None:
        """取消未交接的 Action，取得 ID 时还要等到终态。"""
        if not self.action_pending:
            return
        self._client.abort_current_action()
        if self._active_action_id is not None:
            self._client.wait_for_action(
                action_id=self._active_action_id,
                timeout_s=self.config.request_timeout_s,
                poll_interval_s=self.config.action_poll_interval_s,
                require_success=False,
            )
        self._active_action_id = None
        self.action_pending = False
        self._report_motion_plan(None, ())

    def _execute_monitored_action(
        self,
        action_name: str,
        options: Mapping[str, Any],
        *,
        dispatch_timings: TimingSpans,
        move: Optional[TranslationMonitor] = None,
    ) -> None:
        """创建和监控共用取消路径。到位可保留 Action，真正结束后才清除 ID。"""
        action_label = action_name.rsplit(".", 1)[-1]
        target_world_xy = move.target_world_xy if move is not None else None
        target_yaw = float(options["angle"]) if move is None else None
        action_id = None
        # 创建前先检查，上一条提前交接的 Action ID 要保留到取消确认完毕。
        self.check_stop_requested()
        self.action_pending = True
        self._needs_stop_check = True
        try:
            previous_action_id = self._active_action_id
            # POST 失败时无法确定新任务是否被受理，异常路径必须取消 :current。
            self._active_action_id = None
            with measure_stage(dispatch_timings, "motion.create_action"):
                action_id = self._client.create_action(action_name, options)
            self._active_action_id = action_id
            self.check_stop_requested()
            started_s = time.monotonic()
            with measure_stage(dispatch_timings, "motion.monitor_pose"):
                started_pose = self._client.get_pose()
            self.check_stop_requested()
            monitor_state = _ActionMonitorState(
                started_s=started_s, last_sample_s=float("-inf"),
                last_motion_s=started_s, last_motion_pose=started_pose,
            )
            self._report_action_progress(f"Hermes Action #{action_id} {action_label} 已创建。")
            self._report_action_progress(
                f"Hermes Action #{action_id} 下发计时（秒）："
                + ", ".join(f"{span['stage']}={span['duration_s']:.4f}" for span in dispatch_timings)
            )
            if previous_action_id is not None:
                self._report_action_progress(f"Hermes Action #{action_id} 替换到位的 Action #{previous_action_id}。")
            self._report_motion_plan(target_world_xy, ())

            def monitor_action(status: int, stage: str) -> Optional[float]:
                self._monitor_action(
                    action_id, action_label, monitor_state, status, stage,
                    move, target_yaw,
                )
                if monitor_state.arrival_since_s is not None:
                    return max(0.0, self.config.action_arrival_hold_s
                               - (time.monotonic() - monitor_state.arrival_since_s))

            try:
                self._client.wait_for_action(
                    action_id=action_id,
                    timeout_s=self.config.action_timeout_s,
                    poll_interval_s=self.config.action_poll_interval_s,
                    on_poll=monitor_action,
                    stop_requested=self._stop_requested,
                )
            except _ActionArrivedError as arrived:
                # Hermes 创建新 Action 会替换旧任务；保留 ID，供替换或停止时收尾。
                self._report_action_progress(
                    f"Hermes Action #{action_id} {action_label} 按位姿确认到达，"
                    f"保留任务等待下一动作替换：{arrived}"
                )
            else:
                self._active_action_id = None
                self.action_pending = False
                self._report_motion_plan(None, ())

            # 提前交接时固件仍可处于 working，复核失败也要先取消并确认终态。
            self.check_stop_requested()
            completion_detail = ""
            if target_world_xy is not None:
                completion_detail = self._check_translation_result(started_pose, target_world_xy)
            self.check_stop_requested()
        except HermesStopRequested:
            # 适配器在命令边界调用 stop，确认前不会返回导航循环。
            raise
        except BaseException as exc:
            detail = str(exc) or type(exc).__name__
            try:
                self.cancel_active_action()
            except RuntimeError as abort_error:
                detail = f"{detail}；终止 Action 或确认结束失败：{abort_error}"
                self._report_action_progress(f"Hermes Action #{action_id} {action_label} 失败：{detail}")
                raise RuntimeError(detail) from abort_error

            if isinstance(exc, (_NewObstacle, _ActionStalledError, HermesActionError, RecoverableMotionError)):
                self.check_stop_requested()
            if move is not None and isinstance(exc, (_NewObstacle, _ActionStalledError)):
                self._report_action_progress(f"{detail}，已取消并确认终态，等待底盘停稳。")
                stopped_pose = self._wait_for_stopped_pose()
                self.check_stop_requested()
                if isinstance(exc, _ActionStalledError):
                    raise MotionStalledError(detail) from exc

                obstacle = self._confirm_obstacle(move, exc.obstacle)
                x, y = obstacle.center
                if not obstacle.was_measured_free():
                    self.check_stop_requested()
                    reason = f"Hermes Action #{action_id} 补全格 ({x:.3f}, {y:.3f}) 持续受阻，跳过建墙"
                    self._report_action_progress(reason)
                    raise RecoverableMotionError(reason) from exc
                self._commit_wall(move, stopped_pose, obstacle.wall_at(stopped_pose), "原路径持续受阻")
                raise MotionBlockedError(
                    f"Hermes Action #{action_id} 停稳后确认原路径 ({x:.3f}, {y:.3f}) 持续受阻"
                ) from exc
            if move is not None and isinstance(exc, MotionPathUnknownError) and move.unknown_entry is not None:
                self._commit_wall(move, self._client.get_pose(), move.unknown_entry, "路径未知长度超限")

            if target_yaw is not None and isinstance(exc, _ActionStalledError):
                pose, target_yaw, yaw_error = self._read_rotation_error(target_yaw)
                if yaw_error <= self.config.yaw_tolerance_rad:
                    self._report_action_progress(
                        f"Hermes Action #{action_id} {action_label} 状态停滞，"
                        "但实际朝向已经到达目标，按完成处理："
                        f"pose={math.degrees(pose.yaw_rad):.2f}°，"
                        f"target={math.degrees(target_yaw):.2f}°，"
                        f"error={math.degrees(yaw_error):.2f}°。"
                    )
                    return

            self._report_action_progress(
                f"Hermes Action #{action_id} {action_label} 失败：{detail}"
            )
            if isinstance(exc, _ActionStalledError):
                raise MotionStalledError(str(exc)) from exc
            if isinstance(exc, HermesActionError):
                raise RecoverableMotionError(str(exc)) from exc
            raise
        outcome = "到位交接" if self.action_pending else "完成"
        self._report_action_progress(
            f"Hermes Action #{action_id} {action_label} {outcome}，"
            f"耗时 {time.monotonic() - started_s:.1f}s"
            f"{completion_detail}。"
        )

    def _monitor_action(
        self,
        action_id: int,
        action_label: str,
        state: _ActionMonitorState,
        status: int,
        stage: str,
        move: Optional[TranslationMonitor],
        target_yaw: Optional[float],
    ) -> None:
        """实时路径检查已有墙与未知路段，首条有效路径检查新增障碍。"""
        self._check_frame_error()
        self.check_stop_requested()
        pose = self._client.get_pose()
        self.check_stop_requested()
        now = time.monotonic()
        target_world_xy = move.target_world_xy if move is not None else None
        path, measurement = (), None
        if move is not None:
            path, measurement = self._check_known_space_path(action_id, move, pose)
            if status == 1:
                # 只在本次 MoveTo 已开始执行后锁定路径，避免把交接前的路线当成新路线。
                move.observe_path(path)
                obstacle = move.new_path_obstacle(self._motion_scan())
                if obstacle is not None:
                    raise _NewObstacle(action_id, obstacle)
        self.check_stop_requested()
        moved_m = math.hypot(
            pose.x_m - state.last_motion_pose.x_m,
            pose.y_m - state.last_motion_pose.y_m,
        )
        turned_rad = abs(wrap_angle(pose.yaw_rad - state.last_motion_pose.yaw_rad))
        made_progress = moved_m >= self.config.action_stall_translation_m
        if target_yaw is not None:
            made_progress = (
                made_progress
                or turned_rad >= self.config.action_stall_rotation_rad
            )
        if made_progress:
            state.last_motion_pose = pose
            state.last_motion_s = now

        self._check_stable_arrival(state, status, pose, now, target_world_xy, target_yaw)
        elapsed_s = now - state.started_s
        blockage_detail = ""
        if move is not None:
            # MoveTo 的 last_motion_s 只由有效平移更新。转向进展不能触发到位交接。
            before_translation = state.last_motion_s == state.started_s
            if path and status == 1 and before_translation and elapsed_s < INITIAL_TURN_LIMIT_S:
                error = move.observe_initial_turn(path, state.last_motion_pose.yaw_rad, pose.yaw_rad)
                if error is not None:
                    blockage_detail = f", align_error={math.degrees(error):.1f}°"
            window_s = self.config.blocked_pose_duration_s
            duration_s, displacement_m = move.displacement(pose, now, window_s, working=status == 1)
            blockage_detail += f", window={duration_s:.2f}s, translation={displacement_m:.3f}m"
            if (state.arrival_since_s is None and duration_s >= window_s
                    and displacement_m < self.config.blocked_pose_radius_m):
                raise _ActionStalledError(
                    f"Hermes Action #{action_id} 平移停滞，{duration_s:.2f}s 内净位移仅 {displacement_m:.3f} m"
                )
        still_s = now - state.last_motion_s
        if target_yaw is not None and still_s >= self.config.action_stall_timeout_s:
            raise _ActionStalledError(
                f"Hermes Action {action_id} 已连续 {still_s:.1f} 秒"
                "没有产生足够位姿变化"
            )
        if now - state.last_sample_s < self.config.action_progress_interval_s:
            return

        stage_text = stage or "-"
        unknown_detail = (
            f", unknown_path={measurement.unknown_length_m:.3f}/{self.config.max_unknown_path_m:.3f} m"
            if measurement is not None else ""
        )
        self._report_action_progress(
            f"Hermes Action #{action_id} {action_label}: "
            f"status={_action_status_text(status)}, "
            f"elapsed={elapsed_s:.1f}s, still={still_s:.1f}s, "
            f"pose=({pose.x_m:.2f}, {pose.y_m:.2f}, "
            f"{math.degrees(pose.yaw_rad):.1f}°), stage={stage_text}{unknown_detail}{blockage_detail}"
        )
        state.last_sample_s = now

    def _check_translation_result(self, started_pose: Pose2D, target_world_xy: WorldPoint) -> str:
        """按实际位移判定 MoveTo 是否有效，返回本次到位日志的终点和误差。"""
        final_pose = self._client.get_pose()
        translated_m = math.hypot(
            final_pose.x_m - started_pose.x_m, final_pose.y_m - started_pose.y_m,
        )
        target_error_m = math.hypot(
            final_pose.x_m - target_world_xy[0], final_pose.y_m - target_world_xy[1],
        )
        if translated_m < self.config.action_stall_translation_m:
            raise RecoverableMotionError(
                f"Hermes MoveToAction 未产生有效平移：{translated_m:.3f} m"
            )
        return (
            f"，final_pose=({final_pose.x_m:.3f}, {final_pose.y_m:.3f}, "
            f"{math.degrees(final_pose.yaw_rad):.2f}°)，"
            f"translated={translated_m:.3f} m，target_error={target_error_m:.3f} m"
        )

    def _pose_at_action_target(
        self, pose: Pose2D, target_xy: Optional[WorldPoint], target_yaw: Optional[float],
    ) -> bool:
        """MoveTo 只检查停靠位置，RotateTo 只检查朝向；两者仍按顺序执行。"""
        if target_xy is not None:
            return math.hypot(pose.x_m - target_xy[0], pose.y_m - target_xy[1]) <= self.config.action_arrival_position_m
        if target_yaw is not None:
            return abs(wrap_angle(target_yaw - pose.yaw_rad)) <= self.config.yaw_tolerance_rad
        return False

    def _check_stable_arrival(
        self, state: _ActionMonitorState, status: int, pose: Pose2D, now: float,
        target_xy: Optional[WorldPoint], target_yaw: Optional[float],
    ) -> None:
        """目标容差内稳定达到配置时长后收尾；实际确认精度受轮询间隔限制。"""
        if (
            status != 1
            or (target_xy is not None and state.last_motion_s <= state.started_s)
            or not self._pose_at_action_target(pose, target_xy, target_yaw)
        ):
            state.arrival_since_s = None
            state.arrival_pose = None
            return
        anchor = state.arrival_pose
        if anchor is None or not self._pose_is_stable(anchor, pose):
            state.arrival_since_s = now
            state.arrival_pose = pose
            return
        if state.arrival_since_s is not None and now - state.arrival_since_s >= self.config.action_arrival_hold_s:
            if target_xy is not None:
                error = f"位置误差 {math.hypot(pose.x_m - target_xy[0], pose.y_m - target_xy[1]):.3f} m"
            else:
                error = f"角度误差 {math.degrees(abs(wrap_angle(target_yaw - pose.yaw_rad))):.2f}°"
            raise _ActionArrivedError(f"{error}，稳定 {now - state.arrival_since_s:.3f}s，阈值 {self.config.action_arrival_hold_s:.3f}s")

    def _pose_is_stable(self, anchor: Pose2D, pose: Pose2D) -> bool:
        return (
            math.hypot(pose.x_m - anchor.x_m, pose.y_m - anchor.y_m) < self.config.action_stall_translation_m
            and abs(wrap_angle(pose.yaw_rad - anchor.yaw_rad)) < self.config.action_stall_rotation_rad
        )

    def _wait_for_stopped_pose(self) -> Pose2D:
        """终态只说明任务结束。再检查相隔一次轮询的两次位姿，排除仍在滑行或转向。"""
        deadline = time.monotonic() + self.config.request_timeout_s
        previous = self._client.get_pose()
        interval_s = self.config.action_poll_interval_s
        while time.monotonic() + interval_s <= deadline:
            time.sleep(interval_s)
            self._check_frame_error()
            pose = self._client.get_pose()
            if time.monotonic() <= deadline and self._pose_is_stable(previous, pose):
                self._needs_stop_check = False
                return pose
            previous = pose
        raise RuntimeError("Hermes 任务已结束，但无法确认底盘停稳，停止运行")

    def _check_known_space_path(
        self,
        action_id: int,
        move: TranslationMonitor,
        pose: Pose2D,
    ) -> Tuple[Tuple[WorldPoint, ...], Optional[UnknownPathMeasurement]]:
        """检查并返回本次剩余路径。受约束移动还要计算路径中的未知长度。"""
        # 检查所需路径读取失败属于系统错误，不能降级为仅隐藏可视化。
        remaining_path = self._client.get_remaining_path()
        self.check_stop_requested()
        if not remaining_path:
            self._report_motion_plan(move.target_world_xy, ())
            # 规划尚未发布路径时继续等待，不能据此判定目标不可达。
            return (), None
        path_world_xy = ((pose.x_m, pose.y_m),) + remaining_path
        self._report_motion_plan(move.target_world_xy, path_world_xy)
        wall_crossing = self._first_wall_crossing(path_world_xy)
        if wall_crossing is not None:
            raise MotionBlockedError(
                f"Hermes Action {action_id} 的剩余路径将穿过永久人工墙："
                f"首次交点 ({wall_crossing[0]:.3f}, {wall_crossing[1]:.3f})，"
                "取消本次移动"
            )
        if move.known_space_map is None:
            return path_world_xy, None
        measurement = measure_unknown_path_length(path_world_xy, move.known_space_map)
        limit_m = self.config.max_unknown_path_m
        # 只吸收纳米量级的浮点误差；恰好达到上限时仍允许继续。
        if measurement.unknown_length_m > limit_m + 1e-9:
            # 绕行可能与首条规划完全不同，封住本次触发超限的路线入口。
            move.unknown_entry = measurement.first_unknown_entry
            raise MotionPathUnknownError(
                f"Hermes Action {action_id} 的剩余路径未知长度超限："
                f"未知区域及地图外累计 {measurement.unknown_length_m:.3f} m，"
                f"允许上限 {limit_m:.3f} m，路径总长 {measurement.total_length_m:.3f} m，"
                f"首个未知格(row, col)={measurement.first_unknown_cell}。",
                path_world_xy=path_world_xy,
                unknown_length_m=measurement.unknown_length_m,
                limit_m=limit_m,
                total_path_length_m=measurement.total_length_m,
            )
        return path_world_xy, measurement

    def _commit_wall(
        self, move: TranslationMonitor, stopped_pose: Pose2D, wall_at: Pose2D, reason: str,
    ) -> None:
        """仅在动作终止后写墙。未知路径与持续受阻各自提供参考点和方向。"""
        self.check_stop_requested()
        count = self._add_wall(wall_at, stopped_pose, move.departure_map)
        if count is None:
            self._report_action_progress(f"{reason}，Action 已终止，保留车身净空后墙中心在图外，跳过建墙。")
            return  # 由调用方继续上报原始受阻或未知超限反馈。
        self._report_action_progress(
            f"{reason}，Action 已终止；"
            f"停止位置=({stopped_pose.x_m:.3f}, {stopped_pose.y_m:.3f})，"
            f"建墙参考点=({wall_at.x_m:.3f}, {wall_at.y_m:.3f})，"
            f"墙法向={math.degrees(wall_at.yaw_rad):.1f}°，新增人工墙占用格 {count}。"
        )

    def _motion_scan(self) -> HermesLaserScan:
        """运动与停车复核直接读取带位姿的原始激光，不等地图线程，也不受相机视场限制。"""
        self.check_stop_requested()
        scan = self._client.get_laser_scan()
        self.check_stop_requested()
        self._check_frame_error()
        if not scan.points:
            raise RuntimeError("Hermes 激光没有有效测距，停止导航")
        return scan

    def _confirm_obstacle(self, move: TranslationMonitor, obstacle: PathObstacle) -> PathObstacle:
        """停稳后独立计时。只接受连续命中或明确穿过原位置的测距，不把失去观测当作消失。"""
        previous = time.monotonic()
        deadline = previous + OBSTACLE_CONFIRMATION_S + self.config.request_timeout_s
        interval_s = min(self.config.action_poll_interval_s, MAX_CONFIRMATION_GAP_S / 2)
        since = None
        while time.monotonic() < deadline:
            scan = self._motion_scan()
            now = time.monotonic()
            if now > deadline:
                break
            evidence = obstacle_state(scan, obstacle)
            if evidence is ObstacleState.PRESENT:
                if since is None or now - previous > MAX_CONFIRMATION_GAP_S:
                    since = now
                    x, y = obstacle.center
                    self._report_action_progress(
                        f"停车复核 ({x:.3f}, {y:.3f}) 开始计时，"
                        f"沿路径前方 {obstacle.ahead_m:.3f} m，距路径 {obstacle.offset_m:.3f} m。"
                    )
                if now - since >= OBSTACLE_CONFIRMATION_S:
                    self._report_action_progress(f"停车复核确认新增障碍连续存在 {now - since:.2f} 秒。")
                    return obstacle
            else:
                since = None
                if evidence is ObstacleState.CLEAR:
                    # 沿同一条原路径检查停稳后前方的通道，换点时重新计时。
                    other = move.new_path_obstacle(scan)
                    if other is None:
                        raise ObstacleCleared("停车复核确认新增障碍已消失")
                    obstacle = other
            previous = now
            delay = min(interval_s, deadline - now)
            if self._stop_requested is None:
                time.sleep(delay)
            else:
                self._stop_requested.wait(delay)
        self.check_stop_requested()
        raise RuntimeError("停车复核超时，无法确认持续受阻或通道清空，停止导航")

    def _read_rotation_error(self, target_yaw: float) -> Tuple[Pose2D, float, float]:
        """读取 RotateToAction 当前朝向与目标朝向的最短角误差。"""
        if not is_finite_number(target_yaw):
            raise RuntimeError("RotateToAction 缺少有限目标角度")
        target_yaw = wrap_angle(target_yaw)
        pose = self._client.get_pose()
        return (
            pose,
            target_yaw,
            abs(wrap_angle(target_yaw - pose.yaw_rad)),
        )

    def _report_motion_plan(
        self,
        target_world_xy: Optional[WorldPoint],
        remaining_path_world_xy: Tuple[WorldPoint, ...],
    ) -> None:
        """发布底盘实际目标和剩余路径；可视化故障由入口统一处理。"""
        if self._on_motion_plan is not None:
            self._on_motion_plan(target_world_xy, remaining_path_world_xy)


def _action_status_text(status: int) -> str:
    return {0: "new", 1: "working", 3: "paused"}.get(status, str(status))
