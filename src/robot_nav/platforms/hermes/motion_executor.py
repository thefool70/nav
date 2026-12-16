"""Hermes 运动执行。主线程下发并监控 Action，采集线程仅报告停滞事实。"""

from __future__ import annotations

import math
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
from robot_nav.interfaces.types import NavigationFrame, ObstacleMap, Pose2D
from robot_nav.platforms.hermes.config import HermesConfig, is_finite_number
from robot_nav.platforms.hermes.motion_blockage import (
    FrontObstruction, FrontObstructionDetector, FrontObstructionProgress,
)
from robot_nav.platforms.hermes.rest_client import HermesActionError, HermesRestClient, resolve_action_name
from robot_nav.recording.timing import TimingSpans, measure_stage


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


class _RetryFrontObstructionError(RuntimeError):
    """首次位姿停滞；统一取消确认成功后，由动作入口重发原目标。"""


class _ActionStalledError(RuntimeError):
    """活跃 Hermes Action 长时间没有产生有效位姿变化。"""


class HermesMotionExecutor:
    """管理正在执行或等待交接的 Action，停止确认后才允许重试和建墙。"""

    def __init__(
        self, config: HermesConfig, client: HermesRestClient, *,
        check_frame_error: Callable[[], None],
        first_wall_crossing: Callable[[Tuple[WorldPoint, ...]], Optional[WorldPoint]],
        add_wall: Callable[[FrontObstruction, Pose2D], int],
        report_progress: Callable[[str], None],
        on_motion_plan: Optional[MotionPlanCallback],
    ) -> None:
        self.config = config
        self._client = client
        self._check_frame_error = check_frame_error
        self._first_wall_crossing = first_wall_crossing
        self._add_wall = add_wall
        self._report_action_progress = report_progress
        self._on_motion_plan = on_motion_plan
        # POST 未返回 ID 也可能已被受理，保留待取消标志直到终态或取消确认。
        self.action_pending = False
        self._active_action_id: Optional[int] = None
        self._front_obstruction_detector = FrontObstructionDetector(
            maximum_depth_m=config.front_blockage_distance_m,
            movement_radius_m=config.blocked_pose_radius_m,
            duration_s=config.blocked_pose_duration_s,
        )
        action_names = client.get_action_names()
        self._move_to_action = resolve_action_name(action_names, "MoveToAction")
        self._rotate_to_action = resolve_action_name(action_names, "RotateToAction")

    def move_to(
        self, target_world_xy: WorldPoint, known_space_map: Optional[ObstacleMap],
        dispatch_timings: TimingSpans,
    ) -> None:
        """首次停滞取消后重发原目标，重发仍受阻才建墙并交回核心恢复。"""
        x_m, y_m = target_world_xy
        options = {"target": {"x": x_m, "y": y_m, "z": 0.0}}
        retrying = False
        while True:
            try:
                return self._execute_monitored_action(
                    self._move_to_action, options, target_world_xy=target_world_xy,
                    known_space_map=known_space_map, dispatch_timings=dispatch_timings,
                    retrying=retrying,
                )
            except _RetryFrontObstructionError:
                # 此异常只有在下层确认 Action 终止后才能到达这里。
                retrying = True
                self._report_action_progress(
                    "首次位姿停滞，Action 已取消并确认结束；不建墙，向原目标重发一次，"
                    "重发后 3 秒仍无有效平移才建墙。"
                )
            finally:
                self._front_obstruction_detector.stop_translation()

    def rotate_to(self, target_yaw: float, dispatch_timings: TimingSpans) -> None:
        """仅检查转向进展和到位，不启动平移停滞检测。"""
        self._execute_monitored_action(
            self._rotate_to_action, {"angle": target_yaw}, dispatch_timings=dispatch_timings,
        )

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

    def observe_frame(self, frame: NavigationFrame) -> None:
        """连续采集线程更新窗口，主线程在下次轮询时处理受阻。"""
        progress = self._front_obstruction_detector.observe(frame)
        if progress is not None:
            self._report_front_obstruction_progress(progress)

    def _execute_monitored_action(
        self,
        action_name: str,
        options: Mapping[str, Any],
        *,
        dispatch_timings: TimingSpans,
        target_world_xy: Optional[WorldPoint] = None,
        known_space_map: Optional[ObstacleMap] = None,
        retrying: bool = False,
    ) -> None:
        """创建和监控共用取消路径。到位可保留 Action，真正结束后才清除 ID。"""
        action_label = action_name.rsplit(".", 1)[-1]
        target_yaw = float(options["angle"]) if action_name == self._rotate_to_action else None
        action_id = None
        self.action_pending = True
        try:
            previous_action_id = self._active_action_id
            # POST 失败时无法确定新任务是否被受理，异常路径必须取消 :current。
            self._active_action_id = None
            with measure_stage(dispatch_timings, "motion.create_action"):
                action_id = self._client.create_action(action_name, options)
            self._active_action_id = action_id
            started_s = time.monotonic()
            with measure_stage(dispatch_timings, "motion.monitor_pose"):
                started_pose = self._client.get_pose()
            if target_world_xy is not None:
                self._front_obstruction_detector.start_translation(
                    target_world_xy, retrying=retrying,
                )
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
                    target_world_xy, known_space_map, target_yaw,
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
            completion_detail = ""
            if target_world_xy is not None:
                completion_detail = self._check_translation_result(started_pose, target_world_xy)
        except BaseException as exc:
            detail = str(exc) or type(exc).__name__
            abort_error: Optional[RuntimeError] = None
            try:
                self.cancel_active_action()
            except RuntimeError as caught_abort_error:
                abort_error = caught_abort_error
            if abort_error is None and isinstance(exc, (MotionBlockedError, MotionPathUnknownError)):
                self._commit_front_obstruction(unknown_path=isinstance(exc, MotionPathUnknownError))

            if (
                abort_error is None
                and target_yaw is not None
                and isinstance(exc, _ActionStalledError)
            ):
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

            if abort_error is not None:
                detail = f"{detail}；终止 Action 或确认结束失败：{abort_error}"
            self._report_action_progress(
                f"Hermes Action #{action_id} {action_label} 失败：{detail}"
            )
            if abort_error is not None:
                raise RuntimeError(detail) from abort_error
            if isinstance(exc, MotionPathUnknownError):
                # 保留异常类型以触发整片屏蔽，路径仅用于记录取消原因。
                raise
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
        target_world_xy: Optional[WorldPoint],
        known_space_map: Optional[ObstacleMap],
        target_yaw: Optional[float],
    ) -> None:
        """每次轮询都检查路径、到位与停滞，进度间隔只限制日志输出。"""
        self._check_frame_error()
        if target_world_xy is not None:
            self._raise_front_obstruction(action_id)
        pose = self._client.get_pose()
        now = time.monotonic()
        measurement = None
        if target_world_xy is not None:
            measurement = self._check_known_space_path(action_id, target_world_xy, known_space_map, pose)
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
        still_s = now - state.last_motion_s
        if target_yaw is not None and still_s >= self.config.action_stall_timeout_s:
            raise _ActionStalledError(
                f"Hermes Action {action_id} 已连续 {still_s:.1f} 秒"
                "没有产生足够位姿变化"
            )
        if now - state.last_sample_s < self.config.action_progress_interval_s:
            return

        elapsed_s = now - state.started_s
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
            f"{math.degrees(pose.yaw_rad):.1f}°), stage={stage_text}{unknown_detail}"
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
        if (
            anchor is None
            or math.hypot(pose.x_m - anchor.x_m, pose.y_m - anchor.y_m) >= self.config.action_stall_translation_m
            or abs(wrap_angle(pose.yaw_rad - anchor.yaw_rad)) >= self.config.action_stall_rotation_rad
        ):
            state.arrival_since_s = now
            state.arrival_pose = pose
            return
        if state.arrival_since_s is not None and now - state.arrival_since_s >= self.config.action_arrival_hold_s:
            if target_xy is not None:
                error = f"位置误差 {math.hypot(pose.x_m - target_xy[0], pose.y_m - target_xy[1]):.3f} m"
            else:
                error = f"角度误差 {math.degrees(abs(wrap_angle(target_yaw - pose.yaw_rad))):.2f}°"
            raise _ActionArrivedError(f"{error}，稳定 {now - state.arrival_since_s:.3f}s，阈值 {self.config.action_arrival_hold_s:.3f}s")

    def _check_known_space_path(
        self,
        action_id: int,
        target_world_xy: WorldPoint,
        obstacle_map: Optional[ObstacleMap],
        pose: Pose2D,
    ) -> Optional[UnknownPathMeasurement]:
        """每次轮询独立计算当前位置及剩余路径的未知长度，超过配置上限才取消。"""
        # 检查所需路径读取失败属于系统错误，不能降级为仅隐藏可视化。
        remaining_path = self._client.get_remaining_path()
        if not remaining_path:
            self._report_motion_plan(target_world_xy, ())
            # 规划尚未发布路径时继续等待，不能据此判定目标不可达。
            return None
        path_world_xy = ((pose.x_m, pose.y_m),) + remaining_path
        self._report_motion_plan(target_world_xy, path_world_xy)
        wall_crossing = self._first_wall_crossing(path_world_xy)
        if wall_crossing is not None:
            raise MotionBlockedError(
                f"Hermes Action {action_id} 的剩余路径将穿过永久人工墙："
                f"首次交点 ({wall_crossing[0]:.3f}, {wall_crossing[1]:.3f})，"
                "取消本次移动"
            )
        if obstacle_map is None:
            return None
        measurement = measure_unknown_path_length(path_world_xy, obstacle_map)
        limit_m = self.config.max_unknown_path_m
        # 只吸收纳米量级的浮点误差；恰好达到上限时仍允许继续。
        if measurement.unknown_length_m > limit_m + 1e-9:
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
        return measurement

    def _raise_front_obstruction(self, action_id: int) -> None:
        """将连续观察到的阻塞移交给统一的动作取消路径。"""
        obstruction = self._front_obstruction_detector.obstruction
        if obstruction is None:
            return
        if not obstruction.confirmed_after_retry:
            raise _RetryFrontObstructionError(
                f"Hermes Action {action_id} 首次位姿停滞 {obstruction.duration_s:.1f}s，取消后重发原目标"
            )
        raise MotionBlockedError(
            f"Hermes Action {action_id} 重试后，底盘与"
            f" {obstruction.duration_s:.1f}s 前相比，位移不足"
            f" {self.config.blocked_pose_radius_m:.3f} m（转向不算脱困），"
            "取消本次移动后建立人工墙"
        )

    def _commit_front_obstruction(self, *, unknown_path: bool = False) -> None:
        """取消确认后统一写墙。停滞需重试确认，未知路径超限可直接建墙。"""
        obstruction = self._front_obstruction_detector.obstruction
        if not unknown_path and (obstruction is None or not obstruction.confirmed_after_retry):
            return  # 已有墙穿越或首次停滞不制造新墙。
        stopped_pose = self._client.get_pose()
        if unknown_path:
            obstruction = self._front_obstruction_detector.wall_for_unknown_path(stopped_pose)
        self._front_obstruction_detector.stop_translation()
        count = self._add_wall(obstruction, stopped_pose)
        reason = "路径未知长度超限" if unknown_path else f"平移受阻 {obstruction.duration_s:.1f}s"
        self._report_action_progress(
            f"{reason}，Action 已终止；"
            f"按停止位置 ({stopped_pose.x_m:.3f}, {stopped_pose.y_m:.3f}) 保留净空，"
            f"候选墙中心=({obstruction.center_world_xy[0]:.3f}, {obstruction.center_world_xy[1]:.3f})，"
            f"墙法向={math.degrees(obstruction.heading_world_rad):.1f}°；"
            f"建立永久人工墙，新增 {count} 个原始占用格；深度样本 {obstruction.sample_count}。")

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

    def _report_front_obstruction_progress(
        self,
        progress: FrontObstructionProgress,
    ) -> None:
        """每秒记录一次窗口两端位姿差，满窗口后仍持续记录未触发原因。"""
        depth_detail = (
            f"{progress.depth_m:.3f} m"
            if progress.depth_m is not None
            else (f"前向采样区未检出 ≤{self.config.front_blockage_distance_m:.2f} m "
                  "连续近障碍（不代表目标深度缺失）")
        )
        phase = "重试3秒复查" if progress.retrying else f"普通{self.config.blocked_pose_duration_s:g}秒检测"
        self._report_action_progress(
            f"底盘阻塞窗口：phase={phase}，duration={progress.duration_s:.1f}s，"
            f"depth={depth_detail}，"
            f"translation={progress.displacement_m:.3f} m，"
            f"heading_change={math.degrees(progress.heading_change_rad):.1f}°，"
            f"samples={progress.sample_count}。"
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
