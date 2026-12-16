"""把导航决策帧和 Adapter 运动帧记录到 Rerun。

先读 RerunVisualizer 的公共 log_* 回调，再读内部记录步骤。
面板生成见 panels.py，坐标与轮廓计算见 view_geometry.py。
"""

from __future__ import annotations

import json
import math
import os
import threading
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Tuple
from uuid import uuid4

import numpy as np

from robot_nav.interfaces.geometry import (
    WorldPoint,
    action_command,
    grid_cell_center_to_world,
    world_to_nearest_grid_cell,
)
from robot_nav.interfaces.types import (
    DepthImage,
    NavigationFrame,
    NavigationResult,
    ObstacleMap,
    RgbImage,
    SearchDirectionState,
    TargetObservation,
)
from robot_nav.perception.scene_confirmation import VlmInteraction
from robot_nav.recording.visualization.panels import (
    BBOX_RGB,
    ascii_only,
    frontier_table_text,
    load_panel_font,
    motion_status_text,
    print_font_notice_once,
    render_status_image,
    render_vlm_interaction_card,
    status_lines,
    vlm_card_text,
)
from robot_nav.recording.visualization.semantic_world import SemanticWorldNodes
from robot_nav.recording.visualization.view_geometry import (
    command_world_vector,
    dashed_line_segments,
    point_along_heading,
    robot_triangle_world,
    world_to_map_pixel,
    world_to_view_point,
    world_to_view_vector,
    world_yaw_to_map_vector,
    world_yaw_to_view_vector,
)
from robot_nav.recording.visualization.perception_trace import PerceptionTrace, job_path, request_path


UNKNOWN_RGB = (90, 90, 90)
FREE_RGB = (235, 235, 235)
OCCUPIED_RGB = (25, 25, 25)
CLEARANCE_RGB = (232, 188, 134)
VIRTUAL_WALL_RGB = (211, 30, 117)
ROBOT_RGB = (0, 170, 255)
TRAJECTORY_RGB = (0, 120, 255)
COMMAND_RGB = (255, 140, 0)
MOTION_TARGET_RGB = (255, 70, 70)
MOTION_PATH_RGB = (190, 90, 255)
YOLOE_MASK_RGB = (255, 60, 180)
YOLOE_MASK_ALPHA = 0.38
MAP_FRONTIER_RGB = (0, 220, 100)
SELECTED_FRONTIER_RGB = (255, 210, 0)
OBSERVATION_NODE_RGB = (245, 245, 245)
SCAN_HEADING_RGB = (100, 170, 255)
CURRENT_SCAN_HEADING_RGB = (255, 100, 180)
SELECTED_FRONTIER_RADIUS_CELLS = 1

FrontierMarker = Tuple[WorldPoint, Tuple[int, int, int], int]

DIRECTION_COLORS = {
    SearchDirectionState.COMMITTED: (0, 170, 255),
    SearchDirectionState.EXPLORED: (130, 130, 130),
    SearchDirectionState.INVALIDATED: (255, 70, 70),
    SearchDirectionState.STALLED: (255, 150, 40),
}

COMMAND_HEADING_LENGTH_M = 0.6
SCAN_HEADING_LENGTH_M = 1.2
ROBOT_LINE_RADIUS_M = 0.035
WORLD_FOLLOW_HALF_EXTENT_M = 6.0
OCCUPANCY_THRESHOLD = 0.5


RERUN_SERVER_MEMORY_LIMIT = "25%"


class RerunVisualizer:
    """录制传感器、地图、轨迹和算法状态，可同时开启实时界面。"""

    def __init__(
        self,
        target_text: str,
        *,
        scene_search: bool,
        recording_path: Optional[Path] = None,
        viewer: str = "web",
    ) -> None:
        try:
            import rerun as rr
        except ImportError as exc:
            raise RuntimeError(
                "未安装 rerun-sdk，请通过 pip install -e '.[visualization]' 安装"
            ) from exc

        self._rr = rr
        self._target_text = target_text
        self._log_lock = threading.RLock()
        self._sample_index = 0
        self._trajectory_xy: List[Tuple[float, float]] = []
        self._frontier_markers: Tuple[FrontierMarker, ...] = ()
        self._current_frontiers: Tuple[Mapping[str, Any], ...] = ()
        self._selected_frontier_id: Optional[str] = None
        self._last_result: Optional[NavigationResult] = None
        self._last_frame: Optional[NavigationFrame] = None
        # 扩图时用决策时的起终点、绝对朝向和底盘最后报告的路径重画像素层。
        self._command: Optional[Tuple[WorldPoint, WorldPoint, float]] = None
        self._motion_plan: Optional[Tuple[WorldPoint, Tuple[WorldPoint, ...]]] = None
        # 各类底盘反馈独立到达；保留最近响应及接收时间，完整历史写入 RRD。
        self._chassis_status: Dict[str, Any] = {}
        self._trace = PerceptionTrace()
        self._world_nodes = SemanticWorldNodes(rr, self._log, self._trace.jobs)
        self._object_progress = None
        self._panel_font = load_panel_font()
        if self._panel_font is None:
            print_font_notice_once()
        if viewer not in ("web", "native", "record"):
            raise ValueError(f"未知 Rerun 输出模式：{viewer}")

        if recording_path is None:
            timestamp = datetime.now().astimezone().strftime("%Y%m%d-%H%M%S-%f")
            recording_path = Path("data/run_logs") / f"rerun-{timestamp}-{os.getpid()}.rrd"
        recording_path = recording_path.expanduser().resolve()
        recording_path.parent.mkdir(parents=True, exist_ok=True)
        # save 会覆盖文件；先独占创建，拒绝覆盖用户已有的录制。
        with recording_path.open("xb"):
            pass
        # 0.22.1 的 save / serve_web 会替换各自记录流的 sink。
        # 用不同 ID 建立独立文件流，避免保存文件时关闭实时服务。
        disk_recording = rr.new_recording("robot-nav", recording_id=uuid4())
        rr.save(recording_path, recording=disk_recording)
        self._recordings = (disk_recording,)
        print(f"Rerun 自动录制文件：{recording_path}", flush=True)
        # 先连接实时输出，再发送布局和图像，避免切换 sink 时与后台写入争用。
        if viewer == "record":
            print("Rerun 仅录制，不启动实时界面或网络服务。", flush=True)
        else:
            live_recording = rr.new_recording("robot-nav", recording_id=uuid4())
            self._recordings += (live_recording,)
            if viewer == "native":
                print("正在启动 Rerun 桌面 App。", flush=True)
                rr.spawn(port=9878, recording=live_recording)
            else:
                rr.serve_web(
                    open_browser=False,
                    web_port=9090,
                    ws_port=9877,
                    recording=live_recording,
                    server_memory_limit=RERUN_SERVER_MEMORY_LIMIT,
                )
                print(
                    "Rerun Web Viewer 地址："
                    "http://127.0.0.1:9090/?url=ws://127.0.0.1:9877",
                    flush=True,
                )
        _send_default_blueprint(
            rr,
            recordings=self._recordings,
            text_panels_as_images=self._panel_font is not None,
            scene_search=scene_search,
        )
        # 0.22.1 的 flush 位于记录流对象上；等待时会释放 GIL。
        # 文件由 SDK 后台持续写入；SDK 的退出钩子负责刷新并关闭记录流。
        for recording in self._recordings:
            recording.flush(blocking=True)

    def log_cycle(
        self,
        frame: NavigationFrame,
        result: NavigationResult,
    ) -> None:
        """记录算法决策帧及其观测、命令和状态。"""
        with self._log_lock:
            self._log_cycle(frame, result)

    def log_motion_frame(self, frame: NavigationFrame) -> None:
        """记录 Adapter 执行动作后的传感器帧，不推进算法状态。"""
        with self._log_lock:
            self._log_motion_frame(frame)

    def log_chassis_status(self, source: str, payload: Mapping[str, Any]) -> None:
        """显示 Hermes 健康、任务和事件原始反馈，不据此改变导航判断。"""
        with self._log_lock:
            self._begin_sample()
            self._chassis_status[source] = {
                "received_at": datetime.now().astimezone().isoformat(timespec="milliseconds"),
                "response": dict(payload),
            }
            text = (
                "Hermes 最近采集的反馈（各项独立更新，时间不代表硬件同步）\n"
                "health: baseError 保留错误码、等级和说明；read_error 表示读取失败。\n"
                "action: status 0=新建, 1=执行中, 3=暂停, 4=结束；\n"
                "result 在结束时解释：0=成功, -1=失败, -2=取消。\n"
                "action 是最后一次任务反馈，不代表当前仍有活跃任务；未出现表示尚未采集。\n"
                "前向深度持续挡路与人工墙通过 Action 日志记录；平台事件不参与该判断。\n\n"
                + json.dumps(self._chassis_status, ensure_ascii=False, indent=2)
            )
            self._log("chassis/status", self._rr.TextDocument(text, media_type="text/plain"))

    def log_motion_plan(
        self,
        target_world_xy: Optional[Tuple[float, float]],
        remaining_path_world_xy: Tuple[Tuple[float, float], ...],
    ) -> None:
        """显示 Adapter 实际采用的目标与规划路径。"""
        with self._log_lock:
            if self._sample_index == 0:
                self._begin_sample()
            else:
                self._set_frame_time(self._sample_index)
            self._log_motion_plan(
                target_world_xy,
                remaining_path_world_xy,
            )

    def log_vlm_interaction(
        self,
        interaction: VlmInteraction,
    ) -> None:
        """完整卡片按真实到达时刻记录，简表和归档通过请求编号关联。"""
        with self._log_lock:
            self._log_vlm_interaction(interaction)

    def log_semantic_queue_event(self, event: Mapping[str, Any]) -> None:
        """按真实到达时间记录检测任务、定位结果与停靠后的各方向画面。"""
        with self._log_lock:
            self._begin_sample()
            job_ids = self._trace.record_queue_event(event, self._sample_index)
            self._world_nodes.record_queue_event(event)
            if event["event"] == "object_localized":
                self._log_yoloe_result(event["observation_frame"], event["observation"])
            if event["event"] == "scene_view":
                image = event["image"]
                rgb = np.frombuffer(image.rgb_bytes, dtype=np.uint8).reshape(
                    image.height_px, image.width_px, 3)
                self._log(f"model/scene/views/V{event['view_id']}", self._rr.Image(rgb))
            if event["event"] in ("object_localization_started", "object_localized"):
                self._object_progress = {key: value for key, value in event.items()
                                         if key not in ("observation_frame", "observation")}
                self._log_object_progress()
            for key in job_ids:
                self._log_detection_job(key)
            self._log_perception_overview()

    def _log(
        self,
        entity_path: str,
        entity: Any,
        *extra: Any,
        static: bool = False,
    ) -> None:
        """同一份可视化数据写入文件和实时流，不依赖 Viewer 是否保留旧帧。"""
        for recording in self._recordings:
            self._rr.log(entity_path, entity, *extra, static=static, recording=recording)

    def _set_frame_time(self, sample_index: int) -> None:
        """每个回调线程都为两个记录流设置相同的 frame 时间。"""
        for recording in self._recordings:
            self._rr.set_time_sequence("frame", sample_index, recording=recording)

    def _begin_frame(self, frame: NavigationFrame) -> None:
        """切换坐标系时清除旧叠加，原点或尺寸变化时重投影仍有效的指令与路径。"""
        self._begin_sample()
        previous = self._last_frame.obstacle_map if self._last_frame is not None else None
        grid = frame.obstacle_map
        self._last_frame = frame
        if previous is not None and previous.frame_id != grid.frame_id:
            self._trajectory_xy.clear()
            self._frontier_markers = ()
            self._current_frontiers = ()
            self._selected_frontier_id = None
            self._last_result = None
            self._command = None
            self._motion_plan = None
            self._log("world", self._rr.Clear(recursive=True))
            self._log("map/occupancy", self._rr.Clear(recursive=True))
        self._world_nodes.set_map(grid.frame_id)
        if previous is None or _map_pixel_geometry(previous) != _map_pixel_geometry(grid):
            if self._command is not None:
                self._log_command_on_map(frame, *self._command)
            if self._motion_plan is not None:
                self._log_motion_plan_on_map(frame, *self._motion_plan)

    def _log_cycle(
        self,
        frame: NavigationFrame,
        result: NavigationResult,
    ) -> None:
        self._begin_frame(frame)
        self._last_result = result
        self._object_progress = None
        self._world_nodes.record_cycle(result)
        self._trace.record_cycle(result, self._sample_index)
        for item in result.debug.details.get("semantic_received_jobs", ()):
            self._log_detection_job(item["job_id"])
        self._update_frontier_markers(frame.obstacle_map, result)
        self._log_rgb(frame)
        self._log_depth(frame)
        self._log_occupancy_map(frame)
        self._log_robot_pose(frame)
        self._log_command(frame, result)
        self._log_scan_plan(frame, result)
        self._log_current_frontiers(result)
        self._log_history(result)
        self._log_motion_status(frame, result)
        self._log_status(frame, result)
        self._log_perception_overview()


    def _log_motion_frame(self, frame: NavigationFrame) -> None:
        self._begin_frame(frame)
        self._log_rgb(frame)
        self._log_depth(frame)
        self._log_occupancy_map(frame)
        self._log_robot_pose(frame)
        if self._last_result is not None:
            self._log_motion_status(frame, self._last_result)

    def _log_motion_plan(
        self,
        target_world_xy: Optional[Tuple[float, float]],
        remaining_path_world_xy: Tuple[Tuple[float, float], ...],
    ) -> None:
        if target_world_xy is None:
            self._motion_plan = None
            self._log("world/motion_plan", self._rr.Clear(recursive=True))
            self._log(
                "map/occupancy/motion_plan",
                self._rr.Clear(recursive=True),
            )
            return

        self._motion_plan = (target_world_xy, remaining_path_world_xy)
        target_view = world_to_view_point(target_world_xy)
        self._log(
            "world/motion_plan/target",
            self._rr.Points2D(
                [target_view],
                colors=[MOTION_TARGET_RGB],
                radii=0.13,
            ),
        )
        if len(remaining_path_world_xy) >= 2:
            self._log(
                "world/motion_plan/path",
                self._rr.LineStrips2D(
                    [[
                        world_to_view_point(point)
                        for point in remaining_path_world_xy
                    ]],
                    colors=[MOTION_PATH_RGB],
                    radii=0.035,
                ),
            )
        else:
            self._clear("world/motion_plan/path")

        if self._last_frame is not None:
            self._log_motion_plan_on_map(self._last_frame, *self._motion_plan)

    def _log_motion_plan_on_map(
        self, frame: NavigationFrame, target_world_xy: WorldPoint,
        remaining_path_world_xy: Tuple[WorldPoint, ...],
    ) -> None:
        target_pixel = world_to_map_pixel(target_world_xy, frame)
        if target_pixel is None:
            self._clear("map/occupancy/motion_plan/target")
        else:
            self._log(
                "map/occupancy/motion_plan/target",
                self._rr.Points2D(
                    [target_pixel],
                    colors=[MOTION_TARGET_RGB],
                    radii=4.0,
                    draw_order=35.0,
                ),
            )

        path_pixels = tuple(
            pixel
            for point in remaining_path_world_xy
            for pixel in [world_to_map_pixel(point, frame)]
            if pixel is not None
        )
        if (
            len(path_pixels) >= 2
            and len(path_pixels) == len(remaining_path_world_xy)
        ):
            self._log(
                "map/occupancy/motion_plan/path",
                self._rr.LineStrips2D(
                    [path_pixels],
                    colors=[MOTION_PATH_RGB],
                    radii=1.5,
                    draw_order=34.0,
                ),
            )
        else:
            self._clear("map/occupancy/motion_plan/path")

    def _log_vlm_interaction(
        self,
        interaction: VlmInteraction,
    ) -> None:
        self._begin_sample()
        self._trace.record_interaction(interaction, self._sample_index)
        if interaction.phase == "request":
            image = interaction.image
            rgb = np.frombuffer(image.rgb_bytes, dtype=np.uint8).reshape(image.height_px, image.width_px, 3)
            self._log(request_path(interaction.interaction_id) + "/input", self._rr.Image(rgb))
        self._log_vlm_card(interaction, "model/interaction", request_path(interaction.interaction_id))
        self._log(request_path(interaction.interaction_id) + "/text", self._rr.TextDocument(
            vlm_card_text(interaction), media_type="text/plain",
        ))
        self._log_perception_overview()
        if interaction.phase == "response":
            if self._last_frame is not None and self._last_result is not None:
                self._log_motion_status(self._last_frame, self._last_result)

    def _log_vlm_card(self, interaction: VlmInteraction, *paths: str) -> None:
        """用本机 CJK 字体渲染单一卡片，避免 Rerun 中文字体问题。"""
        if self._panel_font is None:
            entity = self._rr.TextDocument(
                ascii_only(vlm_card_text(interaction)), media_type="text/plain",
            )
        else:
            entity = self._rr.Image(render_vlm_interaction_card(self._panel_font, interaction))
        for path in paths:
            self._log(path, entity)

    def _log_detection_job(self, job_id: int) -> None:
        self._log(job_path(job_id), self._rr.TextDocument(
            json.dumps(self._trace.jobs[job_id], ensure_ascii=False, indent=2), media_type="text/plain",
        ))

    def _log_perception_overview(self) -> None:
        self._world_nodes.refresh_panels(self._panel_font)
        self._log("model/perception/summary", self._rr.TextDocument(
            self._trace.overview(), media_type="text/markdown",
        ))

    def _log_object_progress(self) -> None:
        """显示历史画面定位结果，不沿用上一条运动命令。"""
        event = self._object_progress
        phase = "localizing_object"
        method = event.get("target_source", "YOLOE")
        stage = "finished" if event["event"] == "object_localized" else "starting"
        lines = [
            f"target: {self._target_text}",
            f"phase: {phase} | robot paused for perception",
            f"clue: {event.get('clue_id', '-')}",
            f"input: {event.get('source', '-')}",
            f"position source: {method} / {stage}",
            f"elapsed: {event.get('duration_s', 0.0):.1f}s",
        ]
        pose = event.get("robot_pose")
        if pose is not None:
            lines.append(f"robot pose: ({pose['x_m']:.2f}, {pose['y_m']:.2f}) m")
        if event.get("localization_method") == "obstacle_assumption":
            lines.append("position basis: first obstacle on image ray (assumption)")
        text = "\n".join(lines)
        self._log("navigation/motion", self._rr.TextDocument(text))
        self._log("navigation/live", self._rr.TextDocument(
            f"**{phase}** | {event.get('clue_id', '-')}\n\n"
            f"{method}: {stage} / {event.get('duration_s', 0.0):.1f}s | robot paused",
            media_type="text/markdown",
        ))
        self._log("navigation/status_text", self._rr.TextDocument(text))
        if self._panel_font is None:
            self._log("navigation/status", self._rr.TextDocument(text))
        else:
            self._log("navigation/status", self._rr.Image(render_status_image(self._panel_font, lines)))

    def _begin_sample(self) -> None:
        """决策、运动与模型事件共享递增时间轴，迟到结果不能写回旧帧。"""
        self._sample_index += 1
        self._set_frame_time(self._sample_index)

    def _log_rgb(self, frame: NavigationFrame) -> None:
        """直播帧只显示实时 RGB。目标检测框与掩码跟随拍摄时的历史图像。"""
        if frame.rgb is None or len(frame.rgb) == 0 or len(frame.rgb[0]) == 0:
            self._log("camera/rgb", self._rr.Clear(recursive=True))
            return
        self._log("camera/rgb", self._rr.Image(_rgb_to_numpy(frame.rgb)))

    def _log_yoloe_result(self, frame: NavigationFrame, observation: TargetObservation) -> None:
        """定位事件携带拍摄时的原图和同一实例，保留最近成功的分割叠图。"""
        lines = [
            f"YOLOE {observation.class_text} / confidence {observation.confidence:.3f}",
            f"capture: {frame.timestamp_s:.3f}s",
        ]
        if observation.target_mask is None:
            lines.append("mask: unavailable")
        else:
            image = _rgb_to_numpy(frame.rgb)
            mask = np.asarray(observation.target_mask, dtype=bool)
            if mask.shape != image.shape[:2]:
                lines.append(f"mask: size mismatch {mask.shape} vs RGB {image.shape[:2]}")
            elif not np.any(mask):
                lines.append("mask: empty")
            else:
                result_image = _overlay_target_mask(image, mask)
                _draw_bbox_outline(result_image, observation.bbox_norm, BBOX_RGB)
                lines.extend((
                    f"mask: {mask.shape[1]}x{mask.shape[0]}, foreground {np.count_nonzero(mask)} px",
                    "display: magenta YOLOE mask, green detector box",
                ))
                self._log("model/yoloe/latest_success", self._rr.Image(result_image))
        self._log("model/yoloe/status", self._rr.TextDocument("\n".join(lines), media_type="text/plain"))

    def _log_depth(self, frame: NavigationFrame) -> None:
        """记录米制深度图；None 像素转换为 NaN。"""
        if (
            frame.depth is None
            or len(frame.depth) == 0
            or len(frame.depth[0]) == 0
        ):
            self._clear("camera/depth")
            return
        self._log(
            "camera/depth",
            self._rr.DepthImage(_depth_to_numpy(frame.depth), meter=1.0),
        )

    def _log_occupancy_map(self, frame: NavigationFrame) -> None:
        """世界视图和地图详情共用占用与净空底图，详情额外标出前沿轮廓。"""
        grid = frame.obstacle_map
        if len(grid.occupancy) == 0 or len(grid.occupancy[0]) == 0:
            self._log("map/occupancy", self._rr.Clear(recursive=True))
            self._log("world/occupancy", self._rr.Clear(recursive=True))
            return
        image = _occupancy_to_rgb_numpy(grid)
        self._log_world_map(frame, np.flipud(image).copy())
        _draw_frontier_markers(image, grid, self._frontier_markers)
        self._log("map/occupancy", self._rr.Image(np.flipud(image).copy()))

    def _log_world_map(self, frame: NavigationFrame, image: np.ndarray) -> None:
        """将栅格边缘对齐世界米制坐标，World 直接叠加机器人与任务标记。"""
        grid = frame.obstacle_map
        origin, scale = grid.origin, grid.resolution_m
        c, s = math.cos(origin.yaw_rad), math.sin(origin.yaw_rad)
        # origin 是左下格中心；图片从翻转后的左上角边缘开始，World 的 y 取反。
        local_x, local_y = -0.5 * scale, (image.shape[0] - 0.5) * scale
        self._log("world/occupancy", self._rr.Transform3D(
            translation=[origin.x_m + c * local_x - s * local_y,
                         -origin.y_m - s * local_x - c * local_y, 0],
            mat3x3=[[scale * c, scale * s, 0], [-scale * s, scale * c, 0], [0, 0, 1]],
        ), self._rr.Image(image, draw_order=-20))

    def _update_frontier_markers(self, grid: ObstacleMap, result: NavigationResult) -> None:
        """保存决策帧中的世界坐标，运动中即使地图扩展也能找回同一边界。"""
        if "frontier_candidates" not in result.debug.details:
            # 一轮多视角扫描的后续周期不重复携带格子，继续显示首次规划结果。
            if not result.debug.stage.startswith("scan."):
                self._frontier_markers = ()
                self._current_frontiers = ()
                self._selected_frontier_id = None
            return

        candidates = tuple(result.debug.details["frontier_candidates"])
        selected_id = result.debug.details.get("candidate_id")
        markers = []
        for candidate in candidates:
            candidate_id = str(candidate["candidate_id"])
            markers.extend(
                (grid_cell_center_to_world(row, col, grid), MAP_FRONTIER_RGB, 0)
                for row, col in candidate["frontier_cells"]
            )
            if candidate_id == selected_id:
                selected_xy = (candidate["world_x_m"], candidate["world_y_m"])
                markers.append((selected_xy, SELECTED_FRONTIER_RGB, SELECTED_FRONTIER_RADIUS_CELLS))
        self._frontier_markers = tuple(markers)
        self._current_frontiers = candidates
        self._selected_frontier_id = (
            None if selected_id is None else str(selected_id)
        )

    def _log_robot_pose(self, frame: NavigationFrame) -> None:
        """用朝向三角形在 world 和 map 中记录机器人实时位姿。"""
        world_position = (frame.pose.x_m, frame.pose.y_m)
        # 视图原点随位姿平移，轴向保持世界方向；同一变换也用于录制回放。
        view_x, view_y = world_to_view_point(world_position)
        self._log("world/robot_view", self._rr.Transform3D(
            translation=[view_x, view_y, 0.0],
        ))
        triangle_world = robot_triangle_world(frame.pose)
        self._log(
            "world/robot",
            self._rr.LineStrips2D(
                [[world_to_view_point(point) for point in triangle_world]],
                colors=[ROBOT_RGB],
                radii=ROBOT_LINE_RADIUS_M,
            ),
        )

        if not self._trajectory_xy or world_position != self._trajectory_xy[-1]:
            self._trajectory_xy.append(world_position)
        if len(self._trajectory_xy) >= 2:
            self._log(
                "world/trajectory",
                self._rr.LineStrips2D(
                    [[world_to_view_point(point) for point in self._trajectory_xy]],
                    colors=[TRAJECTORY_RGB],
                    radii=0.025,
                ),
            )
        self._log_robot_pose_on_map(frame)

    def _log_robot_pose_on_map(self, frame: NavigationFrame) -> None:
        """把机器人朝向三角形换算到翻转后的地图图像坐标。"""
        triangle = tuple(
            pixel
            for point in robot_triangle_world(frame.pose)
            for pixel in [world_to_map_pixel(point, frame)]
            if pixel is not None
        )
        if len(triangle) != 4:
            self._log(
                "map/occupancy/robot", self._rr.Clear(recursive=True)
            )
        else:
            self._log(
                "map/occupancy/robot",
                self._rr.LineStrips2D(
                    [triangle],
                    colors=[ROBOT_RGB],
                    radii=1.8,
                    draw_order=30.0,
                ),
            )

        trajectory = tuple(
            pixel
            for point in self._trajectory_xy
            for pixel in [world_to_map_pixel(point, frame)]
            if pixel is not None
        )
        if len(trajectory) < 2:
            self._clear("map/occupancy/trajectory")
            return
        self._log(
            "map/occupancy/trajectory",
            self._rr.LineStrips2D(
                [trajectory],
                colors=[TRAJECTORY_RGB],
                radii=1.0,
                draw_order=20.0,
            ),
        )

    def _log_command(self, frame: NavigationFrame, result: NavigationResult) -> None:
        """在 world 和 map 中显示本周期平移目标与目标朝向。"""
        command = action_command(result.action, frame.pose)
        if command is None:
            self._command = None
            self._log("world/command", self._rr.Clear(recursive=True))
            self._log(
                "map/occupancy/command", self._rr.Clear(recursive=True)
            )
            return

        origin = (frame.pose.x_m, frame.pose.y_m)
        world_vector = command_world_vector(command, frame.pose)
        target = (origin[0] + world_vector[0], origin[1] + world_vector[1])
        heading = frame.pose.yaw_rad + command.yaw_rad
        self._command = (origin, target, heading)
        self._log(
            "world/command/translation",
            self._rr.Arrows2D(
                origins=[world_to_view_point(origin)],
                vectors=[world_to_view_vector(world_vector)],
                colors=[COMMAND_RGB],
                radii=0.04,
            ),
        )
        self._log(
            "world/command/heading",
            self._rr.Arrows2D(
                origins=[world_to_view_point(target)],
                vectors=[world_yaw_to_view_vector(heading, COMMAND_HEADING_LENGTH_M)],
                colors=[COMMAND_RGB],
                radii=0.025,
            ),
        )

        self._log_command_on_map(frame, *self._command)

    def _log_command_on_map(
        self, frame: NavigationFrame, origin: WorldPoint, target: WorldPoint, heading: float,
    ) -> None:
        origin_pixel = world_to_map_pixel(origin, frame)
        target_pixel = world_to_map_pixel(target, frame)
        if origin_pixel is None or target_pixel is None:
            self._log(
                "map/occupancy/command", self._rr.Clear(recursive=True)
            )
            return
        pixel_vector = (
            target_pixel[0] - origin_pixel[0],
            target_pixel[1] - origin_pixel[1],
        )
        self._log(
            "map/occupancy/command/translation",
            self._rr.Arrows2D(
                origins=[origin_pixel],
                vectors=[pixel_vector],
                colors=[COMMAND_RGB],
                radii=1.5,
                draw_order=32.0,
            ),
        )
        self._log(
            "map/occupancy/command/heading",
            self._rr.Arrows2D(
                origins=[target_pixel],
                vectors=[world_yaw_to_map_vector(heading, frame, COMMAND_HEADING_LENGTH_M)],
                colors=[COMMAND_RGB],
                radii=1.2,
                draw_order=32.0,
            ),
        )

    def _log_scan_plan(
        self, frame: NavigationFrame, result: NavigationResult
    ) -> None:
        """显示本轮全部机器人扫描朝向，并突出下一个待执行朝向。"""
        headings = result.state.scan_headings_world_rad
        if not headings:
            self._log("world/scan", self._rr.Clear(recursive=True))
            return

        origin = (frame.pose.x_m, frame.pose.y_m)
        view_origin = world_to_view_point(origin)
        strips = [
            [
                view_origin,
                world_to_view_point(
                    point_along_heading(
                        origin, heading, SCAN_HEADING_LENGTH_M
                    )
                ),
            ]
            for heading in headings
        ]
        self._log(
            "world/scan/planned",
            self._rr.LineStrips2D(
                strips,
                colors=[SCAN_HEADING_RGB] * len(strips),
                radii=0.012,
            ),
        )
        current_index = min(len(result.state.scan_views), len(headings) - 1)
        current_heading = headings[current_index]
        self._log(
            "world/scan/current",
            self._rr.Arrows2D(
                origins=[view_origin],
                vectors=[
                    world_yaw_to_view_vector(
                        current_heading, SCAN_HEADING_LENGTH_M
                    )
                ],
                colors=[CURRENT_SCAN_HEADING_RGB],
                radii=0.025,
            ),
        )

    def _log_current_frontiers(self, result: NavigationResult) -> None:
        """World 只画候选点；编号、暂存顺序和分数在独立面板中显示。"""
        self._log(
            "navigation/frontiers",
            self._rr.TextDocument(
                frontier_table_text(self._current_frontiers, self._selected_frontier_id, result),
                media_type="text/markdown",
            ),
        )
        if not self._current_frontiers:
            self._clear("world/current_frontiers")
            return

        positions = []
        colors = []
        labels = []
        for candidate in self._current_frontiers:
            candidate_id = str(candidate["candidate_id"])
            labels.append(candidate_id)
            positions.append(
                world_to_view_point(
                    (
                        float(candidate["world_x_m"]),
                        float(candidate["world_y_m"]),
                    )
                )
            )
            colors.append(
                SELECTED_FRONTIER_RGB
                if candidate_id == self._selected_frontier_id
                else MAP_FRONTIER_RGB
            )
        self._log(
            "world/current_frontiers",
            self._rr.Points2D(
                positions,
                colors=colors,
                radii=0.14,
                labels=labels,
                show_labels=False,
            ),
        )

    def _log_history(self, result: NavigationResult) -> None:
        """显示实际尝试过的停靠点；未选区域只在当前 Frontier 图层显示。"""
        node_positions = []
        candidate_positions = []
        candidate_colors = []
        link_segments = []
        link_colors = []
        for node in result.state.observation_history:
            node_view_position = world_to_view_point(node.position_world_xy)
            node_positions.append(node_view_position)
            color = DIRECTION_COLORS[node.state]
            candidate_view_position = world_to_view_point(node.destination_world_xy)
            candidate_positions.append(candidate_view_position)
            candidate_colors.append(color)
            segments = dashed_line_segments(node_view_position, candidate_view_position)
            link_segments.extend(segments)
            link_colors.extend([color] * len(segments))

        if node_positions:
            self._log(
                "world/history/nodes",
                self._rr.Points2D(
                    node_positions,
                    colors=[OBSERVATION_NODE_RGB] * len(node_positions),
                    radii=0.16,
                ),
            )
        else:
            self._clear("world/history/nodes")

        if candidate_positions:
            self._log(
                "world/history/candidates",
                self._rr.Points2D(
                    candidate_positions,
                    colors=candidate_colors,
                    radii=0.11,
                ),
            )
        else:
            self._clear("world/history/candidates")

        if not link_segments:
            self._clear("world/history/links")
            return
        self._log(
            "world/history/links",
            self._rr.LineStrips2D(
                link_segments,
                colors=link_colors,
                radii=0.012,
            ),
        )

    def _log_motion_status(
        self,
        frame: NavigationFrame,
        result: NavigationResult,
    ) -> None:
        """在侧栏更新实时位姿与最近决策，不在 World 图形上叠加文字。"""
        if self._object_progress is not None:
            self._log_object_progress()
            return
        text = motion_status_text(frame, result)
        self._log(
            "navigation/motion",
            self._rr.TextDocument(text),
        )
        self._log("navigation/live", self._rr.TextDocument(
            f"**{result.debug.stage}** | target: {self._target_text}\n\n"
            f"robot ({frame.pose.x_m:.2f}, {frame.pose.y_m:.2f}) m / "
            f"{math.degrees(frame.pose.yaw_rad):.0f} deg | {result.state.phase.value}",
            media_type="text/markdown",
        ))

    def _log_status(
        self,
        frame: NavigationFrame,
        result: NavigationResult,
    ) -> None:
        """记录状态面板；有 CJK 字体时渲染为图像，否则回退为 ASCII 文本。"""
        lines = status_lines(self._target_text, frame, result)
        # 始终保留可查询文本，离线分析 RRD 不必从中文状态图片做 OCR。
        self._log("navigation/status_text", self._rr.TextDocument("\n".join(lines)))
        if self._panel_font is None:
            self._log(
                "navigation/status",
                self._rr.TextDocument(
                    "\n".join(f"- {ascii_only(line)}" for line in lines),
                    media_type="text/markdown",
                ),
            )
            return
        image = render_status_image(self._panel_font, lines)
        self._log("navigation/status", self._rr.Image(image))

    def _clear(self, path: str) -> None:
        self._log(path, self._rr.Clear(recursive=False))


def _send_default_blueprint(
    rr: Any,
    *,
    recordings: Tuple[Any, ...],
    text_panels_as_images: bool,
    scene_search: bool,
) -> None:
    """固定调试布局，避免 Rerun 为每个实体自动创建散乱视图。"""
    import rerun.blueprint as rrb

    panel_view = (
        rrb.Spatial2DView if text_panels_as_images else rrb.TextDocumentView
    )
    world_views = rrb.Tabs(
        rrb.Spatial2DView(
            origin="/world/robot_view", name="World",
            contents=["/world/**", "- /world/observations/**", "- /world/history/**"],
            visual_bounds=rrb.VisualBounds2D(
                x_range=[-WORLD_FOLLOW_HALF_EXTENT_M, WORLD_FOLLOW_HALF_EXTENT_M],
                y_range=[-WORLD_FOLLOW_HALF_EXTENT_M, WORLD_FOLLOW_HALF_EXTENT_M],
            ),
        ),
        rrb.Spatial2DView(
            origin="/world", name="World history",
            contents=["/world/**", "- /world/jobs/**"],
        ),
        rrb.Spatial2DView(origin="/map/occupancy", name="Map details"),
        active_tab=0,
    )
    debug_views = rrb.Tabs(
        rrb.TextDocumentView(origin="/observations/index", name="Observations"),
        rrb.TextDocumentView(origin="/navigation/frontiers", name="Frontiers"),
        rrb.TextDocumentView(origin="/navigation/motion", name="Motion details"),
        rrb.TextDocumentView(origin="/chassis/status", name="Chassis"),
        panel_view(origin="/navigation/status", name="Status"),
        rrb.Spatial2DView(
            origin="/model/yoloe/latest_success",
            name="YOLOE mask",
        ),
        rrb.TextDocumentView(origin="/model/perception/summary", name="Perception"),
        *([panel_view(origin="/model/interaction", name="Scene confirmation")] if scene_search else []),
        rrb.Spatial2DView(origin="/camera/depth", name="Depth"),
        active_tab=0,
        name="Debug",
    )
    sidebar = rrb.Vertical(
        rrb.Tabs(
            rrb.Spatial2DView(origin="/observations/focus", name="YOLOE detections"),
            rrb.Spatial2DView(origin="/camera/rgb", name="Live camera"),
            active_tab=0,
        ),
        debug_views,
        row_shares=[3, 2],
        name="Details",
    )
    blueprint = rrb.Blueprint(
        rrb.Horizontal(
            rrb.Vertical(
                world_views,
                rrb.TextDocumentView(origin="/navigation/live", name="Live"),
                row_shares=[8, 1],
            ),
            sidebar,
            column_shares=[2, 1],
        ),
        rrb.SelectionPanel(state="expanded"),
        auto_views=False,
        auto_layout=False,
        collapse_panels=True,
    )
    for recording in recordings:
        rr.send_blueprint(blueprint, recording=recording)


def _rgb_to_numpy(rgb: RgbImage) -> np.ndarray:
    return np.asarray(rgb, dtype=np.uint8)


def _overlay_target_mask(image: np.ndarray, mask_array: np.ndarray) -> np.ndarray:
    """在副本上标出 YOLOE 掩码，保留原始 RGB。"""
    overlay = image.copy()
    foreground = overlay[mask_array].astype(np.float32)
    mask_color = np.asarray(YOLOE_MASK_RGB, dtype=np.float32)
    overlay[mask_array] = np.rint(
        foreground * (1.0 - YOLOE_MASK_ALPHA)
        + mask_color * YOLOE_MASK_ALPHA
    ).astype(np.uint8)
    return overlay


def _draw_bbox_outline(
    image: np.ndarray,
    bbox_norm: Tuple[float, float, float, float],
    color: Tuple[int, int, int],
) -> None:
    """在独立 YOLOE 结果图上直接画检测框，避免依赖视图叠加设置。"""
    height, width = image.shape[:2]
    x_min, y_min, x_max, y_max = bbox_norm
    left = max(0, min(width - 1, int(math.floor(x_min * width))))
    top = max(0, min(height - 1, int(math.floor(y_min * height))))
    right = max(0, min(width - 1, int(math.ceil(x_max * width)) - 1))
    bottom = max(0, min(height - 1, int(math.ceil(y_max * height)) - 1))
    if left > right or top > bottom:
        return

    thickness = max(2, min(5, round(min(height, width) / 160)))
    image[top : min(bottom + 1, top + thickness), left : right + 1] = color
    image[max(top, bottom - thickness + 1) : bottom + 1, left : right + 1] = color
    image[top : bottom + 1, left : min(right + 1, left + thickness)] = color
    image[top : bottom + 1, max(left, right - thickness + 1) : right + 1] = color


def _depth_to_numpy(depth: DepthImage) -> np.ndarray:
    return np.asarray(
        [[np.nan if value is None else value for value in row] for row in depth],
        dtype=np.float32,
    )


def _map_pixel_geometry(grid: ObstacleMap):
    """影响世界坐标到地图像素投影或裁剪的参数。"""
    height = len(grid.occupancy)
    width = len(grid.occupancy[0]) if height else 0
    return grid.origin, grid.resolution_m, height, width


def _occupancy_to_rgb_numpy(grid: ObstacleMap) -> np.ndarray:
    """净空带只标在自由格，未知格保持灰色，人工墙单独标出。"""
    # None 转为 NaN，与阈值比较均为 False，未知格保留底色。
    values = np.asarray(grid.occupancy, dtype=float)
    free = values <= OCCUPANCY_THRESHOLD
    image = np.full((*values.shape, 3), UNKNOWN_RGB, dtype=np.uint8)
    image[free] = FREE_RGB
    image[values > OCCUPANCY_THRESHOLD] = OCCUPIED_RGB
    if grid.clearance_mask:
        clearance = np.frombuffer(b"".join(grid.clearance_mask), dtype=np.bool_).reshape(values.shape)
        image[free & clearance] = CLEARANCE_RGB
    for row, col in grid.virtual_walls:
        image[row, col] = VIRTUAL_WALL_RGB
    return image


def _draw_frontier_markers(
    image: np.ndarray,
    grid: ObstacleMap,
    markers: Tuple[FrontierMarker, ...],
) -> None:
    """逐格绘制 Frontier，并把选中代表点画得更醒目。"""
    height, width = image.shape[:2]
    for world_xy, color, radius in markers:
        row, col = world_to_nearest_grid_cell(world_xy, grid)
        if not 0 <= row < height or not 0 <= col < width:
            continue
        row_min = max(0, row - radius)
        row_max = min(height, row + radius + 1)
        col_min = max(0, col - radius)
        col_max = min(width, col + radius + 1)
        image[row_min:row_max, col_min:col_max] = color


__all__ = ["RerunVisualizer"]
