"""生成导航状态文本和面板，不调用 Rerun，不修改导航状态。"""

from __future__ import annotations

import math
import os
from typing import Any, List, Mapping, Optional, Tuple

import numpy as np

from robot_nav.interfaces.geometry import action_command, robot_point_to_world
from robot_nav.interfaces.types import (
    NavigationFrame,
    NavigationResult,
    SearchDirectionState,
)

BBOX_RGB = (0, 255, 80)
STATUS_IMAGE_WIDTH = 560
STATUS_FONT_SIZE = 16
STATUS_LINE_SPACING_PX = 6
STATUS_PADDING_PX = 12
STATUS_BG_RGB = (24, 24, 24)
STATUS_TEXT_RGB = (235, 235, 235)
STATUS_FONT_CANDIDATES = (
    "/mnt/c/Windows/Fonts/msyh.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
    "/usr/share/fonts/truetype/arphic/uming.ttc",
    "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf",
)


def motion_status_text(
    frame: NavigationFrame,
    result: NavigationResult,
) -> str:
    """构造侧栏实时摘要；位姿随运动帧更新，阶段来自最近一次决策。"""
    lines = [
        f"decision: {result.debug.stage} | next: {result.state.phase.value}",
        (
            f"pose x={frame.pose.x_m:.2f} y={frame.pose.y_m:.2f} "
            f"yaw={math.degrees(frame.pose.yaw_rad):.1f}deg"
        ),
    ]
    headings = result.state.scan_headings_world_rad
    lines.append(f"Hot62 R3 pending={result.state.pending_semantic_jobs}")
    if result.state.active_target_clue is not None:
        lines.append(f"target clue: {result.state.active_target_clue.clue_id}")
    approach = result.state.object_approach
    if approach.target is not None:
        lines.append(
            f"object source={approach.target.source} target={approach.target.target_world_xy} "
            f"moves={len(approach.tried_positions)} depth points={approach.target.sample_count}"
        )
    planning = result.debug.details
    if "standoff_clearance_m" in planning:
        lines.append(
            f"standoff clearance={planning['standoff_clearance_m']:.2f}m "
            f"candidates={planning['standoff_candidate_count']}"
        )
        if "standoff_distance_m" in planning:
            lines.append(f"planned distance to target={planning['standoff_distance_m']:.2f}m")
    if headings and "scan_mode" in result.debug.details:
        scan_index = min(len(result.state.scan_views), len(headings) - 1)
        lines.append(
            f"scan {scan_index + 1}/{len(headings)} "
            f"yaw={math.degrees(headings[scan_index]):.1f}deg"
        )
        lines.append(_scan_basis_text(result.debug.details["scan_mode"]))
    command = action_command(result.action, frame.pose)
    if command is not None:
        lines.append(
            f"command move={math.hypot(command.forward_m, command.left_m):.2f}m "
            f"turn={math.degrees(command.yaw_rad):.1f}deg"
        )
    selected_id = result.debug.details.get("candidate_id")
    parent_id = result.debug.details.get("parent_node_id") or result.state.backtrack_node_id
    if parent_id is not None:
        lines.append(f"parent: {parent_id}")
    if "branch_depth" in result.debug.details:
        lines.append(
            f"return depth: {result.debug.details['branch_depth']} | "
            f"pending at parent: {result.debug.details['pending_direction_count']}"
        )
    if selected_id is not None:
        lines.append(
            f"frontier: {selected_id} ({result.debug.details.get('frontier_selection_source')})"
        )
    return "\n".join(lines)


def frontier_table_text(
    candidates: Tuple[Mapping[str, Any], ...],
    selected_id: Optional[str],
    result: NavigationResult,
) -> str:
    """表格行与 Points2D 实例顺序一致；编号链接到对应点，暂存状态取当前状态。"""
    blocked_ids = ", ".join(
        region.region_id for region in result.state.blocked_frontier_regions
    )
    blocked_text = (
        f"Blocked regions (no retry during this run): {blocked_ids}."
        if blocked_ids else "Blocked regions: none."
    )
    if not candidates:
        return f"No current frontier candidates.\n\n{blocked_text}"
    orders = {region.region_id: region.deferred_order for region in result.state.frontier_regions}
    lines = [
        "Click an ID to select its World point. Yellow = selected; green = candidate.",
        "",
        "| Frontier | State | Saved order | Path (m) | Score |",
        "| --- | --- | --- | ---: | ---: |",
    ]
    for index, candidate in enumerate(candidates):
        candidate_id = str(candidate["candidate_id"])
        order = orders.get(candidate_id, candidate.get("deferred_order"))
        state = "selected" if candidate_id == selected_id else "deferred" if order is not None else "new"
        order_text = "-" if order is None else f"{order[0]}:{order[1]}"
        label = f"[{candidate_id}](recording://world/current_frontiers[#{index}])"
        lines.append(
            f"| {label} | {state} | {order_text} | "
            f"{float(candidate['path_distance_m']):.2f} | {float(candidate['score']):.2f} |"
        )
    lines.extend([
        "",
        blocked_text,
        "",
        "New directions rank by score. When they run out, return through the branch "
        "one node at a time until a reached node has a remaining direction to explore.",
        "Positions and distances are from the latest frontier update.",
    ])
    return "\n".join(lines)


def load_panel_font() -> Optional[object]:
    """加载面板 CJK 字体；Pillow 缺失或所有候选加载失败时返回 None。"""
    try:
        from PIL import ImageFont
    except ImportError:
        return None
    for path in STATUS_FONT_CANDIDATES:
        if not os.path.exists(path):
            continue
        try:
            return ImageFont.truetype(path, size=STATUS_FONT_SIZE)
        except OSError:
            continue
    return None


def render_status_image(font: object, lines: List[str]) -> np.ndarray:
    """把状态行渲染为深色背景 RGB 图像，供 rr.Image 记录。"""
    from PIL import Image, ImageDraw

    max_pixels = STATUS_IMAGE_WIDTH - 2 * STATUS_PADDING_PX
    wrapped: List[str] = []
    for line in lines:
        wrapped.extend(_wrap_text(font, line, max_pixels))

    line_height = STATUS_FONT_SIZE + STATUS_LINE_SPACING_PX
    height = 2 * STATUS_PADDING_PX + len(wrapped) * line_height
    image = Image.new("RGB", (STATUS_IMAGE_WIDTH, height), STATUS_BG_RGB)
    draw = ImageDraw.Draw(image)
    y = STATUS_PADDING_PX
    for line in wrapped:
        draw.text((STATUS_PADDING_PX, y), line, font=font, fill=STATUS_TEXT_RGB)
        y += line_height
    return np.asarray(image)


def ascii_only(text: str) -> str:
    """把非 ASCII 字符替换为 '?'，供无字体时生成纯 ASCII 回退文本。"""
    return "".join(char if ord(char) < 128 else "?" for char in text)


def status_lines(
    target_text: str,
    frame: NavigationFrame,
    result: NavigationResult,
) -> List[str]:
    """构造按决策顺序组织的状态面板，避免直接打印难读的 details 字典。"""
    lines = [
        f"target: {target_text}",
        (
            f"decision: status={result.status.value}, "
            f"phase={result.state.phase.value}, stage={result.debug.stage}"
        ),
        f"message: {result.debug.message}",
        (
            "pose: "
            f"x={frame.pose.x_m:.2f} m, y={frame.pose.y_m:.2f} m, "
            f"yaw={math.degrees(frame.pose.yaw_rad):.1f} deg"
        ),
    ]
    command = action_command(result.action, frame.pose)
    if command is not None:
        target_world = robot_point_to_world((command.forward_m, command.left_m), frame.pose)
        lines.append(
            "command: "
            f"move={math.hypot(command.forward_m, command.left_m):.2f} m, "
            f"forward={command.forward_m:.2f} m, left={command.left_m:.2f} m, "
            f"turn={math.degrees(command.yaw_rad):.1f} deg, "
            f"target=({target_world[0]:.2f}, {target_world[1]:.2f})"
        )

    lines.extend(_scan_status_lines(result))
    lines.extend(_frontier_status_lines(result.debug.details))
    lines.extend(_history_status_lines(result))
    lines.append("gray=unknown, white=free, black=obstacle")
    if frame.obstacle_map.clearance_m or frame.obstacle_map.virtual_walls:
        lines.append("tan=clearance band, magenta=virtual wall")
    lines.extend(
        (
            "map legend: robot=blue, frontier=green, selected=yellow, "
            "command=orange, adapter target=red, adapter path=purple",
            "history links: committed=blue, explored=gray, "
            "invalidated=red, stalled=orange",
        )
    )
    return lines


def _scan_status_lines(result):
    """汇总视频检测、线索、扫描计划和覆盖情况。"""
    lines = []
    details = result.debug.details
    if "vision_video_frames" in details:
        lines.append(
            f"Hot62 R3 frames={details['vision_video_frames']}, "
            f"snapshots={details['semantic_snapshot_count']}, "
            f"waiting clues={details['semantic_clues_waiting']}"
        )
        if details["clue_admission_paused"]:
            lines.append("New clues paused. Video detection continues.")
    if "scan_heading_count" in details:
        target_heading_deg = math.degrees(
            float(details.get("target_heading_world_rad", 0.0))
        )
        lines.append(
            "scan plan: "
            f"mode={details.get('scan_mode')}, "
            f"view={int(details.get('scan_index', 0)) + 1}/"
            f"{details.get('scan_heading_count')}, "
            f"target yaw={target_heading_deg:.1f} deg"
        )
        lines.append(_scan_basis_text(details.get("scan_mode", "unknown")))
    if "frontier_scan_cell_count" in details:
        lines.append(
            "frontier map: "
            f"move_candidates={details['frontier_move_candidate_count']}, "
            f"scan_boundary_cells={details['frontier_scan_cell_count']}"
        )
    if "local_observation_point_count" in details:
        lines.append(
            "frontier coverage: "
            f"local_frontier_points={details.get('local_observation_point_count', 0)}, "
            f"need_check={details.get('observation_point_count', 0)}, "
            f"reused={details.get('reused_observation_point_count', 0)}, "
            f"skipped_small={details.get('skipped_observation_point_count', 0)}"
        )

    return lines


def _frontier_status_lines(details):
    """展示选点分数与本次决策关联的节点信息。"""
    lines = []
    candidates = details.get("frontier_candidates", ())
    if "frontier_selection_source" in details:
        lines.append(
            f"frontier choice: source={details['frontier_selection_source']}, "
            f"new={details['new_frontier_count']}, "
            f"deferred={details['deferred_frontier_count']}"
        )
    selected_id = details.get("candidate_id")
    if selected_id is not None:
        selected = next(
            (
                candidate
                for candidate in candidates
                if candidate["candidate_id"] == selected_id
            ),
            None,
        )
        if selected is not None:
            lines.append(
                "selected frontier: "
                f"{selected_id}, rank=1/{details.get('candidate_count')}, "
                f"path={float(selected['path_distance_m']):.2f} m, "
                f"span={float(selected['frontier_span_m']):.2f} m, "
                f"deferred order={selected.get('deferred_order')}, "
                f"score={float(selected['score']):.2f}"
            )

    context = [
        f"{key}={details[key]}"
        for key in ("node_id", "parent_node_id", "direction_id", "reason")
        if details.get(key) is not None
    ]
    if context:
        lines.append("context: " + ", ".join(context))

    return lines


def _history_status_lines(result):
    """统计探索历史并显示最近的执行异常。"""
    lines = []
    details = result.debug.details
    direction_counts = {state.value: 0 for state in SearchDirectionState}
    for node in result.state.observation_history:
        direction_counts[node.state.value] += 1
    lines.append(
        "history: "
        f"nodes={len(result.state.observation_history)}, "
        f"committed={direction_counts['committed']}, "
        f"explored={direction_counts['explored']}, "
        f"invalidated={direction_counts['invalidated']}, "
        f"stalled={direction_counts['stalled']}"
    )
    lines.append(
        f"regions={len(result.state.frontier_regions)}, "
        f"blocked={len(result.state.blocked_frontier_regions)}, "
        f"deferred={sum(region.deferred_order is not None for region in result.state.frontier_regions)}, "
        f"active={result.state.active_frontier_id}, "
        f"checked_views={len(result.state.observed_views)}, "
        f"planned_frontier_points={len(result.state.scan_observation_points)}"
    )
    if result.state.observed_views:
        view = result.state.observed_views[-1]
        lines.append(
            f"last checked view: visible_points={len(view.visible_world_xy)}, "
            f"depth_coverage={view.depth_coverage_available}"
        )
    latest_issue = next(
        (
            node
            for node in reversed(result.state.observation_history)
            if node.execution_reason
        ),
        None,
    )
    if latest_issue is not None:
        lines.append(
            f"last exploration issue: {latest_issue.node_id}, {latest_issue.state.value}, "
            f"{latest_issue.execution_reason}"
        )
    if "destination_world_xy" in details:
        lines.append(f"exploration destination={details['destination_world_xy']}")
    return lines


def _scan_basis_text(mode: str) -> str:
    """说明本次观察用于 Frontier 补查还是当前画面目标检查。"""
    basis = {
        "frontier": "unchecked local Frontier directions",
        "current_view": "target check at current pose (no extra turn)",
    }
    return f"scan basis: {basis.get(mode, mode)}"


def _wrap_text(font: object, text: str, max_pixels: float) -> List[str]:
    """按像素宽度把文本折成多行，不打断单个字符。"""
    lines: List[str] = []
    current = ""
    for char in text:
        if font.getlength(current + char) <= max_pixels:
            current += char
        else:
            lines.append(current)
            current = char
    if current:
        lines.append(current)
    return lines
