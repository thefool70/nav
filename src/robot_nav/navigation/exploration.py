"""探索决策。选择前沿、维护分支历史、回退到父节点并处理运动失败。

frontiers.py 计算单帧几何，本模块负责跨帧区域关联、屏蔽和暂存顺序。
"""

from __future__ import annotations

import math
from dataclasses import replace
from typing import Any, Mapping, Optional, Sequence, Set, Tuple

from robot_nav.interfaces.geometry import grid_cell_center_to_world, world_to_nearest_grid_cell, wrap_angle
from robot_nav.interfaces.types import (
    ActionExecutionResult,
    ActionKind,
    ActionOutcome,
    ActionPurpose,
    BlockedFrontierRegion,
    FrontierCandidate,
    FrontierRegion,
    NavigationAction,
    NavigationFrame,
    NavigationResult,
    NavigationStatus,
    ObservationNode,
    ObstacleMap,
    Pose2D,
    SearchDirectionState,
    SearchPhase,
    SearchState,
    result,
)
from robot_nav.navigation.frontiers import (
    PATH_DISTANCE_SCORE_WEIGHT,
    DecisionContext,
    FrontierExtraction,
    four_neighbors,
    frontier_rank_key,
)
from robot_nav.navigation.scan_state import reset_scan_after_move, scan_coverage_details
from robot_nav.recording.timing import measure_stage


BACKTRACK_ARRIVAL_M = 0.25


# 选点与分支推进


def select_exploration_target(
    cycle: DecisionContext, state: SearchState,
) -> NavigationResult:
    """优先选择新 Frontier；新候选耗尽时沿当前分支逐个返回父节点。"""
    state = mark_latest_committed_explored(state)
    state, frontiers = refresh_frontier_regions(cycle, state)
    with measure_stage(cycle.timings, "frontier.select_rank"):
        ranked_new, deferred = _rank_frontier_directions(frontiers.candidates)
    if not ranked_new:
        return begin_backtracking(cycle, state, deferred)
    with measure_stage(cycle.timings, "frontier.commit"):
        return commit_frontier_move(cycle.frame, state, ranked_new + deferred)


def commit_frontier_move(
    frame: NavigationFrame,
    state: SearchState,
    candidates: Tuple[FrontierCandidate, ...],
    *,
    parent_node_id: Optional[str] = None,
) -> NavigationResult:
    """记录并提交排在首位的 Frontier；返回父节点本身不消耗探索方向。"""
    selected = candidates[0]
    destination = selected.world_xy
    resuming = parent_node_id is not None
    # 只有实际出发探索时才创建历史；暂存序号指向创建时的父节点位置。
    node = ObservationNode(
        node_id=f"observation:{len(state.observation_history)}",
        position_world_xy=(frame.pose.x_m, frame.pose.y_m),
        candidate_id=selected.candidate_id,
        destination_world_xy=destination,
        heading_world_rad=wrap_angle(selected.heading_world_rad),
    )
    next_state = reset_scan_after_move(replace(
        state,
        observation_history=state.observation_history + (node,),
        branch_node_ids=state.branch_node_ids + (node.node_id,),
        frontier_regions=defer_unselected_frontiers(
            state.frontier_regions, () if resuming else candidates,
            selected.candidate_id, len(state.observation_history),
        ),
        active_frontier_id=selected.candidate_id,
    ))
    return result(
        NavigationStatus.OK, next_state,
        "backtrack.resume" if resuming else "explore.select",
        (
            "已回到父节点，按保存顺序恢复该节点仍有效的探索方向。"
            if resuming
            else "优先探索新 Frontier，其余新方向暂存；等待完整移动结束后再决策。"
        ),
        NavigationAction(
            ActionKind.MOVE_TO_POSE,
            destination=Pose2D(*destination, selected.heading_world_rad),
            purpose=ActionPurpose.RESUME if resuming else ActionPurpose.EXPLORE,
            candidate_id=selected.candidate_id,
            node_id=node.node_id,
        ),
        {
            **scan_coverage_details(state),
            **_frontier_details(candidates),
            "frontier_selection_source": "deferred" if resuming else "new",
            "candidate_id": selected.candidate_id,
            "node_id": node.node_id,
            "parent_node_id": parent_node_id,
            "candidate_count": len(candidates),
            "candidate_score": selected.score,
            "frontier_path_distance_weight": PATH_DISTANCE_SCORE_WEIGHT,
            "destination_world_xy": destination,
        },
    )


def continue_backtracking(
    cycle: DecisionContext, state: SearchState,
) -> NavigationResult:
    """返回命令已同步结束，检查实际到达位置，再刷新父节点的剩余候选。"""
    frame = cycle.frame
    node = next(node for node in state.observation_history
                if node.node_id == state.backtrack_node_id)
    distance = distance_to_node(frame.pose, node)
    if distance > BACKTRACK_ARRIVAL_M:
        return recover_backtrack_issue(
            state,
            f"返回动作已结束，距父节点 {distance:.3f} m，超过 {BACKTRACK_ARRIVAL_M:.2f} m 到达容差。",
            issue_kind="not_arrived", actual_pose=frame.pose,
        )
    state, frontiers = refresh_frontier_regions(cycle, state)
    return begin_backtracking(cycle, state, frontiers.candidates)


def begin_backtracking(
    cycle: DecisionContext,
    state: SearchState,
    candidates: Tuple[FrontierCandidate, ...],
) -> NavigationResult:
    """只返回栈顶节点；到达且没有剩余方向才出栈，继续返回上一层。"""
    frame = cycle.frame
    working_state = replace(reset_scan_after_move(state), active_frontier_id=None)
    nodes = {node.node_id: (index, node) for index, node in enumerate(working_state.observation_history)}
    while working_state.branch_node_ids:
        node_index, node = nodes[working_state.branch_node_ids[-1]]
        next_state = replace(
            working_state, phase=SearchPhase.BACKTRACKING, backtrack_node_id=node.node_id,
        )
        distance = distance_to_node(frame.pose, node)
        if distance > BACKTRACK_ARRIVAL_M:
            return result(
                NavigationStatus.OK,
                next_state,
                "backtrack.return",
                "返回当前分支的上一节点；到达后检查方向，没有剩余方向再退一层。",
                NavigationAction(
                    ActionKind.MOVE_TO_POSE,
                    destination=Pose2D(*node.position_world_xy, math.atan2(
                        node.position_world_xy[1] - frame.pose.y_m,
                        node.position_world_xy[0] - frame.pose.x_m)),
                    purpose=ActionPurpose.BACKTRACK,
                ),
                {
                    "node_id": node.node_id,
                    "parent_node_id": node.node_id,
                    "destination_world_xy": node.position_world_xy,
                    "branch_depth": len(next_state.branch_node_ids),
                    "pending_direction_count": sum(
                        candidate.deferred_order is not None
                        and candidate.deferred_order[0] == node_index
                        for candidate in candidates
                    ),
                    "frontier_selection_source": "deferred",
                    **_frontier_details(candidates),
                    "distance_to_parent_m": distance,
                },
            )
        resumed = resume_pending_direction(frame, next_state, node_index, candidates)
        if resumed is not None:
            return resumed
        # 只有实际到达且方向已耗尽的节点才能退栈；历史记录仍保留用于屏蔽和复盘。
        working_state = replace(
            working_state, branch_node_ids=working_state.branch_node_ids[:-1],
        )
        if any(candidate.deferred_order is None for candidate in candidates):
            with measure_stage(cycle.timings, "frontier.select_rank"):
                new, deferred = _rank_frontier_directions(candidates)
            with measure_stage(cycle.timings, "frontier.commit"):
                return commit_frontier_move(frame, working_state, new + deferred)

    return wait_for_semantics_or_finish(working_state)


def resume_pending_direction(
    frame: NavigationFrame,
    state: SearchState,
    node_index: int,
    candidates: Tuple[FrontierCandidate, ...],
) -> Optional[NavigationResult]:
    """恢复已到达节点的首个有效暂存方向；没有剩余方向时返回 None。"""
    selected = min(
        (candidate for candidate in candidates
         if candidate.deferred_order is not None
         and candidate.deferred_order[0] == node_index),
        key=lambda candidate: (candidate.deferred_order[1], candidate.candidate_id),
        default=None,
    )
    if selected is None:
        return None
    ordered = (selected,) + tuple(
        candidate for candidate in candidates if candidate.candidate_id != selected.candidate_id
    )
    return commit_frontier_move(
        frame, state, ordered, parent_node_id=state.backtrack_node_id,
    )


# 执行反馈与恢复


def recover_backtrack_issue(
    state: SearchState,
    reason: str,
    *,
    issue_kind: str,
    actual_pose: Optional[Pose2D] = None,
    rejected_path_world_xy: Tuple[Tuple[float, float], ...] = (),
) -> NavigationResult:
    """返回动作已结束但未完成：跳过失败节点，释放其暂存方向，从实际位置重新检查。"""
    node_index = next(index for index, node in enumerate(state.observation_history)
                      if node.node_id == state.backtrack_node_id)
    node = state.observation_history[node_index]
    released_ids = tuple(
        region.region_id for region in state.frontier_regions
        if region.deferred_order is not None and region.deferred_order[0] == node_index
    )
    next_state = reset_scan_after_move(replace(
        state,
        branch_node_ids=state.branch_node_ids[:-1],
        active_frontier_id=None,
        frontier_regions=tuple(
            replace(region, deferred_order=None) if region.region_id in released_ids else region
            for region in state.frontier_regions
        ),
    ))
    details = {
        "parent_node_id": node.node_id,
        "skipped_backtrack_node_id": node.node_id,
        "issue_kind": issue_kind,
        "reason": str(reason),
        "released_frontier_ids": released_ids,
        "parent_world_xy": node.position_world_xy,
        "rejected_path_world_xy": rejected_path_world_xy,
    }
    if actual_pose is not None:
        details.update(
            actual_world_xy=(actual_pose.x_m, actual_pose.y_m),
            distance_to_parent_m=distance_to_node(actual_pose, node),
            arrival_tolerance_m=BACKTRACK_ARRIVAL_M,
        )
    return result(
        NavigationStatus.OK, next_state, "motion.backtrack_recovered",
        "本次返回未完成，跳过该返回节点；保留其有效 Frontier，从实际位置重新检查并继续探索。",
        details=details,
    )


def recover_frontier_motion(
    state: SearchState, action: NavigationAction, execution: ActionExecutionResult,
) -> Optional[NavigationResult]:
    """一次解释探索失败：停滞保留实际位置；普通失败排除目标；路径问题屏蔽整片边界。"""
    stalled = execution.outcome is ActionOutcome.STALLED
    if stalled and state.phase is not SearchPhase.SCANNING:
        return None
    candidate_id, reason = action.candidate_id, execution.reason
    block_region = bool(execution.rejected_path_world_xy) or execution.outcome is ActionOutcome.PATH_BLOCKED
    blocked_regions = state.blocked_frontier_regions
    if block_region and not stalled:
        region = next((item for item in state.frontier_regions if item.region_id == candidate_id), None)
        if region is None:
            # 缺少完整边界时不能降为点屏蔽；交回运行层传播原始执行异常。
            return None
        blocked_regions += (BlockedFrontierRegion(region.region_id, region.boundary_world_xy),)

    node = next((item for item in reversed(state.observation_history)
                 if item.candidate_id == candidate_id and item.state is SearchDirectionState.COMMITTED
                 and (stalled or action.node_id is None or item.node_id == action.node_id)), None)
    if node is None and not stalled:
        return None
    if node is not None:
        updated = replace(node, execution_reason=str(reason), state=(
            SearchDirectionState.STALLED if stalled else SearchDirectionState.INVALIDATED))
        state = replace(state, active_frontier_id=None,
                        observation_history=replace_history_node(state.observation_history, updated))
    if stalled:
        return result(
            NavigationStatus.OK, state, "motion.stalled_continue",
            "移动连续静止达到门槛，按当前位置结束本次移动并继续扫描。",
            details={"direction_id": candidate_id, "reason": str(reason)},
        )

    state = reset_scan_after_move(replace(
        state, blocked_frontier_regions=blocked_regions,
        frontier_regions=(tuple(region for region in state.frontier_regions if region.region_id != candidate_id)
                          if block_region else state.frontier_regions),
    ))
    return result(
        NavigationStatus.OK, state, "motion.frontier_rejected",
        ("移动被取消，已屏蔽整个 Frontier 区域，本次运行中不再重试该区域。" if block_region
         else "本次探索动作执行失败，先检查当前位置，再重新选择区域。"),
        details={
            "direction_id": candidate_id, "reason": str(reason),
            "rejection_scope": "region" if block_region else "point",
            "blocked_frontier_region_count": len(blocked_regions),
            "rejected_path_world_xy": execution.rejected_path_world_xy,
        },
    )


def wait_for_semantics_or_finish(state: SearchState) -> NavigationResult:
    """没有可走方向时先排空已提交的检测；待处理不等于目标不存在。"""
    pending = state.pending_semantic_jobs
    return result(
        NavigationStatus.OK if pending else NavigationStatus.NO_SOLUTION,
        replace(state, phase=SearchPhase.WAITING_FOR_SEMANTICS if pending else SearchPhase.FAILED),
        "perception.wait" if pending else "explore.exhausted",
        (
            f"没有剩余有效探索方向，保持当前位置等待 {pending} 项视觉工作。"
            if pending else "当前分支已退完，视觉队列已处理完，没有剩余有效探索方向。"
        ),
        details={
            "blocked_frontier_region_count": len(state.blocked_frontier_regions),
            "pending_semantic_jobs": pending,
        },
    )


# 探索历史与区域关联


def mark_latest_committed_explored(state: SearchState) -> SearchState:
    """扫描结束后确认最近一次探索移动完成，不代表整个 Frontier 已探索。"""
    history = state.observation_history
    for node in reversed(history):
        if node.state is SearchDirectionState.COMMITTED:
            updated_node = replace(node, state=SearchDirectionState.EXPLORED)
            return replace(
                state,
                observation_history=replace_history_node(history, updated_node),
            )
    return state


def replace_history_node(
    history: Tuple[ObservationNode, ...],
    replacement: ObservationNode,
) -> Tuple[ObservationNode, ...]:
    """按 node_id 替换一个不可变历史节点。"""
    return tuple(
        replacement if node.node_id == replacement.node_id else node
        for node in history
    )


def distance_to_node(pose: Pose2D, node: ObservationNode) -> float:
    """机器人与父节点位置的二维距离，单位为米。"""
    return math.hypot(pose.x_m - node.position_world_xy[0], pose.y_m - node.position_world_xy[1])


def refresh_frontier_regions(
    cycle: DecisionContext, state: SearchState,
) -> Tuple[SearchState, FrontierExtraction]:
    """保留完整扫描边界，只对移动候选应用区域屏蔽与稳定 ID 关联。"""
    with measure_stage(cycle.timings, "frontier.extract"):
        extraction = cycle.frontiers(tried_candidate_points(state.observation_history))
    with measure_stage(cycle.timings, "frontier.match_regions"):
        candidates, regions, next_id, blocked_regions = match_frontier_regions(
            cycle.frame.obstacle_map, extraction.candidates, state,
        )
    active_id = state.active_frontier_id
    if not any(region.region_id == active_id for region in regions):
        active_id = None
    return replace(
        state, frontier_regions=regions, next_frontier_region_id=next_id,
        active_frontier_id=active_id,
        blocked_frontier_regions=blocked_regions,
        frontier_hole_filter_applied=extraction.hole_filter_applied,
        ignored_frontier_hole_count=extraction.ignored_hole_count,
        ignored_frontier_hole_area_m2=extraction.ignored_hole_area_m2,
        ignored_frontier_cell_count=extraction.ignored_frontier_cell_count,
    ), replace(extraction, candidates=candidates)


def _frontier_details(candidates: Tuple[FrontierCandidate, ...]) -> Mapping[str, Any]:
    """探索和回退都记录选点前的完整候选及新旧方向数量。"""
    new_count = sum(candidate.deferred_order is None for candidate in candidates)
    return {
        "new_frontier_count": new_count,
        "deferred_frontier_count": len(candidates) - new_count,
        "frontier_candidates": tuple(_candidate_details(candidate) for candidate in candidates),
    }


def _candidate_details(candidate: FrontierCandidate) -> Mapping[str, Any]:
    """拆开候选分数，供命令发送前的可选终端诊断使用。"""
    distance_penalty = PATH_DISTANCE_SCORE_WEIGHT * candidate.path_distance_m
    return {
        "candidate_id": candidate.candidate_id,
        "row": candidate.row,
        "col": candidate.col,
        "world_x_m": candidate.world_xy[0],
        "world_y_m": candidate.world_xy[1],
        "heading_world_rad": candidate.heading_world_rad,
        "frontier_cells": candidate.frontier_cells,
        "frontier_cell_count": len(candidate.frontier_cells),
        "frontier_span_m": candidate.frontier_span_m,
        "path_distance_m": candidate.path_distance_m,
        "distance_penalty": distance_penalty,
        "deferred_order": candidate.deferred_order,
        "score": candidate.score,
    }


def tried_candidate_points(history: Tuple[ObservationNode, ...]) -> Tuple[Tuple[float, float], ...]:
    """屏蔽已完成或执行异常的目标位置，避免原地重复下发同一个探索任务。"""
    return tuple(
        node.destination_world_xy for node in history
        if node.state is not SearchDirectionState.COMMITTED
    )


def filter_blocked_frontier_regions(
    obstacle_map: ObstacleMap,
    candidates: Tuple[FrontierCandidate, ...],
    blocked_regions: Tuple[BlockedFrontierRegion, ...],
) -> Tuple[Tuple[FrontierCandidate, ...], Tuple[BlockedFrontierRegion, ...]]:
    """整片过滤被未知路径拒绝的边界，本次运行中持续保留屏蔽。

    按世界边界匹配，不依赖代表点或 region ID。记住匹配过的完整边界，使分裂、
    合并、一格移动及短暂消失不会遗忘屏蔽；已知障碍之间不做邻域匹配。
    """
    candidate_cells = tuple(set(candidate.frontier_cells) for candidate in candidates)
    excluded_indices = set()
    retained = []
    for blocked in blocked_regions:
        _, neighborhood = _boundary_cells_and_neighborhood(
            obstacle_map, blocked.boundary_world_xy,
        )
        boundary = set(blocked.boundary_world_xy)
        for index, cells in enumerate(candidate_cells):
            if cells & neighborhood:
                excluded_indices.add(index)
                boundary.update(
                    grid_cell_center_to_world(row, col, obstacle_map)
                    for row, col in cells
                )
        retained.append(replace(blocked, boundary_world_xy=tuple(sorted(boundary))))
    return (
        tuple(candidate for index, candidate in enumerate(candidates)
              if index not in excluded_indices),
        tuple(retained),
    )


def match_frontier_regions(
    obstacle_map: ObstacleMap,
    candidates: Tuple[FrontierCandidate, ...],
    state: SearchState,
) -> Tuple[Tuple[FrontierCandidate, ...], Tuple[FrontierRegion, ...], int, Tuple[BlockedFrontierRegion, ...]]:
    """过滤受阻边界，再按世界边界重叠关联区域。

    允许边界在自由格内移动一个栅格，但不跨越已知障碍。分裂时最大重叠部分继承 ID，
    其他子区域继承暂存顺序。合并时保留重叠旧方向中最先应恢复的顺序。
    """
    candidates, blocked_regions = filter_blocked_frontier_regions(
        obstacle_map, candidates, state.blocked_frontier_regions,
    )
    previous = state.frontier_regions
    next_region_id = state.next_frontier_region_id
    old_boundaries = [
        _boundary_cells_and_neighborhood(obstacle_map, region.boundary_world_xy)
        for region in previous
    ]
    # 每个新区域保留自己的重叠父区域；ID 配对与暂存继承共用这份关系。
    overlaps = []
    for candidate in candidates:
        cells = set(candidate.frontier_cells)
        parents = []
        for old_index, (old_cells, neighborhood) in enumerate(old_boundaries):
            overlap = len(cells & neighborhood)
            if overlap:
                parents.append((-len(cells & old_cells), -overlap, old_index))
        overlaps.append(parents)
    # 先按精确重叠、再按邻域重叠配对；旧 ID 只能被一个新区域继承。
    matches = sorted((exact, overlap, new_index, old_index)
                     for new_index, parents in enumerate(overlaps)
                     for exact, overlap, old_index in parents)
    assignments = {}
    used_old = set()
    for _, _, new_index, old_index in matches:
        if new_index not in assignments and old_index not in used_old:
            assignments[new_index] = previous[old_index].region_id
            used_old.add(old_index)

    updated = []
    regions = []
    for index, candidate in enumerate(candidates):
        region_id = assignments.get(index)
        if region_id is None:
            region_id = f"region:{next_region_id}"
            next_region_id += 1
        # 暂存顺序独立于 ID 配对继承，分裂后未继承旧 ID 的部分也保留历史次序。
        deferred_order = _inherited_deferred_order(overlaps[index], previous)
        updated.append(replace(
            candidate, candidate_id=region_id, deferred_order=deferred_order,
        ))
        regions.append(FrontierRegion(
            region_id=region_id,
            boundary_world_xy=tuple(
                grid_cell_center_to_world(row, col, obstacle_map)
                for row, col in candidate.frontier_cells
            ),
            deferred_order=deferred_order,
        ))
    return tuple(updated), tuple(regions), next_region_id, blocked_regions


def defer_unselected_frontiers(
    regions: Tuple[FrontierRegion, ...],
    ranked_candidates: Tuple[FrontierCandidate, ...],
    selected_id: str,
    observation_index: int,
) -> Tuple[FrontierRegion, ...]:
    """选定一次移动后，按几何排名暂存其他新方向，旧方向保持原顺序。"""
    orders = {
        candidate.candidate_id: (observation_index, rank)
        for rank, candidate in enumerate(ranked_candidates)
        if candidate.deferred_order is None and candidate.candidate_id != selected_id
    }
    return tuple(
        replace(
            region,
            deferred_order=(
                None if region.region_id == selected_id
                else orders.get(region.region_id, region.deferred_order)
            ),
        )
        for region in regions
    )


def _rank_frontier_directions(
    candidates: Tuple[FrontierCandidate, ...],
) -> Tuple[Tuple[FrontierCandidate, ...], Tuple[FrontierCandidate, ...]]:
    """新方向按几何分排序，暂存方向先恢复最近节点，再按该节点的原排名。"""
    new, deferred = [], []
    for candidate in candidates:
        if candidate.deferred_order is None:
            new.append(candidate)
        else:
            deferred.append(candidate)
    # 区域关联更新了 ID，同分候选在此按区域 ID 重新确定顺序。
    new.sort(key=frontier_rank_key)
    deferred.sort(key=lambda item: (
        -item.deferred_order[0], item.deferred_order[1], item.candidate_id,
    ))
    return tuple(new), tuple(deferred)


def _boundary_cells_and_neighborhood(
    obstacle_map: ObstacleMap,
    boundary_world_xy: Tuple[Tuple[float, float], ...],
) -> Tuple[Set[Tuple[int, int]], Set[Tuple[int, int]]]:
    """把世界边界投到当前地图，并沿自由格扩展一格，供关联与屏蔽共用。"""
    cells = {world_to_nearest_grid_cell(point, obstacle_map) for point in boundary_world_xy}
    neighborhood = set()
    for row, col in cells:
        if not _is_free_grid_cell(obstacle_map, row, col):
            continue
        neighborhood.add((row, col))
        for neighbor in four_neighbors(row, col):
            if _is_free_grid_cell(obstacle_map, *neighbor):
                neighborhood.add(neighbor)
    return cells, neighborhood


def _inherited_deferred_order(
    parents: Sequence[Tuple[int, int, int]],
    previous: Tuple[FrontierRegion, ...],
) -> Optional[Tuple[int, int]]:
    """从本区域的（负实际重叠数，负邻域重叠数，旧序号）继承暂存顺序。"""
    exact_parents = [item for item in parents if item[0] < 0]
    if exact_parents:
        parents = exact_parents
    elif parents:
        best_overlap = min(item[1] for item in parents)
        parents = [item for item in parents if item[1] == best_overlap]
    orders = [
        previous[old_index].deferred_order
        for _, _, old_index in parents
        if previous[old_index].deferred_order is not None
    ]
    return min(orders, key=lambda order: (-order[0], order[1])) if orders else None


def _is_free_grid_cell(grid: ObstacleMap, row: int, col: int) -> bool:
    if not (0 <= row < len(grid.occupancy) and 0 <= col < len(grid.occupancy[row])):
        return False
    value = grid.exploration_value(row, col)
    return value is not None and value <= 0.5
