"""扫描、探索和目标搜索共用的扫描计划重置与覆盖摘要。"""

from dataclasses import replace
from typing import Any, Mapping

from robot_nav.interfaces.types import SearchPhase, SearchState


def reset_scan_after_move(state: SearchState) -> SearchState:
    """移动命令完成后，延迟到下一帧再按新的真实朝向建立扫描。"""
    return replace(
        state,
        phase=SearchPhase.SCANNING,
        scan_headings_world_rad=(),
        scan_views=(),
        scan_observation_points=(),
        scan_local_point_count=0,
        scan_skipped_point_count=0,
        backtrack_node_id=None,
        active_target_clue=None,
    )


def scan_coverage_details(state: SearchState) -> Mapping[str, Any]:
    """保留本轮规划时的覆盖数量，首次图像同周期完成时也可在日志中查看。"""
    return {
        "local_observation_point_count": state.scan_local_point_count,
        "blocked_frontier_region_count": len(state.blocked_frontier_regions),
        "observation_point_count": len(state.scan_observation_points),
        "skipped_observation_point_count": state.scan_skipped_point_count,
        "reused_observation_point_count": (
            state.scan_local_point_count - state.scan_skipped_point_count - len(state.scan_observation_points)
        ),
    }
