"""前沿几何。由单帧地图计算可达区、完整观察边界和可供移动的候选点。

扫描只需要边界，探索才排除已尝试的位置并选代表点。区域关联和回退在 exploration.py。
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import AbstractSet, Dict, Mapping, Optional, Sequence, Set, Tuple

from robot_nav.interfaces.geometry import (
    Cell,
    WorldPoint,
    grid_cell_center_to_world,
    world_to_nearest_grid_cell,
)
from robot_nav.interfaces.types import FrontierCandidate, Grid, NavigationFrame, ObstacleMap, Pose2D
from robot_nav.recording.timing import TimingSpans, measure_stage


PATH_DISTANCE_SCORE_WEIGHT = 0.05
FRONTIER_CLEARANCE_SEARCH_M = 0.75
FRONTIER_FRAGMENT_GAP_M = 0.30
MAX_UNKNOWN_HOLE_AREA_M2 = 0.05
MIN_FRONTIER_SPAN_M = 0.50
MIN_FRONTIER_GOAL_DISTANCE_M = 0.35


@dataclass(frozen=True)
class FrontierExtraction:
    """去除小孔洞后的完整边界、移动候选及过滤统计；不修改输入地图。"""

    # 小前沿也可顺路扫描。分组按完整边界确定，不受局部视野或移动候选筛选影响。
    boundary_cells: Tuple[Cell, ...] = ()
    small_group_by_cell: Mapping[Cell, int] = field(default_factory=dict)
    candidates: Tuple[FrontierCandidate, ...] = ()
    hole_filter_applied: bool = False
    ignored_hole_count: int = 0
    ignored_hole_area_m2: float = 0.0
    ignored_frontier_cell_count: int = 0


@dataclass(frozen=True)
class DecisionContext:
    """一次决策使用的只读帧、计时和按需计算的前沿。取新帧就新建，不跨周期保存。"""

    frame: NavigationFrame
    timings: TimingSpans
    _extractions: Dict[Tuple[WorldPoint, ...], FrontierExtraction] = field(default_factory=dict, init=False, repr=False)

    def frontiers(self, excluded_points: Tuple[WorldPoint, ...]) -> FrontierExtraction:
        """同一帧可能先扫描再选点。提交上一段移动后，排除点可能改变。"""
        if excluded_points in self._extractions:
            with measure_stage(self.timings, "frontier.cache_hit"):
                return self._extractions[excluded_points]
        extraction = extract_frontiers(self.frame, excluded_points, self.timings)
        self._extractions[excluded_points] = extraction
        return extraction


def extract_frontiers(
    frame: NavigationFrame, excluded_points: Tuple[WorldPoint, ...], timings: TimingSpans,
) -> FrontierExtraction:
    """生成完整边界与移动候选，关联区域后再区分新方向和暂存方向。"""
    obstacle_map, pose = frame.obstacle_map, frame.pose
    resolution = obstacle_map.resolution_m
    reachable_distance = reachable_free_distances(obstacle_map, pose, timings=timings)
    if not reachable_distance:
        return FrontierExtraction()
    reachable_cells = reachable_distance.keys()
    with measure_stage(timings, "frontier.boundary_and_holes"):
        frontier_cells = _find_frontier_cells(obstacle_map.occupancy, reachable_cells)
        original_frontier_count = len(frontier_cells)
        frontier_cells, ignored_unknown, hole_sizes, filter_applied = _filter_frontier_holes(
            obstacle_map, frontier_cells,
        )

    with measure_stage(timings, "frontier.cluster"):
        candidate_groups = _merge_frontier_fragments(
            frontier_cells, obstacle_map.occupancy, resolution, ignored_unknown, reachable_cells,
        )

    with measure_stage(timings, "frontier.representatives_and_rank"):
        candidates, small_groups = _classify_frontier_groups(
            frame, candidate_groups, reachable_distance, excluded_points,
        )

    return FrontierExtraction(
        boundary_cells=tuple(sorted(frontier_cells)),
        small_group_by_cell=small_groups,
        candidates=candidates, hole_filter_applied=filter_applied,
        ignored_hole_count=len(hole_sizes),
        ignored_hole_area_m2=sum(hole_sizes) * resolution * resolution,
        ignored_frontier_cell_count=original_frontier_count - len(frontier_cells),
    )


def reachable_free_distances(
    obstacle_map: ObstacleMap, pose: Pose2D, *, timings: Optional[TimingSpans] = None,
) -> Dict[Cell, int]:
    """前沿和停靠共用满足车身净空的自由区，返回四邻接 BFS 的最短步数。"""
    with measure_stage(timings, "frontier.prepare"):
        free_cells = _free_cells(obstacle_map)
        if not free_cells:
            return {}

    with measure_stage(timings, "frontier.reachable_distances"):
        requested = world_to_nearest_grid_cell((pose.x_m, pose.y_m), obstacle_map)
        seed = _nearest_free_cell(requested, free_cells)
        distances = {seed: 0}
        queue = deque([seed])
        while queue:
            row, col = queue.popleft()
            for neighbor in four_neighbors(row, col):
                if neighbor in free_cells and neighbor not in distances:
                    distances[neighbor] = distances[(row, col)] + 1
                    queue.append(neighbor)
    return distances


def frontier_rank_key(candidate: FrontierCandidate) -> Tuple[float, float, str]:
    """几何分高的优先，同分先走短路径，最后按当前候选 ID 确定顺序。"""
    return -candidate.score, candidate.path_distance_m, candidate.candidate_id


def _filter_frontier_holes(obstacle_map: ObstacleMap, frontier_cells: Set[Cell]):
    """只过滤激光射线间的小孔洞，按膨胀前的原始占用判断连通性。"""
    if not obstacle_map.from_laser_scan:
        return frontier_cells, set(), (), False
    grid = obstacle_map.occupancy
    height, width = len(grid), len(grid[0])
    seeds = {
        (r, c) for row, col in frontier_cells
        for r, c in _eight_neighbors(row, col)
        if 0 <= r < height and 0 <= c < width and grid[r][c] is None
    }
    ignored_unknown, hole_sizes = _small_unknown_holes(
        grid, seeds, obstacle_map.resolution_m,
    )
    if ignored_unknown:
        # 忽略孔洞只会删去原边界中的格子，无需重查整个可达区。
        frontier_cells = _find_frontier_cells(grid, frontier_cells, ignored_unknown)
    return frontier_cells, ignored_unknown, hole_sizes, True


def _classify_frontier_groups(
    frame: NavigationFrame,
    candidate_groups: Tuple[Set[Cell], ...],
    reachable_distance: Mapping[Cell, int],
    excluded_points: Tuple[WorldPoint, ...],
) -> Tuple[Tuple[FrontierCandidate, ...], Dict[Cell, int]]:
    """标出仅供扫描的小前沿。其余边界按净空选代表点，再用跨度和路径距离评分。"""
    obstacle_map, pose = frame.obstacle_map, frame.pose
    resolution = obstacle_map.resolution_m
    clearance_search_steps = max(1, math.ceil(FRONTIER_CLEARANCE_SEARCH_M / resolution))
    excluded_radius = max(0.4, 2.0 * resolution)
    candidates = []
    small_groups = {}
    for group_id, cells in enumerate(candidate_groups):
        frontier_span = _frontier_span_m(cells, resolution)
        if frontier_span < MIN_FRONTIER_SPAN_M:
            small_groups.update(dict.fromkeys(cells, group_id))
            continue
        eligible_cells = {
            cell for cell in cells
            if reachable_distance[cell] * resolution >= MIN_FRONTIER_GOAL_DISTANCE_M
            and not _is_excluded(
                grid_cell_center_to_world(*cell, obstacle_map),
                excluded_points,
                excluded_radius,
            )
        }
        if not eligible_cells:
            continue
        # 每片边界只选一个移动代表点，完整边界仍保留给覆盖判断与跨帧关联。
        row, col = _safest_frontier_cell(
            eligible_cells,
            obstacle_map,
            reachable_distance,
            clearance_search_steps,
        )
        path_distance = reachable_distance[(row, col)] * resolution
        world_xy = grid_cell_center_to_world(row, col, obstacle_map)
        # 此 ID 只标识本帧格子；match_frontier_regions 再分配跨帧区域 ID。
        candidate_id = f"frontier:{row}:{col}"
        heading = math.atan2(world_xy[1] - pose.y_m, world_xy[0] - pose.x_m)
        score = frontier_span - PATH_DISTANCE_SCORE_WEIGHT * path_distance
        candidates.append(
            FrontierCandidate(
                candidate_id=candidate_id,
                row=row,
                col=col,
                world_xy=world_xy,
                heading_world_rad=heading,
                frontier_cells=tuple(sorted(cells)),
                frontier_span_m=frontier_span,
                path_distance_m=path_distance,
                score=score,
            )
        )

    return tuple(sorted(candidates, key=frontier_rank_key)), small_groups


def _small_unknown_holes(
    grid: Grid, seeds: Set[Cell], resolution_m: float,
) -> Tuple[Set[Cell], Tuple[int, ...]]:
    """只从候选邻接未知格开始八邻接搜索；超面积或连到图边即保留，不遍历整片外部未知区。"""
    height, width = len(grid), len(grid[0])
    cell_area = resolution_m * resolution_m
    ignored, preserved = set(), set()
    sizes = []
    for seed in sorted(seeds):
        if seed in ignored or seed in preserved:
            continue
        component = {seed}
        queue = deque([seed])
        small_closed = cell_area <= MAX_UNKNOWN_HOLE_AREA_M2
        while queue and small_closed:
            row, col = queue.popleft()
            if row in (0, height - 1) or col in (0, width - 1):
                small_closed = False
                break
            for neighbor in _eight_neighbors(row, col):
                # 当前格不在图边，八邻格均在图内。
                if grid[neighbor[0]][neighbor[1]] is not None or neighbor in component:
                    continue
                if neighbor in preserved:
                    small_closed = False
                    break
                component.add(neighbor)
                if len(component) * cell_area > MAX_UNKNOWN_HOLE_AREA_M2:
                    small_closed = False
                    break
                queue.append(neighbor)
        if small_closed:
            ignored.update(component)
            sizes.append(len(component))
        else:
            preserved.update(component)
    return ignored, tuple(sizes)


def _merge_frontier_fragments(
    cells: Set[Cell], grid: Grid, resolution: float,
    ignored_unknown: Set[Cell], reachable: AbstractSet[Cell],
) -> Tuple[Set[Cell], ...]:
    """复用本帧可达格，合并未知侧朝向相近且自由区短路径不超过 0.30 m 的断段。"""
    components = _connected_components(cells)
    owners = {cell: index for index, part in enumerate(components) for cell in part}
    normals = tuple(_unknown_side_normal(part, grid, ignored_unknown) for part in components)
    steps = int(FRONTIER_FRAGMENT_GAP_M / resolution)
    links = set()
    for index, part in enumerate(components):
        visited = set(part)
        queue = deque((cell, 0) for cell in sorted(part))
        while queue:
            cell, distance = queue.popleft()
            other = owners.get(cell, index)
            if other > index:
                first, second = normals[index], normals[other]
                if first[0] * second[0] + first[1] * second[1] >= math.cos(math.pi / 4):
                    links.add((index, other))
            if distance >= steps:
                continue
            for neighbor in four_neighbors(*cell):
                if neighbor in reachable and neighbor not in visited:
                    visited.add(neighbor)
                    queue.append((neighbor, distance + 1))

    groups = {index: set(part) for index, part in enumerate(components)}
    parents = list(range(len(components)))
    for first, second in sorted(links):
        while parents[first] != first:
            first = parents[first]
        while parents[second] != second:
            second = parents[second]
        if first == second:
            continue
        groups[first].update(groups[second])
        del groups[second]
        parents[second] = first
    return tuple(groups[index] for index in sorted(groups))


def _unknown_side_normal(
    component: Set[Cell], grid: Grid, ignored_unknown: Set[Cell],
) -> Tuple[float, float]:
    """用邻接未知格方向的均值区分边界朝向；方向不明确时不跨断口合并。"""
    dr_sum = dc_sum = 0
    for row, col in component:
        for near_row, near_col in _eight_neighbors(row, col):
            if (
                0 <= near_row < len(grid) and 0 <= near_col < len(grid[0])
                and grid[near_row][near_col] is None
                and (near_row, near_col) not in ignored_unknown
            ):
                dr_sum += near_row - row
                dc_sum += near_col - col
    magnitude = math.hypot(dr_sum, dc_sum)
    return (dr_sum / magnitude, dc_sum / magnitude) if magnitude else (0.0, 0.0)


def _frontier_span_m(component: Set[Cell], resolution_m: float) -> float:
    """返回 Frontier 聚类所占完整栅格包围框的对角跨度。"""
    rows = [cell[0] for cell in component]
    cols = [cell[1] for cell in component]
    return math.hypot(
        max(rows) - min(rows) + 1,
        max(cols) - min(cols) + 1,
    ) * resolution_m


def _free_cells(grid: ObstacleMap) -> Set[Cell]:
    """筛选已知且能容纳车身的自由格。"""
    blocked = grid.clearance_mask
    return {
        (row, col)
        for row, values in enumerate(grid.occupancy)
        if values.count(None) != len(values)
        for col, value in enumerate(values)
        if value is not None and value <= 0.5
        and (not blocked or not blocked[row][col])
    }


def _nearest_free_cell(requested: Cell, free_cells: Set[Cell]) -> Cell:
    """返回 requested 本身或欧氏格距最近的自由格。"""
    if requested in free_cells:
        return requested
    return min(
        free_cells,
        key=lambda cell: (
            (cell[0] - requested[0]) ** 2 + (cell[1] - requested[1]) ** 2,
            cell,
        ),
    )


def _find_frontier_cells(
    grid: Grid, reachable: AbstractSet[Cell], ignored_unknown: Optional[Set[Cell]] = None,
) -> Set[Cell]:
    """返回八邻域接触未知格的可达自由格。"""
    height, width = len(grid), len(grid[0])
    ignored = ignored_unknown if ignored_unknown is not None else set()
    result = set()
    for row, col in reachable:
        if any(
            grid[near_row][near_col] is None
            and (near_row, near_col) not in ignored
            for near_row, near_col in _eight_neighbors(row, col)
            if 0 <= near_row < height and 0 <= near_col < width
        ):
            result.add((row, col))
    return result


def _connected_components(cells: Set[Cell]) -> Tuple[Set[Cell], ...]:
    """按八邻接提取完整的 Frontier 连通段。"""
    remaining = set(cells)
    components = []
    while remaining:
        seed = min(remaining)
        component = {seed}
        remaining.remove(seed)
        queue = deque([seed])
        while queue:
            row, col = queue.popleft()
            for neighbor in _eight_neighbors(row, col):
                if neighbor in remaining:
                    remaining.remove(neighbor)
                    component.add(neighbor)
                    queue.append(neighbor)
        components.append(component)
    return tuple(components)


def _safest_frontier_cell(
    component: Set[Cell],
    grid: ObstacleMap,
    reachable_distance: Mapping[Cell, int],
    clearance_search_steps: int,
) -> Cell:
    """优先选择远离占据格、其次靠近聚类质心的 Frontier 格。"""
    center_row = sum(cell[0] for cell in component) / len(component)
    center_col = sum(cell[1] for cell in component) / len(component)
    return min(
        component,
        key=lambda cell: (
            -_occupied_clearance_score(
                cell,
                grid,
                clearance_search_steps,
            ),
            (cell[0] - center_row) ** 2 + (cell[1] - center_col) ** 2,
            reachable_distance[cell],
            cell,
        ),
    )


def _occupied_clearance_score(
    cell: Cell,
    grid: ObstacleMap,
    search_steps: int,
) -> int:
    """返回到最近占据格的平方格距，搜索范围外统一视为更安全。"""
    row, col = cell
    height, width = len(grid.occupancy), len(grid.occupancy[0])
    maximum_distance_squared = search_steps * search_steps
    nearest_distance_squared = (search_steps + 1) ** 2
    for near_row in range(
        max(0, row - search_steps),
        min(height, row + search_steps + 1),
    ):
        for near_col in range(
            max(0, col - search_steps),
            min(width, col + search_steps + 1),
        ):
            value = grid.exploration_value(near_row, near_col)
            if value is None or value <= 0.5:
                continue
            distance_squared = (near_row - row) ** 2 + (near_col - col) ** 2
            if distance_squared > maximum_distance_squared:
                continue
            nearest_distance_squared = min(nearest_distance_squared, distance_squared)
    return nearest_distance_squared


def _is_excluded(
    world_xy: Tuple[float, float],
    excluded_points: Sequence[Tuple[float, float]],
    radius_m: float,
) -> bool:
    return any(
        math.hypot(world_xy[0] - point[0], world_xy[1] - point[1]) <= radius_m
        for point in excluded_points
    )


def four_neighbors(row: int, col: int) -> Tuple[Cell, ...]:
    return ((row - 1, col), (row + 1, col), (row, col - 1), (row, col + 1))


def _eight_neighbors(row: int, col: int) -> Tuple[Cell, ...]:
    return tuple(
        (row + row_offset, col + col_offset)
        for row_offset in (-1, 0, 1)
        for col_offset in (-1, 0, 1)
        if row_offset != 0 or col_offset != 0
    )
