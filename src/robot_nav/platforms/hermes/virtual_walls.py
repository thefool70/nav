"""保存本轮人工墙，叠加到激光快照并检查底盘剩余路径。"""

from __future__ import annotations

import math
from dataclasses import replace
from typing import Optional, Sequence, Set, Tuple

from robot_nav.interfaces.clearance import disk_spans
from robot_nav.interfaces.geometry import grid_intervals, world_point_to_robot, world_to_nearest_grid_cell
from robot_nav.interfaces.types import ObstacleMap, Pose2D


Cell = Tuple[int, int]
MIN_WALL_DISTANCE_M = 0.60
WALL_BEFORE_OBSTACLE_M = 0.15


class VirtualWalls:
    """组帧锁保护人工墙。索引相对首次格心，扩图时只平移行列号。"""

    def __init__(self) -> None:
        self._anchor: Optional[Pose2D] = None
        self._resolution_m = 0.0
        self._frame_id = ""
        self._walls: Set[Cell] = set()
        # 路径可能经过地图数组边界外，人工墙净空单独按世界格索引检查。
        self._wall_clearance: Set[Cell] = set()

    def apply(self, source: ObstacleMap) -> ObstacleMap:
        """只复制墙所在行，保留原激光快照和已经交付的决策帧。"""
        if not self._same_grid(source):
            self._anchor = source.origin
            self._resolution_m = source.resolution_m
            self._frame_id = source.frame_id
            self._walls.clear()
            self._wall_clearance.clear()

        if not self._walls:
            return source

        row0, col0 = self._world_to_key((source.origin.x_m, source.origin.y_m))
        height, width = len(source.occupancy), len(source.occupancy[0])
        walls = frozenset(
            (row - row0, col - col0) for row, col in self._walls
            if 0 <= row - row0 < height and 0 <= col - col0 < width
        )
        if not walls:
            return source
        rows = list(source.occupancy)
        changed = {}
        for row, col in walls:
            if row not in changed:
                changed[row] = list(rows[row])
            changed[row][col] = 1.0
        for row, values in changed.items():
            rows[row] = tuple(values)
        return replace(source, occupancy=tuple(rows), virtual_walls=walls)

    def add_permanent_wall(
        self,
        obstacle_map: ObstacleMap,
        wall_at: Pose2D,
        robot_pose: Pose2D,
        *,
        departure_map: ObstacleMap,
    ) -> Optional[int]:
        """按当前地图定位墙心并写墙，仅用出发快照判断两侧的激光占用。"""
        if not self._same_grid(obstacle_map) or not self._same_grid(departure_map):
            raise RuntimeError("出发后格网已改变，无法按原坐标写入人工墙")
        # 车头摆动不影响方向。停稳后按墙法向留出车身净空和栅格取整余量。
        forward_heading_rad = wall_at.yaw_rad
        forward = (math.cos(forward_heading_rad), math.sin(forward_heading_rad))
        separation = ((wall_at.x_m - robot_pose.x_m) * forward[0]
                      + (wall_at.y_m - robot_pose.y_m) * forward[1])
        clearance = max(MIN_WALL_DISTANCE_M, obstacle_map.clearance_m + 2 * obstacle_map.resolution_m)
        shift = max(-WALL_BEFORE_OBSTACLE_M, clearance - separation)
        center_world_xy = (wall_at.x_m + shift * forward[0], wall_at.y_m + shift * forward[1])
        center_cell = world_to_nearest_grid_cell(center_world_xy, obstacle_map)
        if not _cell_in_map(center_cell, obstacle_map):
            return None

        wall_cells = {center_cell}
        left_heading = forward_heading_rad + math.pi / 2.0
        # 扩图可能平移行列原点。把当前图的 (0, 0) 格心换算到出发快照，只计算一次偏移。
        origin_xy = (obstacle_map.origin.x_m, obstacle_map.origin.y_m)
        row_offset, col_offset = world_to_nearest_grid_cell(origin_xy, departure_map)
        # 靠近角落的斜墙可能长于地图的任意一条边。
        maximum_steps = math.ceil(2 * math.hypot(len(obstacle_map.occupancy), len(obstacle_map.occupancy[0])))
        # 半格采样避免斜墙留下缝隙。已有人工墙依然截断延伸，途中新增的激光散点不截断。
        step_m = obstacle_map.resolution_m * 0.5
        for sign in (-1.0, 1.0):
            previous_cell = center_cell
            for step in range(1, maximum_steps + 1):
                distance_m = sign * step * step_m
                world_xy = (
                    center_world_xy[0] + distance_m * math.cos(left_heading),
                    center_world_xy[1] + distance_m * math.sin(left_heading),
                )
                cell = world_to_nearest_grid_cell(world_xy, obstacle_map)
                if cell == previous_cell:
                    continue
                previous_cell = cell
                if not _cell_in_map(cell, obstacle_map) or cell in obstacle_map.virtual_walls:
                    break
                row, col = cell[0] + row_offset, cell[1] + col_offset
                if not _cell_in_map((row, col), departure_map):
                    break
                value = departure_map.occupancy[row][col]
                if value is None or value > 0.5:
                    break
                wall_cells.add(cell)

        row0, col0 = self._world_to_key(origin_xy)
        keys = {(row0 + row, col0 + col) for row, col in wall_cells}
        new_count = len(keys - self._walls)
        spans = disk_spans(obstacle_map.resolution_m, obstacle_map.clearance_m)
        inflated_keys = {
            (row + dr, col + dc)
            for row, col in keys for dr, half in spans for dc in range(-half, half + 1)
        }
        if self._world_to_key((robot_pose.x_m, robot_pose.y_m)) in inflated_keys:
            raise RuntimeError("人工墙膨胀覆盖机器人当前位置，拒绝写入地图")
        self._walls.update(keys)
        self._wall_clearance.update(inflated_keys)
        return new_count

    def first_artificial_wall_crossing(
        self,
        path_world_xy: Sequence[Tuple[float, float]],
    ) -> Optional[Tuple[float, float]]:
        """返回实际路径首次进入人工墙净空的位置；没有穿墙时返回 None。"""
        if not self._wall_clearance or len(path_world_xy) < 2:
            return None
        rows, cols = zip(*self._wall_clearance)
        x_limits, y_limits = (min(cols), max(cols) + 1), (min(rows), max(rows) + 1)
        previous = path_world_xy[0]
        start = self._grid_point(previous)
        if self._world_to_key(previous) in self._wall_clearance:
            return previous
        for current in path_world_xy[1:]:
            end = self._grid_point(current)
            for t, _, cells in grid_intervals(start, end, x_limits, y_limits):
                if any(cell in self._wall_clearance for cell in cells):
                    return (previous[0] + t * (current[0] - previous[0]),
                            previous[1] + t * (current[1] - previous[1]))
            if self._world_to_key(current) in self._wall_clearance:
                return current
            previous, start = current, end
        return None

    def _same_grid(self, grid: ObstacleMap) -> bool:
        """同一格网允许扩图时原点按整格平移。"""
        return (self._anchor is not None and self._frame_id == grid.frame_id
                and self._resolution_m == grid.resolution_m
                and self._anchor.yaw_rad == grid.origin.yaw_rad)

    def _grid_point(self, world_xy: Tuple[float, float]) -> Tuple[float, float]:
        """初始格网的连续 (x, y)，格心在半整数处。"""
        x, y = world_point_to_robot(world_xy, self._anchor)
        return x / self._resolution_m + 0.5, y / self._resolution_m + 0.5

    def _world_to_key(self, world_xy: Tuple[float, float]) -> Cell:
        x, y = self._grid_point(world_xy)
        return math.floor(y), math.floor(x)


def _cell_in_map(cell: Cell, obstacle_map: ObstacleMap) -> bool:
    height = len(obstacle_map.occupancy)
    width = len(obstacle_map.occupancy[0]) if height else 0
    return 0 <= cell[0] < height and 0 <= cell[1] < width
