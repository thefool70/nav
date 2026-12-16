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
        if (self._anchor is None or self._frame_id != source.frame_id
                or self._resolution_m != source.resolution_m
                or self._anchor.yaw_rad != source.origin.yaw_rad):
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
    ) -> int:
        """沿路径切线向后退 0.15 m，垂直于该段路径建墙。返回新增的原始占用格数。"""
        if (self._frame_id != obstacle_map.frame_id or self._resolution_m != obstacle_map.resolution_m
                or self._anchor.yaw_rad != obstacle_map.origin.yaw_rad):
            raise RuntimeError("停稳后格网已改变，无法按原坐标写入人工墙")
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
            raise ValueError("人工墙中心落在当前地图外")

        wall_cells = {center_cell}
        left_heading = forward_heading_rad + math.pi / 2.0
        maximum_steps = 2 * max(
            len(obstacle_map.occupancy),
            len(obstacle_map.occupancy[0]),
        )
        # 半格采样避免斜墙在栅格上留下可通行缝隙；遇到已有墙或未知边界即闭合。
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
                if not _cell_in_map(cell, obstacle_map):
                    break
                value = obstacle_map.occupancy[cell[0]][cell[1]]
                if value is None or value > 0.5:
                    break
                wall_cells.add(cell)

        row0, col0 = self._world_to_key((obstacle_map.origin.x_m, obstacle_map.origin.y_m))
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
