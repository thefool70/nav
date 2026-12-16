"""单次 MoveTo 的净位移窗口、车头前方的新增激光障碍和建墙方向。"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Optional, Tuple

from robot_nav.interfaces.geometry import WorldPoint, world_point_to_robot, world_to_nearest_grid_cell
from robot_nav.interfaces.types import ObstacleMap, Pose2D
from robot_nav.platforms.hermes.laser_map import LaserSnapshot, RECENT_HIT_WINDOW_S


LOOKAHEAD_M = 0.5


@dataclass
class TranslationMonitor:
    """仅由本次平移动作的轮询线程使用，动作结束即丢弃。

    选点地图约束未知路径长度。下发快照记录此刻已经可见的障碍，两者时刻可以不同。
    """

    target_world_xy: WorldPoint
    known_space_map: Optional[ObstacleMap]
    initial_map: ObstacleMap
    dispatched_s: float
    original_path: Tuple[WorldPoint, ...] = ()
    # 未知路径超限时保留触发超限的路线入口，确认终止后才写墙。
    unknown_entry: Optional[Pose2D] = None
    _poses: deque[Tuple[float, WorldPoint]] = field(default_factory=deque, init=False)

    def observe_path(self, path: Tuple[WorldPoint, ...]) -> None:
        """保留首条有长度的规划，仅用于确定受阻后的墙朝向。"""
        if not self.original_path and any(point != path[0] for point in path[1:]):
            self.original_path = path

    def displacement(self, pose: Pose2D, now_s: float, window_s: float) -> Tuple[float, float]:
        """取窗口起点或此前最近的位姿，与当前位姿比较。转向不计入净平移。"""
        xy = (pose.x_m, pose.y_m)
        self._poses.append((now_s, xy))
        while len(self._poses) > 1 and self._poses[1][0] <= now_s - window_s:
            self._poses.popleft()
        start_s, start_xy = self._poses[0]
        return now_s - start_s, math.dist(start_xy, xy)

    def new_obstacle(self, pose: Pose2D, laser: LaserSnapshot, now_s: float) -> Optional[WorldPoint]:
        """按本次轮询的实时位姿筛选近期命中，返回车头前最近的新增障碍格心。"""
        baseline = self.initial_map
        current = laser.obstacle_map
        if (baseline.frame_id != current.frame_id or baseline.resolution_m != current.resolution_m
                or baseline.origin.yaw_rad != current.origin.yaw_rad):
            return None

        # 所有命中都转到当前车体系。车头转动时，检测区域随之转动。
        cutoff = max(self.dispatched_s, now_s - RECENT_HIT_WINDOW_S)
        grid = baseline.occupancy
        nearest = None
        nearest_m = math.inf
        for xy, hit_s in laser.recent_hits:
            if hit_s < cutoff:
                continue
            forward_m, left_m = world_point_to_robot(xy, pose)
            if not (0 < forward_m <= LOOKAHEAD_M and abs(left_m) <= baseline.clearance_m):
                continue
            row, col = world_to_nearest_grid_cell(xy, baseline)
            if not (0 <= row < len(grid) and 0 <= col < len(grid[0]) and grid[row][col] == 0.0):
                continue
            distance_m = math.hypot(forward_m, left_m)
            if distance_m < nearest_m:
                nearest, nearest_m = xy, distance_m
        return nearest

    def wall_at_obstacle(self, xy: WorldPoint, stopped_pose: Pose2D) -> Optional[Pose2D]:
        """以命中格心为建墙参考点，取离它最近的原路径段方向作墙法向。"""
        nearest_m = math.inf
        wall_at = None
        for start, end in zip(self.original_path, self.original_path[1:]):
            dx, dy = end[0] - start[0], end[1] - start[1]
            squared_length = dx * dx + dy * dy
            if squared_length == 0.0:
                continue
            t = ((xy[0] - start[0]) * dx + (xy[1] - start[1]) * dy) / squared_length
            t = min(1.0, max(0.0, t))
            distance_m = math.dist(xy, (start[0] + t * dx, start[1] + t * dy))
            if distance_m < nearest_m:
                nearest_m = distance_m
                # 车头可能已转向来路。法向取朝障碍的一侧，避免留净空时把墙推到车后。
                if dx * (xy[0] - stopped_pose.x_m) + dy * (xy[1] - stopped_pose.y_m) < 0:
                    dx, dy = -dx, -dy
                wall_at = Pose2D(xy[0], xy[1], math.atan2(dy, dx))
        return wall_at
