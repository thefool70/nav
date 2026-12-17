"""单次 MoveTo 的净位移窗口、停车后车头前方的激光命中和建墙方向。"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Optional, Tuple

from robot_nav.interfaces.geometry import WorldPoint, world_point_to_robot
from robot_nav.interfaces.types import ObstacleMap, Pose2D
from robot_nav.platforms.hermes.laser_map import LaserSnapshot


LOOKAHEAD_M = 0.5
OBSTACLE_RADIUS_M = 0.10


def front_obstacle_cells(pose: Pose2D, laser: LaserSnapshot) -> set[WorldPoint]:
    """按停稳位姿筛选本帧车头前方的命中，历史占用不能证明障碍仍在。"""
    hits = set()
    for xy in laser.hit_centers:
        forward_m, left_m = world_point_to_robot(xy, pose)
        if 0 < forward_m <= LOOKAHEAD_M and abs(left_m) <= laser.obstacle_map.clearance_m:
            hits.add(xy)
    return hits


def persistent_obstacle_centers(centers: set[WorldPoint], hits: set[WorldPoint]) -> set[WorldPoint]:
    """只保留本帧附近仍有命中的首帧格心。固定圆心，避免跟随移动物体累积时间。"""
    # 允许分辨率从单精度转换带来的边界误差。
    return {
        center for center in centers
        if any(math.dist(center, hit) <= OBSTACLE_RADIUS_M + 1e-8 for hit in hits)
    }


@dataclass
class TranslationMonitor:
    """选点图约束未知路径，首次出发图决定墙的延伸范围。每次平移独立记录位姿和规划。"""

    target_world_xy: WorldPoint
    known_space_map: Optional[ObstacleMap]
    departure_map: ObstacleMap
    original_path: Tuple[WorldPoint, ...] = ()
    # 未知路径超限时保留触发超限的路线入口，确认终止后才写墙。
    unknown_entry: Optional[Pose2D] = None
    _poses: deque[Tuple[float, WorldPoint]] = field(default_factory=deque, init=False)

    def observe_path(self, path: Tuple[WorldPoint, ...]) -> None:
        """保留首条有长度的规划，仅用于确定受阻后的墙朝向。"""
        if not self.original_path and any(point != path[0] for point in path[1:]):
            self.original_path = path

    def displacement(
        self, pose: Pose2D, now_s: float, window_s: float, *, working: bool,
    ) -> Tuple[float, float]:
        """比较连续执行窗口首尾的位姿。暂停清空窗口，恢复后重新计时。"""
        if not working:
            self._poses.clear()
            return 0.0, 0.0
        xy = (pose.x_m, pose.y_m)
        self._poses.append((now_s, xy))
        while len(self._poses) > 1 and self._poses[1][0] <= now_s - window_s:
            self._poses.popleft()
        start_s, start_xy = self._poses[0]
        return now_s - start_s, math.dist(start_xy, xy)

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
