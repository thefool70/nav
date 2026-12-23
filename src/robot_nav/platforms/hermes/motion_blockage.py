"""MoveTo 前方新增障碍、固定位置复核、平移进度与建墙方向。"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Optional, Tuple

from robot_nav.interfaces.geometry import (
    WorldPoint, robot_point_to_world, world_point_to_robot, world_to_nearest_grid_cell, wrap_angle,
)
from robot_nav.interfaces.types import ObstacleMap, Pose2D
from robot_nav.platforms.hermes.rest_client import HermesLaserScan


LOOKAHEAD_M = 0.5
MIN_BEAMS = 3
NEIGHBOR_M = 0.05
OBSTACLE_RADIUS_M = 0.10
ALIGN_START_RAD = math.radians(45.0)
ALIGN_DONE_RAD = math.radians(15.0)
ALIGN_PROGRESS_RAD = math.radians(5.0)
ANGLE_EPS_RAD = 1e-12


class ObstacleState(Enum):
    PRESENT = auto()
    CLEAR = auto()
    UNKNOWN = auto()


def new_front_obstacle(scan: HermesLaserScan, departure_map: ObstacleMap) -> Optional[WorldPoint]:
    """只看车前通道内、出发时已知自由的原始测距。取有相邻波束支持的最近命中。"""
    hits = {}
    for distance, angle in scan.points:
        forward, left = distance * math.cos(angle), distance * math.sin(angle)
        if 0 < forward <= LOOKAHEAD_M and abs(left) <= departure_map.clearance_m:
            xy = robot_point_to_world((forward, left), scan.pose)
            if _was_free(departure_map, xy):
                hits[wrap_angle(angle)] = xy
    return _supported_hit(hits, (scan.pose.x_m, scan.pose.y_m))


def obstacle_state(
    scan: HermesLaserScan, center: WorldPoint, departure_map: ObstacleMap,
) -> ObstacleState:
    """从每次扫描的位姿看同一世界位置。缺测、被遮挡或只擦过边缘都不能证明通道已清空。"""
    x, y = world_point_to_robot(center, scan.pose)
    hits, through = {}, set()
    occluded = False
    for distance, angle in scan.points:
        dx, dy = math.cos(angle), math.sin(angle)
        along = x * dx + y * dy
        across = x * dy - y * dx
        if along <= 0 or abs(across) > OBSTACLE_RADIUS_M:
            continue
        # 射线穿过复核圆的半弦长。只有实际测距超过远端交点，才看到了圆后方。
        half = math.sqrt(OBSTACLE_RADIUS_M ** 2 - across ** 2)
        if abs(distance - along) <= half:
            occluded = True
            xy = robot_point_to_world((distance * dx, distance * dy), scan.pose)
            if _was_free(departure_map, xy):
                hits[wrap_angle(angle)] = xy
        elif abs(across) <= OBSTACLE_RADIUS_M / 2:
            if distance > along + half:
                through.add(across)
            else:
                occluded = True

    if _supported_hit(hits, center) is not None:
        return ObstacleState.PRESENT
    # 穿透的射线要覆盖圆心两侧，并且至少一束经过中央，单侧可见不足以判空。
    if (
        not occluded and len(through) >= MIN_BEAMS
        and min(through) < 0 < max(through)
        and min(map(abs, through)) <= OBSTACLE_RADIUS_M / 4
    ):
        return ObstacleState.CLEAR
    return ObstacleState.UNKNOWN


def _supported_hit(hits: dict[float, WorldPoint], origin: WorldPoint) -> Optional[WorldPoint]:
    """每个测距角只算一次，邻域内包含命中点本身。"""
    for point in sorted(hits.values(), key=lambda p: math.dist(p, origin)):
        if sum(math.dist(other, point) <= NEIGHBOR_M for other in hits.values()) >= MIN_BEAMS:
            return point
    return None


def _was_free(departure_map: ObstacleMap, xy: WorldPoint) -> bool:
    row, col = world_to_nearest_grid_cell(xy, departure_map)
    grid = departure_map.occupancy
    return 0 <= row < len(grid) and 0 <= col < len(grid[row]) and grid[row][col] == 0.0


@dataclass
class TranslationMonitor:
    """选点图约束未知路径，首次出发图用于识别新障碍和延伸墙。每次平移独立记录位姿和规划。"""

    target_world_xy: WorldPoint
    known_space_map: Optional[ObstacleMap]
    departure_map: ObstacleMap
    original_path: Tuple[WorldPoint, ...] = ()
    # 未知路径超限时保留触发超限的路线入口，确认终止后才写墙。
    unknown_entry: Optional[Pose2D] = None
    _poses: deque[Tuple[float, WorldPoint]] = field(default_factory=deque, init=False)
    _initial_path_yaw: Optional[float] = field(default=None, init=False)
    _last_alignment_error: Optional[float] = field(default=None, init=False)

    def observe_path(self, path: Tuple[WorldPoint, ...]) -> None:
        """保留首条有长度的规划，仅用于确定受阻后的墙朝向。"""
        if not self.original_path and any(point != path[0] for point in path[1:]):
            self.original_path = path

    def observe_initial_turn(
        self, path: Tuple[WorldPoint, ...], start_yaw: float, yaw: float,
    ) -> Optional[float]:
        """起步时每向路径方向多对准 5° 才重计平移窗口。返回本次对准误差供日志记录。"""
        if self._initial_path_yaw is None:
            # 跳过紧贴车身的点。只锁定一次近端方向，避免重规划造成虚假的转向进展。
            start = path[0]
            near = next((p for p in path[1:] if math.dist(start, p) >= 0.30), path[-1])
            if math.dist(start, near) < 0.05:
                return None
            self._initial_path_yaw = math.atan2(near[1] - start[1], near[0] - start[0])
            initial_error = abs(wrap_angle(self._initial_path_yaw - start_yaw))
            if initial_error >= ALIGN_START_RAD - ANGLE_EPS_RAD:
                self._last_alignment_error = initial_error
        if self._last_alignment_error is None:
            return None
        error = abs(wrap_angle(self._initial_path_yaw - yaw))
        if self._last_alignment_error - error >= ALIGN_PROGRESS_RAD - ANGLE_EPS_RAD:
            self._poses.clear()
            self._last_alignment_error = error
        if error <= ALIGN_DONE_RAD + ANGLE_EPS_RAD:
            self._last_alignment_error = None  # 对准后保留锁定的方向，禁止重新进入。
        return error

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
        """以触发停车的世界坐标为建墙参考点，取离它最近的原路径段方向作墙法向。"""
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
