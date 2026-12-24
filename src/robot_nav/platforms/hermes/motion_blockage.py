"""MoveTo 原规划路径上的新增障碍、停车复核与平移进度。"""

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


LOOKAHEAD_M = 0.8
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


@dataclass(frozen=True)
class PathObstacle:
    """停车复核保留命中位置、方向和当时检查的路径范围，避免制动位移改变判断。"""

    center: WorldPoint
    heading_rad: float
    ahead_m: float
    offset_m: float
    window: _PathWindow

    def was_measured_free(self) -> bool:
        """真实回波在补全格上也要停车，只有出发时实测空闲的参考点才允许建墙。"""
        departure = self.window.departure_map
        return departure.measured_free(*world_to_nearest_grid_cell(self.center, departure))

    def wall_at(self, stopped_pose: Pose2D) -> Pose2D:
        """沿命中段定向。法向朝向障碍一侧，避免留净空时把墙推到车后。"""
        x, y = self.center
        heading = self.heading_rad
        forward = (x - stopped_pose.x_m) * math.cos(heading) + (y - stopped_pose.y_m) * math.sin(heading)
        if forward < 0:
            heading = wrap_angle(heading + math.pi)
        return Pose2D(x, y, heading)


@dataclass(frozen=True)
class _Segment:
    """首条规划中的非零路段。起止里程从本次规划起点累计，单位为米。"""

    start: WorldPoint
    ux: float
    uy: float
    begin_m: float
    end_m: float


@dataclass(frozen=True)
class _PathWindow:
    """固定在原规划上的一段通道。首次检测和停车复核共用同一范围与出发图。"""

    segments: Tuple[_Segment, ...]
    begin_m: float
    end_m: float
    departure_map: ObstacleMap

    def is_new_hit(self, xy: WorldPoint) -> bool:
        row, col = world_to_nearest_grid_cell(xy, self.departure_map)
        grid = self.departure_map.occupancy
        if not (0 <= row < len(grid) and 0 <= col < len(grid[row]) and grid[row][col] == 0.0):
            return False
        along, offset, _ = _project(xy, self.segments)
        return self.begin_m < along <= self.end_m and offset <= self.departure_map.clearance_m


def _project(point: WorldPoint, segments: Tuple[_Segment, ...]) -> Tuple[float, float, _Segment]:
    """返回沿线里程、离折线距离和最近路段。拐点可落在端点，末端以外保留超出的里程。"""
    best_distance = math.inf
    for segment in segments:
        dx, dy = point[0] - segment.start[0], point[1] - segment.start[1]
        along = segment.begin_m + dx * segment.ux + dy * segment.uy
        across = dx * segment.uy - dy * segment.ux
        clamped = min(segment.end_m, max(segment.begin_m, along))
        distance = math.hypot(across, along - clamped)
        if distance < best_distance:
            best_distance = distance
            best_segment = segment
            # 最后一段不向目标以外增加半圆形检测区。
            best_along = max(clamped, along) if segment is segments[-1] else clamped
    return best_along, best_distance, best_segment


def obstacle_state(scan: HermesLaserScan, obstacle: PathObstacle) -> ObstacleState:
    """从每次扫描的位姿看同一世界位置。缺测、被遮挡或只擦过边缘都不能证明通道已清空。"""
    x, y = world_point_to_robot(obstacle.center, scan.pose)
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
            if obstacle.window.is_new_hit(xy):
                hits[wrap_angle(angle)] = xy
        elif abs(across) <= OBSTACLE_RADIUS_M / 2:
            if distance > along + half:
                through.add(across)
            else:
                occluded = True

    if _supported_hit(hits, obstacle.center) is not None:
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


@dataclass
class TranslationMonitor:
    """选点图约束未知路径，首次出发图用于识别新障碍和延伸墙。每次平移独立记录位姿和规划。"""

    target_world_xy: WorldPoint
    known_space_map: Optional[ObstacleMap]
    departure_map: ObstacleMap
    _original_path: Tuple[_Segment, ...] = field(default=(), init=False)
    # 未知路径超限时保留触发超限的路线入口，确认终止后才写墙。
    unknown_entry: Optional[Pose2D] = None
    _poses: deque[Tuple[float, WorldPoint]] = field(default_factory=deque, init=False)
    _initial_path_yaw: Optional[float] = field(default=None, init=False)
    _last_alignment_error: Optional[float] = field(default=None, init=False)

    def observe_path(self, path: Tuple[WorldPoint, ...]) -> None:
        """只保存本次 MoveTo 的首条有效折线，后续绕行和短暂空路径都不覆盖它。"""
        if self._original_path:
            return
        segments = []
        along = 0.0
        for start, end in zip(path, path[1:]):
            dx, dy = end[0] - start[0], end[1] - start[1]
            length = math.hypot(dx, dy)
            if length > 0:
                segments.append(_Segment(start, dx / length, dy / length, along, along + length))
                along += length
        self._original_path = tuple(segments)

    def new_path_obstacle(self, scan: HermesLaserScan) -> Optional[PathObstacle]:
        """从扫描位姿在原路线上的投影向前看，车头转动只改变激光到世界坐标的变换。"""
        if not self._original_path:
            return None
        robot = (scan.pose.x_m, scan.pose.y_m)
        start, deviation, _ = _project(robot, self._original_path)
        end = min(start + LOOKAHEAD_M, self._original_path[-1].end_m)
        if start >= end:
            return None
        segments = tuple(s for s in self._original_path if s.end_m > start and s.begin_m < end)
        window = _PathWindow(segments, start, end, self.departure_map)
        # 扫描位置可能已偏离原路线。以三角不等式排除肯定够不到通道的远点。
        max_range = deviation + (end - start) + self.departure_map.clearance_m
        hits = {}
        for distance, angle in scan.points:
            if distance > max_range:
                continue
            xy = robot_point_to_world((distance * math.cos(angle), distance * math.sin(angle)), scan.pose)
            if window.is_new_hit(xy):
                hits[wrap_angle(angle)] = xy

        center = _supported_hit(hits, robot)
        if center is None:
            return None
        along, offset, segment = _project(center, segments)
        return PathObstacle(center, math.atan2(segment.uy, segment.ux), along - start, offset, window)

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
