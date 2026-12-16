"""将相机水平视场内的激光射线累积为一张占用图。"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

from robot_nav.interfaces.geometry import Cell, WorldPoint, robot_point_to_world
from robot_nav.interfaces.types import CameraExtrinsics, ObstacleMap, Pose2D
from robot_nav.platforms.hermes.rest_client import HermesExploreMap, HermesLaserScan


MAX_FOV_DISTANCE_M = 5.0
RECENT_HIT_WINDOW_S = 3.0
# Hermes 外形为 0.465 m × 0.545 m，半对角线向上取整。
HERMES_CLEARANCE_M = 0.36


@dataclass(frozen=True)
class LaserSnapshot:
    """原始激光图和仍被占用的近期命中格心。时间统一用导航机的单调接收时刻。"""

    obstacle_map: ObstacleMap
    received_s: float
    recent_hits: Tuple[Tuple[WorldPoint, float], ...]
    sequence: int  # 本次建图的发布序号，供停车复核识别被新快照覆盖的中间帧。


class HermesLaserMap:
    """地图线程独占占用历史。只更新本次视场内有测距证据的格子。"""

    def __init__(self, camera_extrinsics: CameraExtrinsics) -> None:
        self._camera_extrinsics = camera_extrinsics
        self._anchor = None
        self._resolution = None
        self._occupancy: Dict[Cell, float] = {}
        self._sequence = 0
        # 只记录最近命中的时间。扫描穿过该格时立即删除，视野外按时间过期。
        self._hit_times: Dict[Cell, float] = {}

    def update(
        self,
        geometry: HermesExploreMap,
        scan: HermesLaserScan,
        camera_slopes: Optional[Tuple[float, float]],
        received_s: float,
    ) -> LaserSnapshot:
        """以首格中心为固定锚点。无相机的底盘预检只返回格网尺寸，所有格保持未知。"""
        half = geometry.resolution_m / 2.0
        center = (geometry.origin_x_m + half, geometry.origin_y_m + half)
        if self._anchor is None or self._resolution != geometry.resolution_m:
            self._anchor = center
            self._resolution = geometry.resolution_m
            self._occupancy.clear()
            self._hit_times.clear()
        self._hit_times = {
            cell: t for cell, t in self._hit_times.items() if received_s - t <= RECENT_HIT_WINDOW_S
        }
        if camera_slopes is not None:
            self._integrate_scan(scan, camera_slopes, received_s)
        # 使用固定格网锚点转世界坐标，扩图后仍能对照下发时的快照。
        recent_hits = tuple(
            ((self._anchor[0] + col * self._resolution, self._anchor[1] + row * self._resolution), t)
            for (row, col), t in self._hit_times.items()
        )
        self._sequence += 1
        return LaserSnapshot(self._snapshot(geometry, center), received_s, recent_hits, self._sequence)

    def _integrate_scan(
        self, scan: HermesLaserScan, camera_slopes: Tuple[float, float], received_s: float,
    ) -> None:
        """按扫描时刻的位姿投影格心。雷达与光心有偏移，不能只按激光角度筛整条射线。"""
        mount = self._camera_extrinsics
        camera_x, camera_y = robot_point_to_world((mount.forward_m, mount.left_m), scan.pose)
        yaw = scan.pose.yaw_rad + mount.yaw_rad
        cosine, sine = math.cos(yaw), math.sin(yaw)
        left_slope, right_slope = camera_slopes

        def in_view(x_m: float, y_m: float) -> bool:
            dx, dy = x_m - camera_x, y_m - camera_y
            if dx * dx + dy * dy > MAX_FOV_DISTANCE_M ** 2:
                return False
            forward = dx * cosine + dy * sine
            left = -dx * sine + dy * cosine
            # 对应图像列 [-0.5, width - 0.5)，允许主点偏离中心。
            return forward > 0.0 and -right_slope * forward < left <= left_slope * forward

        start = self._grid_point((scan.pose.x_m, scan.pose.y_m))
        # 多留一格，保证遍历截断处的格心也在视野半径之外。
        limit = MAX_FOV_DISTANCE_M + math.hypot(mount.forward_m, mount.left_m) + self._resolution
        free = set()
        occupied = set()
        for distance, angle in scan.points:
            heading = scan.pose.yaw_rad + angle
            length = min(distance, limit)
            end_x = scan.pose.x_m + length * math.cos(heading)
            end_y = scan.pose.y_m + length * math.sin(heading)
            cells = _ray_cells(start, self._grid_point((end_x, end_y)))
            free.update(cells[:-1])
            # 只有真实命中点也在视场内才能写障碍，不能把截断处当成墙。
            if distance <= limit and in_view(end_x, end_y):
                occupied.add(cells[-1])

        # 每个格心只投影一次，同帧真实命中优先于其他射线的自由证据。
        for row, col in free | occupied:
            x_m = self._anchor[0] + col * self._resolution
            y_m = self._anchor[1] + row * self._resolution
            if not in_view(x_m, y_m):
                continue
            if (row, col) in occupied:
                self._occupancy[row, col] = 1.0
                self._hit_times[row, col] = received_s
            else:
                self._occupancy[row, col] = 0.0
                self._hit_times.pop((row, col), None)

    def _snapshot(self, geometry: HermesExploreMap, center: Tuple[float, float]) -> ObstacleMap:
        """数组覆盖底盘格网，并随视场内的激光历史扩展。"""
        origin = self._grid_point(center)
        row0, col0 = math.floor(origin[1]), math.floor(origin[0])
        height, width = geometry.height, geometry.width
        first_row = min(row0, min((cell[0] for cell in self._occupancy), default=row0))
        first_col = min(col0, min((cell[1] for cell in self._occupancy), default=col0))
        last_row = max(row0 + height - 1, max((cell[0] for cell in self._occupancy), default=row0))
        last_col = max(col0 + width - 1, max((cell[1] for cell in self._occupancy), default=col0))
        values = [[None] * (last_col - first_col + 1) for _ in range(last_row - first_row + 1)]
        for (row, col), value in self._occupancy.items():
            values[row - first_row][col - first_col] = value
        return ObstacleMap(
            occupancy=tuple(map(tuple, values)), resolution_m=self._resolution,
            origin=Pose2D(self._anchor[0] + first_col * self._resolution,
                          self._anchor[1] + first_row * self._resolution, 0.0),
            frame_id="slamtec_map",
            from_laser_scan=True,
            clearance_m=HERMES_CLEARANCE_M,
        )

    def _grid_point(self, world_xy: Tuple[float, float]) -> Tuple[float, float]:
        """返回以格边界为整数的连续坐标，供射线逐格遍历。"""
        return ((world_xy[0] - self._anchor[0]) / self._resolution + 0.5,
                (world_xy[1] - self._anchor[1]) / self._resolution + 0.5)


def _ray_cells(start: Tuple[float, float], end: Tuple[float, float]) -> Tuple[Cell, ...]:
    """逐格遍历激光线段；仅接触格角的邻格不标自由，末格留给命中。"""
    x, y = start
    col, row = math.floor(x), math.floor(y)
    end_col, end_row = math.floor(end[0]), math.floor(end[1])
    dx, dy = end[0] - x, end[1] - y
    step_x, step_y = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
    next_x = ((col + 1 - x) / dx if dx > 0 else (col - x) / dx) if dx else math.inf
    next_y = ((row + 1 - y) / dy if dy > 0 else (row - y) / dy) if dy else math.inf
    delta_x = abs(1 / dx) if dx else math.inf
    delta_y = abs(1 / dy) if dy else math.inf
    cells = [(row, col)]
    while (row, col) != (end_row, end_col):
        # 已到末格的轴不再前进，避免端点恰好在格角时越过终点。
        tx = next_x if col != end_col else math.inf
        ty = next_y if row != end_row else math.inf
        if tx <= ty:
            col += step_x
            next_x += delta_x
        if ty <= tx:
            row += step_y
            next_y += delta_y
        cells.append((row, col))
    return tuple(cells)
