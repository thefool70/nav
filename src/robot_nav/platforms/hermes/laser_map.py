"""将相机水平视场内的激光射线累积为一张占用图。"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Iterator, Optional, Tuple

from robot_nav.interfaces.geometry import Cell, robot_point_to_world, wrap_angle
from robot_nav.interfaces.types import CameraExtrinsics, ObstacleMap, Pose2D
from robot_nav.platforms.hermes.rest_client import HermesExploreMap, HermesLaserScan


MAX_FOV_DISTANCE_M = 5.0
MAX_GAP_RAD = math.radians(6.0)
MAX_GAP_WIDTH_M = 0.20
SUPPORT_ANGLE_RAD = math.radians(0.5)
# Hermes 外形为 0.465 m × 0.545 m，半对角线向上取整。
HERMES_CLEARANCE_M = 0.36


@dataclass(frozen=True)
class LaserSnapshot:
    """累积占用图与激光接收时刻（本机单调时间）。"""

    obstacle_map: ObstacleMap
    received_s: float


class HermesLaserMap:
    """地图线程只累积实测证据。相邻射线推断的空闲格仅用于本次快照。"""

    def __init__(self, camera_extrinsics: CameraExtrinsics, *, fill_laser_gaps: bool) -> None:
        self._camera_extrinsics = camera_extrinsics
        self._fill_laser_gaps = fill_laser_gaps
        self._anchor = None
        self._resolution = None
        self._occupancy: Dict[Cell, float] = {}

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
        inferred = self._integrate_scan(scan, camera_slopes) if camera_slopes is not None else set()
        return LaserSnapshot(self._snapshot(geometry, center, inferred), received_s)

    def _integrate_scan(
        self, scan: HermesLaserScan, camera_slopes: Tuple[float, float],
    ) -> set[Cell]:
        """先更新实测历史，再返回本帧能补的未知格。实测与补全共用光心视场。"""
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
            self._occupancy[row, col] = 1.0 if (row, col) in occupied else 0.0

        inferred = set()
        if not self._fill_laser_gaps:
            return inferred
        for angle, length in _gap_rays(scan, mount.yaw_rad, camera_slopes, limit, self._resolution):
            heading = scan.pose.yaw_rad + angle
            end = (scan.pose.x_m + length * math.cos(heading), scan.pose.y_m + length * math.sin(heading))
            for row, col in _ray_cells(start, self._grid_point(end))[:-1]:
                value = self._occupancy.get((row, col))
                if value == 1.0:
                    break
                if value is not None:
                    continue
                x_m = self._anchor[0] + col * self._resolution
                y_m = self._anchor[1] + row * self._resolution
                if in_view(x_m, y_m) and math.hypot(x_m - scan.pose.x_m, y_m - scan.pose.y_m) <= length:
                    inferred.add((row, col))
        return inferred

    def _snapshot(
        self, geometry: HermesExploreMap, center: Tuple[float, float], inferred: set[Cell],
    ) -> ObstacleMap:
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
        # 推断不扩图。索引与快照一起换算，下一帧重新推断。
        inferred_free = frozenset(
            (row - first_row, col - first_col) for row, col in inferred
            if first_row <= row <= last_row and first_col <= col <= last_col
        )
        for row, col in inferred_free:
            values[row][col] = 0.0
        return ObstacleMap(
            occupancy=tuple(map(tuple, values)), resolution_m=self._resolution,
            origin=Pose2D(self._anchor[0] + first_col * self._resolution,
                          self._anchor[1] + first_row * self._resolution, 0.0),
            frame_id="slamtec_map",
            from_laser_scan=True,
            clearance_m=HERMES_CLEARANCE_M,
            inferred_free=inferred_free,
        )

    def _grid_point(self, world_xy: Tuple[float, float]) -> Tuple[float, float]:
        """返回以格边界为整数的连续坐标，供射线逐格遍历。"""
        return ((world_xy[0] - self._anchor[0]) / self._resolution + 0.5,
                (world_xy[1] - self._anchor[1]) / self._resolution + 0.5)


def _gap_rays(
    scan: HermesLaserScan, camera_yaw: float, camera_slopes: Tuple[float, float],
    limit_m: float, resolution_m: float,
) -> Iterator[Tuple[float, float]]:
    """仅在两侧都有连续远距回波的窄缝内插值。返回车体系角度和可补长度，不产生障碍端点。"""
    if scan.invalid_angles is None:
        return
    # 按相机朝向展开角度。近距离和显式无效点都要打断相邻关系。
    beams = [(wrap_angle(a - camera_yaw), d >= limit_m) for d, a in scan.points]
    beams.extend((wrap_angle(a - camera_yaw), False) for a in scan.invalid_angles)
    beams.sort()
    left_slope, right_slope = camera_slopes
    low, high = -math.atan(right_slope), math.atan(left_slope)
    for i in range(1, len(beams) - 2):
        a, far_a = beams[i]
        b, far_b = beams[i + 1]
        if not (low <= a < b <= high and far_a and far_b and b - a <= MAX_GAP_RAD):
            continue
        # 缝宽随距离增长。到最远处也不足一格的角间隔不用插值。
        width_per_m = 2.0 * math.tan((b - a) / 2.0)
        if limit_m * width_per_m <= resolution_m:
            continue
        before, far_before = beams[i - 1]
        after, far_after = beams[i + 2]
        if not (far_before and far_after and 0 < a - before <= SUPPORT_ANGLE_RAD
                and 0 < after - b <= SUPPORT_ANGLE_RAD):
            continue
        length = min(limit_m, MAX_GAP_WIDTH_M / width_per_m)
        # 在补全最远处，插值射线间距不超过半格。
        steps = math.ceil(2.0 * length * width_per_m / resolution_m)
        for step in range(1, steps):
            yield camera_yaw + a + (b - a) * step / steps, length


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
