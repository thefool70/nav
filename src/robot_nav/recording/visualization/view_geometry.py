"""导航世界坐标到可视化坐标的转换，以及机器人轮廓和路径线段计算。"""

from __future__ import annotations

import math
from typing import Optional, Tuple

from robot_nav.interfaces.geometry import WorldPoint, robot_point_to_world, world_point_to_robot
from robot_nav.interfaces.types import NavigationFrame, Pose2D

HISTORY_DASH_LENGTH_M = 0.12
HISTORY_DASH_GAP_M = 0.08
ROBOT_FRONT_M = 0.30
ROBOT_REAR_M = 0.20
ROBOT_HALF_WIDTH_M = 0.22


def robot_triangle_world(pose: Pose2D) -> Tuple[WorldPoint, ...]:
    """返回指向机器人前方的闭合三角形世界坐标。"""
    local_points = (
        (ROBOT_FRONT_M, 0.0),
        (-ROBOT_REAR_M, ROBOT_HALF_WIDTH_M),
        (-ROBOT_REAR_M, -ROBOT_HALF_WIDTH_M),
        (ROBOT_FRONT_M, 0.0),
    )
    return tuple(robot_point_to_world(point, pose) for point in local_points)


def world_to_view_xy(world_xy: WorldPoint) -> Tuple[float, float]:
    """点与向量都只翻转 Y 轴，使 Rerun 二维画布按数学坐标显示 Y 向上。"""
    return (world_xy[0], -world_xy[1])


def world_yaw_to_view_vector(
    yaw_rad: float,
    length_m: float,
) -> Tuple[float, float]:
    return world_to_view_xy(
        (math.cos(yaw_rad) * length_m, math.sin(yaw_rad) * length_m)
    )


def world_to_map_pixel(
    world_xy: Tuple[float, float],
    frame: NavigationFrame,
) -> Optional[Tuple[float, float]]:
    """世界点以左上格边为像素原点，保留格内位置，与 World 的半格偏移一致。"""
    obstacle_map = frame.obstacle_map
    local_x, local_y = world_point_to_robot(world_xy, obstacle_map.origin)
    col = local_x / obstacle_map.resolution_m + 0.5
    row = local_y / obstacle_map.resolution_m + 0.5
    height = len(obstacle_map.occupancy)
    width = len(obstacle_map.occupancy[0]) if height else 0
    if not 0 <= row < height or not 0 <= col < width:
        return None
    return (col, height - row)


def world_yaw_to_map_vector(
    yaw_rad: float,
    frame: NavigationFrame,
    length_m: float,
) -> Tuple[float, float]:
    """把世界朝向转换为翻转后地图图像中的像素向量。"""
    obstacle_map = frame.obstacle_map
    relative_yaw = yaw_rad - obstacle_map.origin.yaw_rad
    length_cells = length_m / obstacle_map.resolution_m
    return world_to_view_xy((math.cos(relative_yaw) * length_cells, math.sin(relative_yaw) * length_cells))


def point_along_heading(
    origin: Tuple[float, float],
    heading_rad: float,
    distance_m: float,
) -> Tuple[float, float]:
    return (
        origin[0] + math.cos(heading_rad) * distance_m,
        origin[1] + math.sin(heading_rad) * distance_m,
    )


def dashed_line_segments(
    start: Tuple[float, float],
    end: Tuple[float, float],
) -> Tuple[Tuple[Tuple[float, float], Tuple[float, float]], ...]:
    """把一条线拆成短线段，模拟 Rerun 0.22 尚不支持的虚线。"""
    delta_x = end[0] - start[0]
    delta_y = end[1] - start[1]
    length = math.hypot(delta_x, delta_y)
    if length <= 1e-9:
        return ()
    direction_x = delta_x / length
    direction_y = delta_y / length
    segments = []
    distance = 0.0
    while distance < length:
        segment_end = min(distance + HISTORY_DASH_LENGTH_M, length)
        segments.append(
            (
                (
                    start[0] + direction_x * distance,
                    start[1] + direction_y * distance,
                ),
                (
                    start[0] + direction_x * segment_end,
                    start[1] + direction_y * segment_end,
                ),
            )
        )
        distance += HISTORY_DASH_LENGTH_M + HISTORY_DASH_GAP_M
    return tuple(segments)
