"""共用空间计算：位姿与栅格转换、相机视场、动作相对位姿、路径未知长度。

距离使用米，角度使用弧度；栅格为 (row, col)，origin 表示 (0, 0) 格中心。
转换不限制地图边界，地图外路径也要计入未知长度；算法与 Adapter 共用这些规则。"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterator, Optional, Sequence, Tuple

from robot_nav.interfaces.types import (
    ActionKind, CameraIntrinsics, NavigationAction, NavigationFrame, ObstacleMap, Pose2D, RelativePoseCommand,
)


Cell = Tuple[int, int]
WorldPoint = Tuple[float, float]
_GRID_TOLERANCE = 1e-10  # 单位为格，格边判定和格角交点去重共用。


@dataclass(frozen=True)
class UnknownPathMeasurement:
    """路径长度用米。入口位姿是进入首个未知区的世界坐标与该段路径的朝向。"""

    unknown_length_m: float
    total_length_m: float
    first_unknown_cell: Optional[Cell]
    first_unknown_entry: Optional[Pose2D]


def action_command(
    action: Optional[NavigationAction], pose: Pose2D,
) -> Optional[RelativePoseCommand]:
    """将世界系目标位姿转换为以输入帧为基准的相对位姿（米、弧度）。"""
    if action is None:
        return None
    if action.kind is ActionKind.TURN_IN_PLACE:
        return action.command
    destination = action.destination
    if destination is None:
        raise ValueError("世界系移动缺少目标位姿")
    forward, left = world_point_to_robot((destination.x_m, destination.y_m), pose)
    return RelativePoseCommand(forward_m=forward, left_m=left,
        yaw_rad=shortest_turn_to_heading(pose.yaw_rad, destination.yaw_rad))


def wrap_angle(angle_rad: float) -> float:
    """把弧度角归一化到 [-π, π)。"""
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def world_point_to_robot(
    world_xy: Tuple[float, float], robot_pose: Pose2D
) -> Tuple[float, float]:
    """同一世界系中的点转到机器人局部系，返回 (前向米数, 左向米数)。"""
    delta_x = world_xy[0] - robot_pose.x_m
    delta_y = world_xy[1] - robot_pose.y_m
    cosine, sine = math.cos(robot_pose.yaw_rad), math.sin(robot_pose.yaw_rad)
    return delta_x * cosine + delta_y * sine, -delta_x * sine + delta_y * cosine


def robot_point_to_world(robot_xy: Tuple[float, float], pose: Pose2D) -> WorldPoint:
    """把机器人局部的 (前向米数, 左向米数) 转到地图坐标系。"""
    forward, left = robot_xy
    cosine, sine = math.cos(pose.yaw_rad), math.sin(pose.yaw_rad)
    return (pose.x_m + forward * cosine - left * sine,
            pose.y_m + forward * sine + left * cosine)


def world_point_key(point: WorldPoint) -> WorldPoint:
    """跨帧比对扫描覆盖点时，将米制坐标统一保留六位小数。"""
    return round(point[0], 6), round(point[1], 6)


def camera_world_position(frame: NavigationFrame) -> WorldPoint:
    """返回相机光心的世界平面位置，包含安装平移。"""
    extrinsics = frame.camera_extrinsics_in_robot
    return robot_point_to_world((extrinsics.forward_m, extrinsics.left_m), frame.pose)


def horizontal_camera_slopes(intrinsics: CameraIntrinsics, width: int) -> Tuple[float, float]:
    """返回水平视场左、右半角的正切。像素中心两边各计半个像素。"""
    if not math.isfinite(intrinsics.fx) or float(intrinsics.fx) <= 0.0:
        raise ValueError("相机 fx 必须为正有限值")
    if not math.isfinite(intrinsics.cx):
        raise ValueError("相机 cx 必须为有限值")

    focal_length = float(intrinsics.fx)
    principal_x = float(intrinsics.cx)
    left_pixels = principal_x + 0.5
    right_pixels = width - 0.5 - principal_x
    if left_pixels <= 0.0 or right_pixels <= 0.0:
        raise ValueError("相机 cx 必须位于图像水平范围内")

    return left_pixels / focal_length, right_pixels / focal_length


def horizontal_camera_view(frame: NavigationFrame) -> Tuple[float, float]:
    """返回相机水平视场中心相对底盘的偏角，以及完整水平 FOV。"""
    if frame.camera_intrinsics is None:
        raise ValueError("缺少相机内参")
    return horizontal_view_angles(
        frame.camera_intrinsics, _camera_image_width(frame), frame.camera_extrinsics_in_robot.yaw_rad,
    )


def horizontal_view_angles(
    intrinsics: CameraIntrinsics, width: int, camera_yaw: float,
) -> Tuple[float, float]:
    """视频和导航帧共用同一视场中心，主点偏离图像中心时需补偿左右视角差。"""
    left, right = horizontal_camera_slopes(intrinsics, width)
    left_extent, right_extent = math.atan(left), math.atan(right)
    intrinsic_center_offset = (left_extent - right_extent) / 2.0
    if not math.isfinite(camera_yaw):
        raise ValueError("相机 yaw 外参必须为有限值")
    return (
        float(camera_yaw) + intrinsic_center_offset,
        left_extent + right_extent,
    )


def grid_cell_center_to_world(
    row: int, col: int, obstacle_map: ObstacleMap
) -> Tuple[float, float]:
    """返回栅格中心的世界坐标（米），包含地图原点的平移和旋转。"""
    origin = obstacle_map.origin
    local_x = col * obstacle_map.resolution_m
    local_y = row * obstacle_map.resolution_m
    cosine, sine = math.cos(origin.yaw_rad), math.sin(origin.yaw_rad)
    return (origin.x_m + local_x * cosine - local_y * sine,
            origin.y_m + local_x * sine + local_y * cosine)


def world_to_nearest_grid_cell(
    world_xy: Tuple[float, float], obstacle_map: ObstacleMap
) -> Tuple[int, int]:
    """世界点转最近栅格 (row, col)；半值向上取整，不用银行家舍入。"""
    local_x, local_y = world_point_to_robot(world_xy, obstacle_map.origin)
    col = math.floor(local_x / obstacle_map.resolution_m + 0.5)
    row = math.floor(local_y / obstacle_map.resolution_m + 0.5)
    return row, col


def shortest_turn_to_heading(
    current_heading_rad: float, target_heading_rad: float
) -> float:
    """返回从当前朝向转到目标朝向的有符号最短角差，范围 [-π, π)（弧度）。"""
    current_heading = require_finite_angle(current_heading_rad, "current_heading_rad")
    target_heading = require_finite_angle(target_heading_rad, "target_heading_rad")
    return wrap_angle(target_heading - current_heading)


def require_finite_angle(value: float, name: str) -> float:
    """要求有限弧度角，不做字符串或其他类型的兼容转换。"""
    if not math.isfinite(value):
        raise ValueError(f"{name} must be a finite angle")
    return value


def measure_unknown_path_length(
    path_world_xy: Sequence[WorldPoint],
    obstacle_map: ObstacleMap,
) -> UnknownPathMeasurement:
    """累加每段路径位于未知格及地图外的实际长度；不按经过格数近似。

    路径与地图须在同一坐标系，调用方应把当前位置加在剩余路径前。
    只按原始占用判断未知，车身净空不改变未知格的长度。
    沿格边行走时任一侧未知即计入一次；只接触格角不产生长度。重复路径段按
    实际行程累加，零长度段不贡献长度。占据格与车体净空仍由底盘规划器处理。
    """
    resolution = float(obstacle_map.resolution_m)
    if not math.isfinite(resolution) or resolution <= 0.0:
        raise ValueError("路径检查需要正有限地图分辨率")
    grid = obstacle_map.occupancy
    if not grid or not grid[0] or any(len(row) != len(grid[0]) for row in grid):
        raise ValueError("路径检查需要非空矩形地图")

    previous = None
    unknown_lengths = []
    segment_lengths = []
    first_unknown_cell = None
    first_unknown_entry = None
    for index, point in enumerate(path_world_xy):
        local_x, local_y = world_point_to_robot(point, obstacle_map.origin)
        # origin 是 (0, 0) 格中心；平移半格后可用 floor 定位格子及交叉边界。
        current = (local_x / resolution + 0.5, local_y / resolution + 0.5)
        if previous is not None:
            dx, dy = current[0] - previous[0], current[1] - previous[1]
            length_m = math.hypot(dx, dy) * resolution
            if not math.isfinite(length_m):
                raise ValueError("路径线段长度必须为有限值")
            segment_lengths.append(length_m)
            if length_m > 0.0:
                for start_t, end_t, cells in grid_intervals(
                    previous, current, (0, len(grid[0])), (0, len(grid)),
                ):
                    for row, col in cells:
                        inside = 0 <= row < len(grid) and 0 <= col < len(grid[0])
                        if not inside or grid[row][col] is None:
                            unknown_lengths.append(length_m * (end_t - start_t))
                            if first_unknown_cell is None:
                                first_unknown_cell = (row, col)
                                x, y = path_world_xy[index - 1]
                                first_unknown_entry = Pose2D(
                                    x + start_t * (point[0] - x),
                                    y + start_t * (point[1] - y),
                                    math.atan2(point[1] - y, point[0] - x),
                                )
                            break  # 沿格边时同一段最多计入一次。
        previous = current
    return UnknownPathMeasurement(
        math.fsum(unknown_lengths), math.fsum(segment_lengths), first_unknown_cell, first_unknown_entry,
    )


def grid_intervals(
    start: Tuple[float, float], end: Tuple[float, float],
    x_limits: Tuple[int, int], y_limits: Tuple[int, int],
) -> Iterator[Tuple[float, float, Tuple[Cell, ...]]]:
    """以格边为整数坐标，按格线切分路径，返回起止比例和经过的 (row, col)。

    沿格边检查两侧，仅触角不增加区间。只在关注的格线范围内切分，避免枚举地图外长线段。
    """
    cuts = {0.0, 1.0}
    for first, last, limits in zip(start, end, (x_limits, y_limits)):
        delta = last - first
        if delta == 0.0:
            continue
        lower = max(limits[0], math.ceil(min(first, last)))
        upper = min(limits[1], math.floor(max(first, last)))
        for boundary in range(lower, upper + 1):
            t = (boundary - first) / delta
            if 0.0 < t < 1.0:
                cuts.add(t)
    times = sorted(cuts)
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_cells = math.hypot(dx, dy)
    for t0, t1 in zip(times, times[1:]):
        # 穿过格角时 x、y 切点可能仅差浮点尾数，不能把伪区间当作未知区入口。
        if (t1 - t0) * length_cells <= _GRID_TOLERANCE:
            continue
        middle = (t0 + t1) * 0.5
        rows = _touching_axis_cells(start[1] + dy * middle)
        cols = _touching_axis_cells(start[0] + dx * middle)
        yield t0, t1, tuple((row, col) for row in rows for col in cols)


def _touching_axis_cells(coordinate: float) -> Tuple[int, ...]:
    """坐标落在格边时返回两侧格号，否则只返回所在格号。"""
    boundary = round(coordinate)
    if math.isclose(coordinate, boundary, rel_tol=0.0, abs_tol=_GRID_TOLERANCE):
        return boundary - 1, boundary
    return (math.floor(coordinate),)


def _camera_image_width(frame: NavigationFrame) -> int:
    """返回与相机内参对应的图像宽度；优先使用 RGB，随后使用对齐深度。"""
    image = frame.rgb if frame.rgb is not None else frame.depth
    if image is None:
        raise ValueError("缺少 RGB 或深度图像尺寸")
    width = len(image[0]) if len(image) else 0
    if width < 1:
        raise ValueError("相机图像宽度必须大于零")
    return width
