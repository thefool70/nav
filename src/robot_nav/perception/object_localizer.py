"""历史物体定位：用同一个 YOLOE 实例的框与分割掩码，通过 RGB-D 或障碍射线求位置。

localize_object 展示完整流程；下方是同一定位任务的深度与坐标计算。
不选择底盘停靠点、不更新搜索状态；这些决策在 navigation/target_search.py。"""

from __future__ import annotations

import math
import statistics
import time
from dataclasses import asdict, dataclass
from itertools import product
from typing import Iterable, Optional, Tuple

from robot_nav.interfaces.geometry import camera_world_position, robot_point_to_world, world_point_to_robot
from robot_nav.interfaces.types import (
    CameraExtrinsics,
    CameraIntrinsics,
    DepthImage,
    NavigationFrame,
    ObjectLocalization,
    Pose2D,
    TargetObservation,
)


@dataclass(frozen=True)
class _Estimate:
    """一次定位尝试。世界坐标为空表示失败，距离和方位角仅用于诊断。"""

    reason: str
    target_world_xy: Optional[Tuple[float, float]] = None
    distance_m: Optional[float] = None
    bearing_rad: Optional[float] = None
    sample_count: int = 0


def localize_object(
    frame: NavigationFrame, observation: TargetObservation, *, context=None, on_event=None,
) -> ObjectLocalization:
    """复用同帧 YOLOE 掩码测距；无对应掩码或无有效深度时依次尝试框和障碍射线。"""
    if on_event is not None:
        context = context or {}
        started = time.monotonic()
        on_event({"event": "object_localization_started", **context, "pose": asdict(frame.pose),
                  "map_frame_id": frame.obstacle_map.frame_id, "timestamp_s": frame.timestamp_s})
    bbox_norm, mask = observation.bbox_norm, observation.target_mask
    reasons = []
    method = "rgbd"
    estimate = _estimate_from_depth(frame, bbox_norm, mask)
    target_source = "yoloe_mask" if mask is not None else "yoloe_bbox"
    if estimate.target_world_xy is None and mask is not None:
        reasons.append(estimate.reason)
        estimate = _estimate_from_depth(frame, bbox_norm)
        target_source = "yoloe_bbox"
    if estimate.target_world_xy is None:
        reasons.append(estimate.reason)
        estimate = _estimate_from_obstacle(frame, bbox_norm)
        target_source, method = "bbox_obstacle", "obstacle_assumption"
    reasons.append(estimate.reason)
    result = ObjectLocalization(
        target_world_xy=estimate.target_world_xy,
        source=target_source,
        sample_count=estimate.sample_count, reason="; ".join(reasons),
    )
    if on_event is not None:
        on_event({
            "event": "object_localized", **context, "bbox_norm": bbox_norm,
            "target_world_xy": result.target_world_xy, "target_source": result.source,
            "sample_count": result.sample_count, "reason": result.reason,
            "localization_method": method, "mask_used": target_source == "yoloe_mask",
            "distance_m": estimate.distance_m, "bearing_rad": estimate.bearing_rad,
            "duration_s": time.monotonic() - started,
            # 仅供 Rerun 画同帧掩码；JSONL 边界排除图像对象。
            "observation_frame": frame, "observation": observation,
        })
    return result


def _estimate_from_obstacle(frame: NavigationFrame, bbox_norm) -> _Estimate:
    """用拍摄位姿投出射线，以首个已知障碍表面作为物体位置假设；不设假定距离。"""
    grid = frame.obstacle_map
    ray = _image_ray_world(frame, bbox_norm)
    if ray is None:
        return _Estimate("object_ray_calibration_invalid")
    origin, heading = ray
    hit = _first_obstacle_on_ray(grid, origin, heading)
    if hit is None:
        return _Estimate("object_ray_has_no_obstacle")
    base_xy = world_point_to_robot(hit, frame.pose)
    return _Estimate(
        reason="target_assumed_from_bbox_obstacle",
        target_world_xy=hit,
        distance_m=math.hypot(*base_xy), bearing_rad=math.atan2(base_xy[1], base_xy[0]),
    )


def _estimate_from_depth(frame: NavigationFrame, bbox_norm, mask=None) -> _Estimate:
    """估计目标在世界坐标系中的位置，距离和方位相对拍摄时的机器人。

    有掩码时只使用掩码像素；否则优先使用目标框中央区域，深度
    缺失时退回完整目标框。保留所有有限正深度点，不做背景筛选或假定距离回退。
    """
    # 冻结快照时已验证深度与原图对齐，YOLOE 输出的掩码也匹配原图尺寸。
    depth = frame.depth
    intrinsics = frame.camera_intrinsics
    extrinsics = frame.camera_extrinsics_in_robot
    if depth is None or intrinsics is None:
        return _Estimate("object_depth_or_intrinsics_missing")
    if not _valid_intrinsics(intrinsics) or not _valid_pose(frame.pose):
        return _Estimate("target_calibration_invalid")
    if not _valid_extrinsics(extrinsics):
        return _Estimate("camera_extrinsics_invalid")
    height, width = len(depth), len(depth[0])
    if not (0.0 <= intrinsics.cx < width and 0.0 <= intrinsics.cy < height):
        return _Estimate("target_calibration_invalid")
    if mask is not None:
        pixels = (
            (row, col) for row, mask_row in enumerate(mask)
            for col, selected in enumerate(mask_row) if selected
        )
        points_base, mask_pixel_count = _depth_points(depth, pixels, intrinsics, extrinsics)
        if mask_pixel_count == 0:
            return _Estimate("target_mask_empty")
    else:
        points_base = _bbox_depth_points(bbox_norm, depth, intrinsics, extrinsics)

    if not points_base:
        return _Estimate("target_depth_points_insufficient")
    return _estimate_world_target(points_base, frame.pose, used_target_mask=mask is not None)


def _image_ray_world(frame, bbox_norm):
    """从检测框中心投射相机射线，roll/pitch/yaw 与 RGB-D 定位一致。"""
    k = frame.camera_intrinsics
    if frame.rgb is None or len(frame.rgb) == 0 or len(frame.rgb[0]) == 0 or k is None:
        return None
    if not _valid_intrinsics(k):
        return None
    x0, y0, x1, y1 = bbox_norm
    u = (x0 + x1) * 0.5 * len(frame.rgb[0])
    v = (y0 + y1) * 0.5 * len(frame.rgb)
    e, pose = frame.camera_extrinsics_in_robot, frame.pose
    forward, left = _horizontal_projection(v, u, 1.0, k, e)
    if math.hypot(forward, left) < 1e-9:
        return None
    heading = pose.yaw_rad + e.yaw_rad + math.atan2(left, forward)
    return camera_world_position(frame), heading


def _first_obstacle_on_ray(grid, origin_world, heading_world):
    """按穿过格子边界的顺序遍历射线，返回首个占用格的进入点；未知格不提供距离。"""
    height = len(grid.occupancy)
    width = len(grid.occupancy[0]) if height else 0
    if not height or not width:
        return None
    x, y = world_point_to_robot(origin_world, grid.origin)
    yaw = heading_world - grid.origin.yaw_rad
    dx, dy = math.cos(yaw), math.sin(yaw)
    resolution = grid.resolution_m
    start, end = 0.0, math.inf
    # 地图原点是格中心，数组外边界位于半格之外。
    for value, direction, count in ((x, dx, width), (y, dy, height)):
        low, high = -0.5 * resolution, (count - 0.5) * resolution
        if abs(direction) < 1e-12:
            if not low <= value < high:
                return None
            continue
        first, last = sorted(((low - value) / direction, (high - value) / direction))
        start, end = max(start, first), min(end, last)
    if start >= end:
        return None
    # 取边界内侧确定首格；命中位置仍使用精确的进入距离。
    inside = start + min(resolution * 1e-7, (end - start) * 0.5)
    col = math.floor((x + inside * dx) / resolution + 0.5)
    row = math.floor((y + inside * dy) / resolution + 0.5)
    step_col, step_row = (1 if dx >= 0 else -1), (1 if dy >= 0 else -1)
    next_x = ((col + 0.5 * step_col) * resolution - x) / dx if abs(dx) >= 1e-12 else math.inf
    next_y = ((row + 0.5 * step_row) * resolution - y) / dy if abs(dy) >= 1e-12 else math.inf
    delta_x = resolution / abs(dx) if abs(dx) >= 1e-12 else math.inf
    delta_y = resolution / abs(dy) if abs(dy) >= 1e-12 else math.inf
    distance = start
    while 0 <= row < height and 0 <= col < width and distance < end:
        value = grid.occupancy[row][col]
        if value is not None and value > 0.5:
            return (origin_world[0] + distance * math.cos(heading_world),
                    origin_world[1] + distance * math.sin(heading_world))
        distance = min(next_x, next_y)
        cross_x, cross_y = next_x <= next_y, next_y <= next_x
        if cross_x:
            col += step_col
            next_x += delta_x
        if cross_y:
            row += step_row
            next_y += delta_y
    return None


def _bbox_depth_points(bbox, depth, intrinsics, camera_extrinsics_in_robot):
    """先取目标框内缩区域，无有效点时改用完整框；输出机器人平面上的米制点。"""
    height, width = len(depth), len(depth[0])
    for inset_ratio in (0.15, 0.0):
        rows, columns = _bbox_pixels(bbox, height, width, inset_ratio)
        points_base, _ = _depth_points(
            depth, product(rows, columns), intrinsics, camera_extrinsics_in_robot,
        )
        if points_base:
            return points_base
    return []


def _estimate_world_target(points_base, robot_pose_world, used_target_mask):
    """从机器人系点取中位数，转换成世界位置并保留深度来源诊断。"""
    target_forward = float(statistics.median(point[0] for point in points_base))
    target_left = float(statistics.median(point[1] for point in points_base))
    distance = math.hypot(target_forward, target_left)
    if not math.isfinite(distance):
        return _Estimate("target_distance_invalid", sample_count=len(points_base))

    bearing = math.atan2(target_left, target_forward)
    target_world_xy = robot_point_to_world((target_forward, target_left), robot_pose_world)
    return _Estimate(
        reason="target_grounded_with_mask" if used_target_mask else "target_grounded",
        target_world_xy=target_world_xy,
        distance_m=distance,
        bearing_rad=bearing,
        sample_count=len(points_base),
    )


def _depth_points(
    depth: DepthImage,
    pixels: Iterable[Tuple[int, int]],
    intrinsics: CameraIntrinsics,
    extrinsics: CameraExtrinsics,
) -> Tuple[list[Tuple[float, float]], int]:
    """把选中像素的有限正深度投影到机器人平面；像素数用于区分空掩码与深度缺测。"""
    points_base = []
    cosine, sine = math.cos(extrinsics.yaw_rad), math.sin(extrinsics.yaw_rad)
    pixel_count = 0
    for row, col in pixels:
        pixel_count += 1
        raw_depth = depth[row][col]
        if raw_depth is None or not math.isfinite(raw_depth):
            continue
        forward_camera = float(raw_depth)
        if forward_camera <= 0.0:
            continue
        forward, left = _horizontal_projection(row, col, forward_camera, intrinsics, extrinsics)
        points_base.append((
            extrinsics.forward_m + cosine * forward - sine * left,
            extrinsics.left_m + sine * forward + cosine * left,
        ))
    return points_base, pixel_count


def _bbox_pixels(
    bbox: Tuple[float, float, float, float],
    height: int,
    width: int,
    inset_ratio: float,
) -> Tuple[range, range]:
    """返回目标框按给定比例向内收缩后的像素行列范围。"""
    x1, y1, x2, y2 = bbox
    inset_x = (x2 - x1) * inset_ratio
    inset_y = (y2 - y1) * inset_ratio
    first_col = max(0, min(width - 1, int(math.floor((x1 + inset_x) * width))))
    last_col = max(first_col + 1, min(width, int(math.ceil((x2 - inset_x) * width))))
    first_row = max(0, min(height - 1, int(math.floor((y1 + inset_y) * height))))
    last_row = max(first_row + 1, min(height, int(math.ceil((y2 - inset_y) * height))))
    return range(first_row, last_row), range(first_col, last_col)


def _horizontal_projection(
    row: float,
    col: float,
    forward_camera: float,
    intrinsics: CameraIntrinsics,
    extrinsics: CameraExtrinsics,
) -> Tuple[float, float]:
    """按 roll、pitch 投影到水平面。深度点和框中心射线共用，yaw 由调用方处理。"""
    # 像素向右、向下增长；内部使用前、左、上，因此横纵坐标都取负号。
    left_camera = (intrinsics.cx - col) * forward_camera / intrinsics.fx
    up_camera = (intrinsics.cy - row) * forward_camera / intrinsics.fy
    roll_cosine = math.cos(extrinsics.roll_rad)
    roll_sine = math.sin(extrinsics.roll_rad)
    rolled_left = left_camera * roll_cosine + up_camera * roll_sine
    rolled_up = -left_camera * roll_sine + up_camera * roll_cosine

    pitch = extrinsics.pitch_down_rad
    return forward_camera * math.cos(pitch) + rolled_up * math.sin(pitch), rolled_left


def _valid_intrinsics(intrinsics: CameraIntrinsics) -> bool:
    return all(
        math.isfinite(value)
        for value in (intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy)
    ) and float(intrinsics.fx) > 0.0 and float(intrinsics.fy) > 0.0


def _valid_pose(pose: Pose2D) -> bool:
    return all(
        math.isfinite(value) for value in (pose.x_m, pose.y_m, pose.yaw_rad)
    )


def _valid_extrinsics(extrinsics: CameraExtrinsics) -> bool:
    return all(
        math.isfinite(value)
        for value in (
            extrinsics.forward_m,
            extrinsics.left_m,
            extrinsics.height_m,
            extrinsics.yaw_rad,
            extrinsics.pitch_down_rad,
            extrinsics.roll_rad,
        )
    )
