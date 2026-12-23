"""扫描：规划观察朝向、推进转向与采集请求，计算并复用视觉覆盖。

从 continue_scanning 规划方向，prepare_scan_capture 计算本帧覆盖。
运行层取得该方向视频结果后，record_scanned_direction 登记覆盖并推进扫描。"""

from __future__ import annotations

import math
from bisect import bisect_right
from dataclasses import replace
from typing import Iterable, Sequence, Tuple

from robot_nav.interfaces.geometry import (
    WorldPoint,
    camera_world_position,
    grid_cell_center_to_world,
    horizontal_camera_view,
    shortest_turn_to_heading,
    wrap_angle,
    world_point_key,
    world_point_to_robot,
    world_to_nearest_grid_cell,
)
from robot_nav.interfaces.types import (
    ActionKind,
    ActionPurpose,
    Grid,
    NavigationAction,
    NavigationFrame,
    NavigationResult,
    NavigationStatus,
    ObservationView,
    ObstacleMap,
    RelativePoseCommand,
    SearchPhase,
    SearchState,
    result,
)
from robot_nav.navigation.exploration import (
    refresh_frontier_regions,
    select_exploration_target,
    tried_candidate_points,
    wait_for_semantics_or_finish,
)
from robot_nav.navigation.frontiers import DecisionContext, FrontierExtraction
from robot_nav.navigation.scan_state import reset_scan_after_move, scan_coverage_details
from robot_nav.recording.timing import measure_stage


TURN_TOLERANCE_RAD = math.radians(5.0)
SMALL_FRONTIER_EXTRA_TURN_RAD = math.radians(90.0)
HEADING_BIN_RAD = math.radians(2.0)
OBSERVATION_RANGE_M = 4.0
OBSERVATION_SPACING_M = 0.25
MIN_OBSERVATION_DISTANCE_M = 0.5
VIEW_EDGE_MARGIN_RAD = math.radians(5.0)
VIEWPOINT_CHANGE_RAD = math.radians(30.0)
DEPTH_MARGIN_M = 0.10
SAME_POSITION_REUSE_M = 0.10


# 扫描推进与采集确认


def continue_scanning(
    cycle: DecisionContext,
    state: SearchState,
) -> NavigationResult:
    """每轮都按未观察的局部 Frontier 扫描；没有待查方向时采集当前画面。"""
    frame = cycle.frame
    planning_details = {}
    if not state.scan_headings_world_rad:
        try:
            state, frontiers = refresh_frontier_regions(cycle, state)
            local_points = frontier_observation_points(frame, frontiers.boundary_cells)
            pending = unobserved_observation_points(
                local_points, frame, state.observed_views,
            )
            points, headings = _plan_frontier_scan(frame, frontiers, pending)
            # 本轮跳过的小前沿不能单独唤醒等待，否则会在原地反复检查正前方。
            if state.phase is SearchPhase.WAITING_FOR_SEMANTICS:
                if not frontiers.candidates and not points:
                    return wait_for_semantics_or_finish(state)
                state = reset_scan_after_move(state)
        except ValueError as exc:
            return result(
                NavigationStatus.MISSING_DATA, state, "scan.plan",
                f"无法规划待检查视角：{exc}",
            )
        planning_details = {
            "frontier_move_candidate_count": len(frontiers.candidates),
            "frontier_scan_cell_count": len(frontiers.boundary_cells),
        }
        state = replace(
            state, phase=SearchPhase.SCANNING,
            scan_headings_world_rad=headings, scan_views=(),
            scan_observation_points=points, scan_local_point_count=len(local_points),
            scan_skipped_point_count=len(pending) - len(points),
        )

    # 本周期只请求转向或采集；采集完成后由 record_scanned_direction 推进扫描。
    scan_index = len(state.scan_views)
    target_heading = state.scan_headings_world_rad[scan_index]
    relative_turn = shortest_turn_to_heading(frame.pose.yaw_rad, target_heading)
    details = {
        **scan_coverage_details(state),
        "scan_index": scan_index,
        "scan_heading_count": len(state.scan_headings_world_rad),
        "scan_mode": "frontier" if state.scan_observation_points else "current_view",
        "target_heading_world_rad": target_heading,
        "checked_view_count": len(state.observed_views),
        **planning_details,
    }
    if abs(relative_turn) > TURN_TOLERANCE_RAD:
        return result(
            NavigationStatus.OK,
            state,
            "scan.turn",
            "转向下一个扫描方向。",
            NavigationAction(
                ActionKind.TURN_IN_PLACE,
                command=RelativePoseCommand(yaw_rad=relative_turn),
                purpose=ActionPurpose.SCAN_TURN,
            ),
            details,
        )
    return result(
        NavigationStatus.NEEDS_SCAN_CAPTURE, state, "scan.capture",
        "扫描方向已对齐，等待当前视角的视频结果。",
        details=details,
    )


def prepare_scan_capture(
    cycle: DecisionContext,
    state: SearchState,
) -> ObservationView:
    """合并扫描计划中的观察点和拍摄时的可见边界，不修改移动候选或区域历史。"""
    frame = cycle.frame
    tried_points = tried_candidate_points(state.observation_history)
    with measure_stage(cycle.timings, "snapshot.frontier_preview"):
        frontiers = cycle.frontiers(tried_points)
    with measure_stage(cycle.timings, "snapshot.observation_points"):
        points = frontier_observation_points(frame, frontiers.boundary_cells)
    with measure_stage(cycle.timings, "snapshot.coverage"):
        # 计划开始时冻结的观察点也要登记，即使转向后当前边界已变化。
        return capture_observation_view(
            frame, observation_points=state.scan_observation_points + points,
        )


def record_scanned_direction(
    cycle: DecisionContext,
    state: SearchState,
    captured_view: ObservationView,
) -> NavigationResult:
    """只登记已完成推理的实际视角。重复读取同一帧不增加覆盖历史。"""
    history = state.observed_views
    if not history or captured_view.timestamp_s != history[-1].timestamp_s:
        history = history + (captured_view,)
    scanned_state = replace(state, scan_views=state.scan_views + (captured_view,), observed_views=history)
    if len(scanned_state.scan_views) < len(state.scan_headings_world_rad):
        return continue_scanning(cycle, scanned_state)
    # 选点、回退或结束都会清空本轮计划，先把实际扫描统计交给日志。
    decision = select_exploration_target(cycle, scanned_state)
    details = {**decision.debug.details, **scan_coverage_details(scanned_state)}
    return replace(decision, debug=replace(decision.debug, details=details))


def recover_scan_turn(state: SearchState, reason: str) -> NavigationResult:
    """转向已停止后按下一帧真实朝向重建剩余观察，不假装该方向已检查。"""
    return result(
        NavigationStatus.OK, reset_scan_after_move(state), "motion.scan_recovered",
        "本方向未完成观察，按实际朝向和已有观察记录重新规划。",
        details={"reason": str(reason)},
    )


# 观察朝向规划


def _plan_frontier_scan(
    frame: NavigationFrame, frontiers: FrontierExtraction, pending: Tuple[WorldPoint, ...],
) -> Tuple[Tuple[WorldPoint, ...], Tuple[float, ...]]:
    """先覆盖大前沿，再按与当前视向的夹角从小到大尝试加入小片。"""
    current_heading = frame.pose.yaw_rad
    if not pending:
        return (), (current_heading,)
    camera_offset, horizontal_fov = horizontal_camera_view(frame)
    origin = camera_world_position(frame)
    if not all(math.isfinite(value) for value in (*origin, current_heading)):
        raise ValueError("扫描需要有限的相机位置与底盘朝向")
    effective_fov = max(
        horizontal_fov / 2.0,
        horizontal_fov - 2.0 * VIEW_EDGE_MARGIN_RAD - HEADING_BIN_RAD,
    )
    current_camera_heading = wrap_angle(current_heading + camera_offset)
    bearings = {
        p: round(_bearing(origin, p) / HEADING_BIN_RAD) * HEADING_BIN_RAD for p in pending
    }
    required = []
    small_groups = {}
    for point in pending:
        cell = world_to_nearest_grid_cell(point, frame.obstacle_map)
        group_id = frontiers.small_group_by_cell.get(cell)
        if group_id is None:
            required.append(point)
        else:
            small_groups.setdefault(group_id, []).append(point)

    def plan(points: Sequence[WorldPoint]) -> Tuple[float, ...]:
        headings = {bearings[p] for p in points}
        if all(abs(wrap_angle(h - current_camera_heading)) <= effective_fov / 2 for h in headings):
            return (current_heading,)
        return _fewest_covering_robot_headings(
            sorted({h % (2 * math.pi) for h in headings}),
            current_heading, camera_offset, effective_fov,
        )

    def turn_to_group(group: Sequence[WorldPoint]) -> float:
        return min(abs(wrap_angle(bearings[p] - current_camera_heading)) for p in group)

    headings = plan(required) if required else ()
    selected = list(required)
    # 额外转角按整轮累计。已经能看到的小片不改变计划，也不重新居中。
    limit = _total_turn_distance(headings, current_heading) + SMALL_FRONTIER_EXTRA_TURN_RAD
    for group in sorted(small_groups.values(), key=turn_to_group):
        missing = [
            p for p in group
            if not any(abs(wrap_angle(bearings[p] - h - camera_offset)) <= effective_fov / 2
                       for h in headings)
        ]
        trial = headings
        if missing:
            trial = _order_by_nearest_turn(headings + plan(missing), current_heading)
        if _total_turn_distance(trial, current_heading) <= limit + 1e-12:
            selected.extend(group)
            headings = trial
    return tuple(selected), headings or (current_heading,)


# 局部可见性与覆盖复用


def frontier_observation_points(
    frame: NavigationFrame,
    frontier_cells: Iterable[Tuple[int, int]],
) -> Tuple[WorldPoint, ...]:
    """将边界格转换为局部可见的观察点，不判断它们能否作为移动目标。

    扫描传入移动筛选前的完整边界；距离和地图遮挡仍限制可观察范围。
    """
    origin = camera_world_position(frame)
    points = {
        grid_cell_center_to_world(row, col, frame.obstacle_map)
        for row, col in frontier_cells
    }
    return tuple(
        point for point in sorted(points)
        if 0.10 < math.dist(origin, point) <= OBSERVATION_RANGE_M
        and _has_map_line_of_sight(frame.obstacle_map, origin, point)
    )


def unobserved_observation_points(
    points: Sequence[WorldPoint],
    frame: NavigationFrame,
    views: Sequence[ObservationView],
) -> Tuple[WorldPoint, ...]:
    """复用已检查的同一区域；明显换角度或走近后允许重新检查。"""
    origin = camera_world_position(frame)
    coverage = {}
    checked_directions = set()
    for view in views:
        for point in view.visible_world_xy:
            coverage.setdefault(world_point_key(point), []).append(view)
        # 同一位置已经检查过此视锥，无需为仍被遮挡的点重复拍摄。
        # 新露出的点不在旧视锥的地图可见点列表中，仍然会补查。
        if math.dist(_view_origin(view), origin) <= SAME_POSITION_REUSE_M:
            checked_directions.update(world_point_key(point) for point in view.map_visible_world_xy)
    return tuple(
        point for point in points
        if world_point_key(point) not in checked_directions
        and not any(_similar_viewpoint(point, origin, view) for view in coverage.get(world_point_key(point), ()))
    )


def capture_observation_view(
    frame: NavigationFrame,
    *,
    observation_points: Sequence[WorldPoint],
) -> ObservationView:
    """用视频推理帧的位姿、内外参和深度计算实际可见范围。"""
    camera_center_offset_rad, horizontal_fov_rad = horizontal_camera_view(frame)
    origin = camera_world_position(frame)
    heading = frame.pose.yaw_rad + camera_center_offset_rad
    depth_available = _aligned_depth_available(frame)
    map_points = _local_coverage_points(frame)
    # Frontier 格心未必落在固定采样网格上，显式记录才能按同一点复用检查结果。
    map_points.update(
        point for point in observation_points
        if 0.10 < math.dist(origin, point) <= OBSERVATION_RANGE_M
        and _has_map_line_of_sight(frame.obstacle_map, origin, point)
    )
    in_view = tuple(
        point for point in sorted(map_points)
        if abs(wrap_angle(_bearing(origin, point) - heading))
        <= max(0.0, horizontal_fov_rad / 2.0 - VIEW_EDGE_MARGIN_RAD)
    )
    visible = ()
    if depth_available:
        visible = tuple(
            point for point in in_view if _depth_supports_point(frame, point)
        )
    return ObservationView(
        pose=frame.pose,
        camera_heading_world_rad=heading,
        horizontal_fov_rad=horizontal_fov_rad,
        timestamp_s=frame.timestamp_s,
        camera_world_xy=origin,
        visible_world_xy=visible,
        map_visible_world_xy=in_view,
        depth_coverage_available=depth_available,
    )


# 内部朝向与覆盖计算


def _fewest_covering_robot_headings(
    circular_headings: Sequence[float],
    current_heading: float,
    camera_offset: float,
    field_of_view: float,
) -> Tuple[float, ...]:
    """尝试从每个目标方向切开圆周，保留视角最少的覆盖方案。"""
    full_turn = 2.0 * math.pi
    doubled_headings = tuple(circular_headings) + tuple(
        heading + full_turn for heading in circular_headings
    )
    best_headings = ()
    best_key = None
    point_count = len(circular_headings)
    for first_index in range(point_count):
        stop_index = first_index + point_count
        group_start = first_index
        camera_headings = []
        while group_start < stop_index:
            group_end = bisect_right(
                doubled_headings,
                doubled_headings[group_start] + field_of_view + 1e-12,
                group_start + 1,
                stop_index,
            ) - 1
            camera_headings.append(
                (doubled_headings[group_start] + doubled_headings[group_end])
                / 2.0
            )
            group_start = group_end + 1

        robot_headings = tuple(
            wrap_angle(camera_heading - camera_offset)
            for camera_heading in camera_headings
        )
        ordered_headings = _order_by_nearest_turn(
            robot_headings, current_heading
        )
        plan_key = (
            len(ordered_headings),
            _total_turn_distance(ordered_headings, current_heading),
            ordered_headings,
        )
        if best_key is None or plan_key < best_key:
            best_key = plan_key
            best_headings = ordered_headings
    return best_headings


def _order_by_nearest_turn(
    headings: Tuple[float, ...], current_heading: float
) -> Tuple[float, ...]:
    """每次优先选择转角最小的剩余朝向，减少无关往返旋转。"""
    remaining = list(headings)
    ordered = []
    reference_heading = current_heading
    while remaining:
        nearest_index = min(
            range(len(remaining)),
            key=lambda index: (
                abs(shortest_turn_to_heading(reference_heading, remaining[index])),
                remaining[index],
            ),
        )
        reference_heading = remaining.pop(nearest_index)
        ordered.append(reference_heading)
    return tuple(ordered)


def _total_turn_distance(
    headings: Tuple[float, ...], current_heading: float
) -> float:
    """返回依次执行扫描朝向时的累计绝对转角。"""
    total_turn = 0.0
    reference_heading = current_heading
    for heading in headings:
        total_turn += abs(shortest_turn_to_heading(reference_heading, heading))
        reference_heading = heading
    return total_turn


def _local_coverage_points(frame: NavigationFrame) -> set[WorldPoint]:
    """采样当前图像可记录的局部覆盖；这些点本身不用于发起扫描。"""
    origin = camera_world_position(frame)
    spacing = OBSERVATION_SPACING_M
    points = set()
    for ix in range(
        math.ceil((origin[0] - OBSERVATION_RANGE_M) / spacing),
        math.floor((origin[0] + OBSERVATION_RANGE_M) / spacing) + 1,
    ):
        for iy in range(
            math.ceil((origin[1] - OBSERVATION_RANGE_M) / spacing),
            math.floor((origin[1] + OBSERVATION_RANGE_M) / spacing) + 1,
        ):
            point = (ix * spacing, iy * spacing)
            distance = math.dist(origin, point)
            if (
                MIN_OBSERVATION_DISTANCE_M <= distance <= OBSERVATION_RANGE_M
                and _has_map_line_of_sight(frame.obstacle_map, origin, point)
            ):
                points.add(point)
    # 记录首层未知边界的覆盖，后续地图公开时可复用；不推测边界后方可见。
    points.update(_visible_unknown_boundary_points(frame.obstacle_map, origin))
    return points


def _visible_unknown_boundary_points(
    obstacle_map: ObstacleMap, origin: WorldPoint,
) -> Tuple[WorldPoint, ...]:
    """返回视线能到达的首层未知格，仅用于当前图像的覆盖记录。"""
    grid = obstacle_map.occupancy
    row, col = world_to_nearest_grid_cell(origin, obstacle_map)
    radius = math.ceil(OBSERVATION_RANGE_M / obstacle_map.resolution_m) + 1
    points = []
    for r in range(max(0, row - radius), min(len(grid), row + radius + 1)):
        for c in range(max(0, col - radius), min(len(grid[0]), col + radius + 1)):
            if grid[r][c] is not None or not any(
                _free_cell(grid, neighbor)
                for neighbor in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1))
            ):
                continue
            point = grid_cell_center_to_world(r, c, obstacle_map)
            if (
                0.10 < math.dist(origin, point) <= OBSERVATION_RANGE_M
                and _has_map_line_of_sight(obstacle_map, origin, point)
            ):
                points.append(point)
    return tuple(points)


def _has_map_line_of_sight(
    obstacle_map: ObstacleMap, origin: WorldPoint, target: WorldPoint,
) -> bool:
    """只允许视线穿过已知自由格；终点障碍可观察，禁止穿过对角墙角。"""
    grid = obstacle_map.occupancy
    start = world_to_nearest_grid_cell(origin, obstacle_map)
    end = world_to_nearest_grid_cell(target, obstacle_map)
    if not (0 <= end[0] < len(grid) and 0 <= end[1] < len(grid[0])):
        return False
    steps = max(1, math.ceil(math.dist(origin, target) / (obstacle_map.resolution_m / 2.0)))
    previous = start
    for index in range(1, steps + 1):
        fraction = index / steps
        cell = world_to_nearest_grid_cell((
            origin[0] + (target[0] - origin[0]) * fraction,
            origin[1] + (target[1] - origin[1]) * fraction,
        ), obstacle_map)
        if cell[0] != previous[0] and cell[1] != previous[1]:
            if not all(_free_cell(grid, side) for side in (
                (previous[0], cell[1]), (cell[0], previous[1]),
            )):
                return False
        if cell == end:
            return True
        if cell != start and not _free_cell(grid, cell):
            return False
        previous = cell
    return True


def _free_cell(grid: Grid, cell: Tuple[int, int]) -> bool:
    row, col = cell
    if not (0 <= row < len(grid) and 0 <= col < len(grid[0])):
        return False
    value = grid[row][col]
    return value is not None and value <= 0.5


def _view_origin(view: ObservationView) -> WorldPoint:
    return view.camera_world_xy or (view.pose.x_m, view.pose.y_m)


def _bearing(origin: WorldPoint, point: WorldPoint) -> float:
    return math.atan2(point[1] - origin[1], point[0] - origin[0])


def _similar_viewpoint(point: WorldPoint, origin: WorldPoint, view: ObservationView) -> bool:
    previous = _view_origin(view)
    angle_change = abs(wrap_angle(_bearing(previous, point) - _bearing(origin, point)))
    previous_distance = math.dist(previous, point)
    distance = math.dist(origin, point)
    # 显著接近后，原本很小的物体可能变得可辨认；不能仅因坐标曾覆盖而跳过。
    return (
        angle_change <= VIEWPOINT_CHANGE_RAD
        and previous_distance <= max(distance * 1.5, distance + 0.5)
    )


def _aligned_depth_available(frame: NavigationFrame) -> bool:
    """检查 RGB 与深度的尺寸及可用内参；实际深度对齐由 Adapter 保证。"""
    depth, rgb, intrinsics = frame.depth, frame.rgb, frame.camera_intrinsics
    if depth is None or rgb is None or intrinsics is None:
        return False
    height = len(depth)
    width = len(depth[0]) if height else 0
    return (
        height > 0 and width > 0 and len(rgb) == height
        and all(len(row) == width for row in depth)
        and all(len(row) == width for row in rgb)
        and all(math.isfinite(float(value)) for value in (
            intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy,
        ))
        and intrinsics.fx > 0.0 and intrinsics.fy > 0.0
    )


def _depth_supports_point(frame: NavigationFrame, point: WorldPoint) -> bool:
    """在相机高度及其上下 0.25 m 投影采样；任一高度被深度遮挡则不登记覆盖。"""
    intrinsics = frame.camera_intrinsics
    depth = frame.depth
    extrinsics = frame.camera_extrinsics_in_robot
    forward, left = world_point_to_robot(point, frame.pose)
    forward -= extrinsics.forward_m
    left -= extrinsics.left_m
    cyaw, syaw = math.cos(extrinsics.yaw_rad), math.sin(extrinsics.yaw_rad)
    pitched_forward = cyaw * forward + syaw * left
    rolled_left = -syaw * forward + cyaw * left
    cp, sp = math.cos(extrinsics.pitch_down_rad), math.sin(extrinsics.pitch_down_rad)
    cr, sr = math.cos(extrinsics.roll_rad), math.sin(extrinsics.roll_rad)
    for up in (-0.25, 0.0, 0.25):
        camera_forward = cp * pitched_forward - sp * up
        rolled_up = sp * pitched_forward + cp * up
        camera_left = cr * rolled_left - sr * rolled_up
        camera_up = sr * rolled_left + cr * rolled_up
        if camera_forward <= 0.0:
            return False
        col = round(intrinsics.cx - intrinsics.fx * camera_left / camera_forward)
        row = round(intrinsics.cy - intrinsics.fy * camera_up / camera_forward)
        if not (1 <= row < len(depth) - 1 and 1 <= col < len(depth[0]) - 1):
            return False
        for dy, dx in ((0, 0), (-1, 0), (1, 0), (0, -1), (0, 1)):
            value = depth[row + dy][col + dx]
            if value is None:
                return False
            if (
                not math.isfinite(value) or value <= 0.0
                or camera_forward > value + DEPTH_MARGIN_M
            ):
                return False
    return True
