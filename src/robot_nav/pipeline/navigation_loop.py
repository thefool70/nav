"""运行层：把底盘、语义感知与搜索核心连成完整的导航循环。

阅读顺序：run_navigation 总循环 → run_navigation_cycle 单周期 → 下方内部步骤。
单个周期的顺序固定为：

1. 读取一帧底盘数据。
2. 向感知模块取回已完成的分析结果（新增覆盖与目标线索）。
3. 推进搜索核心一次决策，得到显式请求的动作或外部能力请求。
4. 按请求提交扫描画面、定位物体或环视确认场景。
5. 记录决策与计时，再同步执行动作，把执行结果交回核心解释。
6. 总循环记录执行后的结果，判断退出条件。

本模块只负责编排：换点、遮蔽区域、跳过父节点、放弃目标线索都由搜索核心决定。
它不解析 ``debug`` 字符串来改变行为，只按 ``NavigationAction`` 的类型执行。
"""

from __future__ import annotations

from dataclasses import replace
from functools import partial
from time import monotonic
from typing import Any, Callable, Mapping, Optional

from robot_nav.interfaces.chassis import (
    ChassisInterface,
    KnownSpaceChassisInterface,
    MotionPathUnknownError,
    MotionBlockedError,
    MotionStalledError,
    RecoverableMotionError,
)
from robot_nav.interfaces.geometry import action_command
from robot_nav.interfaces.types import (
    ActionConstraint,
    ActionOutcome,
    ActionExecutionResult,
    NavigationAction,
    NavigationFrame,
    NavigationResult,
    NavigationStatus,
    SearchPhase,
    SearchState,
    TargetSearchGoal,
)
from robot_nav.navigation.exploration import FrameFrontierCache
from robot_nav.navigation.navigator import (
    apply_execution_result,
    navigate,
    receive_perception,
    target_handling_active,
)
from robot_nav.navigation.scan import prepare_scan_capture, record_scanned_direction
from robot_nav.navigation.target_search import (
    finish_scene_confirmation,
    plan_scene_turns,
    scene_turn,
    scene_turn_failure,
)
from robot_nav.perception.session import MAX_SNAPSHOTS, SemanticPerception
from robot_nav.recording.timing import TimingSpans, measure_stage
from robot_nav.recording.run_log import (
    NavigationRunLogger,
    record_decision,
    optional_callback,
    print_cycle,
    report_cycle_decision,
)

NavigationCycleCallback = Callable[[NavigationFrame, NavigationResult], None]


def run_navigation(
    chassis: ChassisInterface,
    goal: TargetSearchGoal,
    max_cycles: int,
    perception: SemanticPerception,
    *,
    on_cycle=None,
    debug_frontier: bool,
    run_logger: Optional[NavigationRunLogger] = None,
) -> int:
    """重复执行环境无关的单周期入口，直到完成、失败或达到上限。"""

    state = None
    cycle_index = 0
    decision_cycles = 0
    on_cycle = optional_callback(on_cycle, "导航可视化")
    while decision_cycles < max_cycles:
        cycle_index += 1
        if run_logger is not None:
            run_logger.log_cycle_start(cycle_index)
        cycle_callback = partial(
            record_decision, on_cycle=on_cycle, debug_frontier=debug_frontier,
            run_logger=run_logger, cycle_index=cycle_index,
        )
        result, submitted_scan = run_navigation_cycle(
            chassis,
            goal,
            state,
            perception,
            on_cycle=cycle_callback,
            on_timing=None if run_logger is None else run_logger.log_cycle_timing,
        )
        state = result.state
        if run_logger is not None:
            run_logger.log_cycle_result(cycle_index, result)
        print_cycle(cycle_index, result)

        if result.status is NavigationStatus.OK and state.phase is SearchPhase.WAITING_FOR_SEMANTICS:
            # 纯等待不计数。新提交扫描后立即等结果仍是一次决策，不能因反复失败无限重采。
            if submitted_scan:
                decision_cycles += 1
            if decision_cycles < max_cycles:
                perception.wait_for_result()
            continue
        decision_cycles += 1

        if state.phase is SearchPhase.COMPLETE:
            return 0
        if state.phase is SearchPhase.STOPPED:
            return 3
        if result.status in {
            NavigationStatus.NEEDS_SCAN_CAPTURE,
            NavigationStatus.NEEDS_OBJECT_LOCALIZATION,
            NavigationStatus.NEEDS_SCENE_CONFIRMATION,
        }:
            # 同帧再次决策产生的新感知请求交给下一帧。
            continue
        if state.phase is SearchPhase.FAILED or result.status is not NavigationStatus.OK:
            return 1

    print(f"达到最大导航决策周期数 {max_cycles}（不含队列等待），搜索尚未结束。")
    return 1


def run_navigation_cycle(
    chassis: ChassisInterface,
    goal: TargetSearchGoal,
    state: Optional[SearchState],
    perception: SemanticPerception,
    on_cycle: Optional[NavigationCycleCallback] = None,
    on_timing: Optional[Callable[[dict], None]] = None,
) -> tuple[NavigationResult, bool]:
    """返回执行反馈和本周期是否提交了新扫描，供总循环区分采集与纯等待。

    跨周期状态由 ``SearchState`` 显式传入和返回；后台任务与快照由感知模块管理。
    ``on_timing`` 在执行动作前接收本周期阶段计时，不包含运动时长。
    """
    started = monotonic()
    timings = [] if on_timing is not None else None
    with measure_stage(timings, "cycle.read_frame"):
        frame = chassis.read_frame()
    # 本周期补充感知后可能再次决策，复用同一帧的几何提取，避免重复计算。
    frontier_cache = FrameFrontierCache(frame)
    if timings is not None:
        timings.extend(frame.acquisition_timings)

    working_state = _prepare_state(frame, perception, state or SearchState())
    with measure_stage(timings, "cycle.navigate"):
        decision = navigate(frame, goal, working_state, timings=timings, frontier_cache=frontier_cache)
    # 核心只提出感知请求；运行层取得结果后，仍由核心决定下一步。
    if decision.status in (NavigationStatus.NEEDS_OBJECT_LOCALIZATION,
                            NavigationStatus.NEEDS_SCENE_CONFIRMATION):
        chassis.stop()  # 历史定位和环视前，先确认上一次动作已经停止。
    submitted_scan = decision.status is NavigationStatus.NEEDS_SCAN_CAPTURE
    with measure_stage(timings, "cycle.supply_perception"):
        decision = _supply_perception(frame, goal, decision, perception,
            timings=timings, frontier_cache=frontier_cache,
        )
    if decision.status is NavigationStatus.NEEDS_SCENE_CONFIRMATION:
        chassis.stop()
        _sync_perception_pause(decision.state, perception)
        frame, decision = _confirm_scene_at_target(chassis, frame, goal, decision, perception,
                                                  on_cycle=on_cycle)
    _sync_perception_pause(decision.state, perception)
    decision = _merge_perception_diagnostics(decision, perception)

    report_cycle_decision(frame, decision, started, timings,
                          on_cycle=on_cycle, on_timing=on_timing)
    # 先记录将要执行的决策，再同步运动；可恢复失败在返回前交给核心解释。
    return _execute_action(chassis, decision, frame), submitted_scan


def _confirm_scene_at_target(chassis, frame, goal, decision, perception, *, on_cycle):
    """每个方向先拍一张再转向，结束时回到原朝向，只提交一次环视合图。"""
    state = decision.state
    clue = state.active_target_clue
    headings = plan_scene_turns(frame, max_views=MAX_SNAPSHOTS)
    map_id = frame.obstacle_map.frame_id
    views = []
    for index, heading in enumerate(headings, 1):
        views.append(perception.capture_scene_view(frame, index))
        perception.check_scene_snapshot_budget(views)

        turn = scene_turn(state, frame.pose, heading, index, len(headings))
        if on_cycle is not None:
            on_cycle(frame, turn)
        executed = _execute_action(chassis, turn, frame)
        if executed.state.phase is not SearchPhase.CONFIRMING_SCENE:
            return frame, executed
        frame = chassis.read_frame()
        failure = scene_turn_failure(state, frame, map_id, heading)
        if failure is not None:
            return frame, failure

    chassis.stop()
    analysis = perception.confirm_scene(views, goal, clue)
    if analysis.found is None:
        raise RuntimeError(analysis.error or "环视场景确认失败，未获得有效判断")
    confirmed = perception.scene_confirmed(analysis)
    if analysis.found is False:
        perception.reject_scene_objects(views, frame)
    return frame, finish_scene_confirmation(state, confirmed,
        clue_id=clue.clue_id, class_text=clue.class_text,
        interaction_id=analysis.interaction_id, scene_found=analysis.found,
        scene_confidence=analysis.confidence, view_count=len(views))


def _prepare_state(
    frame: NavigationFrame,
    perception: SemanticPerception,
    state: SearchState,
) -> SearchState:
    """取回后台结果并同步感知计数；返回给核心作为本周期输入的显式状态。"""
    observed_views = perception.begin_cycle(frame)
    clue = perception.take_target_clue(frame.obstacle_map.frame_id, busy=target_handling_active(state))
    pending, pending_views = perception.pending_counts()
    working_state = receive_perception(state, observed_views,
        pending=pending, pending_views=pending_views, clue=clue)
    _sync_perception_pause(working_state, perception)
    return working_state


def _supply_perception(
    frame: NavigationFrame,
    goal: TargetSearchGoal,
    decision: NavigationResult,
    perception: SemanticPerception,
    *,
    timings: Optional[TimingSpans] = None,
    frontier_cache: Optional[FrameFrontierCache] = None,
) -> NavigationResult:
    """按本周期请求补充一次定位或采集，拿到结果后在同一帧内继续决策。"""
    if decision.status is NavigationStatus.NEEDS_OBJECT_LOCALIZATION:
        clue = decision.state.active_target_clue
        if clue is None:
            return decision
        with measure_stage(timings, "observer.localize_object"):
            localization = perception.localize_object(frame, clue)
        return navigate(frame, goal, decision.state, object_localization=localization,
            timings=timings, frontier_cache=frontier_cache,
        )

    if decision.status is NavigationStatus.NEEDS_SCAN_CAPTURE:
        _sync_perception_pause(decision.state, perception)
        return _capture_scan_direction(frame, decision, perception,
            timings=timings, frontier_cache=frontier_cache,
        )

    return decision


def _execute_action(
    chassis: ChassisInterface,
    decision: NavigationResult,
    frame: NavigationFrame,
) -> NavigationResult:
    """同步执行动作并交回执行结果，由核心处理可恢复失败。"""
    action = decision.action
    if decision.status is not NavigationStatus.OK or action is None:
        chassis.stop()
        return decision

    try:
        _send(chassis, action, frame)
    except (MotionStalledError, MotionPathUnknownError, RecoverableMotionError) as exc:
        if isinstance(exc, MotionPathUnknownError):
            execution = ActionExecutionResult(ActionOutcome.PATH_UNKNOWN, str(exc),
                rejected_path_world_xy=exc.path_world_xy,
                unknown_length_m=exc.unknown_length_m, limit_m=exc.limit_m,
                total_path_length_m=exc.total_path_length_m)
        elif isinstance(exc, MotionBlockedError):
            execution = ActionExecutionResult(ActionOutcome.PATH_BLOCKED, str(exc))
        else:
            execution = ActionExecutionResult(
                ActionOutcome.STALLED if isinstance(exc, MotionStalledError)
                else ActionOutcome.INTERRUPTED, str(exc))
        recovered = apply_execution_result(decision, execution)
        if recovered is None:
            raise
        return recovered
    return apply_execution_result(decision, ActionExecutionResult(ActionOutcome.SUCCEEDED))


def _sync_perception_pause(state, perception):
    """按目标处理状态及排队线索暂停或恢复模型队列。"""
    perception.pause_for_target_handling(
        target_handling_active(state) or perception.has_target_clues(),
    )


def _capture_scan_direction(
    frame: NavigationFrame,
    decision: NavigationResult,
    perception: SemanticPerception,
    *,
    timings: Optional[TimingSpans] = None,
    frontier_cache: Optional[FrameFrontierCache] = None,
) -> NavigationResult:
    """导航冻结当前帧的扫描覆盖，感知接纳后才推进扫描。"""
    state = decision.state
    with measure_stage(timings, "observer.capture_scan"):
        coverage = prepare_scan_capture(
            frame, state, timings=timings, frontier_cache=frontier_cache,
        )
        perception.submit_scan(frame, coverage=coverage)
    pending, pending_views = perception.pending_counts()
    state = receive_perception(state, pending=pending, pending_views=pending_views)
    return record_scanned_direction(frame, state, coverage,
        timings=timings, frontier_cache=frontier_cache,
    )


def _merge_perception_diagnostics(
    decision: NavigationResult,
    perception: SemanticPerception,
) -> NavigationResult:
    """把观测器诊断并入日志详情；仅用于解释与记录，不参与决策。"""
    details: Mapping[str, Any] = perception.diagnostics()
    return replace(decision, debug=replace(decision.debug, details={**decision.debug.details, **details}))


def _send(chassis: ChassisInterface, action: NavigationAction, frame: NavigationFrame) -> None:
    """按动作类型与约束选择已校验的已知空间移动或直接相对移动。"""
    command = action_command(action, frame.pose)
    if command is None:
        raise RecoverableMotionError("动作缺少相对移动量。")
    if action.constraint is ActionConstraint.REQUIRE_KNOWN_PATH:
        if not isinstance(chassis, KnownSpaceChassisInterface):
            raise RuntimeError("Adapter 不支持动作要求的未知路径检查，不能降级执行")
        # 所有受约束动作都用决策时的地图检查路径，用同帧位姿固定世界目标。
        chassis.send_relative_pose_in_known_space(command, frame.obstacle_map, reference_pose=frame.pose)
    else:
        # 没有已知区约束的动作（如扫描转向）走普通同步执行接口。
        chassis.send_relative_pose(command)


__all__ = ["NavigationCycleCallback", "run_navigation", "run_navigation_cycle"]
