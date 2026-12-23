"""运行循环负责取帧、补充感知、同步执行和记录。搜索核心决定下一步并解释失败。"""

from __future__ import annotations

from dataclasses import replace
from functools import partial
from time import monotonic
from typing import Callable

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
from robot_nav.navigation.frontiers import DecisionContext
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
from robot_nav.perception.temporal import WINDOW_SIZE
from robot_nav.recording.timing import measure_stage
from robot_nav.recording.run_log import (
    NavigationRunLogger,
    record_decision,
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
    on_cycle,
    debug_frontier: bool,
    run_logger: NavigationRunLogger,
) -> int:
    """逐帧运行。纯等待不计入决策上限，提交扫描后进入等待仍算一次决策。"""
    state = SearchState()
    cycle_index = 0
    decision_cycles = 0
    record = partial(
        record_decision,
        on_cycle=on_cycle,
        debug_frontier=debug_frontier,
        run_logger=run_logger,
    )
    while decision_cycles < max_cycles:
        cycle_index += 1
        run_logger.log_cycle_start(cycle_index)
        result, submitted_scan = run_navigation_cycle(
            chassis, goal, state, perception,
            on_cycle=record, on_timing=run_logger.log_cycle_timing,
        )
        state = result.state
        run_logger.log_cycle_result(result)
        print_cycle(cycle_index, result)

        waiting = result.status is NavigationStatus.OK and state.phase is SearchPhase.WAITING_FOR_SEMANTICS
        if not waiting or submitted_scan:
            decision_cycles += 1
        if waiting:
            if decision_cycles < max_cycles:
                perception.wait_for_result()
            continue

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
    state: SearchState,
    perception: SemanticPerception,
    *,
    on_cycle: NavigationCycleCallback,
    on_timing: Callable[[dict], None],
) -> tuple[NavigationResult, bool]:
    """读一帧，完成决策并同步执行。返回执行反馈及本周期是否提交了扫描。"""
    started = monotonic()
    timings = []
    with measure_stage(timings, "cycle.read_frame"):
        frame = chassis.read_frame()
    timings.extend(frame.acquisition_timings)
    cycle = DecisionContext(frame, timings)
    state = _prepare_state(frame, perception, state)
    with measure_stage(timings, "cycle.navigate"):
        decision = navigate(cycle, goal, state)

    # 历史定位和环视前必须结束上一动作。扫描则在感知接纳后才推进。
    submitted_scan = decision.status is NavigationStatus.NEEDS_SCAN_CAPTURE
    if decision.status is NavigationStatus.NEEDS_OBJECT_LOCALIZATION:
        chassis.stop()
    with measure_stage(timings, "cycle.supply_perception"):
        decision = _supply_perception(chassis, cycle, goal, decision, perception)
    if decision.status is NavigationStatus.NEEDS_SCENE_CONFIRMATION:
        chassis.stop()
        _sync_perception_pause(decision.state, perception)
        frame, decision = _confirm_scene_at_target(
            chassis, frame, goal, decision, perception, on_cycle=on_cycle,
        )
    _sync_perception_pause(decision.state, perception)
    decision = _merge_perception_diagnostics(decision, perception)

    report_cycle_decision(frame, decision, started, timings,
                          on_cycle=on_cycle, on_timing=on_timing)
    # 先记录将要执行的决策，再同步运动；可恢复失败在返回前交给核心解释。
    return _execute_action(chassis, decision, frame), submitted_scan


def _confirm_scene_at_target(chassis, frame, goal, decision, perception, *, on_cycle):
    """每个方向先连拍再转向，转回原朝向后每个方向只计一票。"""
    state = decision.state
    clue = state.active_target_clue
    headings = plan_scene_turns(frame, max_views=MAX_SNAPSHOTS)
    map_id = frame.obstacle_map.frame_id
    views = []
    for index, heading in enumerate(headings, 1):
        samples = chassis.read_camera_burst(WINDOW_SIZE)
        views.append(perception.capture_scene_view(frame, index, samples))
        perception.check_scene_snapshot_budget(views)

        turn = scene_turn(state, frame.pose, heading, index, len(headings))
        on_cycle(frame, turn)
        executed = _execute_action(chassis, turn, frame)
        if executed.state.phase is not SearchPhase.CONFIRMING_SCENE:
            return frame, executed
        frame = chassis.read_frame()
        failure = scene_turn_failure(state, frame, map_id, heading)
        if failure is not None:
            return frame, failure

    chassis.stop()
    vote = perception.confirm_scene(views, goal, clue)
    if vote.rejected:
        perception.reject_scene_objects(views, frame)
    return frame, finish_scene_confirmation(
        state, vote.confirmed,
        clue_id=clue.clue_id, class_text=clue.class_text,
        view_count=len(views), valid_votes=vote.valid_votes, target_votes=vote.target_votes,
        scene_confirmed=vote.confirmed, scene_rejected=vote.rejected,
    )


def _prepare_state(
    frame: NavigationFrame,
    perception: SemanticPerception,
    state: SearchState,
) -> SearchState:
    """取回后台结果并同步感知计数；返回给核心作为本周期输入的显式状态。"""
    observed_views = perception.begin_cycle(frame)
    clue = perception.take_target_clue(frame.obstacle_map.frame_id, busy=target_handling_active(state))
    pending, pending_views = perception.pending_counts()
    working_state = receive_perception(
        state, observed_views, pending=pending, pending_views=pending_views, clue=clue,
    )
    _sync_perception_pause(working_state, perception)
    return working_state


def _supply_perception(
    chassis: ChassisInterface,
    cycle: DecisionContext,
    goal: TargetSearchGoal,
    decision: NavigationResult,
    perception: SemanticPerception,
) -> NavigationResult:
    """补充一次历史定位或扫描，复用本帧的地图与几何结果。"""
    state = decision.state
    if decision.status is NavigationStatus.NEEDS_OBJECT_LOCALIZATION:
        with measure_stage(cycle.timings, "observer.localize_object"):
            localization = perception.localize_object(cycle.frame, state.active_target_clue)
        return navigate(cycle, goal, state, object_localization=localization)

    if decision.status is NavigationStatus.NEEDS_SCAN_CAPTURE:
        _sync_perception_pause(state, perception)
        with measure_stage(cycle.timings, "observer.capture_scan"):
            coverage = prepare_scan_capture(cycle, state)
            samples = chassis.read_camera_burst(WINDOW_SIZE)
            perception.submit_scan(cycle.frame, samples, coverage=coverage)
        pending, pending_views = perception.pending_counts()
        state = receive_perception(state, pending=pending, pending_views=pending_views)
        return record_scanned_direction(cycle, state, coverage)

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
    except (MotionStalledError, RecoverableMotionError) as exc:
        recovered = apply_execution_result(decision, _motion_failure(exc))
        if recovered is None:
            raise
        return recovered
    return apply_execution_result(decision, ActionExecutionResult(ActionOutcome.SUCCEEDED))


def _motion_failure(exc: RuntimeError) -> ActionExecutionResult:
    """将底盘已确认停止的可恢复错误转为搜索核心使用的动作反馈。"""
    if isinstance(exc, MotionPathUnknownError):
        return ActionExecutionResult(
            ActionOutcome.PATH_UNKNOWN, str(exc),
            rejected_path_world_xy=exc.path_world_xy,
            unknown_length_m=exc.unknown_length_m,
            limit_m=exc.limit_m,
            total_path_length_m=exc.total_path_length_m,
        )
    if isinstance(exc, MotionBlockedError):
        return ActionExecutionResult(ActionOutcome.PATH_BLOCKED, str(exc))
    if isinstance(exc, MotionStalledError):
        return ActionExecutionResult(ActionOutcome.STALLED, str(exc))
    return ActionExecutionResult(ActionOutcome.INTERRUPTED, str(exc))


def _sync_perception_pause(state, perception):
    """按目标处理状态及排队线索暂停或恢复模型队列。"""
    perception.pause_for_target_handling(
        target_handling_active(state) or perception.has_target_clues(),
    )


def _merge_perception_diagnostics(
    decision: NavigationResult,
    perception: SemanticPerception,
) -> NavigationResult:
    """把观测器诊断并入日志详情；仅用于解释与记录，不参与决策。"""
    details = {**decision.debug.details, **perception.diagnostics()}
    return replace(decision, debug=replace(decision.debug, details=details))


def _send(chassis: ChassisInterface, action: NavigationAction, frame: NavigationFrame) -> None:
    """原地转向走普通接口，世界目标按决策帧的地图和位姿执行。"""
    command = action_command(action, frame.pose)
    if command is None:
        raise RecoverableMotionError("动作缺少相对移动量。")
    if action.constraint is ActionConstraint.REQUIRE_KNOWN_PATH:
        if not isinstance(chassis, KnownSpaceChassisInterface):
            raise RuntimeError("Adapter 不支持动作要求的未知路径检查，不能降级执行")
        # 所有受约束动作都用决策时的地图检查路径，用同帧位姿固定世界目标。
        chassis.send_relative_pose_in_known_space(command, frame.obstacle_map, reference_pose=frame.pose)
    else:
        chassis.send_relative_pose(command)
