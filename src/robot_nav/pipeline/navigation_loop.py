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
    SearchMode,
    SearchPhase,
    SearchState,
    TargetSearchGoal,
)
from robot_nav.navigation.exploration import wait_for_semantics_or_finish
from robot_nav.navigation.frontiers import DecisionContext
from robot_nav.navigation.navigator import (
    apply_execution_result,
    navigate,
    target_handling_active,
)
from robot_nav.navigation.scan import prepare_scan_capture, record_scanned_direction, recover_scan_turn
from robot_nav.navigation.target_search import target_stopped
from robot_nav.perception.session import SemanticPerception
from robot_nav.perception.snapshots import frame_from_view
from robot_nav.perception.temporal import WINDOW_SIZE, same_viewpoint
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
    """逐帧运行。纯等待不计入决策上限，检查方向后进入等待仍算一次决策。"""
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
        result, requested_scan = run_navigation_cycle(
            chassis, goal, state, perception,
            on_cycle=record, on_timing=run_logger.log_cycle_timing,
        )
        state = result.state
        run_logger.log_cycle_result(result)
        print_cycle(cycle_index, result)

        waiting = result.status is NavigationStatus.OK and state.phase is SearchPhase.WAITING_FOR_SEMANTICS
        if not waiting or requested_scan:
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
    """读一帧，完成决策并同步执行。返回执行反馈及本周期是否请求了扫描。"""
    started = monotonic()
    timings = []
    # 启动前移或周期间隙也会收到命中，先收尾，再读取停稳后的地图和位姿。
    if perception.target_detected.is_set():
        return _handle_target_stop(chassis, goal, state, perception, on_cycle), False
    with measure_stage(timings, "cycle.read_frame"):
        frame = chassis.read_frame()
    timings.extend(frame.acquisition_timings)
    cycle = DecisionContext(frame, timings)
    if perception.target_detected.is_set():
        return _handle_target_stop(chassis, goal, state, perception, on_cycle), False
    state = _prepare_state(frame, perception, state)
    with measure_stage(timings, "cycle.navigate"):
        decision = navigate(cycle, goal, state)

    requested_scan = decision.status is NavigationStatus.NEEDS_SCAN_CAPTURE
    if decision.status is NavigationStatus.NEEDS_OBJECT_LOCALIZATION:
        chassis.stop()
    if not perception.target_detected.is_set():
        with measure_stage(timings, "cycle.supply_perception"):
            frame, decision = _supply_perception(chassis, cycle, goal, decision, perception)

    if not perception.target_detected.is_set():
        _sync_perception_pause(decision.state, perception)
        if decision.status is NavigationStatus.NO_SOLUTION:
            # 扫描结束到选点之间可能已有引导线索。暂停接纳后复查，避免提前退出。
            pending = perception.pending_count()
            if pending:
                decision = wait_for_semantics_or_finish(replace(decision.state, pending_semantic_jobs=pending))
        decision = _merge_perception_diagnostics(decision, perception)
        report_cycle_decision(frame, decision, started, timings,
                              on_cycle=on_cycle, on_timing=on_timing)
        if not perception.target_detected.is_set():
            decision = _execute_action(chassis, decision, frame)

    if perception.target_detected.is_set():
        # 从本次动作前的状态交接，取消的探索不能被登记为已经到达。
        decision = _handle_target_stop(chassis, goal, state, perception, on_cycle)
    return decision, requested_scan


def _handle_target_stop(chassis, goal, state, perception, on_cycle):
    """执行器已在运动中响应信号。确认停稳后再交接，报告时区分命中和停车位姿。"""
    chassis.stop()
    stopped_frame = chassis.read_frame()
    if goal.search_mode is SearchMode.SCENE:
        decision = target_stopped(state, perception.record_scene_found())
    else:
        perception.acknowledge_object_stop()
        decision = target_stopped(state)
    decision = _merge_perception_diagnostics(decision, perception)
    on_cycle(stopped_frame, decision)
    return decision


def _observe_direction(chassis, perception, frame):
    """读取同方向窗口，目标命中或可领取的关联物体线索可提前结束等待。"""
    deadline = monotonic() + perception.view_timeout_s
    video = perception.video_result()
    after = 0
    while not perception.target_detected.is_set() and not perception.has_target_clues():
        if video is not None:
            after = video.frame_count
            latest = video.latest.view
            if (video.sample_count == WINDOW_SIZE
                    and latest.map_frame_id == frame.obstacle_map.frame_id
                    and latest.coverage.timestamp_s >= frame.timestamp_s
                    and same_viewpoint(latest.coverage.pose, frame.pose)):
                return video
        remaining = deadline - monotonic()
        if remaining <= 0:
            return None
        # 真机检查采集线程状态，仿真由主线程推进传感器。
        chassis.advance_video()
        video = perception.video_result(after=after, wait_s=min(remaining, 0.25))
    return None


def _prepare_state(
    frame: NavigationFrame,
    perception: SemanticPerception,
    state: SearchState,
) -> SearchState:
    """每轮决策前和扫描等待后都先领取新线索，避免看到目标后再走一个探索动作。"""
    clue = perception.take_target_clue(frame.obstacle_map.frame_id, busy=target_handling_active(state))
    state = replace(state, pending_semantic_jobs=perception.pending_count(),
                    active_target_clue=clue if clue is not None else state.active_target_clue)
    _sync_perception_pause(state, perception)
    return state


def _supply_perception(
    chassis: ChassisInterface,
    cycle: DecisionContext,
    goal: TargetSearchGoal,
    decision: NavigationResult,
    perception: SemanticPerception,
) -> tuple[NavigationFrame, NavigationResult]:
    """用真实推理帧登记扫描覆盖。定位始终取历史命中帧，与当前地图配合。"""
    frame, state = cycle.frame, decision.state
    if decision.status is NavigationStatus.NEEDS_OBJECT_LOCALIZATION:
        with measure_stage(cycle.timings, "observer.localize_object"):
            localization = perception.localize_object(frame, state.active_target_clue)
        return frame, navigate(cycle, goal, state, object_localization=localization)

    if decision.status is NavigationStatus.NEEDS_SCAN_CAPTURE:
        with measure_stage(cycle.timings, "observer.video_scan"):
            video = _observe_direction(chassis, perception, frame)
            if perception.target_detected.is_set():
                return frame, decision
            state = _prepare_state(frame, perception, state)
            if state.active_target_clue is not None:
                return frame, navigate(cycle, goal, state)
            if video is None:
                return frame, recover_scan_turn(state, "同方向视频证据不足，按新位姿重选视角。")
            frame = frame_from_view(video.latest.view, frame)
            observed = DecisionContext(frame, cycle.timings)
            coverage = prepare_scan_capture(observed, state)
            perception.record_scan(video)
        return frame, record_scanned_direction(observed, state, coverage)

    return frame, decision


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
    """按目标处理状态及排队线索暂停或恢复普通线索接纳。"""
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
