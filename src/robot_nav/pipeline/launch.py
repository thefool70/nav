"""装配日志、Rerun、感知和底盘。只有正式导航会进入公共运行循环。"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional

from robot_nav.interfaces.types import SearchMode, TargetSearchGoal
from robot_nav.perception.models.vision_process import VisionConfig
from robot_nav.perception.session import SemanticPerception
from robot_nav.pipeline.navigation_loop import run_navigation
from robot_nav.platforms.setup import create_chassis, prepare_navigation, run_preflight, validate_environment
from robot_nav.recording.run_log import NavigationRunLogger, default_run_log_path, optional_callback


def run_entries(args: argparse.Namespace) -> int:
    """预检直接读设备。正式导航记录启动、异常和退出，始终关闭日志。"""
    validate_environment(args)
    if args.preflight_only:
        return run_preflight(args)

    run_logger = _build_run_logger(args)
    return_code = 1
    error_message = None
    try:
        return_code = _assemble_and_run(args, run_logger)
    except RuntimeError as exc:
        error_message = str(exc)
        run_logger.log_error(exc)
        print(f"{args.adapter} 导航停止：{exc}")
    # 中断和其他异常只记录后重抛；finally 仍负责写结束记录、关闭日志。
    except BaseException as exc:
        error_message = f"{type(exc).__name__}: {exc}"
        run_logger.log_error(exc)
        raise
    finally:
        try:
            run_logger.log_run_end(return_code, error_message)
        finally:
            run_logger.close()
    return return_code


def _assemble_and_run(args: argparse.Namespace, run_logger: NavigationRunLogger) -> int:
    """创建显示、感知和设备，完成准备后进入两种环境共用的导航循环。"""
    # 仅正式导航读取类别表。目标解析失败时不启动模型，也不创建底盘。
    from robot_nav.perception.models.targets import resolve_goal

    goal = resolve_goal(args.target, SearchMode(args.search_mode), args.object_class)
    visualization = _build_visualization(args)
    # 感知先创建，设备后创建；退出时先关闭设备并结束尚未完成的动作。
    with _build_perception(args, visualization, run_logger, goal) as perception:
        with create_chassis(
            args,
            on_motion_frame=visualization.on_motion_frame,
            on_motion_plan=visualization.on_motion_plan,
            on_action_progress=_action_progress_callback(run_logger),
            on_chassis_status=visualization.on_chassis_status,
            on_rgbd_frame=perception.observe_rgbd_frame,
            on_sensor_frame=perception.observe_navigation_frame,
        ) as chassis:
            # 仅真机执行启动前移；随后两种环境进入完全相同的导航循环。
            prepare_navigation(args, chassis)
            return run_navigation(
                chassis, goal, args.max_cycles, perception,
                on_cycle=visualization.on_cycle,
                debug_frontier=args.debug_frontier,
                run_logger=run_logger,
            )


def _build_run_logger(args: argparse.Namespace) -> NavigationRunLogger:
    """两种环境均记录导航、语义队列与执行反馈。"""
    path = Path(args.run_log) if args.run_log else default_run_log_path(args.adapter)
    logger = NavigationRunLogger(path)
    configuration = dict(vars(args), perception="hot62_r3", rerun_enabled=not args.no_rerun)
    try:
        logger.log_run_start(
            adapter_name=args.adapter, target_text=args.target,
            max_cycles=args.max_cycles, configuration=configuration,
        )
    except BaseException:
        logger.close()
        raise
    print(f"详细运行日志：{logger.path.resolve()}")
    return logger


def _build_visualization(args: argparse.Namespace) -> _VisualizationCallbacks:
    """将 Rerun 的记录方法按用途命名；关闭显示时各字段为 None。"""
    if args.no_rerun:
        return _VisualizationCallbacks()

    from robot_nav.recording.visualization import RerunVisualizer

    visualizer = RerunVisualizer(
        args.target, scene_search=args.search_mode == SearchMode.SCENE.value,
        recording_path=args.rerun_save, viewer=args.rerun_viewer,
    )
    return _VisualizationCallbacks(
        on_cycle=optional_callback(visualizer.log_cycle, "导航可视化"),
        on_motion_frame=optional_callback(visualizer.log_motion_frame, "运动帧可视化"),
        on_motion_plan=optional_callback(visualizer.log_motion_plan, "路径可视化"),
        on_semantic_event=optional_callback(visualizer.log_semantic_queue_event, "感知队列可视化"),
        on_chassis_status=optional_callback(visualizer.log_chassis_status, "底盘状态可视化"),
    )


def _build_perception(
    args: argparse.Namespace,
    visualization: _VisualizationCallbacks,
    run_logger: NavigationRunLogger,
    goal: TargetSearchGoal,
) -> SemanticPerception:
    """两种任务共用单个视觉进程。场景任务先按线索物体接近，停靠后再环视投票。"""
    on_event = _perception_event_callback(visualization.on_semantic_event, run_logger)
    object_config = VisionConfig(
        python_executable=args.object_python, device=args.object_device, model_dir=args.vision_model_dir,
        timeout_s=args.object_timeout_s, frequency_hz=args.detection_frequency_hz,
        confidence=args.detection_confidence, enable_scene=goal.search_mode is SearchMode.SCENE,
    )
    if goal.search_mode is SearchMode.SCENE:
        on_event({"event": "scene_objects_selected", "scene": goal.target_text,
                  "scene_ids": goal.scene_ids, "object_classes": goal.object_classes})
        print(f"预设场景线索物体：{', '.join(goal.object_classes)}", flush=True)
    return SemanticPerception(object_config=object_config, classes=goal.object_classes, on_event=on_event)


def _perception_event_callback(on_event, run_logger: NavigationRunLogger):
    """队列事件分别送往 Rerun 和 JSONL，显示故障不影响日志。"""

    def callback(event):
        run_logger.log_semantic_queue_event(event)
        # 采样和编码计时只落 JSONL，不刷新感知可视化。
        if on_event is not None and event["event"] not in ("scan_prepared", "vision_frame"):
            on_event(event)

    return callback


def _action_progress_callback(run_logger: NavigationRunLogger):
    """同时输出并落盘设备 Action 反馈。"""

    def callback(message: str) -> None:
        print(message)
        run_logger.log_action_progress(message)

    return callback


@dataclass(frozen=True)
class _VisualizationCallbacks:
    """启动装配用的具名记录函数；只保存回调，不管理资源或导航状态。"""

    on_cycle: Optional[Callable] = None
    on_motion_frame: Optional[Callable] = None
    on_motion_plan: Optional[Callable] = None
    on_semantic_event: Optional[Callable] = None
    on_chassis_status: Optional[Callable] = None
