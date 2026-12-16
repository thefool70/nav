"""运行组件装配：把 CLI 参数组装成底盘、感知与日志。

两种环境共用同一套装配；设备创建与准备在 platforms/setup.py。
导航循环由 navigation_loop.run_navigation 执行。
阅读顺序：入口分派 → 运行日志生命周期 → 组件装配 → 各组件与回调的构造。

``__main__.py`` 负责解析参数、按需读取场景确认凭据并调用本模块。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional
from uuid import uuid4

from robot_nav.interfaces.types import SearchMode, TargetSearchGoal
from robot_nav.perception.models.vlm_client import (
    OpenAIApiFormat,
    OpenAICompatibleConfig,
    OpenAICompatibleSceneObserver,
)
from robot_nav.perception.models.yoloe_process import ObjectModelConfig
from robot_nav.perception.models.yoloe_targets import predefined_scene_objects
from robot_nav.perception.session import SemanticPerception
from robot_nav.pipeline.navigation_loop import run_navigation
from robot_nav.platforms.setup import create_chassis, prepare_navigation, run_preflight, validate_environment
from robot_nav.recording.run_log import NavigationRunLogger, default_run_log_path, optional_callback


def run_entries(args: argparse.Namespace, api_key: str) -> int:
    """环境准备独立分派，正式导航只走一套公共装配。"""
    # 此处的 args 已完成文件配置与命令行合并；设备准备条件由 platforms.setup 检查。
    validate_environment(args)
    if args.preflight_only:
        return run_preflight(args)
    return _run_logged_navigation(args, api_key)


def _run_logged_navigation(args: argparse.Namespace, api_key: str) -> int:
    """记录一次运行的开始、异常与结束；组件装配和导航交给下一层。"""
    run_logger = _build_run_logger(args)
    return_code = 1
    error_message = None
    try:
        return_code = _assemble_and_run(args, api_key, run_logger)
    except RuntimeError as exc:
        return_code = 1
        error_message = str(exc)
        run_logger.log_error(exc)
        print(f"{args.adapter} 导航停止：{exc}")
    # 中断和其他异常只记录后重抛；finally 仍负责写结束记录、关闭日志。
    except BaseException as exc:
        return_code = 1
        error_message = f"{type(exc).__name__}: {exc}"
        run_logger.log_error(exc)
        raise
    finally:
        try:
            run_logger.log_run_end(return_code, error_message)
        finally:
            run_logger.close()
    return return_code


def _assemble_and_run(args: argparse.Namespace, api_key: str, run_logger: NavigationRunLogger) -> int:
    """创建显示、感知和设备，完成准备后进入两种环境共用的导航循环。"""
    mode = SearchMode(args.search_mode)
    # 在创建底盘、清图和运动之前确认场景清单可用。
    classes = predefined_scene_objects(args.target) if mode is SearchMode.SCENE else ()
    goal = TargetSearchGoal(args.target, mode, object_classes=classes)
    visualization = _build_visualization(args)
    # 感知先创建，设备后创建；退出时先关闭设备并结束尚未完成的动作。
    with _build_perception(args, api_key, visualization, run_logger, goal) as perception:
        with create_chassis(
            args,
            on_motion_frame=optional_callback(visualization.on_motion_frame, "运动帧可视化"),
            on_motion_plan=visualization.on_motion_plan,
            on_action_progress=_action_progress_callback(run_logger),
            on_chassis_status=visualization.on_chassis_status,
            on_rgbd_frame=perception.observe_rgbd_frame,
            on_sensor_frame=perception.observe_navigation_frame,
        ) as chassis:
            # 仅真机执行启动前移；随后两种环境进入完全相同的导航循环。
            prepare_navigation(args, chassis)
            return run_navigation(
                chassis, goal, args.max_cycles,
                perception, on_cycle=visualization.on_cycle, debug_frontier=args.debug_frontier,
                run_logger=run_logger,
            )


def _build_run_logger(args: argparse.Namespace) -> NavigationRunLogger:
    """两种环境均记录导航、语义队列与执行反馈；日志配置不包含模型密钥。"""
    path = Path(args.run_log) if args.run_log else default_run_log_path(args.adapter)
    logger = NavigationRunLogger(path)
    configuration = dict(vars(args), perception="yoloe", rerun_enabled=not args.no_rerun)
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
        on_cycle=visualizer.log_cycle,
        on_motion_frame=visualizer.log_motion_frame,
        on_vlm_interaction=optional_callback(visualizer.log_vlm_interaction, "VLM 交互可视化"),
        on_motion_plan=optional_callback(visualizer.log_motion_plan, "路径可视化"),
        on_semantic_event=visualizer.log_semantic_queue_event,
        on_chassis_status=optional_callback(visualizer.log_chassis_status, "底盘状态可视化"),
    )


def _build_perception(
    args: argparse.Namespace,
    api_key: str,
    visualization: _VisualizationCallbacks,
    run_logger: NavigationRunLogger,
    goal: TargetSearchGoal,
) -> SemanticPerception:
    """两种任务都由 YOLOE 检测物体。场景确认客户端只在环视后发起请求。"""
    on_event = _perception_event_callback(visualization.on_semantic_event, run_logger)
    object_config = ObjectModelConfig(
        python_executable=args.object_python, class_text=args.object_class or "", device=args.object_device,
        yolo_model=args.object_yolo_model, frequency_hz=args.yolo_frequency_hz,
        timeout_s=args.object_timeout_s,
    )
    scene_observer = None
    if goal.search_mode is SearchMode.SCENE:
        on_event({"event": "scene_objects_selected", "scene": goal.target_text,
                  "object_classes": goal.object_classes})
        print(f"预设场景线索物体：{', '.join(goal.object_classes)}", flush=True)
        scene_observer = _build_scene_observer(args, api_key, visualization.on_vlm_interaction)
    return SemanticPerception(
        goal, object_config=object_config, on_event=on_event,
        yolo_confidence=args.yolo_confidence, scene_confidence=args.scene_confidence,
        scene_observer=scene_observer,
    )


def _build_scene_observer(
    args: argparse.Namespace,
    api_key: str,
    on_vlm_interaction=None,
) -> OpenAICompatibleSceneObserver:
    """仅校验服务配置，同一次导航中的多轮环视共用会话标识。"""
    session_id = uuid4().hex
    print(f"环视确认模型：{args.vlm_model}，接口 {args.vlm_endpoint}，会话 {session_id}", flush=True)
    return OpenAICompatibleSceneObserver(
        OpenAICompatibleConfig(
            endpoint_url=args.vlm_endpoint,
            model=args.vlm_model,
            api_key=api_key,
            timeout_s=args.vlm_timeout_s,
            api_format=OpenAIApiFormat(args.vlm_api_format),
            max_output_tokens=args.vlm_max_output_tokens,
            opencode_session_id=session_id,
        ),
        on_vlm_interaction=on_vlm_interaction,
    )


def _perception_event_callback(on_event, run_logger: NavigationRunLogger):
    """队列事件分别送往 Rerun 和 JSONL，显示故障不影响日志。"""
    visualization = optional_callback(on_event, "感知队列可视化")

    def callback(event):
        run_logger.log_semantic_queue_event(event)
        # 采样和编码计时只落 JSONL，不刷新感知可视化。
        if visualization is not None and event["event"] not in ("scan_prepared", "yolo_frame"):
            visualization(event)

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
    on_vlm_interaction: Optional[Callable] = None
    on_motion_plan: Optional[Callable] = None
    on_semantic_event: Optional[Callable] = None
    on_chassis_status: Optional[Callable] = None


__all__ = [
    "run_entries",
    "run_navigation",
]
