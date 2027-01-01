"""命令行参数定义与参数值校验。"""

import argparse
import math
import sys
from pathlib import Path

from robot_nav.interfaces.types import SearchMode
from robot_nav.pipeline.config import DEFAULT_CONFIG, apply_config, load_config


def parse_arguments(argv=None):
    """配置文件提供默认值，显式 CLI 参数覆盖；--config 可放在子命令前后。"""
    argv = list(sys.argv[1:] if argv is None else argv)
    selector = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    selector.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    selected, remaining = selector.parse_known_args(argv)
    parser, subparsers = _build_parser()
    parser.add_argument("--config", default=argparse.SUPPRESS,
                        help="公共配置路径，同目录读取所选平台配置及可选的本机覆盖")
    # 帮助、缺失或非法的子命令由 argparse 自己处理，不打开配置文件。
    if not remaining or remaining[0] not in subparsers or "--help" in argv or "-h" in argv:
        return parser.parse_args(remaining)
    adapter = remaining[0]
    config = selected.config.resolve()
    try:
        values, sources = load_config(config, adapter)
        apply_config(subparsers[adapter], values, config.parent)
    except (ValueError, OSError) as exc:
        parser.error(f"运行配置无效：{exc}")
    args = parser.parse_args(remaining)
    args.config_files = list(sources)
    _validate_arguments(parser, args)
    if args.object_python is None:
        args.object_python = _default_object_python()
    return args


def _build_parser():
    """定义仿真与真机运行入口的参数。"""
    parser = argparse.ArgumentParser(description="运行机器人语义目标搜索", allow_abbrev=False)
    adapters = parser.add_subparsers(dest="adapter", required=True)

    _add_habitat_parser(adapters)
    _add_hermes_parser(adapters)
    return parser, adapters.choices


def _add_habitat_parser(adapters):
    """仿真场景、起点与渲染参数。"""
    habitat = adapters.add_parser("habitat", allow_abbrev=False, help="使用 Habitat-Sim Adapter")
    habitat.add_argument("--scene", help="Habitat .glb 场景路径")
    habitat.set_defaults(preflight_only=False)
    _add_navigation_arguments(habitat)
    habitat.add_argument(
        "--seed",
        type=int,
        help="Habitat navmesh 随机起点种子；相同场景和种子可复现实验",
    )
    habitat.add_argument(
        "--gpu-device-id",
        type=int,
        help="Habitat 渲染设备；Mesa/llvmpipe 使用 -1",
    )


def _add_hermes_parser(adapters):
    """真机连接、外参、运动约束与只读预检参数。"""
    hermes = adapters.add_parser(
        "hermes", allow_abbrev=False, help="使用 SLAMTEC Hermes 与本机或随车笔记本 D435i"
    )
    _add_navigation_arguments(hermes)
    hermes.add_argument(
        "--base-url",
        help="Hermes Robot Agent 地址；经随车笔记本转发时改成本机转发端口",
    )
    hermes.add_argument(
        "--camera-serial",
        help="有多台 RealSense 时指定 D435i 序列号",
    )
    hermes.add_argument(
        "--camera-calibration",
        help="本地 USB 的外参文件；六项固定外参齐全时不再读取",
    )
    hermes.add_argument(
        "--camera-height-m",
        type=_positive_float,
        help="覆盖标定文件中的 D435i 光心高度（米）",
    )
    hermes.add_argument(
        "--camera-forward-m",
        type=_finite_float,
        help="覆盖标定文件中的前向偏移（米）",
    )
    hermes.add_argument(
        "--camera-left-m",
        type=_finite_float,
        help="覆盖标定文件中的左向偏移（米）",
    )
    hermes.add_argument(
        "--camera-yaw-deg",
        type=_finite_float,
        help="覆盖标定文件中的左偏 yaw（度）",
    )
    hermes.add_argument(
        "--camera-pitch-down-deg",
        type=_finite_float,
        help="覆盖标定文件中的向下俯仰角（度）",
    )
    hermes.add_argument(
        "--camera-roll-deg",
        type=_finite_float,
        help="覆盖标定文件中的图像顺时针侧倾角（度）",
    )
    hermes.add_argument(
        "--action-timeout-s",
        type=_positive_float,
        help="单个 Hermes 运动 Action 的超时秒数",
    )
    hermes.add_argument(
        "--action-stall-timeout-s",
        type=_positive_float,
        help="原地转向没有有效进展时的等待秒数",
    )
    hermes.add_argument(
        "--min-localization-quality",
        type=_localization_quality,
        help="允许运动的最低定位质量，默认 1（范围 0-100）",
    )
    hermes.add_argument(
        "--base-only",
        action="store_true",
        help="跳过相机，只预检 Hermes 状态、位姿、格网和激光接口",
    )
    hermes.add_argument(
        "--preflight-only",
        action="store_true",
        help="只读取设备状态与一帧数据，不执行导航",
    )
    hermes.add_argument(
        "--enable-motion",
        action="store_true",
        help="明确允许真机创建运动 Action",
    )
    hermes.add_argument("--startup-forward-m", type=_non_negative_float, help="启动前移距离，0 表示跳过")
    hermes.add_argument(
        "--fill-laser-gaps", action=argparse.BooleanOptionalAction, default=True,
        help="默认用相邻远距激光补全当前地图中的窄缝，可用 --no-fill-laser-gaps 关闭",
    )
    _add_hermes_tuning(hermes)
    _add_camera_source_arguments(hermes)


def _add_navigation_arguments(
    parser: argparse.ArgumentParser,
) -> None:
    """注册仿真与真机共用的导航选项；文件默认值稍后由 apply_config 注入。"""
    parser.add_argument(
        "--max-unknown-path-m",
        type=_non_negative_float,
        help="当前剩余路径允许经过未知区的累计长度（米），超过才取消，默认 2.0",
    )
    parser.add_argument(
        "--run-log",
        help="导航 JSONL 日志路径；默认自动保存到 data/run_logs/",
    )

    parser.add_argument(
        "--target",
        help="物体或场景的中英文名称，也可使用 H01–H62 或 R01–R14 编号",
    )
    parser.add_argument(
        "--search-mode",
        choices=tuple(mode.value for mode in SearchMode),
        help="搜索具体物体 object，或寻找目的场景 scene；默认 object",
    )
    parser.add_argument("--object-class", help="物体搜索时指定 Hot62 检测类别，默认使用 --target")
    parser.add_argument(
        "--object-python",
        help="视觉模型推理解释器，默认复用 robot-nav 环境",
    )
    parser.add_argument("--object-device", help="视觉模型推理设备，默认 cuda")
    parser.add_argument("--vision-model-dir", type=Path, help="Hot62 R5 统一权重所在目录")
    parser.add_argument("--detection-confidence", type=_probability, help="用统一数值覆盖物体逐类阈值，默认采用权重中的逐类设置")
    parser.add_argument("--scene-confidence", type=_probability, help="场景分类最低置信度，默认 0.60")
    parser.add_argument("--detection-frequency-hz", type=_positive_float,
                        help="移动和扫描共用的视频检测频率上限，默认 10 Hz，始终取最新帧")
    parser.add_argument(
        "--object-timeout-s",
        type=_positive_float,
        help="一次视觉模型推理请求的超时秒数",
    )
    parser.add_argument(
        "--max-cycles",
        type=_positive_int,
        help="最大导航周期数，默认 200",
    )
    parser.add_argument(
        "--no-rerun",
        action="store_true",
        help="关闭 Rerun 实时可视化及自动录制",
    )
    parser.add_argument("--rerun-viewer", choices=("web", "native", "record"),
                        help="配合 --rerun 选择 web 网页、native 桌面 App 或 record 仅录制 RRD")
    parser.add_argument(
        "--rerun-save",
        type=Path,
        metavar="PATH",
        help="Rerun 录制路径；默认在 data/run_logs/ 自动创建 RRD，不覆盖已有文件",
    )
    parser.add_argument("--rerun", dest="no_rerun", action="store_false", default=argparse.SUPPRESS,
                        help="开启 Rerun（默认关闭），未指定显示方式时使用网页")
    parser.add_argument(
        "--debug-frontier",
        action="store_true",
        help="在发送移动命令前打印本轮 Frontier 候选及排序依据",
    )
    parser.add_argument("--no-debug-frontier", dest="debug_frontier", action="store_false", default=argparse.SUPPRESS)


def _default_object_python() -> str:
    """用现有模型环境承接本地推理，不修改仿真环境依赖。"""
    candidates = (
        Path(sys.prefix).parent / "robot-nav" / "bin" / "python",
        Path.home() / "micromamba" / "envs" / "robot-nav" / "bin" / "python",
    )
    return next((str(path) for path in candidates if path.is_file()), sys.executable)


def _positive_int(value: str) -> int:
    number = int(value)
    if number <= 0:
        raise argparse.ArgumentTypeError("必须是正整数")
    return number


def _positive_float(value: str) -> float:
    number = _finite_float(value)
    if number <= 0.0:
        raise argparse.ArgumentTypeError("必须是正数")
    return number


def _non_negative_float(value: str) -> float:
    number = _finite_float(value)
    if number < 0.0:
        raise argparse.ArgumentTypeError("必须是不小于 0 的数字")
    return number


def _finite_float(value: str) -> float:
    number = float(value)
    if not math.isfinite(number):
        raise argparse.ArgumentTypeError("必须是有限数")
    return number


def _probability(value: str) -> float:
    number = _finite_float(value)
    if not 0.0 < number <= 1.0:
        raise argparse.ArgumentTypeError("必须在 (0, 1] 内")
    return number


def _localization_quality(value: str) -> int:
    number = int(value)
    if not 0 <= number <= 100:
        raise argparse.ArgumentTypeError("必须是 0 到 100 的整数")
    return number


def _add_camera_source_arguments(parser):
    parser.add_argument("--camera-source", choices=("local", "remote"),
                        help="D435i 在本机 USB 或随车笔记本上采集")
    parser.add_argument("--camera-endpoint",
                        help="ZMQ IPC 订阅地址；默认经 SSH Unix 套接字转发到随车发布器")
    parser.add_argument("--camera-topic", help="同步 RGB-D/位姿主题，默认 rgbd.pose")
    parser.add_argument("--camera-timeout-s", type=_positive_float,
                        help="订阅新帧的最大等待秒数；不是跨机绝对帧龄")


def _validate_arguments(parser, args):
    """按入口检查参数组合，后续装配直接使用已解析的字段。"""
    if args.adapter == "habitat" and not args.scene:
        parser.error("必须设置 habitat.scene 或 --scene")
    if not args.preflight_only and not (args.target or "").strip():
        parser.error("必须通过 navigation.target 或 --target 设置非空目标")


def _add_hermes_tuning(parser):
    """运动监控与到位容差；单位由参数名明确表示。"""
    parser.add_argument("--request-timeout-s", type=_positive_float)
    parser.add_argument("--action-poll-interval-s", type=_positive_float)
    parser.add_argument("--action-progress-interval-s", type=_positive_float)
    parser.add_argument("--action-stall-translation-m", type=_positive_float)
    parser.add_argument("--action-stall-rotation-deg", type=_positive_float)
    parser.add_argument("--action-arrival-position-m", type=_positive_float)
    parser.add_argument("--action-arrival-hold-s", type=_positive_float)
    parser.add_argument("--motion-frame-interval-s", type=_positive_float)
    parser.add_argument(
        "--blocked-pose-radius-m",
        type=_positive_float,
        help="平移停滞的净位移门槛，默认 0.25 米",
    )
    parser.add_argument(
        "--blocked-pose-duration-s",
        type=_positive_float,
        help="平移停滞的净位移窗口，默认 3 秒。新增障碍独立触发停车，不等待此窗口",
    )
    parser.add_argument("--position-tolerance-m", type=_positive_float)
    parser.add_argument("--yaw-tolerance-deg", type=_positive_float)
