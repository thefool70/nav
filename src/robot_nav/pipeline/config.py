"""按所选平台合并公共参数、设备参数与本机覆盖，再交给命令行解析器。"""

import argparse
import json
from pathlib import Path

DEFAULT_CONFIG = Path("configs/navigation.json")
COMMON_GROUPS = {"navigation", "perception", "logging"}
PLATFORM_GROUPS = {"hermes": {"hermes", "camera"}, "habitat": {"habitat"}}
# 文件分组只决定字段归属。运动授权、预检等启动开关始终来自命令行。
FIELDS = {
    "navigation": "target search_mode max_cycles debug_frontier max_unknown_path_m",
    "habitat": "scene seed gpu_device_id",
    "hermes": (
        "base_url action_timeout_s action_stall_timeout_s min_localization_quality "
        "startup_forward_m request_timeout_s action_poll_interval_s "
        "action_progress_interval_s action_stall_translation_m action_stall_rotation_deg "
        "action_arrival_position_m action_arrival_hold_s motion_frame_interval_s "
        "blocked_pose_radius_m blocked_pose_duration_s "
        "position_tolerance_m yaw_tolerance_deg"
    ),
    "camera": (
        "camera_source camera_endpoint camera_topic camera_timeout_s camera_serial "
        "camera_calibration camera_height_m camera_forward_m camera_left_m camera_yaw_deg "
        "camera_pitch_down_deg camera_roll_deg"
    ),
    "perception": (
        "object_class object_python object_device vision_model_dir "
        "detection_frequency_hz object_timeout_s detection_confidence scene_confidence"
    ),
    "logging": "no_rerun rerun_viewer rerun_save run_log",
}
# 本机文件仅描述设备、环境和文件位置。决策、运动和可视化模式由共享配置或当次命令指定。
LOCAL_FIELDS = {
    "hermes": {"base_url"},
    "camera": set(FIELDS["camera"].split()),
    "habitat": {"scene", "gpu_device_id"},
    "perception": {"object_python", "object_device", "vision_model_dir"},
    "logging": {"rerun_save", "run_log"},
}
NULLABLE = {
    "target", "scene", "camera_serial", "camera_height_m", "camera_forward_m",
    "camera_left_m", "camera_yaw_deg", "camera_pitch_down_deg", "camera_roll_deg",
    "object_class", "object_python", "detection_confidence", "rerun_save", "run_log",
}
PATHS = {
    "scene", "camera_calibration", "vision_model_dir",
    "rerun_save", "run_log",
}
BOOLS = {"debug_frontier", "no_rerun"}
INTS = {"seed", "gpu_device_id", "max_cycles", "min_localization_quality"}


def load_config(path: Path, adapter: str):
    """返回合并后的参数和按路径保存的原始分组，便于标定时只更新本机外参。"""
    platform = path.with_name(f"{adapter}.json")
    local = path.with_name(f"{adapter}.local.json")
    groups = PLATFORM_GROUPS[adapter]
    sources = {
        path: _read_groups(path, COMMON_GROUPS),
        platform: _read_groups(platform, groups),
    }
    try:
        sources[local] = _read_groups(local, COMMON_GROUPS | groups, partial=True)
    except FileNotFoundError:
        # 仅本机文件可缺省。损坏或无权限时不能静默退回另一套设备参数。
        if local.is_symlink():
            raise

    values = {}
    for document in sources.values():
        for fields in document.values():
            values.update(fields)
    values.pop("_comments", None)
    return values, sources


def apply_config(parser, values, directory):
    """复用子命令的数值范围和枚举校验，显式命令行参数仍然优先。"""
    actions = {action.dest: action for action in parser._actions}
    defaults = {}
    for name, value in values.items():
        try:
            defaults[name] = _convert(name, value, actions[name], directory)
        except (ValueError, argparse.ArgumentTypeError) as exc:
            raise ValueError(f"配置字段 {name} 无效：{exc}") from exc
    parser.set_defaults(**defaults)


def _read_groups(path, groups, *, partial=False):
    """公共与平台文件必须完整。本机文件只允许设备相关的覆盖项。"""
    try:
        data = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=_unique_object)
    except ValueError as exc:
        raise ValueError(f"{path}：{exc}") from exc
    if not isinstance(data, dict):
        raise ValueError(f"{path} 顶层必须是对象")
    unknown = data.keys() - groups
    missing = set() if partial else groups - data.keys()
    if unknown or missing:
        raise ValueError(f"{path} 分组错误：未知 {sorted(unknown)}，缺少 {sorted(missing)}")
    for group, values in data.items():
        if not isinstance(values, dict):
            raise ValueError(f"{path} 分组 {group} 必须是对象")
        expected = set(FIELDS[group].split())
        fields = values.keys() - {"_comments"}
        unknown = fields - expected
        missing = set() if partial else expected - fields
        if unknown or missing:
            raise ValueError(f"{path} 分组 {group} 字段错误：未知 {sorted(unknown)}，缺少 {sorted(missing)}")
        if partial:
            shared = fields - LOCAL_FIELDS.get(group, set())
            if shared:
                names = ", ".join(f"{group}.{key}" for key in sorted(shared))
                raise ValueError(f"请从 {path} 移除 {names}，改用共享配置或本次命令行参数")
    return data


def _unique_object(pairs):
    """在 JSON 对象转成字典之前检查重复键，防止同名配置被后值静默覆盖。"""
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"配置存在重复字段：{key}")
        result[key] = value
    return result


def _validate_type(name, value, action):
    """JSON 原始类型在转换前检查，避免把 true 当作数字或把小数截成整数。"""
    if value is None:
        if name not in NULLABLE:
            raise ValueError("不能为 null")
    elif name in BOOLS:
        if type(value) is not bool:
            raise ValueError("必须为布尔值")
    elif name in INTS:
        if type(value) is not int:
            raise ValueError("必须为整数")
    elif action.type is not None and action.type is not Path:
        if type(value) not in (int, float):
            raise ValueError("必须为数字")
    elif not isinstance(value, str) or not value.strip():
        raise ValueError("必须为非空字符串")


def _resolve_path(name, value, directory):
    """文件内的相对路径以配置目录为基准；解释器名称如 python3 保持原样。"""
    interpreter_path = name == "object_python" and ("/" in value or "\\" in value)
    if name not in PATHS and not interpreter_path:
        return value
    path = Path(value).expanduser()
    return str(path if path.is_absolute() else directory / path)


def _convert(name, value, action, directory):
    """检查 JSON 类型、解析路径，再复用 CLI 的数值范围和枚举约束。"""
    _validate_type(name, value, action)
    if value is None:
        return None
    if isinstance(value, str):
        value = _resolve_path(name, value, directory)
    if action.type is not None:
        value = action.type(value)
    if action.choices is not None and value not in action.choices:
        raise ValueError(f"必须是 {tuple(action.choices)} 之一")
    return value
