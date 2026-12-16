"""读取 Hermes 与 D435i 的完整安装外参。

外参描述相机相对底盘的安装位姿，供地图刷新与历史物体定位共用。
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Mapping

from robot_nav.interfaces.types import CameraExtrinsics


def load_camera_extrinsics(source: Path) -> CameraExtrinsics:
    """读取六自由度外参，并拒绝缺失、非有限或非正高度。"""
    try:
        payload = json.loads(source.read_text(encoding="utf-8"))
    except FileNotFoundError:
        raise ValueError(f"相机外参文件不存在：{source}") from None
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"无法读取相机外参 {source}：{exc}") from exc

    if not isinstance(payload, dict) or payload.get("schema_version") != 1:
        raise ValueError(f"相机外参文件格式无效：{source}")
    values = payload.get("camera_extrinsics")
    if not isinstance(values, dict):
        raise ValueError(f"相机外参缺少 camera_extrinsics：{source}")
    extrinsics = CameraExtrinsics(
        height_m=_finite_field(values, "height_m"),
        forward_m=_finite_field(values, "forward_m"),
        left_m=_finite_field(values, "left_m"),
        yaw_rad=math.radians(_finite_field(values, "yaw_deg")),
        pitch_down_rad=math.radians(
            _finite_field(values, "pitch_down_deg")
        ),
        roll_rad=math.radians(_finite_field(values, "roll_deg")),
    )
    if extrinsics.height_m <= 0.0:
        raise ValueError("相机高度必须为正数")
    return extrinsics


def _finite_field(payload: Mapping[str, Any], name: str) -> float:
    value = payload.get(name)
    if isinstance(value, bool):
        raise ValueError(f"相机外参 {name} 必须为有限数")
    try:
        converted = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"相机外参 {name} 必须为有限数") from None
    if not math.isfinite(converted):
        raise ValueError(f"相机外参 {name} 必须为有限数")
    return converted
