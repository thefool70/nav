"""场景确认的环视合图、交互记录与模型回答契约。"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Protocol

from json_repair import repair_json

from robot_nav.interfaces.types import SceneConfirmation


@dataclass(frozen=True)
class VlmInputImage:
    """按行紧凑存储的 RGB 图像。"""

    width_px: int
    height_px: int
    rgb_bytes: bytes


@dataclass(frozen=True)
class VlmInteraction:
    """供 Rerun 复盘的一次场景确认请求或回应。"""

    interaction_id: int
    phase: str
    endpoint_url: str
    model: str
    api_format: str
    reasoning_effort: Optional[str]
    max_output_tokens: int
    prompt: str
    image: VlmInputImage
    assistant_text: str = ""
    response_json: str = ""
    parsed_result: str = ""
    error: str = ""
    context: Mapping[str, Any] = field(default_factory=dict)
    started_monotonic_s: float = 0.0
    elapsed_s: Optional[float] = None


class SceneObserver(Protocol):
    """每轮环视完成后只提交一次合图。"""

    def confirm_scene(
        self, image: VlmInputImage, scene: str,
        *, trace_context: Optional[Mapping[str, Any]] = None,
    ) -> SceneConfirmation: ...


def scene_confirmation_prompt(scene: str) -> str:
    return (
        f"Target scene: {json.dumps(scene, ensure_ascii=False)}. "
        "The numbered grid shows different directions from ONE stationary position. "
        "Consider all tiles together. Set found=true only if the camera is already "
        "inside the target scene. A sign or a view through its entrance is insufficient. "
        "Set confidence to your certainty from 0 to 1 that the camera is inside that scene. "
        'Return JSON only: {"found":false,"confidence":0.0}.'
    )


SCENE_CONFIRMATION_SCHEMA = {
    "type": "object",
    "properties": {
        "found": {"type": "boolean"},
        "confidence": {"type": "number", "minimum": 0, "maximum": 1},
    },
    "required": ["found", "confidence"],
    "additionalProperties": False,
}


def parse_scene_confirmation(text: str) -> SceneConfirmation:
    """无效回答抛错，避免将模型失败当作场景否决并排除线索。"""
    raw = text.strip()
    try:
        payload = json.loads(raw)
    except json.JSONDecodeError:
        payload = repair_json(raw, return_objects=True, skip_json_loads=True)
    if not isinstance(payload, Mapping) or type(payload.get("found")) is not bool:
        raise ValueError("场景判断缺少布尔值 found")
    confidence = payload.get("confidence")
    if type(confidence) not in (int, float) or not 0 <= confidence <= 1:
        raise ValueError("场景判断的 confidence 必须是 0–1 的有限数值")
    return SceneConfirmation(found=payload["found"], confidence=float(confidence))
