"""YOLOE 文本模型边界：固定目标提示词，输出原任务类别与同帧分割。"""

from __future__ import annotations

import math
import os
from pathlib import Path
from typing import Any, Optional, Tuple

import numpy as np

from robot_nav.interfaces.types import TargetObservation
from robot_nav.perception.models.yoloe_targets import text_prompts


IMAGE_SIZE = 640
MAX_DETECTIONS = 10


class YoloEDetector:
    """提示词用于推理，输出类别保留物体目标或场景预设中的名称。"""

    def __init__(
        self, *, class_texts: Tuple[str, ...], model_path: Path, device: str,
        confidence_threshold: float, on_stage,
    ) -> None:
        prompts = text_prompts(class_texts)
        if not model_path.is_file():
            raise RuntimeError(f"缺少 YOLOE 文本模型文件：{model_path}")
        on_stage("importing_yolo")
        try:
            from ultralytics import YOLOE
        except ImportError as exc:
            raise RuntimeError("当前 Python 环境未安装 ultralytics") from exc

        on_stage("loading_yolo")
        # 在权重目录查找 mobileclip2_b.ts，避免切换运行目录时重下载。
        os.chdir(model_path.parent)
        self._model = YOLOE(str(model_path), verbose=False)
        if hasattr(self._model.model.model[-1], "lrpc"):
            raise ValueError(f"当前检测使用文本提示，请配置非 PF 权重：{model_path}")
        self._device = device
        self._confidence_threshold = confidence_threshold
        on_stage("encoding_class_text")
        self._model.set_classes(list(prompts))
        self._classes = class_texts
        self.selection = {
            "mode": "text",
            "model_path": str(model_path),
            "reason": "本轮目标使用固定文本提示词，未收录目标保留原文",
            "class_mapping": [
                {"target": target, "text_prompt": prompt}
                for target, prompt in zip(class_texts, prompts)
            ],
        }
        on_stage("warming_up")
        self.detect_boxes(np.zeros((IMAGE_SIZE, IMAGE_SIZE, 3), dtype=np.uint8))

    def detect_boxes(self, rgb: np.ndarray) -> Tuple[TargetObservation, ...]:
        """输入 H×W×3 的 RGB 图像，按置信度降序返回原图上的框和掩码。"""
        # Ultralytics 的 numpy 输入约定为 OpenCV BGR。
        bgr = np.ascontiguousarray(rgb[:, :, ::-1])
        results = self._model.predict(
            source=bgr,
            conf=self._confidence_threshold,
            imgsz=IMAGE_SIZE,
            max_det=MAX_DETECTIONS,
            device=self._device,
            half=self._device.startswith("cuda") or self._device.isdigit(),
            retina_masks=True,
            verbose=False,
        )
        if not results or results[0].boxes is None:
            return ()

        boxes = results[0].boxes.cpu().numpy()
        normalized_boxes = np.asarray(boxes.xyxyn, dtype=np.float64)
        confidences = np.asarray(boxes.conf, dtype=np.float64)
        classes = np.asarray(boxes.cls, dtype=np.int64)
        candidate_count = len(confidences)
        if candidate_count == 0:
            return ()

        masks = results[0].masks
        masks = masks.data.cpu().numpy().astype(bool) if masks is not None else None
        if masks is not None and masks.shape != (candidate_count, *rgb.shape[:2]):
            raise ValueError("YOLOE 掩码与原始 RGB 尺寸或检测框数量不一致")
        observations = []
        for index in np.argsort(-confidences):
            class_id = int(classes[index])
            if not 0 <= class_id < len(self._classes):
                continue
            bbox_norm = _normalized_box(normalized_boxes[index])
            confidence = float(confidences[index])
            if bbox_norm is None or not math.isfinite(confidence) or not 0.0 <= confidence <= 1.0:
                continue
            observations.append(TargetObservation(
                bbox_norm=bbox_norm,
                confidence=confidence, target_mask=masks[index] if masks is not None else None,
                class_text=self._classes[class_id],
            ))
            if len(observations) >= MAX_DETECTIONS:
                break
        return tuple(observations)


def _normalized_box(values: Any) -> Optional[Tuple[float, float, float, float]]:
    """将模型输出的归一化 xyxy 框裁到 [0, 1]，丢弃非有限或无面积的框。"""
    try:
        x_min, y_min, x_max, y_max = (float(value) for value in values)
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(value) for value in (x_min, y_min, x_max, y_max)):
        return None
    x_min = min(1.0, max(0.0, x_min))
    y_min = min(1.0, max(0.0, y_min))
    x_max = min(1.0, max(0.0, x_max))
    y_max = min(1.0, max(0.0, y_max))
    if x_min >= x_max or y_min >= y_max:
        return None
    return (x_min, y_min, x_max, y_max)
