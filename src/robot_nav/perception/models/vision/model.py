"""Hot62 R5。一个权重文件同时提供物体框、场景标签和逐类阈值。"""

from __future__ import annotations

import hashlib
from pathlib import Path

import torch
from PIL import Image
from torchvision.transforms.functional import pil_to_tensor

from ..targets import OBJECT_NAMES
from .engine.backbone.dinov3_adapter import DINOv3STAs
from .engine.deim.deim import DEIM
from .engine.deim.deim_decoder import DEIMTransformer
from .engine.deim.hybrid_encoder import HybridEncoder
from .objects import ObjectHead, SCORE_FLOOR
from .regions import normalize
from .scene import SceneHead


WEIGHTS = "hot62_r5.pth"
SHA256 = "5cb6bdaa8cd22f868c41e97bdff4ee6adc56c23b9f979cc8b80aea41e22bf248"
SIZE = 800


class VisionModel:
    def __init__(
        self, model_dir: Path, classes, device: str, confidence: float | None, scene_confidence: float, on_stage,
    ):
        self.device = torch.device(f"cuda:{device}" if device.isdigit() else device)
        self.classes = frozenset(classes)
        on_stage("loading_detector")
        weights = _weights(model_dir / WEIGHTS)
        config = weights["config"]
        self.detector = _detector(weights["detector"]).to(self.device)
        self.objects = ObjectHead(weights["rules"])
        self.objects.load_state_dict(weights["objects"], strict=True)
        self.objects.eval().requires_grad_(False).to(self.device)
        self.scene = SceneHead(config["scene_calibration"], scene_confidence)
        self.scene.load_state_dict(weights["scene"], strict=True)
        self.scene.eval().requires_grad_(False).to(self.device)
        self.thresholds = config["thresholds"] if confidence is None else [confidence] * len(OBJECT_NAMES)
        self.review_thresholds = config["review_thresholds"]

        on_stage("warming_up")
        self.infer(Image.new("RGB", (SIZE, SIZE)))
        self.selection = {
            "model_dir": str(model_dir), "device": str(self.device), "classes": classes,
            "confidence": confidence, "scene_confidence": scene_confidence,
            "thresholds": {name: self.thresholds[i] for i, name in enumerate(OBJECT_NAMES) if name in self.classes},
            "version": "Hot62 R5", "detector": WEIGHTS, "sha256": SHA256,
        }

    def infer(self, image: Image.Image) -> dict:
        """先在全图判断类别与位置，再按本次任务筛选物体。场景与物体来自同一帧。"""
        scored, logits = self.score_frame(image)
        return {"observations": self.select(scored, self.thresholds), "scene": self.scene.decode(logits)}

    @torch.inference_mode()
    def score_frame(self, image: Image.Image):
        """保留逐类阈值前的候选和场景分数，供导航与离线评测共用。"""
        rgb = image if image.mode == "RGB" else image.convert("RGB")
        frame = rgb.resize((SIZE, SIZE), Image.Resampling.BILINEAR)
        batch = normalize(pil_to_tensor(frame)[None], self.device)
        with torch.autocast("cuda", dtype=torch.float16, enabled=self.device.type == "cuda"):
            output, features = self.detector(batch)
        cls, pyramid, encoded, patches = features
        logits = self.scene(cls, pyramid, encoded, patches)
        scored = self.objects(rgb, output, patches, encoded, self.detector.backbone.dinov3)
        return scored, logits

    def select(self, scored, thresholds):
        return [
            {"class_text": OBJECT_NAMES[c - 1], "bbox_norm": box, "confidence": score}
            for c, score, box in scored
            if score >= thresholds[c - 1] and OBJECT_NAMES[c - 1] in self.classes
        ]


def _weights(path: Path):
    with path.open("rb") as stream:
        digest = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
        if digest.hexdigest() != SHA256:
            raise ValueError(f"视觉模型权重校验失败：{path}")
        stream.seek(0)
        weights = torch.load(stream, map_location="cpu", weights_only=True)
    config = weights["config"]
    if weights["format"] != "hot62-r5" or config["classes"] != list(OBJECT_NAMES):
        raise ValueError("视觉权重的版本或类别顺序与 Hot62 R5 不符")
    if config["input_size"] != SIZE or config["score_floor"] != SCORE_FLOOR:
        raise ValueError("输入尺寸或候选分数下限与权重不符")
    for name in ("thresholds", "review_thresholds"):
        cuts = config[name]
        if len(cuts) != len(OBJECT_NAMES) or not all(SCORE_FLOOR <= x <= 1 for x in cuts):
            raise ValueError(f"逐类阈值无效：{name}")
    return weights


def _detector(state):
    channels = [224, 224, 224]
    model = DEIM(
        backbone=DINOv3STAs(),
        encoder=HybridEncoder(
            in_channels=channels, hidden_dim=224, dim_feedforward=896, fuse_op="sum",
        ),
        decoder=DEIMTransformer(
            num_classes=len(OBJECT_NAMES), feat_channels=channels, hidden_dim=224, dim_feedforward=1792,
            num_layers=4, num_points=[3, 6, 3], activation="silu", mlp_act="silu",
        ),
    )
    model.load_state_dict(state, strict=True)
    return model.deploy().requires_grad_(False)
