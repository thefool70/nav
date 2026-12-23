"""Hot62 R3 检测物体。场景任务在环视时另用 Hot60 v1.1 的原配特征分类。"""

from __future__ import annotations

import hashlib
from pathlib import Path

import torch
from PIL import Image
from torch import nn
from torchvision.ops import batched_nms, box_convert
from torchvision.transforms import functional as transforms

from ..targets import OBJECT_NAMES
from .engine.backbone.dinov3_adapter import DINOv3STAs
from .engine.deim.deim import DEIM
from .engine.deim.deim_decoder import DEIMTransformer
from .engine.deim.hybrid_encoder import HybridEncoder


DETECTOR = ("hot62_r3_at200_best_ema_23.pth", "368907982aebef461fba820c1b513b389860b4880c2b5a290ebf90bc9fbee23b")
# 场景头在这个特定的主干上训练。即使 R3 的特征形状相同，也不能混用。
SCENE_FEATURES = ("hot60_v1p1_best_ema_24.pth", "40260f886cafac689a639e8962fe9091897c1bac1108d701ba06a090d63d6d62")
SCENE_HEAD = ("scene_head_v1p1_A_visual20261214.pth", "3bdedafba0ff8d7de5dfd9d088667a2c1325a8c1333796652086d0e30043f204")
SIZE = 640


class VisionModel:
    def __init__(self, model_dir: Path, classes, device: str, confidence: float, enable_scene: bool, on_stage):
        self.device = torch.device(f"cuda:{device}" if device.isdigit() else device)
        self.classes = frozenset(classes)
        self.confidence = confidence
        on_stage("loading_detector")
        self.detector = _load_detector(model_dir, DETECTOR, len(OBJECT_NAMES)).to(self.device)
        self.scene = None
        if enable_scene:
            on_stage("loading_scene_classifier")
            self.scene = SceneClassifier(model_dir / "hot60").to(self.device)
        # 在创建设备之前验证本次任务的所有推理路径。
        on_stage("warming_up")
        self.infer(Image.new("RGB", (SIZE, SIZE)), classify_scene=enable_scene)
        self.selection = {
            "model_dir": str(model_dir), "device": str(self.device), "classes": classes,
            "confidence": confidence, "version": "Hot62 R3 at200 EMA 23",
            "detector": DETECTOR[0], "scene_head": SCENE_HEAD[0] if enable_scene else None,
        }

    @torch.inference_mode()
    def infer(self, image: Image.Image, *, classify_scene: bool) -> dict:
        """保持交接版的 RGB 拉伸预处理。归一化 xyxy 可直接投回原图上的深度。"""
        tensor = transforms.to_tensor(transforms.resize(image, [SIZE, SIZE]))
        tensor = transforms.normalize(tensor, [0.485, 0.456, 0.406], [0.229, 0.224, 0.225])
        batch = tensor.unsqueeze(0).to(self.device)
        with torch.autocast("cuda", dtype=torch.float16, enabled=self.device.type == "cuda"):
            output = self.detector(batch)
        result = {"observations": _target_boxes(output, self.classes, self.confidence)}
        if classify_scene:
            if self.scene is None:
                raise RuntimeError("物体任务未加载场景分类器")
            result["scene"] = self.scene(batch)
        return result


def _weights(folder, spec):
    filename, expected = spec
    path = folder / filename
    with path.open("rb") as stream:
        digest = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
        if digest.hexdigest() != expected:
            raise ValueError(f"视觉模型权重校验失败：{path}")
        stream.seek(0)
        return torch.load(stream, map_location="cpu", weights_only=True)


def _load_detector(folder, spec, num_classes: int) -> DEIM:
    """两版 DEIMv2 共用网络结构，按各自的类别数严格加载整份 EMA。"""
    channels = [224, 224, 224]
    size = [SIZE, SIZE]
    model = DEIM(
        backbone=DINOv3STAs(),
        encoder=HybridEncoder(
            in_channels=channels, hidden_dim=224, dim_feedforward=896,
            fuse_op="sum", eval_spatial_size=size,
        ),
        decoder=DEIMTransformer(
            num_classes=num_classes, feat_channels=channels, hidden_dim=224, dim_feedforward=1792,
            num_layers=4, num_points=[3, 6, 3], activation="silu", mlp_act="silu",
            eval_spatial_size=size,
        ),
    )
    model.load_state_dict(_weights(folder, spec)["ema"]["module"], strict=True)
    return model.deploy().requires_grad_(False)


class SceneClassifier(nn.Module):
    """只保留原场景头依赖的特征层，旧检测解码器不进显存。"""

    def __init__(self, folder: Path):
        super().__init__()
        source = _load_detector(folder, SCENE_FEATURES, 60)
        self.backbone = source.backbone
        self.encoder = source.encoder
        self.head = SceneHead()
        self.head.load_state_dict(_weights(folder, SCENE_HEAD), strict=True)
        self.eval().requires_grad_(False)

    def forward(self, batch):
        with torch.autocast("cuda", dtype=torch.float16, enabled=batch.is_cuda):
            pyramid, cls = self.backbone(batch)
            encoded = self.encoder(pyramid)
        return self.head(cls, pyramid[-2], pyramid[-1], encoded[-1])


class SceneHead(nn.Module):
    """A_visual20261214。前 14 项为场景，末 3 项判断视野、适用范围和混合场景。"""

    def __init__(self):
        super().__init__()
        self.v = nn.Sequential(
            nn.LayerNorm(1056), nn.Linear(1056, 192), nn.GELU(), nn.LayerNorm(192), nn.Dropout(0.2),
        )
        self.out = nn.Linear(192, 17)

    def forward(self, cls, middle, coarse, encoded):
        # 对应训练时的 384 维原始 CLS 和三组 224 维全局均值。
        pooled = [feature.float().mean((2, 3)) for feature in (middle, coarse, encoded)]
        logits = self.out(self.v(torch.cat([cls.float(), *pooled], dim=1)))[0]
        if not torch.isfinite(logits).all():
            raise ValueError("Hot60 场景头输出非有限值")
        # scene_calibration.json 的温度和拒识规则。U00 仅代表当前图像无法判别。
        scores = (logits[:14] / 0.7255159468991887).softmax(dim=0)
        view, scope, mixed = logits[14:].sigmoid().tolist()
        values, indices = scores.topk(2)
        best, second = values.tolist()
        ambiguous = (mixed >= 0.15 or best < 0.35) and best - second < 0.12
        unknown = view < 0.45 or scope < 0.55 or ambiguous
        label = "U00" if unknown else f"R{int(indices[0]) + 1:02d}"
        return {"label": label, "confidence": best}


def _target_boxes(output, classes, threshold):
    """先在全部类别上去重和辨别镜像，再交付与任务相关的实例。"""
    logits = output["pred_logits"][0]
    num_classes = logits.shape[-1]
    if num_classes != len(OBJECT_NAMES):
        raise ValueError(f"检测输出 {num_classes} 类，与类别表不符")
    scores, index = logits.sigmoid().flatten().topk(300)
    # 展平后的下标同时编码候选框和类别。类别表编号从 H01 开始。
    labels = (index % num_classes + 1).cpu()
    boxes = box_convert(output["pred_boxes"][0, index // num_classes].float(), "cxcywh", "xyxy").cpu()
    scores = scores.double().cpu()
    if not torch.isfinite(boxes).all() or not torch.isfinite(scores).all():
        raise ValueError("Hot62 检测框或分数非有限")
    boxes = boxes.double().clamp_(0, 1)
    valid = (boxes[:, 2:] > boxes[:, :2]).all(dim=1)
    boxes, scores, labels = boxes[valid], scores[valid], labels[valid]

    # 同类 NMS 后，分别合并桶盆/垃圾桶、饮水机/洗衣机的重叠框。
    keep = batched_nms(boxes, scores, labels, 0.65)
    groups = labels[keep].clone()
    groups[groups == 50] = 49
    groups[groups == 21] = 35
    keep = keep[batched_nms(boxes[keep], scores[keep], groups, 0.75)]
    mirrors = boxes[keep[(labels[keep] == 12) & (scores[keep] >= 0.75)]]
    targets = []
    for i in keep.tolist():
        category = int(labels[i])
        name = OBJECT_NAMES[category - 1]
        if scores[i] < threshold or name not in classes:
            continue
        box = boxes[i]
        if category != 12 and len(mirrors):
            overlap = torch.minimum(mirrors[:, 2:], box[2:]) - torch.maximum(mirrors[:, :2], box[:2])
            area = (box[2:] - box[:2]).prod()
            if (overlap.clamp_min(0).prod(dim=1) >= 0.95 * area).any():
                continue
        targets.append({"class_text": name, "bbox_norm": box.tolist(), "confidence": float(scores[i])})
    return targets
