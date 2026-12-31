"""从同一帧提取房间布局和局部证据，视野不足时输出未知场景。"""

import torch
from torch import nn
from torch.nn import functional as F


class SceneHead(nn.Module):
    """14 个房间类别与视野、适用范围、混合场景 3 项判据。"""

    def __init__(self, calibration, min_confidence: float):
        super().__init__()
        self.calibration = calibration
        self.min_confidence = min_confidence
        self.global_head = _GlobalScene()
        self.view = _ViewQuality()
        self.spatial = _Layout()

    def forward(self, cls, pyramid, encoded, patches):
        features = _global_features(cls, pyramid, encoded, patches)
        scores = self.global_head(features)
        # 视野判据单独学习过局部特写、弱光和模糊画面。
        scores[:, 14] = 0.25 * scores[:, 14] + 0.75 * self.view(features)
        layout = self.spatial(_tiles(patches, encoded))
        return (0.50 * scores + 0.52 * layout)[0]

    def decode(self, logits):
        if not torch.isfinite(logits).all():
            raise ValueError("场景分数非有限")
        cal = self.calibration
        scores = (logits[:14] / cal["T"]).softmax(dim=0)
        view, scope, mixed = logits[14:].sigmoid().tolist()
        values, indices = scores.topk(2)
        best, second = values.tolist()
        ambiguous = (mixed >= cal["mixed"] or best < cal["top"]) and best - second < cal["margin"]
        unknown = view < cal["view"] or scope < cal["scope"] or ambiguous or best < self.min_confidence
        label = "U00" if unknown else f"R{int(indices[0]) + 1:02d}"
        return {"label": label, "confidence": best}


def _global_features(cls, pyramid, encoded, patches):
    pooled = [f.float().mean((2, 3)) for f in (pyramid[-2], pyramid[-1], encoded[-1])]
    last = patches[-1].float()
    mean = last.mean(1)
    # 按行展开的上半幅与全图之差，用来区分墙面、天花板和地面的布局。
    upper = last[:, :last.shape[1] // 2].mean(1)
    return torch.cat([
        cls.float(), *pooled, mean, last.amax(1) - mean, patches[1].float().mean(1), upper - mean,
    ], dim=1)


def _tiles(patches, encoded):
    """将两层 DINO 特征和最粗一层检测特征对齐到 5 × 5 网格。"""
    h, w = encoded[1].shape[-2:]
    layers = [p.transpose(1, 2).reshape(len(p), 384, h, w) for p in patches[1:]]
    layers.append(encoded[-1])
    pooled = [F.avg_pool2d(f.float(), f.shape[-1] // 5) for f in layers]
    return torch.cat(pooled, dim=1).flatten(2).transpose(1, 2)


class _GlobalScene(nn.Module):
    def __init__(self):
        super().__init__()
        self.norm = nn.LayerNorm(1056)
        self.hidden = nn.Linear(2592, 192)
        self.post = nn.LayerNorm(192)
        self.out = nn.Linear(192, 17)
        self.register_buffer("mu", torch.zeros(1536))
        self.register_buffer("inv", torch.ones(1536))

    def forward(self, features):
        frame = self.norm(features[:, :1056])
        detail = ((features[:, 1056:] - self.mu) * self.inv).clamp(-6, 6)
        hidden = self.hidden(torch.cat([frame, detail], dim=1))
        return self.out(self.post(F.gelu(hidden)))


class _ViewQuality(nn.Module):
    def __init__(self):
        super().__init__()
        self.register_buffer("center", torch.zeros(2592))
        self.register_buffer("scale", torch.ones(2592))
        self.layers = nn.Sequential(nn.Linear(2592, 128), nn.LayerNorm(128), nn.GELU(), nn.Linear(128, 1))

    def forward(self, features):
        x = ((features - self.center) * self.scale).clamp(-6, 6)
        return self.layers(x).flatten()


class _Layout(nn.Module):
    def __init__(self):
        super().__init__()
        self.register_buffer("mu", torch.zeros(992))
        self.register_buffer("inv", torch.ones(992))
        self.pool = nn.Sequential(nn.Linear(992, 128), nn.LayerNorm(128), nn.GELU())
        self.where = nn.Linear(128, 4)
        self.pos = nn.Parameter(torch.zeros(25, 4))
        self.fuse = nn.Sequential(
            nn.LayerNorm(256), nn.Linear(256, 160), nn.LayerNorm(160), nn.GELU(), nn.Linear(160, 17),
        )

    def forward(self, tiles):
        features = self.pool(((tiles - self.mu) * self.inv).clamp(-6, 6))
        # 每组通道独立选取有辨识度的位置，保留全图均值作参照。
        attention = (self.where(features) + self.pos).softmax(dim=1)
        groups = features.reshape(len(features), 25, 4, 32)
        selected = (groups * attention[..., None]).sum(1).flatten(1)
        return self.fuse(torch.cat([features.mean(1), selected], dim=1))
