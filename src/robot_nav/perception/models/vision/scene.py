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
        self.context = _RoomContext()

    def forward(self, output, features, reverse, reflected):
        """共享物体检测器的特征，先算房间与视野分数，再决定是否接收结果。"""
        primary = self._read(output, features)
        secondary = self._read(reverse, reflected)
        return torch.lerp(primary, secondary, self.calibration["flip"])

    def _read(self, output, features):
        cls, pyramid, encoded, patches = features
        frame = _global_features(cls, pyramid, encoded, patches)
        tiles = _tiles(patches, encoded)
        scores = self.global_head(frame)
        scores[:, 14] = 0.25 * scores[:, 14] + 0.75 * self.view(frame)
        if tiles.is_cuda:
            tiles = tiles.half().float()
        layout = self.spatial(tiles)
        cal = self.calibration
        summary = self.context(frame, tiles, _object_layout(output), cal["use"])
        initial = 0.50 * scores + 0.52 * layout
        return (initial + cal["alpha"] * (summary - (1 - cal["prior"]) * initial))[0]

    def decode(self, logits):
        if not torch.isfinite(logits).all():
            raise ValueError("场景分数非有限")
        cal = self.calibration
        rooms = logits[:14] + logits.new_tensor(cal["bias"])
        scores = (rooms / cal["T"]).softmax(dim=0)
        view, scope, mixed = logits[14:].sigmoid().tolist()
        values, indices = scores.topk(2)
        best, second = values.tolist()
        ambiguous = (mixed >= cal["mixed"] or best < cal["top"]) and best - second < cal["margin"]
        unknown = view < cal["view"] or scope < cal["scope"] or ambiguous or best < self.min_confidence
        unknown = unknown or _visibility(rooms, logits[14:]) < cal["by_room"][int(indices[0])]
        label = "U00" if unknown else f"R{int(indices[0]) + 1:02d}"
        return {"label": label, "confidence": best}


def _visibility(rooms, quality):
    """在分类之前学习到的视野、适用范围和场景混合程度，分别约束可接受的房间证据。"""
    ordered = rooms.sort(descending=True).values
    certainty = (ordered[0] - ordered[1:].logsumexp(0)).clamp(-1, 3.5)
    view = quality[0].clamp(-4, 3.4)
    scope = quality[1].clamp(-4, 3)
    margin = (ordered[0] - ordered[1]).clamp(0, 4)
    return (torch.minimum(view - 1.55, scope - 0.88) + 0.32 * certainty + 0.13 * margin).item()


def _object_layout(output):
    """逐类汇总最强候选的位置、大小和次强分数，避免用导航阈值提前丢失场景线索。"""
    probabilities = output["pred_logits"].float().sigmoid()
    top, indices = probabilities.topk(5, dim=1)
    boxes = output["pred_boxes"].float().clamp(0, 1)
    x, y, w, h = boxes.gather(1, indices[:, 0, :, None].expand(-1, -1, 4)).unbind(2)
    first = top[:, 0]
    return torch.cat([
        first, top[:, 1], top[:, 2:].mean(1), first * (w * h).sqrt(), first * h,
        first * (y - 0.5), first * (x - 0.5).abs(),
    ], dim=1)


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


class _RoomContext(nn.Module):
    """将全图与物体布局作为查询，在 5 × 5 的局部特征上寻找房间判据。"""

    def __init__(self):
        super().__init__()
        self.register_buffer("center", torch.zeros(2592))
        self.register_buffer("scale", torch.ones(2592))
        self.register_buffer("mu", torch.zeros(992))
        self.register_buffer("inv", torch.ones(992))
        self.register_buffer("codes", torch.zeros(434))
        self.register_buffer("gain", torch.ones(434))
        self.frame = nn.Sequential(nn.Linear(2592, 352), nn.LayerNorm(352), nn.GELU())
        self.items = nn.Sequential(nn.Linear(434, 128), nn.LayerNorm(128), nn.GELU())
        self.grid = nn.Sequential(nn.Linear(992, 224), nn.LayerNorm(224), nn.GELU())
        self.query = nn.Linear(480, 112)
        self.keys = nn.Linear(224, 112)
        self.position = nn.Parameter(torch.zeros(25, 7))
        self.relative = nn.Linear(224, 7)
        self.back = nn.LayerNorm(448)
        self.readout = nn.Sequential(
            nn.Linear(928, 384), nn.LayerNorm(384), nn.GELU(), nn.Linear(384, 17),
        )

    def forward(self, frame, tiles, objects, weight):
        global_view = self.frame(((frame - self.center) * self.scale).clamp(-5, 5))
        local = self.grid(((tiles - self.mu) * self.inv).clamp(-5, 5))
        items = self.items(((objects - self.codes) * self.gain).clamp(-4, 6))
        view = torch.cat([global_view, weight * items], dim=1)
        query = self.query(view)[:, None, :]
        similarity = (self.keys(local) * query).reshape(-1, 25, 7, 16).sum(-1) * 0.25
        weights = (similarity + self.relative(local) + self.position).softmax(dim=1)
        pooled = (local.reshape(-1, 25, 7, 32) * weights[..., None]).sum(dim=1).flatten(1)
        evidence = self.back(torch.cat([pooled, local.mean(1)], dim=1))
        return self.readout(torch.cat([view, evidence], dim=1))
