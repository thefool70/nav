"""从整帧与候选特写中读取区域特征，并按物体大小估计框边界的偏移。"""

import torch
from PIL import Image
from torch import nn
from torch.nn import functional as F
from torchvision.ops import roi_align
from torchvision.transforms.functional import pil_to_tensor


def normalize(pixels, device):
    x = pixels.to(device, non_blocking=True).float() / 255.0
    mean = x.new_tensor([0.485, 0.456, 0.406])[None, :, None, None]
    std = x.new_tensor([0.229, 0.224, 0.225])[None, :, None, None]
    return (x - mean) / std


def region_features(image, boxes, regions, patches, encoded, visual):
    """整帧看物体周围的环境，原图裁剪保留小物体细节。两者使用同一套 DINO 权重。"""
    full = _frame_features(patches, encoded, regions)
    crops = torch.stack([_crop(image, box) for box in boxes])
    local = [_crop_features(visual, normalize(chunk, regions.device)) for chunk in crops.split(96)]
    features = torch.cat([full, torch.cat(local)], dim=1)
    return features.half().float() if features.is_cuda else features


def _crop(image, box):
    w, h = image.size
    x1, y1, x2, y2 = box
    x1, x2 = x1 * w, x2 * w
    y1, y2 = y1 * h, y2 * h
    dx, dy = max(2.0, (x2 - x1) * 0.13), max(2.0, (y2 - y1) * 0.13)
    rect = (max(0, int(x1 - dx)), max(0, int(y1 - dy)), min(w, round(x2 + dx)), min(h, round(y2 + dy)))
    return pil_to_tensor(image.crop(rect).resize((224, 224), Image.Resampling.BICUBIC))


def _crop_features(visual, x):
    with torch.autocast("cuda", dtype=torch.float16, enabled=x.is_cuda):
        (first, middle, final), cls = visual(x, (5, 8, 11))
    tokens = final.float().view(len(x), 14, 14, 384)
    core = tokens[:, 2:-2, 2:-2].mean((1, 2))
    mean = final.float().mean(1)
    return torch.cat([
        F.layer_norm(cls.float(), (384,)), mean, core - mean, final.float().amax(1) - mean,
        middle.float().mean(1), first.float().mean(1),
    ], dim=1)


def _sample(feature, regions, size):
    # 输入按 [所在帧, x1, y1, x2, y2] 排列，归一化框需要换到对应特征图的网格坐标。
    h, w = feature.shape[-2:]
    coords = regions * regions.new_tensor([1, w, h, w, h])
    return roi_align(feature.float(), coords, size, sampling_ratio=2, aligned=True)


def _frame_features(patches, encoded, regions):
    h, w = encoded[1].shape[-2:]
    maps = [p.transpose(1, 2).reshape(len(p), 384, h, w) for p in patches]
    patch = _sample(maps[-1], regions, 4).flatten(2)
    mean = patch.mean(2)
    start, end = regions[:, 1:3], regions[:, 3:]
    pad = (end - start) * 0.27
    context = torch.cat([regions[:, :1], (start - pad).clamp_min(0), (end + pad).clamp_max(1)], dim=1)
    around = _sample(maps[-1], context, 5).flatten(2).mean(2)
    result = [mean, patch.amax(2) - mean, around - mean]
    result.extend(_sample(layer, regions, 3).flatten(2).mean(2) for layer in [*maps[:-1], *encoded])
    return torch.cat(result, dim=1)


class RegionHead(nn.Module):
    """同一个区域同时提供类别、框质量和外观相似度，不需要在线文本模型。"""

    def __init__(self):
        super().__init__()
        self.register_buffer("center", torch.zeros(4896))
        self.register_buffer("scale", torch.ones(4896))
        self.body = nn.Sequential(
            nn.Linear(4896, 1024), nn.LayerNorm(1024), nn.GELU(),
            nn.Linear(1024, 1024), nn.LayerNorm(1024), nn.GELU(),
        )
        self.category = nn.Linear(1024, 63)
        self.quality = nn.Linear(1024, 62)
        self.appearance = nn.Linear(1024, 1152)
        self.register_buffer("prototypes", torch.zeros(225, 1152))
        self.register_buffer("prototype_labels", torch.zeros(225, dtype=torch.long))
        self.register_buffer("contrasts", torch.zeros(333, 1152))
        self.register_buffer("contrast_labels", torch.zeros(333, dtype=torch.long))

    def forward(self, features, classes):
        hidden = self.body(((features - self.center) * self.scale).clamp(-6, 6))
        category = self._class_evidence(hidden, classes)
        similarities = self._similarities(hidden, classes)
        # 前 2592 维来自整图，紧跟的 384 维是局部特写的 CLS。
        visual = torch.cat([hidden, features[:, 2592:2976]], dim=1)
        if features.is_cuda:
            visual = visual.half().float()
        return torch.cat([category, similarities], dim=1), visual

    def _class_evidence(self, hidden, classes):
        logits = self.category(hidden)
        own = logits.gather(1, classes[:, None]).flatten()
        background = logits[:, 0]
        rivals = logits[:, 1:].scatter(1, (classes - 1)[:, None], -100.0)
        best = rivals.amax(1)
        margin = own - torch.logaddexp(rivals.logsumexp(1), background)
        gap, foreground = own - best, own - background
        quality = self.quality(hidden).gather(1, (classes - 1)[:, None]).flatten()
        values = torch.stack([margin, gap, foreground, quality], dim=1)
        raw = torch.stack([own, background, best, quality.clamp_max(0)], dim=1)
        return torch.cat([values, values.sigmoid(), raw], dim=1)

    def _similarities(self, hidden, classes):
        appearance = F.normalize(self.appearance(hidden), dim=1)
        scores = appearance @ self.prototypes.T
        same = self.prototype_labels[None] == classes[:, None]
        positive = scores.masked_fill(~same, -2).amax(1)
        rival = scores.masked_fill(same, -2).amax(1)

        # 有专门的同类和易混样例时，用它们补充普通类别原型。
        contrasts = appearance @ self.contrasts.T
        labels = self.contrast_labels[None]
        match = contrasts.masked_fill(labels != classes[:, None], -2).amax(1)
        wrong = contrasts.masked_fill(labels != -classes[:, None], -2).amax(1)
        match = torch.where(match < -1, positive, match)
        wrong = torch.where(wrong < -1, rival, wrong)
        return torch.stack([positive, positive - rival, match, match - wrong], dim=1)


class BoxRefiner(nn.Module):
    """仅修正开发集上有收益的类别。四条边分别按原框的宽高回归，限制单次位移。"""

    def __init__(self):
        super().__init__()
        self.register_buffer("center", torch.zeros(832, 1, 1))
        self.register_buffer("scale", torch.ones(832, 1, 1))
        self.reduce = nn.Sequential(nn.Conv2d(832, 96, 1, bias=False), nn.BatchNorm2d(96), nn.SiLU())
        self.embedding = nn.Embedding(63, 24)
        self.hint = nn.Sequential(nn.Linear(34, 96), nn.SiLU(), nn.Linear(96, 96))
        self.mix = nn.Sequential(
            nn.Conv2d(96, 96, 3, padding=1, bias=False), nn.BatchNorm2d(96), nn.SiLU(),
            nn.Conv2d(96, 64, 3, padding=1, bias=False), nn.BatchNorm2d(64), nn.SiLU(),
            nn.AvgPool2d(2), nn.Flatten(),
        )
        self.out = nn.Sequential(nn.Linear(1058, 256), nn.LayerNorm(256), nn.SiLU(), nn.Linear(256, 4))

    def forward(self, last, encoded, regions, classes, strength):
        start, end = regions[:, 1:3], regions[:, 3:]
        side = end - start
        # 保留框外信息，伸出图像的部分由 ROI Align 补零。
        extended = torch.cat([regions[:, :1], start - 0.34 * side, end + 0.34 * side], dim=1)
        tokens = last.transpose(1, 2).reshape(len(last), 384, *encoded[1].shape[-2:])
        grid = torch.cat([_sample(layer, extended, 8) for layer in (tokens, encoded[0], encoded[1])], dim=1)
        if grid.is_cuda:
            grid = grid.half().float()
        box = regions[:, 1:]
        with torch.autocast("cuda", dtype=torch.float16, enabled=grid.is_cuda):
            feature = self.reduce(((grid - self.center) * self.scale).clamp(-8, 8))
            hint = torch.cat([
                self.embedding(classes), box, side.clamp_min(0.001).log(), (start < 0.01).float(), (end > 0.99).float(),
            ], dim=1)
            spatial = self.mix(feature + self.hint(hint)[:, :, None, None])
            offset = self.out(torch.cat([spatial, hint], dim=1)).float()
        delta = (0.15 * offset).clamp(-0.35, 0.35) * side.repeat(1, 2)
        adjusted = (box + delta).clamp(0, 1)
        return box + strength[:, None] * (adjusted - box)
