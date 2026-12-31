"""Hot62 单帧物体检测。用整张图中的所有候选判断重复、遮挡和类别冲突。"""

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from torchvision.ops import batched_nms, box_convert

from ..targets import OBJECT_NAMES
from .regions import BoxRefiner, RegionHead, region_features


# 低分候选参与同图判断。导航用的逐类阈值在最终去重之后应用。
PROPOSAL_FLOOR = 0.075
SCORE_FLOOR = 0.028


class ObjectHead(nn.Module):
    def __init__(self, rules):
        super().__init__()
        self.region = RegionHead()
        self.quality = _Quality()
        self.alternate = _CategoryScores()
        self.bounds = BoxRefiner()
        self.calibration = np.asarray(rules["calibration"], dtype=np.float64)
        self.mix = np.asarray(rules["mix"], dtype=np.float64)
        self.strength = np.asarray(rules["box_strength"], dtype=np.float32)
        self.recovery = np.full(62, -np.inf)
        for category, bias in rules["recovery"].items():
            self.recovery[int(category) - 1] = bias

    def forward(self, image, output, patches, encoded, visual):
        labels, scores, boxes, rivals = _proposals(output)
        if not len(labels):
            return []
        context = _context(labels, scores, boxes, rivals, image.size)
        device = patches[0].device
        classes = torch.as_tensor(labels, device=device)
        regions = torch.as_tensor(np.column_stack([np.zeros(len(boxes)), boxes]), device=device, dtype=torch.float32)
        features = region_features(image, boxes, regions, patches, encoded, visual)
        evidence, appearance = self.region(features, classes)
        values = np.column_stack([context, evidence.cpu().numpy()])

        logits, extra_labels, extra_logits = self._scores(values, classes, appearance)
        adjusted = self._adjust_boxes(boxes, scores, regions, classes, patches[-1], encoded)
        # 只给有开发集证据的易混类别补回候选。新类别沿用原框，不能套用原类别的边界偏移。
        recover = np.isfinite(self.recovery[extra_labels - 1])
        labels = np.concatenate([labels, extra_labels[recover]])
        boxes = np.concatenate([adjusted, boxes[recover]])
        logits = np.concatenate([logits, extra_logits[recover]])
        return _suppress(labels, boxes, logits)

    def _scores(self, values, classes, appearance):
        category = classes.cpu().numpy() - 1
        x = torch.as_tensor(values, device=classes.device, dtype=torch.float32)
        quality = self.quality(x, appearance, classes).cpu().numpy()
        by_class = self.alternate(x, appearance, classes)
        own = by_class.gather(1, (classes - 1)[:, None]).flatten().cpu().numpy()
        by_class.scatter_(1, (classes - 1)[:, None], -100)
        second, index = by_class.max(dim=1)
        other = index.cpu().numpy()
        bias = self.recovery[other]

        # 分值均在 logit 空间合并。第 0 列为检测器分数，第 21 列起为区域证据。
        margin, roi_quality = values[:, 21], values[:, 24]
        linear = (values @ self.calibration[:-1] + self.calibration[-1]).clip(-18.420680734, 18.420680734)
        base = (0.61 * linear + 0.63 * values[:, 0] + 0.16 * margin).clip(-11, 9)
        components = np.column_stack([base, values[:, 0], roi_quality, quality])
        weights = self.mix[category]
        first = (components * weights[:, :4]).sum(1).clip(-11, 9)
        rate = weights[:, 4]
        logits = ((1 - rate) * first + rate * own).clip(-11, 9)
        return logits, other + 1, (second.cpu().numpy() + bias).clip(-11, 9)

    def _adjust_boxes(self, boxes, scores, regions, classes, last, encoded):
        strength = self.strength[classes.cpu().numpy() - 1]
        rows = np.flatnonzero((scores >= 0.155) & (strength > 0))
        if not len(rows):
            return boxes
        index = torch.as_tensor(rows, device=regions.device)
        amount = torch.as_tensor(strength[rows], device=regions.device)
        refined = self.bounds(last, encoded, regions[index], classes[index], amount)
        adjusted = boxes.copy()
        adjusted[rows] = refined.cpu().numpy()
        return adjusted


def _proposals(output):
    """保存解码器候选编号，去重后仍能查出这个位置上第二个最可能的类别。"""
    logits = output["pred_logits"][0]
    count = logits.shape[-1]
    if count != len(OBJECT_NAMES):
        raise ValueError(f"检测输出 {count} 类，与类别表不符")
    scores, index = logits.sigmoid().flatten().topk(300)
    query = index // count
    labels = (index % count + 1).cpu()
    boxes = box_convert(output["pred_boxes"][0, query].float(), "cxcywh", "xyxy").cpu().double()
    scores = scores.cpu().double()
    if not torch.isfinite(boxes).all() or not torch.isfinite(scores).all():
        raise ValueError("检测框或分数非有限")
    boxes.clamp_(0, 1)
    valid = (boxes[:, 2:] > boxes[:, :2]).all(dim=1)
    boxes, scores, labels = boxes[valid], scores[valid], labels[valid]
    query = query.cpu()[valid]

    keep = batched_nms(boxes, scores, labels, 0.65)
    # 桶盆与垃圾桶、饮水机与洗衣机可能在同一位置重复出现。
    groups = labels[keep].clone()
    groups[groups == 50] = 49
    groups[groups == 21] = 35
    keep = keep[batched_nms(boxes[keep], scores[keep], groups, 0.75)]
    keep = keep[scores[keep] >= PROPOSAL_FLOOR]
    mirrors = boxes[keep[(labels[keep] == 12) & (scores[keep] >= 0.75)]]
    if len(mirrors):
        candidates = boxes[keep]
        start = torch.maximum(mirrors[:, None, :2], candidates[None, :, :2])
        end = torch.minimum(mirrors[:, None, 2:], candidates[None, :, 2:])
        area = (candidates[:, 2:] - candidates[:, :2]).prod(1)
        inside = ((end - start).clamp_min(0).prod(2) >= 0.95 * area).any(0)
        keep = keep[~inside | (labels[keep] == 12)]

    classes = labels[keep]
    raw = logits.float().cpu()[query[keep]]
    own = raw.gather(1, (classes - 1)[:, None]).flatten()
    raw.scatter_(1, (classes - 1)[:, None], -100)
    rival = raw.amax(1)
    ambiguity = torch.stack([rival, own - rival, raw.logsumexp(1)], dim=1)
    return classes.numpy(), scores[keep].numpy(), boxes[keep].numpy(), ambiguity.numpy()


def _context(labels, scores, boxes, rivals, size):
    """按训练时的顺序计算 21 项分数、重叠、尺寸和画面位置特征。"""
    side = boxes[:, 2:] - boxes[:, :2]
    area = side.prod(1)
    start = np.maximum(boxes[:, None, :2], boxes[None, :, :2])
    end = np.minimum(boxes[:, None, 2:], boxes[None, :, 2:])
    intersection = (end - start).clip(min=0).prod(2)
    iou = intersection / (area[:, None] + area[None, :] - intersection)
    coverage = intersection / area[:, None]
    same = labels[:, None] == labels
    other = ~same
    np.fill_diagonal(same, False)
    conflict = np.zeros_like(same)
    for category, rival in ((29, 28), (19, 28), (23, 20), (35, 20), (58, 32), (32, 28), (50, 49), (49, 50)):
        conflict |= (labels[:, None] == category) & (labels == rival)
    pixels = side * np.asarray(size)
    edge = np.minimum(boxes[:, :2], 1 - boxes[:, 2:])
    odds = np.log(scores.clip(0.001, 0.999) / (1 - scores).clip(0.001, 1.0))
    strongest = (same * scores).max(1)
    return np.column_stack([
        odds, scores, rivals, (same * scores * iou).max(1), strongest, (other * scores * iou).max(1),
        (other * scores * coverage).max(1), (conflict * scores * coverage).max(1),
        0.5 * np.log(pixels.prod(1).clip(min=0.01)), np.log(area + 1e-8), np.abs(np.log(pixels[:, 0] / pixels[:, 1])),
        edge < 0.014, (1 - edge.min(1) / 0.06).clip(0, 1), np.abs(boxes[:, :2] + boxes[:, 2:] - 1),
        (strongest - scores).clip(min=0), np.minimum(0, rivals[:, 1]), strongest > scores,
    ]).astype(np.float32)


def _suppress(labels, boxes, logits):
    if not np.isfinite(logits).all() or not np.isfinite(boxes).all() or np.any(boxes[:, 2:] <= boxes[:, :2]):
        raise ValueError("物体分数或修正后的边界无效")
    keep = batched_nms(torch.from_numpy(boxes), torch.from_numpy(logits), torch.from_numpy(labels), 0.5)
    scores = 1.0 / (1.0 + np.exp(-logits))
    return [(int(labels[i]), float(scores[i]), boxes[i].tolist()) for i in keep.tolist() if scores[i] >= SCORE_FLOOR]


class _Quality(nn.Module):
    def __init__(self):
        super().__init__()
        self.register_buffer("mean", torch.zeros(37))
        self.register_buffer("scale", torch.ones(37))
        self.label = nn.Embedding(63, 24)
        self.appearance = nn.Sequential(nn.Linear(1408, 96, bias=False), nn.LayerNorm(96), nn.SiLU())
        self.merge = nn.Sequential(
            nn.Linear(157, 128), nn.LayerNorm(128), nn.SiLU(),
            nn.Linear(128, 64), nn.LayerNorm(64), nn.SiLU(), nn.Linear(64, 1),
        )

    def forward(self, x, visual, classes):
        values = ((x - self.mean) * self.scale).clamp(-6, 6)
        features = torch.cat([values, self.label(classes), self.appearance(visual)], dim=1)
        return self.merge(features).flatten()


class _CategoryScores(nn.Module):
    """根据同一画面中的其他物体和当前框的外观，重新估计所有类别的分数。"""

    def __init__(self):
        super().__init__()
        self.register_buffer("mu", torch.zeros(37))
        self.register_buffer("inv", torch.ones(37))
        self.visual = nn.Sequential(nn.LayerNorm(1408), nn.Linear(1408, 256), nn.LayerNorm(256), nn.GELU())
        self.physical = nn.Sequential(nn.Linear(161, 96), nn.LayerNorm(96), nn.SiLU())
        self.out = nn.Sequential(nn.Linear(352, 224), nn.LayerNorm(224), nn.SiLU(), nn.Linear(224, 62))
        self.affinity = nn.Embedding(63, 62)

    def forward(self, x, visual, classes):
        values = ((x - self.mu) * self.inv).clamp(-6, 6)
        one_hot = F.one_hot(classes - 1, num_classes=62).float()
        maxima = x.new_zeros(62)
        maxima.scatter_reduce_(0, classes - 1, x[:, 1], reduce="amax")
        scene = maxima.half().float().expand(len(x), -1)
        info = self.physical(torch.cat([values, 4 * one_hot, scene], dim=1))
        scores = self.out(torch.cat([self.visual(visual), info], dim=1)) + self.affinity(classes)
        return scores + one_hot * (0.66 * x[:, :1] + 3.8) - 4.5
