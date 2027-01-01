"""Hot62 R6 物体检测。合并同一帧两种视图的候选，再根据区域外观和画面上下文逐类打分。"""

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
        count = len(OBJECT_NAMES)
        if self.calibration.shape != (38,) or self.mix.shape != (count, 21) or self.strength.shape != (count,):
            raise ValueError("视觉权重中的区域打分参数与类别表不匹配")

    def forward(self, image, output, reverse, patches, encoded, visual):
        labels, scores, boxes, rivals, agreement = _pair_proposals(output, reverse)
        if not len(labels):
            return []
        context = _context(labels, scores, boxes, rivals, image.size)
        device = patches[0].device
        classes = torch.as_tensor(labels, device=device)
        regions = torch.as_tensor(np.column_stack([np.zeros(len(boxes)), boxes]), device=device, dtype=torch.float32)
        features = region_features(image, boxes, regions, patches, encoded, visual)
        evidence, appearance = self.region(features, classes)
        values = torch.cat([torch.as_tensor(context, device=device), evidence], dim=1)
        logits = self._scores(values, classes, appearance, labels, agreement)
        adjusted = self._adjust_boxes(boxes, scores, regions, classes, patches[-1], encoded)
        return _suppress(labels, adjusted, logits)

    def _scores(self, values, classes, appearance, labels, agreement):
        """先估计区域类别和定位质量，再结合两次观察的分数、重叠程度与竞争框校准。"""
        quality = self.quality(values, appearance, classes)
        by_class = self.alternate(values, appearance, classes)
        own = by_class.gather(1, (classes - 1)[:, None]).flatten()
        x = values.cpu().numpy().astype(np.float64)
        margin = x[:, 21]
        linear = (x @ self.calibration[:-1] + self.calibration[-1]).clip(-18.42068, 18.42068)
        base = (0.61 * linear + 0.63 * x[:, 0] + 0.16 * margin).clip(-11, 9)
        first, second, overlap = agreement.astype(np.float64).T
        peak = np.maximum(first, second).clip(0.005, 0.995)
        # 与训练时的 21 维校准向量保持同序。末列对应各类别的常数项。
        evidence = np.column_stack([
            base, x[:, 0], x[:, 24], quality.cpu().numpy(), own.cpu().numpy(),
            np.log(peak / (1 - peak)), (overlap - 0.49) * 0.83, x[:, 3].clip(-3, 3), margin.clip(-4, 4),
            x[:, 5], x[:, 7], x[:, 8], x[:, 9] - 4.25, x[:, 10] + 3, x[:, 14], x[:, 18], x[:, 20],
            (overlap > 0).astype(float) - 0.5, np.abs(first - second), x[:, 33] - x[:, 34], np.ones(len(x)),
        ])
        return (evidence * self.mix[labels - 1]).sum(1)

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


def _view_proposals(output, mirror=False):
    local = {key: value.cpu() for key, value in output.items()}
    if mirror:
        # DEIM 使用归一化中心和宽高，此处只需对称变换中心横坐标。
        boxes = local["pred_boxes"].float().clone()
        boxes[..., 0] = 1 - boxes[..., 0]
        local["pred_boxes"] = boxes
    return _proposals(local)


def _pair_proposals(output, reverse):
    """只融合相互最佳的同类框。相邻的两件物体不会共用同一个匹配框。"""
    labels, scores, boxes, rivals = _view_proposals(output)
    other, second, reflected, alternatives = _view_proposals(reverse, mirror=True)
    start = np.maximum(boxes[:, None, :2], reflected[None, :, :2])
    end = np.minimum(boxes[:, None, 2:], reflected[None, :, 2:])
    overlap = (end - start).clip(min=0).prod(2)
    area = (boxes[:, 2:] - boxes[:, :2]).prod(1)
    other_area = (reflected[:, 2:] - reflected[:, :2]).prod(1)
    ratio = overlap / (area[:, None] + other_area[None, :] - overlap).clip(min=1e-8)
    ratio *= labels[:, None] == other
    if ratio.size:
        best = ratio.argmax(1)
        mutual = np.arange(len(labels)) == ratio.argmax(0)[best]
        first = np.flatnonzero(mutual & (ratio.max(1) >= 0.41))
        partner = best[first]
    else:
        first = partner = np.empty(0, dtype=np.int64)
    iou = ratio[first, partner]
    single = np.ones(len(labels), dtype=bool)
    extra = np.ones(len(other), dtype=bool)
    single[first] = extra[partner] = False

    # 同时看见时，位置更多地参考分数高的视图。只看见一次时保留候选，降低初始分数。
    a, b = scores[first], second[partner]
    fraction = (0.48 * b**1.55 / (0.52 * a**1.55 + 0.48 * b**1.55))[:, None]
    paired = (0.52 * a + 0.48 * b) * (1 - 0.09 * (1 - iou))
    score = np.concatenate([0.65 * scores[single], 0.65 * second[extra], paired])
    classes = np.concatenate([labels[single], other[extra], labels[first]])
    rect = np.vstack([
        boxes[single], reflected[extra], (1 - fraction) * boxes[first] + fraction * reflected[partner],
    ])
    ambiguity = np.vstack([
        rivals[single], alternatives[extra], (1 - fraction) * rivals[first] + fraction * alternatives[partner],
    ])
    bounded = score.clip(0.0001, 0.9999)
    ambiguity[:, 1] = np.log(bounded / (1 - bounded)) - ambiguity[:, 0]
    agreement = np.vstack([
        np.column_stack([scores[single], np.zeros((single.sum(), 2))]),
        np.column_stack([np.zeros(extra.sum()), second[extra], np.zeros(extra.sum())]),
        np.column_stack([a, b, iou]),
    ])
    keep = np.flatnonzero(score >= 0.091)
    keep = keep[np.argsort(-score[keep], kind="stable")]
    keep = keep[batched_nms(
        torch.from_numpy(rect[keep]), torch.from_numpy(score[keep]), torch.from_numpy(classes[keep]), 0.60,
    ).numpy()]
    return classes[keep], score[keep], rect[keep], ambiguity[keep], agreement[keep].astype(np.float32)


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
