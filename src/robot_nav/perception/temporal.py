"""视频用最近的同向推理帧，停稳扫描和环视各用独立连拍。每帧最多贡献一票。"""

from __future__ import annotations

import math
from collections import Counter, deque
from dataclasses import dataclass
from typing import Optional, Tuple

from robot_nav.interfaces.geometry import WorldPoint, wrap_angle
from robot_nav.interfaces.types import Pose2D, ScenePrediction, TargetObservation
from robot_nav.perception.object_localizer import association_position

WINDOW_SIZE = 5
MAX_VIDEO_AGE_S = 1.0
MAX_TURN_RAD = math.radians(15)
MAX_TRAVEL_M = 0.5


@dataclass(frozen=True)
class Prediction:
    """只保存推理结果和粗略位置，移动窗口不持有历史图像。"""

    map_id: str
    pose: Pose2D
    timestamp_s: float
    objects: Tuple[TargetObservation, ...]
    positions: Tuple[Optional[WorldPoint], ...]
    scene: ScenePrediction


def predict(model, image, depth, map_id, pose, timestamp_s) -> Prediction:
    objects, scene = model.infer(image)
    positions = tuple(
        association_position(item.bbox_norm, depth, image.intrinsics, image.camera_extrinsics_in_robot, pose)
        for item in objects
    )
    return Prediction(map_id, pose, timestamp_s, objects, positions, scene)


@dataclass(frozen=True)
class Fusion:
    """所有交付的框都来自同一张实拍图，index 指向该图。"""

    index: int
    observations: Tuple[TargetObservation, ...]
    scene_label: str
    scene_votes: int
    sample_count: int
    raw: Prediction
    object_votes: int

    def details(self):
        return {
            "object_votes": self.object_votes,
            "scene_label": self.scene_label, "scene_votes": self.scene_votes,
            "sample_count": self.sample_count, "raw_scene_label": self.raw.scene.label,
            "raw_scene_confidence": self.raw.scene.confidence,
        }


class VideoWindow:
    """仅由视频检测线程推进。暂停与恢复时更换窗口，隔离跨阶段的在途结果。"""

    def __init__(self):
        self._frames = deque(maxlen=WINDOW_SIZE)

    def push(self, frame: Prediction) -> Optional[Fusion]:
        frames = self._frames
        if frames and frames[-1].map_id == frame.map_id and frame.timestamp_s <= frames[-1].timestamp_s:
            return None
        # 只取连续的同向后缀。转出去再转回来，不能接上转向前的票。
        while any(frame.timestamp_s - old.timestamp_s > MAX_VIDEO_AGE_S
                  or not same_viewpoint(old.map_id, old.pose, frame.map_id, frame.pose) for old in frames):
            frames.popleft()
        frames.append(frame)
        # 视频只交付当前帧里的框。历史命中可以佐证，不能在目标消失后再发线索。
        return _fuse(tuple(frames), (len(frames) - 1,))


def same_viewpoint(map_a, a: Pose2D, map_b, b: Pose2D, *, stationary=False) -> bool:
    """连拍必须仍对应原扫描覆盖。移动视频允许更大位移，实例另查框重叠和深度。"""
    travel_m = 0.10 if stationary else MAX_TRAVEL_M
    turn_rad = math.radians(5) if stationary else MAX_TURN_RAD
    return (map_a == map_b and math.hypot(a.x_m - b.x_m, a.y_m - b.y_m) <= travel_m
            and abs(wrap_angle(a.yaw_rad - b.yaw_rad)) <= turn_rad)


def fuse_burst(frames: Tuple[Prediction, ...]) -> Fusion:
    """停稳后五帧都可作定位图。即使末帧漏检，仍能选中前面重复出现的物体。"""
    return _fuse(frames, range(len(frames)))


def _fuse(frames, candidate_indices):
    counts = Counter(frame.scene.label for frame in frames if frame.scene.label != "U00")
    label, votes = counts.most_common(1)[0] if counts else ("U00", 0)
    if votes < 3:
        label = "U00"

    selected = len(frames) - 1
    confirmed = ()
    object_votes = 0
    for index in candidate_indices:
        # 同类框与另一帧匹配就满足两帧。每对帧一对一关联，避免一个框支持多个邻近实例。
        supported = Counter()
        for other, reference in enumerate(frames):
            if index != other:
                supported.update(_matched_indices(frames[index], reference))
        objects = tuple(obj for i, obj in enumerate(frames[index].objects) if i in supported)
        if objects and (not confirmed or objects[0].confidence > confirmed[0].confidence):
            confirmed, selected = objects, index
            object_votes = 1 + supported[min(supported)]
    return Fusion(selected, confirmed, label, votes, len(frames), frames[selected], object_votes)


def _matched_indices(current, reference):
    matches = []
    for i, obj in enumerate(current.objects):
        for j, old in enumerate(reference.objects):
            if obj.class_text != old.class_text:
                continue
            overlap = _iou(obj.bbox_norm, old.bbox_norm)
            a, b = current.positions[i], reference.positions[j]
            if a is None or b is None:
                if overlap < 0.5:
                    continue
            elif overlap < 0.3 or math.dist(a, b) > 0.5:
                continue
            matches.append((overlap, i, j))
    used, matched = set(), set()
    for _, i, j in sorted(matches, reverse=True):
        if i not in matched and j not in used:
            matched.add(i)
            used.add(j)
    return matched


def _iou(a, b):
    width = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = width * height
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - intersection
    return intersection / union
