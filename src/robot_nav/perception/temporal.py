"""一条视频流维护最近五个已推理帧，导航和可视化读取同一结果。"""

from __future__ import annotations

import math
from collections import Counter, deque
from dataclasses import dataclass, replace
from typing import Optional, Tuple

from robot_nav.interfaces.geometry import WorldPoint, wrap_angle
from robot_nav.interfaces.types import CameraSample, Pose2D, ScenePrediction, TargetObservation
from robot_nav.perception.object_localizer import association_position
from robot_nav.perception.snapshots import CapturedView, buffer_image, capture_view

WINDOW_SIZE = 5
MAX_TURN_RAD = math.radians(15)
MAX_TRAVEL_M = 0.5


@dataclass(frozen=True)
class Prediction:
    """单帧原始结果。框与拍摄时的 RGB-D、位姿、标定始终放在一起。"""

    view: CapturedView
    objects: Tuple[TargetObservation, ...]
    positions: Tuple[Optional[WorldPoint], ...]
    scene: ScenePrediction


@dataclass(frozen=True)
class VideoResult:
    """最新帧用于方向和覆盖，命中帧用于定位。短暂漏检时二者可能不同。"""

    frame_count: int
    latest: Prediction
    representative: CapturedView
    first_timestamp_s: float
    sample_count: int
    object_votes: Tuple[int, ...]
    scene_label: str
    scene_votes: int

    def details(self, object_index: int = 0):
        return {
            "frame_count": self.frame_count, "sample_count": self.sample_count,
            "window_start_s": self.first_timestamp_s,
            "window_end_s": self.latest.view.coverage.timestamp_s,
            "object_votes": self.object_votes[object_index] if self.object_votes else 0,
            "scene_label": self.scene_label,
            "scene_votes": self.scene_votes, "raw_scene_label": self.latest.scene.label,
            "raw_scene_confidence": self.latest.scene.confidence,
        }


class VideoWindow:
    """仅检测线程推进窗口。切换地图、视角变化或长时间断流时淘汰旧证据。"""

    def __init__(self, interval_s: float):
        self._frames = deque(maxlen=WINDOW_SIZE)
        self._max_gap_s = max(1.0, 2 * interval_s)
        self._count = 0

    def update(self, model, sample: CameraSample) -> Optional[VideoResult]:
        frames = self._frames
        if frames:
            last = frames[-1].view
            gap = sample.timestamp_s - last.coverage.timestamp_s
            if sample.map_frame_id != last.map_frame_id or gap > self._max_gap_s:
                frames.clear()
            elif gap <= 0:
                return None
        image = buffer_image(sample)
        objects, scene = model.infer(image)
        view = capture_view(sample, image)
        positions = tuple(
            association_position(item.bbox_norm, view.depth, sample.intrinsics, sample.extrinsics, sample.pose)
            for item in objects
        )
        # 只留连续的同向后缀，转出去再转回来不能接上转向前的票。
        while any(not same_viewpoint(old.view.coverage.pose, sample.pose) for old in frames):
            frames.popleft()
        frames.append(Prediction(view, objects, positions, scene))
        self._count += 1
        return _fuse(frames, self._count)


def same_viewpoint(a: Pose2D, b: Pose2D) -> bool:
    return (math.hypot(a.x_m - b.x_m, a.y_m - b.y_m) <= MAX_TRAVEL_M
            and abs(wrap_angle(a.yaw_rad - b.yaw_rad)) <= MAX_TURN_RAD)


def _fuse(frames, frame_count):
    counts = Counter(frame.scene.label for frame in frames if frame.scene.label != "U00")
    label, votes = counts.most_common(1)[0] if counts else ("U00", 0)
    if votes < 3:
        label = "U00"

    # 选最近一张有重复命中的图。窗口内较早的命中可以展示，但不重复创建导航线索。
    representative = frames[-1].view
    object_votes = ()
    for candidate in reversed(frames):
        if not candidate.objects:
            continue
        supported = Counter()
        for other in frames:
            if other is not candidate:
                supported.update(_matched_indices(candidate, other))
        if supported:
            objects = tuple(obj for i, obj in enumerate(candidate.objects) if i in supported)
            representative = replace(candidate.view, observations=objects)
            object_votes = tuple(1 + supported[i] for i in sorted(supported))
            break
    return VideoResult(
        frame_count, frames[-1], representative, frames[0].view.coverage.timestamp_s,
        len(frames), object_votes, label, votes,
    )


def _matched_indices(current, reference):
    matches = []
    for i, obj in enumerate(current.objects):
        for j, old in enumerate(reference.objects):
            overlap = instance_overlap(obj, current.positions[i], old, reference.positions[j])
            if overlap:
                matches.append((overlap, i, j))
    used, matched = set(), set()
    for _, i, j in sorted(matches, reverse=True):
        if i not in matched and j not in used:
            matched.add(i)
            used.add(j)
    return matched


def instance_overlap(obj, position, other, other_position) -> float:
    """窗口匹配和同视角线索去重共用实例判断，无法关联时返回零。"""
    if obj.class_text != other.class_text:
        return 0.0
    overlap = _iou(obj.bbox_norm, other.bbox_norm)
    if position is None or other_position is None:
        return overlap if overlap >= 0.5 else 0.0
    return overlap if overlap >= 0.3 and math.dist(position, other_position) <= 0.5 else 0.0


def _iou(a, b):
    width = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = width * height
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - intersection
    return intersection / union
