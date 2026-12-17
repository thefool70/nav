"""停靠后只统计本轮环视各方向的单帧分类，每个有效方向一票。"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
from typing import Iterable, Mapping, Tuple


@dataclass(frozen=True)
class SceneVote:
    """没有任何场景获得明确多数时，继续搜索并保留线索物体。"""

    counts: Mapping[str, int]
    valid_votes: int
    target_votes: int
    confirmed: bool
    rejected: bool


def vote_scene(labels: Iterable[str], target_ids: Tuple[str, ...]) -> SceneVote:
    """排除未知票。目标至少获两票且严格过半才确认，其他单一场景同样胜出才否决。"""
    counts = Counter(label for label in labels if label != "U00")
    valid_votes = sum(counts.values())
    target_votes = sum(count for label, count in counts.items() if label in target_ids)
    required = max(2, valid_votes // 2 + 1)
    return SceneVote(
        counts=dict(counts),
        valid_votes=valid_votes,
        target_votes=target_votes,
        confirmed=target_votes >= required,
        rejected=any(count >= required for label, count in counts.items() if label not in target_ids),
    )
