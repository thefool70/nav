"""圆形车身净空。按行生成圆盘跨度，人工墙检查和全图通行判断共用同一半径规则。"""

import math
from typing import Optional, Sequence, Tuple


def disk_spans(resolution_m: float, radius_m: float) -> Tuple[Tuple[int, int], ...]:
    """逐行返回相对中心的行偏移与左右各覆盖的格数，边界格按格心距离判定。"""
    limit = math.ceil(radius_m / resolution_m)
    spans = []
    for dr in range(-limit, limit + 1):
        for dc in range(limit, -1, -1):
            if math.hypot(dr, dc) * resolution_m <= radius_m:
                spans.append((dr, dc))
                break
    return tuple(spans)


def clearance_mask(
    occupancy: Sequence[Sequence[Optional[float]]], resolution_m: float, radius_m: float,
) -> Tuple[bytes, ...]:
    """从原始障碍（含人工墙）求净空禁入范围，不向占用数据写入膨胀值。"""
    if radius_m == 0:
        return ()
    height, width = len(occupancy), len(occupancy[0])
    mask = [bytearray(width) for _ in range(height)]
    spans = disk_spans(resolution_m, radius_m)
    for row, values in enumerate(occupancy):
        if values.count(None) == width:
            continue
        for col, value in enumerate(values):
            if value is None or value <= 0.5:
                continue
            for dr, half in spans:
                if 0 <= row + dr < height:
                    left, right = max(0, col - half), min(width, col + half + 1)
                    mask[row + dr][left:right] = b"\x01" * (right - left)
    return tuple(map(bytes, mask))
