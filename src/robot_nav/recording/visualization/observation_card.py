"""展示 Hot62 R3 拍摄时的 RGB、检测框、场景与拍摄位置。"""

from __future__ import annotations

import math

import numpy as np

from robot_nav.recording.visualization.panels import BBOX_RGB, ascii_only
from robot_nav.recording.visualization.perception_trace import detection_text, scene_text


def render_observation_card(node, color, font):
    """主面板和世界节点共用一张缩略图卡片，原图另存于 V1/rgb。"""
    try:
        from PIL import Image, ImageDraw, ImageFont
    except ImportError:
        return node["thumbnail"]

    fallback_font = font is None
    font = font or ImageFont.load_default()
    pad, width, line = 14, 376, 24
    rgb = Image.fromarray(node["thumbnail"])
    card = Image.new("RGB", (width, 240 + line * 5 + pad * 2), (23, 27, 34))
    draw = ImageDraw.Draw(card)
    draw.rectangle((0, 0, card.width - 1, card.height - 1), outline=color, width=2)
    job = node["job"]
    title = f"J{node['job_id']}  /  {node['source']} #{job['frame_count']}  /  {node['state']}"
    draw.text((pad, pad), title, font=font, fill=color)
    left, top = (width - rgb.width) // 2, pad + line + (240 - rgb.height) // 2
    card.paste(rgb, (left, top))
    detection = job["detection"]
    if detection["found"]:
        x1, y1, x2, y2 = detection["bbox_norm"]
        draw.rectangle(
            (left + x1 * (rgb.width - 1), top + y1 * (rgb.height - 1),
             left + x2 * (rgb.width - 1), top + y2 * (rgb.height - 1)),
            outline=BBOX_RGB, width=2,
        )
    pose = node["pose"]
    details = [
        f"Hot62 R3  {detection_text(job)}",
        f"Scene  {job['scene_label'] if fallback_font else scene_text(job)}",
        f"({pose['x_m']:.2f}, {pose['y_m']:.2f}) m  /  {math.degrees(node['heading']):.0f} deg",
        f"Navigation  {node['navigation']}",
    ]
    for index, detail in enumerate(details, start=1):
        if fallback_font:
            detail = ascii_only(detail)
        draw.text((pad, pad + 240 + line * index), detail, font=font, fill=(225, 231, 240))
    return np.asarray(card)
