"""用导航实际加载的 R6 处理单张图片。"""

import argparse
import json
from pathlib import Path

from PIL import Image

from ..targets import OBJECT_NAMES
from .model import VisionModel


def main():
    parser = argparse.ArgumentParser(description="用 Hot62 R6 同时检测物体和场景")
    parser.add_argument("image", type=Path)
    parser.add_argument("--model-dir", type=Path, default=Path("data/models"))
    parser.add_argument("--device", default="cuda")
    parser.add_argument("--review", action="store_true", help="使用复核阈值，默认使用导航逐类阈值")
    args = parser.parse_args()
    model = VisionModel(args.model_dir, OBJECT_NAMES, args.device, None, 0.60, lambda stage: None)
    with Image.open(args.image) as image:
        scored, logits = model.score_frame(image)
    thresholds = model.review_thresholds if args.review else model.thresholds
    result = {"observations": model.select(scored, thresholds), "scene": model.scene.decode(logits)}
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
