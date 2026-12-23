"""常驻视觉模型子进程；标准输出传协议，日志保存阶段与卡顿时的调用栈。"""

from __future__ import annotations

from contextlib import redirect_stdout
import faulthandler
import json
from pathlib import Path
import sys
import traceback


def main() -> int:
    """持续接收单行 JSON 请求；模型首次请求时加载，此后复用并返回阶段事件和结果。"""
    model = None
    faulthandler.enable(file=sys.stderr)
    for line in sys.stdin.buffer:
        request = json.loads(line)

        def progress(stage):
            if not request.get("initialize"):
                return
            _send({"event": "progress", "stage": stage})
            print(f"视觉模型: {stage}", file=sys.stderr, flush=True)

        # 长时间未返回时保留 Python 栈，区分接收图像、权重加载和推理。
        faulthandler.dump_traceback_later(20.0, repeat=True, file=sys.stderr)
        try:
            rgb_bytes = sys.stdin.buffer.read(request["rgb_length"]) if "rgb_length" in request else None
            if rgb_bytes is not None and len(rgb_bytes) != request["rgb_length"]:
                raise EOFError("视频 RGB 管道提前结束")
            # 第三方模型常向 stdout 打印；重定向后，stdout 才能保持逐行 JSON 协议。
            with redirect_stdout(sys.stderr):
                if model is None:
                    progress("importing")
                    from PIL import Image
                    from robot_nav.perception.models.vision.model import VisionModel

                    model = VisionModel(
                        model_dir=Path(request["model_dir"]),
                        classes=tuple(request["classes"]),
                        device=request["device"],
                        confidence=request["confidence"],
                        enable_scene=request["enable_scene"],
                        on_stage=progress,
                    )
                    progress("ready")
                if request.get("initialize"):
                    result = {"selection": model.selection}
                else:
                    image = Image.frombytes("RGB", (request["width_px"], request["height_px"]), rgb_bytes)
                    result = model.infer(image, classify_scene=request["classify_scene"])
        except Exception as exc:
            traceback.print_exc(file=sys.stderr)
            result = {"error": str(exc) or type(exc).__name__}
        finally:
            faulthandler.cancel_dump_traceback_later()
        _send({"event": "result", "result": result})
    return 0


def _send(message):
    """协议写入原始 stdout，避免模型库的普通打印混入父进程消息。"""
    sys.__stdout__.write(json.dumps(message, allow_nan=False) + "\n")
    sys.__stdout__.flush()


if __name__ == "__main__":
    raise SystemExit(main())
