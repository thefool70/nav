"""YOLOE 常驻进程；RGB 管道、阶段进度与超时收尾。"""

from __future__ import annotations

import base64
import json
import os
import subprocess
import tempfile
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from queue import Empty, Queue
from typing import Tuple

import numpy as np

from robot_nav.interfaces.types import TargetObservation
from robot_nav.perception.snapshots import PackedImage


@dataclass(frozen=True)
class ObjectModelConfig:
    """YOLOE 的运行环境与视频采样频率；扫描图另外按需检测一次。"""

    python_executable: str
    class_text: str
    device: str
    yolo_model: Path
    timeout_s: float
    frequency_hz: float


class ObjectModelProcess:
    """持有一个 YOLOE 进程，扫描和视频请求通过互斥锁串行执行。"""

    def __init__(self, config: ObjectModelConfig, classes: Tuple[str, ...], confidence: float):
        root = Path("data/run_logs")
        root.mkdir(parents=True, exist_ok=True)
        directory = Path(tempfile.mkdtemp(prefix="semantic-", dir=root)).resolve()
        self.log_path = directory / "models/yoloe.log"
        self._config = config
        # 进程意外退出后，下次请求可以用同一组参数重新装载模型。
        self._model_params = {
            "class_texts": classes, "yolo_model": str(config.yolo_model.resolve()),
            "device": config.device, "confidence_threshold": confidence,
        }
        self._process = None
        self._messages = None
        self._request_lock = threading.Lock()
        self._process_lock = threading.Lock()
        self._closed = threading.Event()

    def initialize(self):
        """创建设备之前加载并预热 YOLOE，返回本轮使用的类别与提示词。"""
        result = self._request({"initialize": True})
        if result.get("error"):
            raise RuntimeError(result["error"])
        return result["selection"]

    def detect(self, image: PackedImage) -> Tuple[TargetObservation, ...]:
        """返回按置信度降序排列的实例，掩码与原图对齐。"""
        result = self._request(
            {"width_px": image.width_px, "height_px": image.height_px},
            rgb_bytes=image.rgb_bytes,
        )
        if result.get("error"):
            if self._closed.is_set():
                return ()
            raise RuntimeError(f"YOLOE 检测失败：{result['error']}")
        return tuple(TargetObservation(
            bbox_norm=tuple(item["bbox_norm"]),
            class_text=item["class_text"],
            confidence=item["confidence"],
            target_mask=_decode_mask(item["mask_bits"], image),
        ) for item in result["observations"])

    def close(self):
        self._closed.set()
        self._stop()

    def _request(self, payload, *, rgb_bytes=None):
        """串行请求模型；RGB 和掩码走管道，磁盘仅保留模型错误日志。"""
        started = time.monotonic()
        stage = "starting"

        def report(stage, elapsed):
            if payload.get("initialize"):
                print(f"YOLOE 初始化：{stage} ({elapsed:.1f}s)", flush=True)

        def failed(reason):
            report(f"failed: {reason}", time.monotonic() - started)
            return {"error": reason}

        if not self._request_lock.acquire(timeout=self._config.timeout_s):
            return failed("等待 YOLOE 上一帧超时")
        try:
            if self._closed.is_set():
                return failed("YOLOE 进程已关闭")
            request = {**self._model_params, **payload}
            if rgb_bytes is not None:
                request["rgb_length"] = len(rgb_bytes)
            process, messages = self._ensure_started()
            process.stdin.write((json.dumps(request, ensure_ascii=False) + "\n").encode("utf-8"))
            if rgb_bytes is not None:
                process.stdin.write(rgb_bytes)
            process.stdin.flush()
            last_report = 0.0
            while not self._closed.is_set():
                elapsed = time.monotonic() - started
                if elapsed >= self._config.timeout_s:
                    self._stop()
                    return failed(f"YOLOE 在 {stage} 超时（{elapsed:.1f}s）")
                try:
                    message = messages.get(timeout=0.2)
                except Empty:
                    if elapsed - last_report >= 5.0:
                        report(stage, elapsed)
                        last_report = elapsed
                    continue
                if message is None:
                    code = process.poll()
                    self._stop()
                    return failed(f"YOLOE 进程在 {stage} 退出或输出中断（code={code}）")
                if message["event"] == "result":
                    if message["result"].get("error"):
                        return failed(message["result"]["error"])
                    return message["result"]
                stage = message["stage"]
                report(stage, elapsed)
                last_report = elapsed
            return failed("YOLOE 进程已关闭")
        except (OSError, ValueError, RuntimeError) as exc:
            self._stop()
            return failed(f"YOLOE 启动或通信失败：{exc}")
        finally:
            self._request_lock.release()

    def _ensure_started(self):
        with self._process_lock:
            if self._closed.is_set():
                raise RuntimeError("模型进程已关闭")
            return self._start_process()

    def _start_process(self):
        """复用存活模型进程，否则以指定 Python 启动；stdout 只传消息，stderr 写模型日志。"""
        if self._process is not None and self._process.poll() is None:
            return self._process, self._messages
        if self._process is not None:
            self._process.stdin.close()
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        environment = os.environ.copy()
        for name in ("LD_PRELOAD", "LD_LIBRARY_PATH", "PYTHONHOME"):
            environment.pop(name, None)
        environment["PYTHONPATH"] = str(Path(__file__).resolve().parents[3])
        messages = Queue()
        self._messages = messages
        with self.log_path.open("a") as log:
            self._process = subprocess.Popen(
                [self._config.python_executable, "-u", "-m", "robot_nav.perception.models.yoloe_worker"],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log,
                env=environment,
            )
        threading.Thread(
            target=_read_messages, args=(self._process.stdout, messages), daemon=True,
            name="yoloe-output",
        ).start()
        return self._process, messages

    def _stop(self):
        """先终止、超时再强制结束模型进程，并释放请求管道。"""
        with self._process_lock:
            process = self._process
            self._process = None
        if process is None:
            return
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                process.kill()
                try:
                    process.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    pass
        try:
            process.stdin.close()
        except OSError:
            pass


def _decode_mask(encoded, image: PackedImage):
    """按原图像素数去除位压缩的末尾填充，并保留只读掩码。"""
    if encoded is None:
        return None
    pixels = image.width_px * image.height_px
    bits = base64.b64decode(encoded, validate=True)
    if len(bits) != (pixels + 7) // 8:
        raise ValueError("YOLOE 掩码长度与原始图像尺寸不一致")
    unpacked = np.unpackbits(np.frombuffer(bits, dtype=np.uint8), count=pixels)
    mask = unpacked.reshape(image.height_px, image.width_px).astype(bool)
    mask.flags.writeable = False
    return mask


def _read_messages(stream, messages):
    """把逐行 JSON 协议转入线程队列；流结束或损坏时用 None 通知请求方。"""
    try:
        for line in stream:
            message = json.loads(line)
            if not isinstance(message, dict) or message.get("event") not in ("progress", "result"):
                raise ValueError("invalid model message")
            messages.put(message)
    except (OSError, ValueError):
        pass
    finally:
        stream.close()
        messages.put(None)
