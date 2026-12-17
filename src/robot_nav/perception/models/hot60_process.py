"""Hot60 常驻进程；RGB 管道、阶段进度与超时收尾。"""

from __future__ import annotations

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

from robot_nav.interfaces.types import ScenePrediction, TargetObservation
from robot_nav.perception.snapshots import BufferedScanImage


@dataclass(frozen=True)
class Hot60Config:
    """Hot60 的运行环境与视频采样频率；扫描图另外按需检测一次。"""

    python_executable: str
    device: str
    model_dir: Path
    timeout_s: float
    frequency_hz: float
    confidence: float


class Hot60Closed(RuntimeError):
    """主动关闭时唤醒正在等待的后台推理，不产生虚假的扫描结果。"""


class Hot60Process:
    """持有一个 Hot60 进程，扫描和视频请求通过互斥锁串行执行。"""

    def __init__(self, config: Hot60Config, classes: Tuple[str, ...]):
        root = Path("data/run_logs")
        root.mkdir(parents=True, exist_ok=True)
        directory = Path(tempfile.mkdtemp(prefix="semantic-", dir=root)).resolve()
        self.log_path = directory / "models/hot60.log"
        self._config = config
        # 进程意外退出后，下次请求可以用同一组参数重新装载模型。
        self._model_params = {
            "classes": classes, "model_dir": str(config.model_dir.resolve()),
            "device": config.device, "confidence": config.confidence,
        }
        self._process = None
        self._requests = None
        self._messages = None
        self._request_lock = threading.Lock()
        self._process_lock = threading.Lock()
        self._closed = threading.Event()

    def initialize(self):
        """在创建设备前校验两份权重并预热一次双分支推理。"""
        return self._request({"initialize": True})["selection"]

    def infer(self, image: BufferedScanImage) -> Tuple[Tuple[TargetObservation, ...], ScenePrediction]:
        """同一请求返回按分数降序排列的任务相关实例，以及该帧的场景判断。"""
        result = self._request(
            {"width_px": image.width_px, "height_px": image.height_px},
            rgb_bytes=image.rgb_bytes,
        )
        objects = tuple(TargetObservation(
            bbox_norm=tuple(item["bbox_norm"]), class_text=item["class_text"], confidence=item["confidence"],
        ) for item in result["observations"])
        return objects, ScenePrediction(**result["scene"])

    def close(self):
        self._closed.set()
        self._stop()

    def _request(self, payload, *, rgb_bytes=None):
        """串行请求模型；RGB 和结果走管道，磁盘仅保留模型错误日志。"""
        started = time.monotonic()
        stage = "starting"

        def report(stage, elapsed):
            if payload.get("initialize"):
                print(f"Hot60 初始化：{stage} ({elapsed:.1f}s)", flush=True)

        if not self._request_lock.acquire(timeout=self._config.timeout_s):
            raise TimeoutError("等待 Hot60 上一帧超时")
        try:
            if self._closed.is_set():
                raise Hot60Closed("Hot60 进程已关闭")
            request = {**self._model_params, **payload}
            if rgb_bytes is not None:
                request["rgb_length"] = len(rgb_bytes)
            process, requests, messages = self._ensure_started()
            header = (json.dumps(request, ensure_ascii=False) + "\n").encode("utf-8")
            # 大帧可能写满管道。收发都交给通信线程，调用者才能在子进程停止读取时超时退出。
            requests.put((header, rgb_bytes))
            if rgb_bytes is not None:
                stage = "inference"
            last_report = 0.0
            while not self._closed.is_set():
                elapsed = time.monotonic() - started
                if elapsed >= self._config.timeout_s:
                    raise RuntimeError(f"Hot60 在 {stage} 超时（{elapsed:.1f}s）")
                try:
                    message = messages.get(timeout=min(0.2, self._config.timeout_s - elapsed))
                except Empty:
                    if elapsed - last_report >= 5.0:
                        report(stage, elapsed)
                        last_report = elapsed
                    continue
                if message is None:
                    code = process.poll()
                    raise RuntimeError(f"Hot60 进程在 {stage} 退出或输出中断（code={code}）")
                if isinstance(message, Exception):
                    raise RuntimeError(f"Hot60 管道通信失败：{message}") from message
                if message["event"] == "result":
                    if message["result"].get("error"):
                        raise RuntimeError(message["result"]["error"])
                    return message["result"]
                stage = message["stage"]
                report(stage, elapsed)
                last_report = elapsed
            raise Hot60Closed("Hot60 进程已关闭")
        except (OSError, ValueError, RuntimeError) as exc:
            if self._closed.is_set():
                raise Hot60Closed("Hot60 进程已关闭") from exc
            self._stop()
            raise RuntimeError(f"Hot60 {stage} 失败：{exc}。日志 {self.log_path}") from exc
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
            return self._process, self._requests, self._messages
        if self._process is not None:
            self._requests.put(None)
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        environment = os.environ.copy()
        for name in ("LD_PRELOAD", "LD_LIBRARY_PATH", "PYTHONHOME"):
            environment.pop(name, None)
        environment["PYTHONPATH"] = str(Path(__file__).resolve().parents[3])
        self._requests, self._messages = Queue(), Queue()
        with self.log_path.open("a") as log:
            self._process = subprocess.Popen(
                [self._config.python_executable, "-u", "-m", "robot_nav.perception.models.hot60_worker"],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log,
                env=environment,
            )
        threading.Thread(
            target=_exchange_messages, args=(self._process, self._requests, self._messages), daemon=True,
            name="hot60-io",
        ).start()
        return self._process, self._requests, self._messages

    def _stop(self):
        """先终止、超时再强制结束模型进程，并释放请求管道。"""
        with self._process_lock:
            process = self._process
            self._process = None
            if process is not None:
                self._requests.put(None)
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


def _exchange_messages(process, requests, messages):
    """每个请求写一帧，读进度到最终结果。只有通信线程操作管道。"""
    try:
        with process.stdin as writer, process.stdout as reader:
            for header, rgb in iter(requests.get, None):
                writer.write(header)
                if rgb is not None:
                    writer.write(rgb)
                writer.flush()
                for line in reader:
                    message = json.loads(line)
                    if not isinstance(message, dict) or message.get("event") not in ("progress", "result"):
                        raise ValueError("invalid model message")
                    messages.put(message)
                    if message["event"] == "result":
                        break
                else:
                    return
    except (OSError, ValueError) as exc:
        messages.put(exc)
    finally:
        messages.put(None)
