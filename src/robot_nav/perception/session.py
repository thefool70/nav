"""同一条连续视频流负责推理，扫描、物体定位和场景搜索共享结果。"""

from __future__ import annotations

import math
import threading
import time
import traceback
from collections import deque
from dataclasses import asdict, replace
from typing import Any, Callable, Deque, Dict, Mapping, Optional

from robot_nav.interfaces.types import (
    CameraSample,
    NavigationFrame,
    ObjectLocalization,
    SearchMode,
    TargetClue,
    TargetObservation,
    TargetSearchGoal,
)
from robot_nav.perception.models.vision_process import VisionClosed, VisionConfig, VisionProcess
from robot_nav.perception.object_localizer import localize_object
from robot_nav.perception.snapshots import (
    CapturedView,
    frame_from_view,
    snapshot_bytes,
    view_trace,
)
from robot_nav.perception.temporal import WINDOW_SIZE, VideoResult, VideoWindow, instance_overlap

# 已接纳的定位快照，另有一份最多五帧的视频窗口。
MAX_VIDEO_SNAPSHOTS = 64
MAX_SNAPSHOT_BYTES = 2 * 1024 * 1024 * 1024


class SemanticPerception:
    """在导航周期之间保留最新窗口、物体线索和目标场景首次命中。"""

    def __init__(
        self,
        *,
        object_config: VisionConfig,
        goal: TargetSearchGoal,
        on_event: Callable[[Mapping[str, Any]], None],
    ) -> None:
        self._emit = on_event
        self._condition = threading.Condition()
        self._closed = False
        self._worker_error: Optional[Exception] = None
        self._snapshots: Dict[int, CapturedView] = {}
        self._goal = goal
        # 只发布检测事实。执行器负责取消并确认停止，感知线程不调用底盘。
        self.target_detected = threading.Event()
        self._scene_match: Optional[VideoResult] = None
        self._clues: Deque[TargetClue] = deque()
        self._received_jobs = []
        # 每个视角只记交付过的框和粗略位置，不持有额外图像或屏蔽整个视角。
        self._seen_by_vantage = {}
        self._latest_result: Optional[VideoResult] = None
        self._video_received = 0
        self._video_replaced = 0
        self._video_admission_skipped = 0
        # 相机不断覆盖最新帧；只有检测线程取走时才固定用于一次推理的 RGB-D。
        self._latest_video_frame = None
        self._video_interval_s = 1.0 / object_config.frequency_hz
        # 若配置为低频，仍给足一个窗口的采样时间。超时的视角不计覆盖。
        self.view_timeout_s = max(3.0, (WINDOW_SIZE + 1) * self._video_interval_s)
        self._job_count = 0
        self._clue_admission_paused = False
        self._resume_s = 0.0

        self._model = VisionProcess(object_config, goal.object_classes)
        try:
            selection = self._model.initialize()
            self._emit({"event": "vision_model_selected", **selection})
            cutoff = "逐类" if object_config.confidence is None else f"{object_config.confidence:g}"
            print(f"{selection['version']} 检测阈值 {cutoff}，视频上限 {object_config.frequency_hz:g} Hz，"
                  f"模型目录 {object_config.model_dir}，日志 {self._model.log_path}", flush=True)
            self._worker = threading.Thread(target=self._run_worker, name="vision-detection", daemon=True)
            self._worker.start()
        except BaseException:
            self._model.close()
            raise

    def acknowledge_object_stop(self) -> None:
        """运行层确认停稳后调用。等待触发停车的快照完成交付，定位前禁止重复中断。"""
        with self._condition:
            self._condition.wait_for(lambda: self._clues or self._worker_error is not None or self._closed)
            self._raise_worker_error()
            if self._closed:
                raise VisionClosed("物体线索交付前视频感知已关闭")
            self._clue_admission_paused = True
            self.target_detected.clear()

    def record_scene_found(self):
        """只在确认停车后发布首个命中，使用当时的相机视场中心方向。"""
        hit = self._scene_match
        view = hit.latest.view
        details = {"target": self._goal.target_text, **view_trace(view), **hit.details()}
        self._emit({"event": "scene_found", "image": view.image, **details})
        return details

    def pause_for_target_handling(self, paused: bool) -> None:
        """只暂停新物体线索，场景判断与视频窗口持续更新。"""
        with self._condition:
            if self._clue_admission_paused and not paused:
                self._resume_s = time.monotonic()
            self._clue_admission_paused = paused

    def has_target_clues(self) -> bool:
        with self._condition:
            return bool(self._clues)

    def take_target_clue(self, map_frame_id: str, *, busy: bool) -> Optional[TargetClue]:
        """按确认顺序领取，物体任务先完成停车交接。跨地图线索交给搜索核心放弃。"""
        with self._condition:
            self._raise_worker_error()
            if busy or self.target_detected.is_set() or not self._clues:
                return None
            clue = self._clues.popleft()
            self._clue_admission_paused = True
            valid = clue.map_frame_id == map_frame_id
            if not valid:
                self._snapshots.pop(clue.job_id)
            self._received_jobs.append({"job_id": clue.job_id, "clue_ids": (clue.clue_id,) if valid else ()})
            return clue

    def pending_count(self) -> int:
        """只统计已接纳且仍持有定位快照的线索，持续刷新的视频不会让导航无限等待。"""
        with self._condition:
            self._raise_worker_error()
            return len(self._snapshots)

    def observe_rgbd_frame(self, sample: CameraSample) -> None:
        """相机回调只覆盖最新输入，不能在采集线程等待推理。"""
        with self._condition:
            if self._closed or self._scene_match is not None:
                return
            self._raise_worker_error()
            self._video_received += 1
            if self._latest_video_frame is not None:
                self._video_replaced += 1
            self._latest_video_frame = (sample, time.monotonic())
            self._condition.notify_all()

    def video_result(self, *, after: int = 0, wait_s: float = 0.0) -> Optional[VideoResult]:
        """只读最新的已推理窗口。帧号用于等下一次更新，不用相机源时间计算等待时长。"""
        with self._condition:
            self._condition.wait_for(lambda: (
                self._closed or self._worker_error is not None or self.target_detected.is_set()
                or (self._latest_result is not None and self._latest_result.frame_count > after)
            ), timeout=wait_s)
            self._raise_worker_error()
            if self._closed:
                raise VisionClosed("视频感知已关闭")
            result = self._latest_result
            return result if result is not None and result.frame_count > after else None

    def record_scan(self, result: VideoResult) -> None:
        """记录已检查的方向。线索只由视频线程交付，重复检出也不能再交付一次。"""
        with self._condition:
            self._job_count += 1
            job_id = self._job_count
        self._record_view(job_id, "scan", result)

    def localize_object(self, frame: NavigationFrame, clue: TargetClue) -> ObjectLocalization:
        """历史 RGB-D 优先定位，障碍保底查询当前地图；保留两者各自的时间与位姿。"""
        with self._condition:
            view = self._snapshots.pop(clue.job_id, None)
        if view is None:
            raise RuntimeError(f"目标线索 {clue.clue_id} 缺少内存快照")
        if view.map_frame_id != frame.obstacle_map.frame_id:
            return ObjectLocalization(reason="历史图像与当前地图坐标系不同，继续下一条线索。")
        observation = view.observations[0]
        context = {
            "clue_id": clue.clue_id, "job_id": clue.job_id,
            "class_text": clue.class_text,
            "source": "object_snapshot",
            "detector_source": "hot62_r6",
            "confidence": observation.confidence,
            "robot_pose": asdict(frame.pose),
            "map_timestamp_s": frame.timestamp_s,
        }
        return localize_object(frame_from_view(view, frame), observation, context=context, on_event=self._emit)

    def diagnostics(self) -> Mapping[str, Any]:
        with self._condition:
            stored = self._snapshots.values()
            received, self._received_jobs = self._received_jobs, []
            return {
                "semantic_snapshot_count": len(stored),
                "semantic_snapshot_bytes": sum(snapshot_bytes(view) for view in stored),
                "semantic_clues_waiting": len(self._clues),
                "clue_admission_paused": self._clue_admission_paused,
                "semantic_received_jobs": tuple(received),
                "vision_video_frames": self._latest_result.frame_count if self._latest_result else 0,
                "vision_video_backlog": int(self._latest_video_frame is not None),
                "vision_video_frequency_hz": 1 / self._video_interval_s,
                "vision_video_received": self._video_received,
                "vision_video_replaced": self._video_replaced,
                "vision_video_admission_skipped": self._video_admission_skipped,
            }

    def wait_for_result(self, timeout_s: float = 1.0) -> None:
        """无完成结果时短暂等待通知；后台异常在等待前后传回导航线程。"""
        with self._condition:
            self._raise_worker_error()
            self._condition.wait_for(lambda: (
                self._clues or self.target_detected.is_set() or self._closed or self._worker_error is not None
            ), timeout=timeout_s)
            self._raise_worker_error()

    def close(self) -> None:
        """停止接纳新帧，唤醒等待线程并关闭视觉模型进程，最后释放快照。"""
        with self._condition:
            if self._closed:
                return
            self._closed = True
            self._latest_video_frame = None
            self._condition.notify_all()
        self._model.close()
        self._worker.join()
        with self._condition:
            self._snapshots.clear()
            self._latest_result = None
            self._scene_match = None
            self._clues.clear()
        self._raise_worker_error()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()

    def _detection_loop(self) -> None:
        """所有推理都由这一个线程完成，按上限取最新输入。"""
        window = VideoWindow(self._video_interval_s)
        next_video_s = 0.0
        while True:
            with self._condition:
                while not self._closed:
                    if self._latest_video_frame is None:
                        self._condition.wait()
                        continue
                    delay = next_video_s - time.monotonic()
                    if delay > 0:
                        self._condition.wait(timeout=delay)
                        continue
                    sample, queued_s = self._latest_video_frame
                    self._latest_video_frame = None
                    started = time.monotonic()
                    next_video_s = started + self._video_interval_s
                    break
                else:
                    return
            result = window.update(self._model, sample)
            if result is None:
                continue
            duration_s = time.monotonic() - started
            # 目标标签首次达到 3 票时，末帧就是命中帧。先保留结果，再唤醒执行器。
            scene_found = result.scene_label in self._goal.scene_ids
            job_id = None
            if scene_found:
                with self._condition:
                    self._scene_match = result
                    self.target_detected.set()
                    self._condition.notify_all()
            else:
                job_id = self._admit_video_clue(result, queued_s)
                if job_id is not None:
                    self._record_view(job_id, "video", result)
            # 等扫描结果的导航线程一旦醒来，必须也能领取这次发现的线索。
            with self._condition:
                if self._closed:
                    return
                if job_id is not None:
                    view = self._snapshots[job_id]
                    self._clues.append(TargetClue(
                        f"semantic:{job_id}:1", view.coverage.pose, view.coverage.timestamp_s,
                        view.map_frame_id, job_id=job_id, class_text=view.observations[0].class_text,
                    ))
                self._latest_result = result
                self._condition.notify_all()
            raw = result.latest.objects
            objects = result.representative.observations
            self._emit({"event": "vision_frame", "timestamp_s": sample.timestamp_s,
                        "duration_s": duration_s, "queue_wait_s": started - queued_s,
                        "backlog": int(self._latest_video_frame is not None),
                        "received": self._video_received, "replaced": self._video_replaced,
                        "raw_detection": _detection_details(raw[0] if raw else None),
                        **result.details(), **_detection_details(objects[0] if objects else None)})
            if scene_found:
                return

    def _admit_video_clue(self, result: VideoResult, queued_s: float) -> Optional[int]:
        """仅为当前帧中已经确认、在该视角尚未交付的最高分实例保留快照。"""
        view = result.representative
        if not view.observations or view.coverage.timestamp_s != result.latest.view.coverage.timestamp_s:
            return None
        key = _vantage_key(view.map_frame_id, view.coverage.pose)
        with self._condition:
            if self._closed or self._clue_admission_paused or queued_s < self._resume_s:
                return None
            seen = self._seen_by_vantage.setdefault(key, [])
            for obj, pos in zip(result.latest.objects, result.latest.positions):
                if obj not in view.observations or any(instance_overlap(obj, pos, old, xy) for old, xy in seen):
                    continue
                if (len(self._snapshots) >= MAX_VIDEO_SNAPSHOTS
                        or sum(snapshot_bytes(v) for v in self._snapshots.values()) + snapshot_bytes(view)
                        > MAX_SNAPSHOT_BYTES):
                    self._video_admission_skipped += 1
                    return None
                seen.append((obj, pos))
                self._job_count += 1
                self._snapshots[self._job_count] = replace(view, observations=(obj,))
                if self._goal.search_mode is SearchMode.OBJECT:
                    # 先固定命中帧并通知执行器，写日志和 Rerun 不能拖慢取消。
                    self.target_detected.set()
                    self._condition.notify_all()
                return self._job_count
        return None

    def _record_view(self, job_id: int, source: str, result: VideoResult) -> None:
        # 视频任务此时还没发布给导航。首选框与票数按本次实际接纳的实例记录。
        view = self._snapshots[job_id] if source == "video" else result.representative
        best = view.observations[0] if view.observations else None
        index = result.representative.observations.index(best) if best else 0
        self._emit({"event": "completed", "job_id": job_id, "source": source, "image": view.image,
                    "detection": _detection_details(best), "representative": view_trace(view),
                    **result.details(index)})

    def _run_worker(self) -> None:
        """推理失败传回主线程，不把失败视为扫描完成。"""
        try:
            self._detection_loop()
        except VisionClosed:
            # close() 中断了在途推理，这帧没有完成，不登记扫描覆盖。
            return
        except Exception as exc:
            traceback.print_exc()
            with self._condition:
                # 保留最初异常，唤醒等待者，由主线程取结果时重新抛出。
                if self._worker_error is None:
                    self._worker_error = exc
                self._condition.notify_all()

    def _raise_worker_error(self) -> None:
        if self._worker_error is not None:
            raise self._worker_error


def _detection_details(item: Optional[TargetObservation]) -> Mapping[str, Any]:
    """将原始候选或融合后的目标转成统一记录。"""
    return {"found": item is not None, "source": "hot62_r6",
            "bbox_norm": item.bbox_norm if item else None,
            "class_text": item.class_text if item else "",
            "confidence": item.confidence if item else 0.0}


def _vantage_key(map_id, pose):
    return map_id, round(pose.x_m / 0.5), round(pose.y_m / 0.5), round(pose.yaw_rad / math.radians(15.0)) % 24


__all__ = ["SemanticPerception"]
