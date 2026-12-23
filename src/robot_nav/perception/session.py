"""视频按时间滑窗，停稳扫描与到场环视按方向连拍。导航只接收多帧确认的线索。"""

from __future__ import annotations

import math
import threading
import time
import traceback
from collections import deque
from dataclasses import asdict, replace
from typing import Any, Callable, Deque, Dict, Mapping, Optional, Tuple

from robot_nav.interfaces.types import (
    CameraSample,
    NavigationFrame,
    ObjectLocalization,
    ObservationView,
    TargetClue,
    TargetSearchGoal,
    TargetObservation,
)
from robot_nav.perception.models.vision_process import VisionClosed, VisionConfig, VisionProcess
from robot_nav.perception.object_localizer import localize_object
from robot_nav.perception.scene_confirmation import SceneVote, vote_scene
from robot_nav.perception.snapshots import (
    CapturedView,
    buffer_image,
    capture_view,
    clue_frame,
    snapshot_bytes,
    view_trace,
)
from robot_nav.perception.temporal import WINDOW_SIZE, Fusion, VideoWindow, fuse_burst, predict, same_viewpoint

# 仅限制大块 RGB-D，已接纳的扫描和目标线索不会为了给新视频腾位而被逐出。
MAX_SNAPSHOTS = 256
MAX_SNAPSHOT_BYTES = 2 * 1024 * 1024 * 1024
MAX_VIDEO_SNAPSHOTS = 64
# 仅关联同地图、同类别、邻近位置的被否决实例，不屏蔽整片场景。
REJECTED_OBJECT_RADIUS_M = 0.5


class SemanticPerception:
    """在导航周期之间保留待查视角、物体线索和场景否决实例。"""

    def __init__(
        self,
        *,
        object_config: VisionConfig,
        classes: Tuple[str, ...],
        on_event: Callable[[Mapping[str, Any]], None],
    ) -> None:
        self._emit = on_event
        self._condition = threading.Condition()
        self._closed = False
        self._worker_error: Optional[Exception] = None
        # 连拍任务处理完只留一个命中帧供定位，未命中只留覆盖信息。
        self._batches: Dict[int, Tuple[CapturedView, ...]] = {}
        self._snapshots: Dict[int, CapturedView] = {}
        self._jobs: Deque[int] = deque()
        self._pending_coverage: Dict[int, ObservationView] = {}
        self._completed: Deque[Tuple[int, str]] = deque()  # 任务编号和拍摄地图系
        self._clues: Deque[TargetClue] = deque()
        self._rejected_objects = []
        self._received_jobs = []
        self._video_window = VideoWindow()
        self._video_vantages = set()
        self._video_frames = 0
        self._video_received = 0
        self._video_replaced = 0
        self._video_admission_skipped = 0
        # 相机不断覆盖最新帧；只有检测线程取走时才固定用于一次推理的 RGB-D。
        self._latest_video_frame = None
        self._video_interval_s = 1.0 / object_config.frequency_hz
        self._submitted = 0
        self._finished = 0
        self._active_job: Optional[int] = None
        self._background_paused = False

        self._model = VisionProcess(object_config, classes)
        try:
            selection = self._model.initialize()
            self._emit({"event": "vision_model_selected", **selection})
            print(f"Hot62 R3 检测阈值 {object_config.confidence:g}，视频上限 {object_config.frequency_hz:g} Hz，"
                  f"模型目录 {object_config.model_dir}，日志 {self._model.log_path}", flush=True)
            self._worker = threading.Thread(target=self._run_worker, name="vision-detection", daemon=True)
            self._worker.start()
        except BaseException:
            self._model.close()
            raise

    def begin_cycle(self, frame: NavigationFrame) -> Tuple[ObservationView, ...]:
        """只接收同地图的结果。扫描成功即算已查，视频只能提供线索。"""
        self._received_jobs = []
        with self._condition:
            self._raise_worker_error()
            if self._background_paused:
                return ()
            completed = [
                (job_id, map_id, self._pending_coverage.pop(job_id, None), self._snapshots.get(job_id))
                for job_id, map_id in self._completed
            ]
            self._completed.clear()

        views = []
        for job_id, map_id, coverage, snapshot in completed:
            clue_ids = ()
            observation = None
            same_map = map_id == frame.obstacle_map.frame_id
            if same_map and coverage is not None:
                views.append(coverage)
            if same_map and snapshot is not None:
                # 只有接收时才有当前地图。优先跳过已否决的实例，再选本帧唯一线索。
                observation = next((item for item in snapshot.observations
                                    if not self._is_rejected(snapshot, item, frame)), None)
                if observation is not None:
                    clue_ids = self._accept_clue(job_id, snapshot, observation)
            if snapshot is not None and not clue_ids:
                with self._condition:
                    self._snapshots.pop(job_id)
            self._received_jobs.append({
                "job_id": job_id, "clue_ids": clue_ids, **_detection_details(observation),
            })
        return tuple(views)

    def pause_for_target_handling(self, paused: bool) -> None:
        """搜索核心进入/退出目标处理时显式告知后台暂停状态。"""
        with self._condition:
            if paused != self._background_paused:
                self._background_paused = bool(paused)
                self._video_window = VideoWindow()
                self._latest_video_frame = None
                self._condition.notify_all()

    def has_target_clues(self) -> bool:
        return bool(self._clues)

    def take_target_clue(self, map_frame_id: str, *, busy: bool) -> Optional[TargetClue]:
        """线索按完成顺序交给导航。地图系变化时，导航会直接放弃线索，不再请求定位。"""
        if busy or not self._clues:
            return None
        clue = self._clues.popleft()
        if clue.map_frame_id != map_frame_id:
            # 保留线索交由搜索核心处理恢复；释放不会被 localize_object 消费的快照。
            with self._condition:
                self._snapshots.pop(clue.job_id, None)
        return clue

    def pending_counts(self) -> Tuple[int, Tuple[ObservationView, ...]]:
        """扫描从提交到接收都保留覆盖，已交付的线索在定位取走快照前仍算待处理。"""
        with self._condition:
            self._raise_worker_error()
            # 未命中时快照已释放，待接收的扫描仍在 _pending_coverage 中。
            pending = len(self._snapshots.keys() | self._pending_coverage.keys() | self._batches.keys())
            views = tuple(self._pending_coverage.values())
        return pending, views

    def observe_rgbd_frame(self, sample: CameraSample) -> None:
        """相机交付只读 RGB-D；推理线程限频取最新帧，不修改导航状态或取消运动。"""
        if self._closed:
            return
        self._raise_worker_error()
        with self._condition:
            self._video_received += 1
            if self._latest_video_frame is not None:
                self._video_replaced += 1
            self._latest_video_frame = (sample, time.monotonic(), self._video_window)
            self._condition.notify_all()

    def observe_navigation_frame(self, frame: NavigationFrame) -> None:
        """仿真每个传感器帧也走相同检测入口；地图几何仍只在扫描阶段计算。"""
        import numpy as np
        rgb = np.asarray(frame.rgb, dtype=np.uint8)
        rgb.setflags(write=False)
        self.observe_rgbd_frame(CameraSample(
            rgb=rgb, depth_m=frame.depth, intrinsics=frame.camera_intrinsics, pose=frame.pose,
            timestamp_s=frame.timestamp_s, extrinsics=frame.camera_extrinsics_in_robot,
            map_frame_id=frame.obstacle_map.frame_id,
        ))

    def submit_scan(self, frame: NavigationFrame, samples, *, coverage: ObservationView) -> None:
        """一个停稳方向提交一个后台任务，地图覆盖与推理选中的定位帧分别保存。"""
        views = _capture_burst(frame, samples, "scan")
        self._enqueue(views, coverage=coverage)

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
            "detector_source": "hot62_r3",
            "confidence": observation.confidence,
            "robot_pose": asdict(frame.pose),
            "map_timestamp_s": frame.timestamp_s,
        }
        return localize_object(clue_frame(view, frame), observation, context=context, on_event=self._emit)

    def diagnostics(self) -> Mapping[str, Any]:
        with self._condition:
            stored = self._stored_views()
            return {
                "semantic_submitted": self._submitted, "semantic_finished": self._finished,
                "semantic_queued": len(self._jobs),
                "semantic_active_job": self._active_job, "semantic_snapshot_storage": "memory",
                "semantic_snapshot_count": len(stored),
                "semantic_snapshot_bytes": sum(snapshot_bytes(view) for view in stored),
                "semantic_clues_waiting": len(self._clues),
                "semantic_background_paused": self._background_paused,
                "semantic_received_jobs": tuple(self._received_jobs),
                "vision_video_frames": self._video_frames,
                "vision_video_backlog": int(self._latest_video_frame is not None),
                "vision_video_frequency_hz": 1 / self._video_interval_s,
                "vision_video_received": self._video_received,
                "vision_video_replaced": self._video_replaced,
                "vision_video_admission_skipped": self._video_admission_skipped,
            }

    def capture_scene_view(self, frame: NavigationFrame, index: int, samples) -> CapturedView:
        """环视不经过暂停的后台队列，每个方向独立融合，仅保留一张代表图。"""
        views = _capture_burst(frame, samples, "scene")
        result = self._infer_burst(views)
        view = replace(views[result.index], observations=result.observations, scene_label=result.scene_label)
        self._emit({"event": "scene_view", "image": view.image,
                    **view_trace(view, index), **result.details(),
                    "objects": tuple(asdict(item) for item in view.observations)})
        return view

    def confirm_scene(self, views, goal: TargetSearchGoal, clue: TargetClue) -> SceneVote:
        """整圈拍完再汇总。转向失败时丢弃本轮结果，不跨轮累计。"""
        vote = vote_scene((view.scene_label for view in views), goal.scene_ids)
        self._emit({"event": "scene_vote", "target": goal.target_text, "scene_ids": goal.scene_ids,
                    "clue_id": clue.clue_id, "view_count": len(views), **asdict(vote)})
        return vote

    def check_scene_snapshot_budget(self, views) -> None:
        """环视与暂停队列共用已有图像预算，不为尾处理另开一份 2 GiB 缓存。"""
        with self._condition:
            ordinary = self._stored_views()
            reserved = sum(snapshot_bytes(view) for view in ordinary)
            if (len(ordinary) + len(views) > MAX_SNAPSHOTS
                    or reserved + sum(snapshot_bytes(view) for view in views) > MAX_SNAPSHOT_BYTES):
                raise RuntimeError("环视与已有队列图像超过现有快照预算")

    def reject_scene_objects(self, views, frame: NavigationFrame) -> None:
        """保存环视入镜实例位置，并清掉队列中对应线索；新结果交付时继续过滤。"""
        unresolved = []
        for view in views:
            for item in view.observations:
                location = localize_object(clue_frame(view, frame), item).target_world_xy
                if location is None:
                    unresolved.append({"class_text": item.class_text, "bbox_norm": item.bbox_norm,
                                       "timestamp_s": view.coverage.timestamp_s})
                    continue
                record = (view.map_frame_id, item.class_text, location)
                if not any(old_map == record[0] and old_class == record[1]
                           and math.dist(old_xy, location) <= REJECTED_OBJECT_RADIUS_M
                           for old_map, old_class, old_xy in self._rejected_objects):
                    self._rejected_objects.append(record)
        excluded = []
        remaining = deque()
        for clue in self._clues:
            with self._condition:
                view = self._snapshots[clue.job_id]
            if self._is_rejected(view, view.observations[0], frame):
                excluded.append(clue.clue_id)
                with self._condition:
                    self._snapshots.pop(clue.job_id, None)
            else:
                remaining.append(clue)
        self._clues = remaining
        self._emit({"event": "scene_objects_rejected", "objects": tuple(
            {"map_frame_id": map_id, "class_text": name, "world_xy": xy}
            for map_id, name, xy in self._rejected_objects), "clue_ids": tuple(excluded),
            "unlocalized_objects": tuple(unresolved), "association_radius_m": REJECTED_OBJECT_RADIUS_M})

    def wait_for_result(self, timeout_s: float = 1.0) -> None:
        """无完成结果时短暂等待通知；后台异常在等待前后传回导航线程。"""
        with self._condition:
            self._raise_worker_error()
            if not self._completed and not self._closed:
                self._condition.wait(timeout_s)
            self._raise_worker_error()

    def close(self) -> None:
        """停止接纳新帧，唤醒等待线程并关闭视觉模型进程，最后释放快照。"""
        with self._condition:
            if self._closed:
                return
            self._closed = True
            stopped_jobs = tuple(self._jobs)
            if self._active_job is not None:
                stopped_jobs += (self._active_job,)
            self._jobs.clear()
            self._latest_video_frame = None
            self._condition.notify_all()
        self._model.close()
        self._worker.join()
        with self._condition:
            self._snapshots.clear()
            self._batches.clear()
            self._completed.clear()
            self._pending_coverage.clear()
            self._clues.clear()
        self._emit({"event": "stopped", "job_ids": stopped_jobs})
        self._raise_worker_error()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()

    def _accept_clue(
        self, job_id: int, snapshot: CapturedView, selected: TargetObservation,
    ) -> Tuple[str, ...]:
        """每个扫描方向或获准的视频帧最多生成一条线索。"""
        view = snapshot.coverage
        clue = TargetClue(
            f"semantic:{job_id}:1", view.pose, view.timestamp_s, snapshot.map_frame_id,
            job_id=job_id, class_text=selected.class_text,
        )
        if len(snapshot.observations) > 1:
            with self._condition:
                self._snapshots[job_id] = replace(snapshot, observations=(selected,))
        self._clues.append(clue)
        return (clue.clue_id,)

    def _is_rejected(self, view: CapturedView, item: TargetObservation, frame: NavigationFrame) -> bool:
        """只有同地图、同类出现过被否决实例时，才额外估计候选的位置。"""
        candidates = [xy for map_id, name, xy in self._rejected_objects
                      if map_id == view.map_frame_id and name == item.class_text]
        if not candidates or view.map_frame_id != frame.obstacle_map.frame_id:
            return False
        location = localize_object(clue_frame(view, frame), item).target_world_xy
        return location is not None and any(math.dist(location, xy) <= REJECTED_OBJECT_RADIUS_M for xy in candidates)

    def _detection_loop(self):
        """单个视觉模型进程串行推理。优先处理停稳扫描，视频只取最近一帧。"""
        next_video_s = 0.0
        while True:
            with self._condition:
                while True:
                    if self._closed or self._worker_error is not None:
                        return
                    if self._jobs and not self._background_paused:
                        job_id = self._jobs.popleft()
                        self._active_job = job_id
                        views = self._batches[job_id]
                        break
                    delay = None
                    if self._latest_video_frame is not None:
                        delay = next_video_s - time.monotonic()
                        if delay <= 0:
                            job_id = None
                            frame = self._latest_video_frame
                            self._latest_video_frame = None
                            next_video_s = time.monotonic() + self._video_interval_s
                            break
                    self._condition.wait(timeout=delay)
            if job_id is None:
                self._detect_video_frame(*frame)
                del frame
            else:
                self._emit({"event": "started", "job_id": job_id})
                result = self._infer_burst(views)
                self._publish_result(job_id, views[result.index], result)
                del views, result

    def _infer_burst(self, views) -> Fusion:
        frames = tuple(
            predict(self._model, view.image, view.depth, view.map_frame_id,
                    view.coverage.pose, view.coverage.timestamp_s)
            for view in views
        )
        return fuse_burst(frames)

    def _detect_video_frame(self, sample: CameraSample, queued_s: float, window: VideoWindow):
        """先更新窗口，再做视角去重。未命中也推进窗口，孤立误检不会占掉该视角。"""
        started = time.monotonic()
        image = buffer_image(sample)
        raw = predict(self._model, image, sample.depth_m, sample.map_frame_id, sample.pose, sample.timestamp_s)
        result = window.push(raw)
        if result is None:
            return
        self._video_frames += 1
        duration_s = time.monotonic() - started
        best = result.observations[0] if result.observations else None
        if best is not None:
            key = _vantage_key(sample.map_frame_id, sample.pose)
            if key not in self._video_vantages and not self._background_paused:
                captured = capture_view(sample, image, "video")
                job_id = self._enqueue((captured,), video_window=window)
                if job_id is not None:
                    self._video_vantages.add(key)
                    self._publish_result(job_id, captured, result)
        self._emit({"event": "vision_frame", "timestamp_s": sample.timestamp_s,
                    "frame_count": self._video_frames, "duration_s": duration_s,
                    "queue_wait_s": started - queued_s, "backlog": int(self._latest_video_frame is not None),
                    "received": self._video_received, "replaced": self._video_replaced,
                    "raw_detection": _detection_details(raw.objects[0] if raw.objects else None),
                    **result.details(), **_detection_details(best)})

    def _stored_views(self):
        """调用方持有条件锁。按物理帧计预算，不能把一组五帧只算一张。"""
        return tuple(self._snapshots.values()) + tuple(v for batch in self._batches.values() for v in batch)

    def _enqueue(self, views, *, coverage=None, video_window=None) -> Optional[int]:
        """扫描等待后台处理，视频只有确认命中才入队。暂停或恢复前的在途视频不再接纳。"""
        video = video_window is not None
        with self._condition:
            self._raise_worker_error()
            if self._closed or (video and (self._background_paused or video_window is not self._video_window)):
                return None
            stored = self._stored_views()
            full = (len(stored) + len(views) > MAX_SNAPSHOTS
                    or sum(snapshot_bytes(item) for item in stored + views) > MAX_SNAPSHOT_BYTES)
            if video and (full or sum(item.source == "video" for item in stored) >= MAX_VIDEO_SNAPSHOTS):
                self._video_admission_skipped += 1
                return None
            if full:
                raise RuntimeError("扫描内存快照已达上限，保留现有任务并停止采集")
            self._submitted += 1
            job_id = self._submitted
            self._batches[job_id] = views
            if coverage is not None:
                self._pending_coverage[job_id] = coverage
        first = views[0]
        self._emit({"event": "queued", "job_id": job_id, "source": first.source,
                    "storage": "memory", "view_count": len(views),
                    "views": tuple(view_trace(view, i) for i, view in enumerate(views, 1)),
                    "image": first.image, "width_px": first.image.width_px, "height_px": first.image.height_px,
                    "intrinsics": asdict(first.image.intrinsics),
                    "extrinsics": asdict(first.image.camera_extrinsics_in_robot),
                    "depth_available": first.depth is not None})
        if not video:
            with self._condition:
                if not self._closed:
                    self._jobs.append(job_id)
                    self._condition.notify_all()
        return job_id

    def _publish_result(self, job_id: int, view: CapturedView, result: Fusion) -> None:
        """只交付代表帧中有跨帧证据的候选，避免将别帧框套用到当前深度。"""
        best = result.observations[0] if result.observations else None
        with self._condition:
            if self._closed:
                return
            self._batches.pop(job_id)
            if best is not None:
                self._snapshots[job_id] = replace(view, observations=result.observations)
            self._active_job = None
            self._finished += 1
            self._completed.append((job_id, view.map_frame_id))
            ready_s = time.monotonic()
            self._condition.notify_all()
        view_id = 1 if view.source == "video" else result.index + 1
        self._emit({"event": "completed", "job_id": job_id, "detection": _detection_details(best),
                    "source": view.source, "representative": view_trace(view, view_id),
                    "image": view.image, "ready_monotonic_s": ready_s, **result.details()})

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


def _capture_burst(frame: NavigationFrame, samples: Tuple[CameraSample, ...], source: str) -> Tuple[CapturedView, ...]:
    """扫描覆盖来自决策帧，连拍必须保持在该地图同一视角，不能用重复包补票。"""
    if len(samples) != WINDOW_SIZE or any(b.timestamp_s <= a.timestamp_s for a, b in zip(samples, samples[1:])):
        raise RuntimeError("连拍未收到足够的独立相机帧")
    if not all(same_viewpoint(frame.obstacle_map.frame_id, frame.pose, sample.map_frame_id, sample.pose,
                              stationary=True)
               for sample in samples):
        raise RuntimeError("连拍相机位姿已偏离所选视角，停止本轮导航")
    return tuple(capture_view(sample, buffer_image(sample), source) for sample in samples)


def _detection_details(item: Optional[TargetObservation]) -> Mapping[str, Any]:
    """将原始候选或融合后的目标转成统一记录。"""
    return {"found": item is not None, "source": "hot62_r3",
            "bbox_norm": item.bbox_norm if item else None,
            "class_text": item.class_text if item else "",
            "confidence": item.confidence if item else 0.0}


def _vantage_key(map_id, pose):
    return map_id, round(pose.x_m / 0.5), round(pose.y_m / 0.5), round(pose.yaw_rad / math.radians(15.0))


__all__ = ["SemanticPerception"]
