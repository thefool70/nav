"""YOLOE 检测与历史线索。后台只处理画面，导航线程接收结果、定位并确认场景。

停稳扫描按提交顺序检测，视频仅保留最新输入。每个普通画面最多交付一个实例，
用同帧掩码与深度定位。只有到达场景线索附近后的环视合图会发给视觉语言模型。
"""

from __future__ import annotations

import base64
import math
import tempfile
import threading
import time
import traceback
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path
from typing import Any, Callable, Deque, Dict, Mapping, Optional, Tuple

from robot_nav.interfaces.geometry import horizontal_camera_view
from robot_nav.interfaces.types import (
    NavigationFrame,
    ObjectLocalization,
    ObservationView,
    SceneConfirmation,
    TargetClue,
    TargetSearchGoal,
    TargetObservation,
)
from robot_nav.perception.models.yoloe_process import ObjectModelProcess, ObjectModelConfig
from robot_nav.recording.timing import measure_stage
from robot_nav.perception.scene_confirmation import SceneObserver
from robot_nav.perception.object_localizer import localize_object
from robot_nav.perception.scene_images import scene_contact_sheet
from robot_nav.perception.snapshots import (
    buffer_scan_image, freeze_depth, CapturedView, BufferedScanImage,
    clue_frame, snapshot_bytes, view_trace,
)

# 仅限制大块 RGB-D/掩码；已接纳的扫描和目标线索不会为了给新视频腾位而被逐出。
MAX_SNAPSHOTS = 256
MAX_SNAPSHOT_BYTES = 2 * 1024 * 1024 * 1024
MAX_VIDEO_SNAPSHOTS = 64
# 准备中的 NavigationFrame 还持有地图和 Python 元组，不属于紧凑图像预算。
MAX_SCAN_PREPARATIONS = 32
# 仅关联同地图、同类别、邻近位置的被否决实例，不屏蔽整片场景。
REJECTED_OBJECT_RADIUS_M = 0.5


class SemanticPerception:
    """在导航周期之间保留待查视角、YOLOE 线索和场景否决实例。"""

    def __init__(
        self,
        goal: TargetSearchGoal,
        *,
        object_config: ObjectModelConfig,
        yolo_confidence: float,
        scene_confidence: float,
        scene_observer: Optional[SceneObserver],
        on_event: Optional[Callable[[Mapping[str, Any]], None]] = None,
        directory: Optional[Path] = None,
    ) -> None:
        if directory is None:
            root = Path("data/run_logs")
            root.mkdir(parents=True, exist_ok=True)
            directory = Path(tempfile.mkdtemp(prefix="semantic-", dir=root))
        else:
            directory.mkdir(parents=True, exist_ok=False)
        self.directory = directory.resolve()
        self._scene_observer = scene_observer
        self._scene_confidence = scene_confidence
        self._on_event = on_event
        self._condition = threading.Condition()
        # 扫描图的打包与 YOLO 检测在后台，避免阻塞下一次转向。
        self._snapshot_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="semantic-snapshot")
        self._closed = False
        self._worker_error: Optional[Exception] = None
        # 普通图像从接纳到领取线索只保存一份。未命中立即释放，只保留扫描覆盖。
        self._snapshots: Dict[int, CapturedView] = {}
        self._jobs: Deque[int] = deque()
        self._pending_coverage: Dict[int, ObservationView] = {}
        self._completed: Deque[Tuple[int, str]] = deque()  # 任务编号和拍摄地图系
        self._clues: Deque[TargetClue] = deque()
        self._rejected_objects = []
        self._received_jobs = []
        # 同一张图可能同时来自扫描和视频。扫描要独立登记覆盖，线索只交付一次。
        self._scan_keys = set()
        self._clue_vantages = set()
        self._video_vantages = set()
        self._video_frames = 0
        self._video_received = 0
        self._video_replaced = 0
        self._video_admission_skipped = 0
        # 相机不断覆盖最新帧；只有检测线程取走时才固定用于一次推理的 RGB-D。
        self._latest_video_frame = None
        self._video_interval_s = 1.0 / object_config.frequency_hz
        # 扫描准备期间保留覆盖，避免核心误判队列耗尽或重复扫描。
        self._scan_submissions: Dict[Tuple[str, float], ObservationView] = {}
        self._submitted = 0
        self._finished = 0
        self._active_job: Optional[int] = None
        self._background_paused = False

        classes = goal.object_classes or (object_config.class_text or goal.target_text,)
        self._yolo = ObjectModelProcess(object_config.python_executable,
                                        self.directory / "models", object_config.timeout_s)
        self._yolo_payload = {
            "class_texts": classes, "yolo_model": str(object_config.yolo_model.resolve()),
            "device": object_config.device, "confidence_threshold": yolo_confidence,
        }
        try:
            loaded = self._yolo.request(
                {**self._yolo_payload, "initialize": True},
                lambda model, stage, elapsed: print(f"YOLOE 初始化：{stage} ({elapsed:.1f}s)", flush=True),
            )
            if loaded.get("error"):
                raise RuntimeError(loaded["error"])
            selection = loaded["selection"]
            self._emit({"event": "yolo_model_selected", **selection})
            print(f"YOLOE 检测版本：{selection['mode']}；{selection['reason']}；{selection['model_path']}", flush=True)
            self._worker = threading.Thread(target=self._run_worker, name="yoloe-detection", daemon=True)
            self._worker.start()
        except BaseException:
            self._yolo.close()
            self._snapshot_worker.shutdown(wait=True)
            raise
        print(f"YOLOE 检测阈值 {yolo_confidence:g}，视频上限 {object_config.frequency_hz:g} Hz，"
              f"日志：{self.directory / 'models/yoloe.log'}", flush=True)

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
            observation = snapshot.yolo_observations[0] if snapshot is not None else None
            if map_id == frame.obstacle_map.frame_id:
                if coverage is not None:
                    views.append(coverage)
                if observation is not None:
                    view = snapshot.coverage
                    key = (map_id, view.timestamp_s)
                    if key not in self._clue_vantages:
                        self._clue_vantages.add(key)
                        clue = TargetClue(
                            f"semantic:{job_id}:1", view.pose, view.timestamp_s, map_id,
                            job_id=job_id, class_text=observation.class_text,
                        )
                        if not self._is_rejected_clue(clue, frame):
                            self._clues.append(clue)
                            clue_ids = (clue.clue_id,)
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
        """扫描从打包到接收都保留覆盖，已交付的线索在定位取走快照前仍算待处理。"""
        with self._condition:
            self._raise_worker_error()
            # 未命中时快照已释放，待接收的扫描仍在 _pending_coverage 中。
            pending = len(self._snapshots.keys() | self._pending_coverage.keys()) + len(self._scan_submissions)
            views = tuple(self._pending_coverage.values()) + tuple(self._scan_submissions.values())
        return pending, views

    def observe_rgbd_frame(self, *, rgb, depth_m, intrinsics, pose, timestamp_s,
                           extrinsics, map_frame_id) -> None:
        """相机交付只读 RGB-D；推理线程限频取最新帧，不修改导航状态或取消运动。"""
        if self._closed:
            return
        self._raise_worker_error()
        with self._condition:
            self._video_received += 1
            if self._latest_video_frame is not None:
                self._video_replaced += 1
            self._latest_video_frame = (rgb, depth_m, intrinsics, pose, timestamp_s,
                                        extrinsics, map_frame_id, time.monotonic())
            self._condition.notify_all()

    def observe_navigation_frame(self, frame: NavigationFrame) -> None:
        """仿真每个传感器帧也走相同检测入口；地图几何仍只在扫描阶段计算。"""
        import numpy as np
        self.observe_rgbd_frame(rgb=np.asarray(frame.rgb, dtype=np.uint8), depth_m=frame.depth,
            intrinsics=frame.camera_intrinsics, pose=frame.pose, timestamp_s=frame.timestamp_s,
            extrinsics=frame.camera_extrinsics_in_robot, map_frame_id=frame.obstacle_map.frame_id)

    def submit_scan(self, frame: NavigationFrame, *, coverage: ObservationView) -> None:
        """冻结停稳帧和待查视角，后台打包并排队检测。"""
        with self._condition:
            self._raise_worker_error()
            key = frame.obstacle_map.frame_id, coverage.timestamp_s
            if key in self._scan_keys:
                return
            if len(self._scan_submissions) >= MAX_SCAN_PREPARATIONS:
                raise RuntimeError("扫描准备队列已满，拒绝继续采集以免内存无界增长")
            # NavigationFrame 的 RGB-D 和地图是不可变元组；保留这帧即可固定拍摄输入。
            self._scan_keys.add(key)
            self._scan_submissions[key] = coverage
            self._snapshot_worker.submit(self._prepare_scan, frame, coverage).add_done_callback(self._scan_work_done)

    def localize_object(self, frame: NavigationFrame, clue: TargetClue) -> ObjectLocalization:
        """历史 RGB-D 优先定位，障碍保底查询当前地图；保留两者各自的时间与位姿。"""
        with self._condition:
            view = self._snapshots.pop(clue.job_id, None)
        if view is None:
            raise RuntimeError(f"目标线索 {clue.clue_id} 缺少内存快照")
        if view.map_frame_id != frame.obstacle_map.frame_id:
            return ObjectLocalization(reason="历史图像与当前地图坐标系不同，继续下一条线索。")
        # 线索与掩码始终来自同一个 YOLOE 实例，无需再按框重叠度配对。
        observation = view.yolo_observations[0]
        context = {
            "clue_id": clue.clue_id, "job_id": clue.job_id,
            "class_text": clue.class_text,
            "source": "object_snapshot",
            "detector_source": "yoloe",
            "yolo_confidence": observation.confidence,
            "robot_pose": asdict(frame.pose),
            "map_timestamp_s": frame.timestamp_s,
            "mask_available": observation.target_mask is not None,
        }
        return localize_object(clue_frame(view, frame), observation, context=context, on_event=self._emit)

    def diagnostics(self) -> Mapping[str, Any]:
        with self._condition:
            return {
                "semantic_submitted": self._submitted, "semantic_finished": self._finished,
                "semantic_queued": len(self._jobs),
                "semantic_active_job": self._active_job, "semantic_snapshot_storage": "memory",
                "semantic_snapshot_count": len(self._snapshots),
                "semantic_snapshot_bytes": sum(snapshot_bytes(view) for view in self._snapshots.values()),
                "semantic_clues_waiting": len(self._clues),
                "semantic_background_paused": self._background_paused,
                "semantic_received_jobs": tuple(self._received_jobs),
                "yolo_video_frames": self._video_frames,
                "yolo_video_backlog": int(self._latest_video_frame is not None),
                "yolo_video_frequency_hz": 1 / self._video_interval_s,
                "yolo_video_received": self._video_received,
                "yolo_video_replaced": self._video_replaced,
                "yolo_video_admission_skipped": self._video_admission_skipped,
            }

    def capture_scene_view(self, frame: NavigationFrame, index: int) -> CapturedView:
        """停稳后的环视快照；与普通任务共用模型，直接采集以避开暂停队列。"""
        image = buffer_scan_image(frame)
        offset, fov = horizontal_camera_view(frame)
        coverage = ObservationView(frame.pose, frame.pose.yaw_rad + offset, fov, frame.timestamp_s)
        view = CapturedView(image, coverage, frame.obstacle_map.frame_id,
            freeze_depth(frame.depth, image.width_px, image.height_px), source="scene",
            yolo_observations=self._detect_yolo(image))
        self._emit({"event": "scene_view", "image": image,
                    **view_trace(view), "view_id": index,
                    "objects": tuple({"class_text": item.class_text, "bbox_norm": item.bbox_norm,
                                      "confidence": item.confidence} for item in view.yolo_observations)})
        return view

    def confirm_scene(self, views, goal: TargetSearchGoal, clue: TargetClue) -> SceneConfirmation:
        """每次停靠后的环视只发一次合图请求。"""
        if self._scene_observer is None:
            raise RuntimeError("场景确认缺少视觉语言模型")
        return self._scene_observer.confirm_scene(scene_contact_sheet(views), goal.target_text, trace_context={
            "source": "scene_confirmation", "clue_id": clue.clue_id,
            "views": tuple({**view_trace(view), "view_id": index}
                           for index, view in enumerate(views, 1)),
        })

    def scene_confirmed(self, analysis: SceneConfirmation) -> bool:
        return bool(analysis.found and analysis.confidence >= self._scene_confidence)

    def check_scene_snapshot_budget(self, views) -> None:
        """环视与暂停队列共用已有图像预算，不为尾处理另开一份 2 GiB 缓存。"""
        with self._condition:
            ordinary = tuple(self._snapshots.values())
            reserved = sum(_reserved_bytes(view) for view in ordinary)
            if (len(ordinary) + len(views) > MAX_SNAPSHOTS
                    or reserved + sum(snapshot_bytes(view) for view in views) > MAX_SNAPSHOT_BYTES):
                raise RuntimeError("环视与已有队列图像超过现有快照预算")

    def reject_scene_objects(self, views, frame: NavigationFrame) -> None:
        """保存环视入镜实例位置，并清掉队列中对应线索；新结果交付时继续过滤。"""
        unresolved = []
        for view in views:
            for item in view.yolo_observations:
                location = self._locate_view_object(view, frame, item)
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
            if self._is_rejected_clue(clue, frame):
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

    def _is_rejected_clue(self, clue: TargetClue, frame: NavigationFrame) -> bool:
        candidates = [xy for map_id, name, xy in self._rejected_objects
                      if map_id == clue.map_frame_id and name == clue.class_text]
        if not candidates:
            return False
        with self._condition:
            view = self._snapshots.get(clue.job_id)
        if view is None or view.map_frame_id != frame.obstacle_map.frame_id:
            return False
        location = self._locate_view_object(view, frame, view.yolo_observations[0])
        return location is not None and any(math.dist(location, xy) <= REJECTED_OBJECT_RADIUS_M for xy in candidates)

    @staticmethod
    def _locate_view_object(view, frame, observation):
        return localize_object(clue_frame(view, frame), observation, context={},
                               on_event=lambda event: None).target_world_xy

    def wait_for_result(self, timeout_s: float = 1.0) -> None:
        """无完成结果时短暂等待通知；后台异常在等待前后传回导航线程。"""
        with self._condition:
            self._raise_worker_error()
            if not self._completed and not self._closed:
                self._condition.wait(timeout_s)
            self._raise_worker_error()

    def close(self) -> None:
        """停止接纳新帧，唤醒等待线程并关闭 YOLOE 进程，最后释放快照。"""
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
        self._yolo.close()
        self._snapshot_worker.shutdown(wait=True)
        self._worker.join()
        with self._condition:
            self._snapshots.clear()
            self._scan_submissions.clear()
            self._completed.clear()
            self._pending_coverage.clear()
            self._clues.clear()
        self._emit({"event": "stopped", "job_ids": stopped_jobs})
        self._raise_worker_error()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()

    # ------------------------------------------------------------------
    # 内部：采集与队列
    # ------------------------------------------------------------------

    def _detection_loop(self):
        """单个 YOLOE 进程串行推理。优先处理停稳扫描，视频只取最近一帧。"""
        next_video_s = 0.0
        while True:
            with self._condition:
                while True:
                    if self._closed or self._worker_error is not None:
                        return
                    if self._jobs and not self._background_paused:
                        job_id = self._jobs.popleft()
                        self._active_job = job_id
                        view = self._snapshots[job_id]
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
                observations = self._detect_yolo(view.image)
                self._publish_result(job_id, view, observations)
                del view, observations

    def _detect_video_frame(self, rgb, depth_m, intrinsics, pose, timestamp_s,
                            extrinsics, map_frame_id, queued_s):
        """只有命中且尚未接纳过的视角才复制深度，处理目标期间不新增视频线索。"""
        image = BufferedScanImage(rgb.shape[1], rgb.shape[0], rgb.tobytes(), pose, intrinsics, extrinsics)
        started = time.monotonic()
        observations = self._detect_yolo(image)
        self._video_frames += 1
        best = observations[0] if observations else None
        duration_s = time.monotonic() - started
        if best is not None:
            key = _vantage_key(map_frame_id, pose)
            if key not in self._video_vantages and not self._background_paused:
                fov = math.atan2(intrinsics.cx + 0.5, intrinsics.fx) + math.atan2(
                    image.width_px - 0.5 - intrinsics.cx, intrinsics.fx)
                coverage = ObservationView(pose, pose.yaw_rad + extrinsics.yaw_rad, fov, timestamp_s)
                captured = CapturedView(image, coverage, map_frame_id,
                    freeze_depth(depth_m, image.width_px, image.height_px), source="video")
                job_id = self._enqueue_snapshot(captured)
                if job_id is not None:
                    self._video_vantages.add(key)
                    self._publish_result(job_id, captured, observations)
        # 先发布命中，再记录耗时，避免日志/可视化延迟阻塞高分交付。
        self._emit({"event": "yolo_frame", "timestamp_s": timestamp_s,
                    "frame_count": self._video_frames, "duration_s": duration_s,
                    "queue_wait_s": started - queued_s, "backlog": int(self._latest_video_frame is not None),
                    "received": self._video_received, "replaced": self._video_replaced,
                    "yolo_confidence": best.confidence if best is not None else 0.0,
                    "bbox_norm": best.bbox_norm if best is not None else None, "found": best is not None})

    def _prepare_scan(self, frame, coverage):
        """打包线程不等待模型，以便尽早释放地图和原始帧。"""
        timings = []
        with measure_stage(timings, "snapshot.image_pack"):
            image = buffer_scan_image(frame)
        with measure_stage(timings, "snapshot.depth_copy"):
            depth = freeze_depth(frame.depth, image.width_px, image.height_px)
        captured = CapturedView(image, coverage, frame.obstacle_map.frame_id, depth)
        timestamp_s = frame.timestamp_s
        del frame  # 不在日志/可视化输出期间继续持有原始元组图像和整幅地图。
        self._enqueue_snapshot(captured)
        self._emit({"event": "scan_prepared", "timestamp_s": timestamp_s, "spans": timings})

    def _detect_yolo(self, image) -> Tuple[TargetObservation, ...]:
        """扫描和视频共用常驻 YOLOE；RGB 字节和位压缩掩码通过管道交接。"""
        import numpy as np
        raw = self._yolo.request({**self._yolo_payload, "width_px": image.width_px,
                                 "height_px": image.height_px}, rgb_bytes=image.rgb_bytes)
        if raw.get("error"):
            if self._closed:
                return ()
            raise RuntimeError(f"YOLOE 检测失败：{raw['error']}")
        observations = []
        pixels = image.width_px * image.height_px
        for item in raw["observations"]:
            mask = None
            if item["mask_bits"] is not None:
                bits = base64.b64decode(item["mask_bits"], validate=True)
                if len(bits) != (pixels + 7) // 8:
                    raise ValueError("YOLOE 掩码长度与原始图像尺寸不一致")
                mask = np.unpackbits(np.frombuffer(bits, dtype=np.uint8), count=pixels).reshape(
                    image.height_px, image.width_px).astype(bool)
                mask.flags.writeable = False
            observations.append(TargetObservation(
                bbox_norm=tuple(item["bbox_norm"]), class_text=item["class_text"],
                confidence=item["confidence"], target_mask=mask,
            ))
        return tuple(observations)

    def _scan_work_done(self, future):
        """准备失败传回主线程，不能把未入队的扫描误当作已检查。"""
        error = future.exception()
        with self._condition:
            if error is not None and not self._closed and self._worker_error is None:
                self._worker_error = error
            self._condition.notify_all()

    def _enqueue_snapshot(self, view: CapturedView) -> Optional[int]:
        """扫描排队推理，已检测的视频命中直接交付。满额时不逐出已有线索。"""
        with self._condition:
            video = view.source == "video"
            if self._closed or (video and self._background_paused):
                return None
            full = (len(self._snapshots) >= MAX_SNAPSHOTS or
                    sum(_reserved_bytes(item) for item in self._snapshots.values()) +
                    _reserved_bytes(view) > MAX_SNAPSHOT_BYTES)
            if video and (full or sum(item.source == "video" for item in self._snapshots.values())
                          >= MAX_VIDEO_SNAPSHOTS):
                self._video_admission_skipped += 1
                return None
            if full:
                raise RuntimeError("扫描内存快照已达上限，保留现有任务并停止采集")
            self._submitted += 1
            job_id = self._submitted
            self._snapshots[job_id] = view
            if not video:
                # 从准备到待接收只移交一次，同一视角不会同时出现在两份待查列表里。
                key = view.map_frame_id, view.coverage.timestamp_s
                self._pending_coverage[job_id] = self._scan_submissions.pop(key)
        self._emit({"event": "queued", "job_id": job_id, "source": view.source,
                    "storage": "memory", "view_count": 1, "views": (view_trace(view),), "image": view.image,
                    "width_px": view.image.width_px, "height_px": view.image.height_px,
                    "intrinsics": asdict(view.image.intrinsics),
                    "extrinsics": asdict(view.image.camera_extrinsics_in_robot),
                    "depth_available": view.depth is not None})
        if not video:
            with self._condition:
                if not self._closed:
                    self._jobs.append(job_id)
                    self._condition.notify_all()
        return job_id

    def _publish_result(self, job_id: int, view: CapturedView, observations: Tuple[TargetObservation, ...]):
        """YOLOE 已按置信度降序排列。普通扫描和视频都只保存最佳实例及其掩码。"""
        best = observations[0] if observations else None
        with self._condition:
            if self._closed:
                return
            if best is None:
                self._snapshots.pop(job_id)
            else:
                self._snapshots[job_id] = replace(view, yolo_observations=(best,))
            self._active_job = None
            self._finished += 1
            self._completed.append((job_id, view.map_frame_id))
            ready_s = time.monotonic()
            self._condition.notify_all()
        self._emit({"event": "completed", "job_id": job_id, "detection": _detection_details(best),
                    "ready_monotonic_s": ready_s})

    def _run_worker(self) -> None:
        """推理失败传回主线程，不把失败视为扫描完成。"""
        try:
            self._detection_loop()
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

    def _emit(self, event: Mapping[str, Any]) -> None:
        if self._on_event is not None:
            self._on_event(event)


def _reserved_bytes(view: CapturedView) -> int:
    # 每张普通图像只留一个实例。按像素预留 RGB 3 字节、深度 4 字节、掩码 1 字节。
    return view.image.width_px * view.image.height_px * 8


def _detection_details(item: Optional[TargetObservation]) -> Mapping[str, Any]:
    """只记录识别数据，不将像素掩码复制进队列日志。"""
    return {"found": item is not None, "source": "yoloe",
            "bbox_norm": item.bbox_norm if item else None,
            "class_text": item.class_text if item else "",
            "yolo_confidence": item.confidence if item else 0.0}


def _vantage_key(map_id, pose):
    return map_id, round(pose.x_m / 0.5), round(pose.y_m / 0.5), round(pose.yaw_rad / math.radians(15.0))


__all__ = ["SemanticPerception"]
