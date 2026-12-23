"""Rerun 的 Hot62 R3 任务索引与场景发现摘要。图像只存入录制流。"""

from __future__ import annotations

import math
from itertools import islice
from typing import Any, Mapping, Tuple

from robot_nav.interfaces.types import NavigationResult
from robot_nav.perception.models.targets import SCENE_NAMES


SCENE_FOUND_PATH = "model/scene/found"


def job_path(job_id: int) -> str:
    return f"model/hot62/jobs/J{job_id:06d}"


def navigation_text(job) -> str:
    """扫描只记录覆盖，视频命中才有待接收状态和接收周期。"""
    if job["source"] == "scan":
        return "coverage"
    if "received_cycle" not in job:
        return "pending"
    return f"C{job['received_cycle']} / {'clue' if job['clue_ids'] else 'skipped'}"


def detection_text(job) -> str:
    return _object_text(job["detection"])


def _object_text(detection) -> str:
    if not detection["found"]:
        return "no target"
    return f"{detection['class_text']} {detection['confidence']:.2f}"


def _scene_name(label: str) -> str:
    return "U00 未知" if label == "U00" else f"{label} {SCENE_NAMES[label]}"


def scene_text(row: Mapping[str, Any]) -> str:
    """未达阈值时仍展示最高已知类别的票数，避免把它误读为 U00 的得票。"""
    label = row["scene_label"]
    prefix = "已知最高 " if label == "U00" else ""
    return f"{_scene_name(label)} ({prefix}{row['scene_votes']}/{row['sample_count']})"


def _video_text(event: Mapping[str, Any]) -> str:
    """左列是最新帧，右列的物体可来自窗口内更早的实拍帧。"""
    label = event["raw_scene_label"]
    raw_scene = _scene_name(label)
    if label != "U00":
        raw_scene += f" {event['raw_scene_confidence']:.2f}"
    fused_object = _object_text(event)
    if event["found"]:
        fused_object += f" ({event['object_votes']}/{event['sample_count']})"
    return (
        f"| Video #{event['frame_count']} | Latest frame | Fused |\n"
        "| --- | --- | --- |\n"
        f"| Scene | {raw_scene} | {scene_text(event)} |\n"
        f"| Object | {_object_text(event['raw_detection'])} | {fused_object} |"
    )


class PerceptionTrace:
    """J 对应一次扫描覆盖或物体线索。场景可独立命中，不分配 J。"""

    def __init__(self) -> None:
        self.jobs = {}
        self._scene_summary = ""
        self.cycle_index = 0
        self.current_usage = ""
        self._video_summary = ""
        self._jobs_summary = ""

    def record_completed(self, event: Mapping[str, Any], frame_index: int) -> None:
        """以代表帧为准归档已完成的检测，不在任务索引里重复保留原图。"""
        row = {key: value for key, value in event.items() if key != "image"}
        row["completed_frame"] = frame_index
        self.jobs[event["job_id"]] = row

    def record_cycle(self, result: NavigationResult, frame_index: int) -> Tuple[int, ...]:
        """登记本轮领取的任务，并返回需要刷新归档的编号。"""
        self.cycle_index += 1
        details = result.debug.details
        received_ids = []
        for item in details.get("semantic_received_jobs", ()):
            job_id = item["job_id"]
            if job_id not in self.jobs:
                # 感知回调因录制故障单独停用时，决策回调仍可继续记录。
                continue
            received_ids.append(job_id)
            row = self.jobs[job_id]
            row.update(received_cycle=self.cycle_index, received_frame=frame_index, clue_ids=item["clue_ids"])
        parts = [f"C{self.cycle_index} / frame {frame_index}: {result.debug.stage}"]
        if details.get("clue_admission_paused"):
            parts.append("New clues paused. Video detection continues.")
        if received_ids:
            parts.append("Received: " + ", ".join(f"J{job_id}" for job_id in received_ids))
        clue = result.state.active_target_clue
        if clue is not None:
            parts.append(f"Active clue: {clue.clue_id}")
        self.current_usage = "\n\n".join(parts)
        return tuple(received_ids)

    def record_scene_found(self, event: Mapping[str, Any]) -> None:
        """命中后固定发现时的摘要，保留原图入口。"""
        pose = event["pose"]
        heading = math.degrees(event["heading_world_rad"]) % 360
        self._scene_summary = (
            f"**找到{event['target']}** · {scene_text(event)} · "
            f"[查看命中帧 #{event['frame_count']}](recording://{SCENE_FOUND_PATH})\n\n"
            f"拍摄时车身位置 ({pose['x_m']:.2f}, {pose['y_m']:.2f}) m · 相机朝向 {heading:.1f}°\n\n"
        )

    def overview(self, video_frame=None) -> str:
        """视频帧只更新即时结果。任务和周期事件重新生成下方的任务摘要。"""
        if video_frame is None:
            self._jobs_summary = self._jobs_text()
        else:
            self._video_summary = _video_text(video_frame)
        return f"# Hot62 R3 detections\n\n{self._scene_summary}{self._video_summary}\n\n{self._jobs_summary}"

    def _jobs_text(self) -> str:
        lines = [self.current_usage, "",
                 "| Job | Source | Detection | Scene | Navigation |", "| --- | --- | --- | --- | --- |"]
        for job_id in islice(reversed(self.jobs), 8):
            row = self.jobs[job_id]
            lines.append(f"| [J{job_id}](recording://{job_path(job_id)}) | "
                         f"{row['source']} #{row['frame_count']} | {detection_text(row)} | "
                         f"{scene_text(row)} | {navigation_text(row)} |")
        return "\n".join(lines)
