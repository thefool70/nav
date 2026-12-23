"""Rerun 的 Hot62 R3 任务索引和环视记录。图像只存入录制流。"""

from __future__ import annotations

import math
from typing import Any, Mapping, Tuple

from robot_nav.interfaces.types import NavigationResult
from robot_nav.perception.models.targets import SCENE_NAMES


def job_path(job_id: int) -> str:
    return f"model/hot62/jobs/J{job_id:06d}"


def displayed_detection(job):
    """有线索时跟随导航实际选中的框，避免迟到的 completed 把它换回模型首选。"""
    if "completed_frame" not in job:
        return None  # 尚未收到融合选中的代表图，不能在连拍首帧上画其它帧的框。
    return job.get("selected_detection", job.get("detection"))


def detection_text(job) -> str:
    return _object_text(displayed_detection(job))


def _object_text(detection) -> str:
    if detection is None:
        return "-"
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
    """单帧被拒识时，候选类别概率不代表未知的概率。"""
    label = event["raw_scene_label"]
    raw_scene = _scene_name(label)
    if label != "U00":
        raw_scene += f" {event['raw_scene_confidence']:.2f}"
    fused_object = _object_text(event)
    if event["found"]:
        fused_object += f" ({event['object_votes']}/{event['sample_count']})"
    return (
        f"| Video #{event['frame_count']} | Single frame | Fused |\n"
        "| --- | --- | --- |\n"
        f"| Scene | {raw_scene} | {scene_text(event)} |\n"
        f"| Object | {_object_text(event['raw_detection'])} | {fused_object} |"
    )


class PerceptionTrace:
    """J 对应一次扫描或视频线索，V 对应本轮环视中一个方向的实拍图。"""

    def __init__(self) -> None:
        self.jobs = {}
        self.scene_rows = []
        self.cycle_index = 0
        self.current_usage = ""
        self.queue_stopped = False
        self._video_summary = ""
        self._jobs_summary = ""

    def record_queue_event(self, event: Mapping[str, Any], frame_index: int) -> Tuple[int, ...]:
        """只给普通检测任务建立索引，不在内存里重复保留原图。"""
        name = event["event"]
        if name == "stopped":
            self.queue_stopped = True
            for job_id in event["job_ids"]:
                self.jobs.setdefault(job_id, {})["stopped_frame"] = frame_index
            return event["job_ids"]
        if name not in ("queued", "started", "completed"):
            return ()
        job_id = event["job_id"]
        row = self.jobs.setdefault(job_id, {})
        row.update({key: value for key, value in event.items() if key != "image"})
        row[f"{name}_frame"] = frame_index
        return (job_id,)

    def record_cycle(self, result: NavigationResult, frame_index: int) -> Tuple[int, ...]:
        """登记本轮领取的任务，并返回需要刷新归档的编号。"""
        self.cycle_index += 1
        details = result.debug.details
        received = details.get("semantic_received_jobs", ())
        for item in received:
            # 检测线程先交付结果再记录回调，接收记录可能比 completed 更早出现。
            row = self.jobs.setdefault(item["job_id"], {})
            row.update(received_cycle=self.cycle_index, received_frame=frame_index, clue_ids=item["clue_ids"])
            if item["clue_ids"]:
                row["selected_detection"] = {key: item[key] for key in ("found", "class_text", "confidence", "bbox_norm")}
        parts = [f"C{self.cycle_index} / frame {frame_index}: {result.debug.stage}"]
        if details.get("semantic_background_paused"):
            parts.append("Background detection queue paused.")
        received_ids = tuple(item["job_id"] for item in received)
        if received_ids:
            parts.append("Received: " + ", ".join(f"J{job_id}" for job_id in received_ids))
        clue = result.state.active_target_clue
        if clue is not None:
            parts.append(f"Active clue: {clue.clue_id}")
        self.current_usage = "\n\n".join(parts)
        return received_ids

    def record_scene_event(self, event: Mapping[str, Any]) -> str:
        """V1 开启新一轮。只展示感知模块实际给出的票数，不在录制端重算判断。"""
        if event["event"] == "scene_view":
            view_id = event["view_id"]
            if view_id == 1:
                self.scene_rows.clear()
            heading = math.degrees(event["heading_world_rad"]) % 360
            objects = ", ".join(item["class_text"] for item in event["objects"]) or "-"
            self.scene_rows.append(
                f"| [V{view_id}](recording://model/scene/views/V{view_id}) | {heading:.0f}° | "
                f"{scene_text(event)} | {objects} |"
            )
            summary = f"Scanning · {view_id} views"
        else:
            status = "confirmed" if event["confirmed"] else "rejected" if event["rejected"] else "inconclusive"
            counts = " · ".join(
                f"{_scene_name(label)} × {n}" for label, n in event["counts"].items()
            ) or "No valid votes"
            summary = (
                f"**{event['target']} ({', '.join(event['scene_ids'])}) · {status}**\n\n"
                f"Target votes {event['target_votes']} · valid {event['valid_votes']} "
                f"· total {event['view_count']} · clue {event['clue_id']}\n\n{counts}"
            )
        return "\n".join([
            "# Scene vote", "", summary, "",
            "| Image | Heading | Scene | Objects |", "| --- | ---: | --- | --- |", *self.scene_rows,
        ])

    def overview(self, video_frame=None) -> str:
        """视频帧只更新即时结果。任务和周期事件重新生成下方的任务摘要。"""
        if video_frame is None:
            self._jobs_summary = self._jobs_text()
        else:
            self._video_summary = _video_text(video_frame)
        return f"# Hot62 R3 detections\n\n{self._video_summary}\n\n{self._jobs_summary}"

    def _jobs_text(self) -> str:
        queued = sum(row.get("event") == "queued" and "stopped_frame" not in row
                     for row in self.jobs.values())
        waiting = sum("completed_frame" in row and "received_cycle" not in row for row in self.jobs.values())
        lines = [f"**Queued:** {queued} | **Awaiting navigation:** {waiting}", "",
                 self.current_usage, ""]
        if self.queue_stopped:
            lines.extend(["**Detection queue stopped.**", ""])
        lines.extend(["| Job | Source | Detection | Scene | Navigation |", "| --- | --- | --- | --- | --- |"])
        for job_id in sorted(self.jobs, reverse=True)[:8]:
            row = self.jobs[job_id]
            if "stopped_frame" in row:
                status = "stopped"
            elif displayed_detection(row) is not None:
                status = detection_text(row)
            else:
                status = "running" if "started_frame" in row else "queued"
            usage = f"received C{row['received_cycle']}" if "received_cycle" in row else "-"
            if row.get("clue_ids"):
                usage += " / clue"
            scene = scene_text(row) if "completed_frame" in row else "-"
            lines.append(f"| [J{job_id}](recording://{job_path(job_id)}) | "
                         f"{row.get('source', '-')} | {status} | {scene} | {usage} |")
        return "\n".join(lines)
