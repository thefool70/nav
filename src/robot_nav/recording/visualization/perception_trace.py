"""Rerun 的 Hot60 任务索引和环视记录。图像只存入录制流。"""

from __future__ import annotations

import math
from typing import Any, Mapping, Tuple

from robot_nav.interfaces.types import NavigationResult


def job_path(job_id: int) -> str:
    return f"model/hot60/jobs/J{job_id:06d}"


def displayed_detection(job):
    """有线索时跟随导航实际选中的框，避免迟到的 completed 把它换回模型首选。"""
    return job.get("selected_detection", job.get("detection"))


def detection_text(job) -> str:
    detection = displayed_detection(job)
    if detection is None:
        return "-"
    if not detection["found"]:
        return "no target"
    return f"{detection['class_text']} {detection['confidence']:.2f}"


def scene_text(row: Mapping[str, Any]) -> str:
    """U00 表示拒识，原分数是候选类别概率，不能当成未知类概率。"""
    label = row.get("scene_label")
    if label is None:
        return "-"
    if label == "U00":
        return "U00 (unknown)"
    return f"{label} {row['scene_confidence']:.2f}"


class PerceptionTrace:
    """J 对应一次扫描或视频线索，V 对应本轮环视中一个方向的实拍图。"""

    def __init__(self) -> None:
        self.jobs = {}
        self.scene_rows = []
        self.cycle_index = 0
        self.current_usage = ""
        self.queue_stopped = False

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
            counts = " · ".join(f"{label} × {n}" for label, n in event["counts"].items()) or "No valid votes"
            summary = (
                f"**{event['target']} ({', '.join(event['scene_ids'])}) · {status}**\n\n"
                f"Target votes {event['target_votes']} · valid {event['valid_votes']} "
                f"· total {event['view_count']} · clue {event['clue_id']}\n\n{counts}"
            )
        return "\n".join([
            "# Hot60 scene vote", "", summary, "",
            "| Image | Heading | Scene | Objects |", "| --- | ---: | --- | --- |", *self.scene_rows,
        ])

    def overview(self) -> str:
        queued = sum(row.get("event") == "queued" and "stopped_frame" not in row
                     for row in self.jobs.values())
        waiting = sum("completed_frame" in row and "received_cycle" not in row for row in self.jobs.values())
        lines = ["# Hot60 detections", "",
                 f"**Queued:** {queued} | **Awaiting navigation:** {waiting}", "",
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
            lines.append(f"| [J{job_id}](recording://{job_path(job_id)}) | "
                         f"{row.get('source', '-')} | {status} | {scene_text(row)} | {usage} |")
        return "\n".join(lines)
