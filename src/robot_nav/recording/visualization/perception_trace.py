"""Rerun 的 YOLOE 任务索引与场景确认记录。原始图像和完整交互单独归档。"""

from __future__ import annotations

from typing import Any, Mapping, Tuple

from robot_nav.interfaces.types import NavigationResult
from robot_nav.perception.scene_confirmation import VlmInteraction


def request_path(request_id: int) -> str:
    return f"model/vlm/requests/R{request_id:06d}"


def job_path(job_id: int) -> str:
    return f"model/yoloe/jobs/J{job_id:06d}"


def detection_text(detection) -> str:
    if detection is None:
        return "-"
    if not detection["found"]:
        return "no target"
    return f"{detection['class_text']} {detection['yolo_confidence']:.2f}"


def context_text(context: Mapping[str, Any]) -> str:
    """编号与场景合图中的拍摄方向一一对应。"""
    lines = [f"目标线索 {context['clue_id']}"]
    for view in context["views"]:
        pose = view["pose"]
        lines.append(
            f"V{view['view_id']}  t={view['timestamp_s']:.3f}s, "
            f"robot=({pose['x_m']:.2f}, {pose['y_m']:.2f})m, "
            f"yaw={pose['yaw_rad']:.3f}rad, map={view['map_frame_id']}"
        )
    return "\n".join(lines)


class PerceptionTrace:
    """J 对应一次 YOLOE 扫描或视频线索，R 对应停靠后的整组环视。"""

    def __init__(self) -> None:
        self.jobs = {}
        self.calls = {}
        self.cycle_index = 0
        self.current_usage = ""
        self.queue_stopped = False

    def record_queue_event(self, event: Mapping[str, Any], frame_index: int) -> Tuple[int, ...]:
        """仅索引检测任务。相机帧、掩码和定位图像不进入摘要。"""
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
            self.jobs.setdefault(item["job_id"], {}).update(
                received_cycle=self.cycle_index, received_frame=frame_index, clue_ids=item["clue_ids"],
            )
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

    def record_interaction(self, interaction: VlmInteraction, frame_index: int) -> None:
        call = self.calls.setdefault(interaction.interaction_id, {})
        call["clue"] = interaction.context["clue_id"]
        call["elapsed_s"] = interaction.elapsed_s
        result = interaction.parsed_result
        if result is None:
            call["request_frame"] = frame_index
            call["result"] = "in flight"
            return
        call["response_frame"] = frame_index
        if result.error:
            call["result"] = "error"
        else:
            answer = "yes" if result.found else "no"
            call["result"] = f"{answer} ({result.confidence:.2f})"

    def overview(self) -> str:
        queued = sum(row.get("event") == "queued" and "stopped_frame" not in row
                     for row in self.jobs.values())
        waiting = sum("completed_frame" in row and "received_cycle" not in row for row in self.jobs.values())
        lines = ["# YOLOE detections", "",
                 f"**Queued:** {queued} | **Awaiting navigation:** {waiting}", "",
                 self.current_usage, ""]
        if self.queue_stopped:
            lines.extend(["**Detection queue stopped.**", ""])
        lines.extend(["| Job | Source | Detection | Navigation |", "| --- | --- | --- | --- |"])
        for job_id in sorted(self.jobs, reverse=True)[:8]:
            row = self.jobs[job_id]
            if "stopped_frame" in row:
                status = "stopped"
            elif "detection" in row:
                status = detection_text(row["detection"])
            else:
                status = "running" if "started_frame" in row else "queued"
            usage = f"received C{row['received_cycle']}" if "received_cycle" in row else "-"
            if row.get("clue_ids"):
                usage += " / clue"
            lines.append(f"| [J{job_id}](recording://{job_path(job_id)}) | "
                         f"{row.get('source', '-')} | {status} | {usage} |")
        if self.calls:
            lines.extend(["", "## Scene confirmation", "",
                          "| Request | Clue | Answer | Time | Send / return frame |",
                          "| --- | --- | --- | --- | --- |"])
            for request_id in sorted(self.calls, reverse=True)[:10]:
                row = self.calls[request_id]
                duration = "-" if row["elapsed_s"] is None else f"{row['elapsed_s']:.1f}s"
                lines.append(f"| [R{request_id}](recording://{request_path(request_id)}) | "
                             f"{row['clue']} | {row['result']} | {duration} | "
                             f"{row.get('request_frame', '-')} / {row.get('response_frame', '-')} |")
        return "\n".join(lines)
