"""World 中的 Hot62 R3 拍摄位置、检测结果和线索处理进度。"""

from __future__ import annotations

import math

from robot_nav.interfaces.types import ActionPurpose, SearchPhase
from robot_nav.recording.visualization.observation_card import render_observation_card
from robot_nav.recording.visualization.perception_trace import detection_text, navigation_text, scene_text
from robot_nav.recording.visualization.view_geometry import world_to_view_xy, world_yaw_to_view_vector


NODE_COLORS = {
    "checked": (100, 160, 215), "target": (60, 220, 110),
    "localizing": (185, 100, 245),
    "localized": (50, 220, 175), "approaching": (50, 220, 175),
    "returning": (240, 165, 45), "complete": (60, 220, 110),
    "failed": (245, 80, 80), "stopped": (135, 135, 145),
}

NODE_LEGEND = "Blue = checked · Green = target · Purple = localizing · Orange = returning · Red = failed"
RECENT_FINISHED_JOBS = 3
JOB_SPACING_M = 0.45


class SemanticWorldNodes:
    """每个 J 在检测完成时写入一张代表图。后续状态更新只刷新缩略图和文本。"""

    def __init__(self, rr, log, jobs):
        self._rr, self._log = rr, log
        self._jobs = jobs
        self._nodes = {}
        self._clues = {}
        self._map_id = None
        self._dirty = set()
        self._visible_markers = set()
        self._focus = None
        self._localizing = None

    def set_map(self, map_id):
        if map_id == self._map_id:
            return
        if self._map_id is not None:
            self._log("observations/focus", self._rr.Clear(recursive=True))
            self._focus = self._localizing = None
            self._nodes.clear()
            self._clues.clear()
            self._visible_markers.clear()
            self._log("observations/index", self._rr.Clear(recursive=True))
        self._map_id = map_id
        self._dirty.update(self._nodes)

    def record_event(self, event):
        """融合结果创建节点，物体定位更新已有节点。"""
        name = event["event"]
        job_id = event.get("job_id")
        if name == "completed":
            self._register_job(event)
        elif name == "object_localization_started" and job_id in self._nodes:
            self._localizing = self._focus = job_id
            self._clues[event["clue_id"]] = job_id
            self._set_state(job_id, "localizing")
        elif name == "object_localized" and job_id in self._nodes:
            location = event.get("target_world_xy")
            self._nodes[job_id].update(target_position=str(location), target_source=event["target_source"])
            self._set_state(job_id, "localized" if location is not None else "failed", event["reason"])

    def record_cycle(self, result):
        """区分检测完成、线索被领取和导航动作结果。"""
        details = result.debug.details
        for item in details.get("semantic_received_jobs", ()):
            job_id = item["job_id"]
            for clue_id in item["clue_ids"]:
                self._clues[clue_id] = job_id
            if not item["clue_ids"]:
                self._set_state(job_id, "checked", "No new clue")
            self._dirty.add(job_id)
        if "failed_clue_id" in details:
            self._set_state(self._clues.get(details["failed_clue_id"]), "failed", details.get("reason", ""))
        if result.debug.stage == "object.complete":
            self._set_state(self._clues.get(details["clue_id"]), "complete")
        if result.state.phase is SearchPhase.STOPPED:
            fallback = result.state.object_approach.fallback_clue
            if fallback is not None:
                self._set_state(fallback.job_id, "stopped", result.debug.message)
        clue = result.state.active_target_clue
        if clue is not None and result.action is not None:
            purpose = result.action.purpose
            if purpose in (ActionPurpose.FALLBACK, ActionPurpose.FALLBACK_TURN):
                self._set_state(clue.job_id, "returning")
            elif purpose is ActionPurpose.APPROACH:
                self._set_state(clue.job_id, "approaching")
        self._localizing = None

    def refresh_panels(self, font):
        if not self._dirty:
            return
        nodes = {key: node for key, node in self._nodes.items() if node["map_id"] == self._map_id}
        for key in self._dirty:
            if key in nodes:
                self._render(nodes[key], font)
        self._render_job_markers(nodes)
        self._log("observations/index", self._rr.TextDocument(self._index_text(nodes), media_type="text/markdown"))
        self._dirty.clear()

    def _register_job(self, event):
        job_id, image = event["job_id"], event["image"]
        view = event["representative"]
        if self._map_id is not None and view["map_frame_id"] != self._map_id:
            return
        pose, heading = view["pose"], view["heading_world_rad"]
        path = f"world/observations/J{job_id:06d}/V1"
        rgb = image.rgb_array()
        raw = self._rr.Image(rgb)
        self._log(path + "/rgb", [raw.buffer, raw.format])
        step = max(1, math.ceil(image.width_px / 336), math.ceil(image.height_px / 240))
        self._nodes[job_id] = {
            "job_id": job_id, "job": self._jobs[job_id], "source": event["source"], "path": path,
            "state": "target" if event["source"] == "video" else "checked",
            "reason": "", "target_position": "", "target_source": "",
            "map_id": view["map_frame_id"], "pose": pose, "heading": heading,
            "timestamp_s": view["timestamp_s"], "thumbnail": rgb[::step, ::step].copy(),
        }
        if self._localizing is None:
            self._focus = job_id
        self._dirty.add(job_id)

    def _set_state(self, job_id, state, reason=""):
        if job_id in self._nodes:
            self._nodes[job_id].update(state=state, reason=reason)
            self._dirty.add(job_id)

    def _render(self, node, font):
        """V1 放在拍摄方向上，J 点留在实际位置。两者选择时共用同一张卡片。"""
        job_id, state = node["job_id"], node["state"]
        color = NODE_COLORS[state]
        pose, heading = node["pose"], node["heading"]
        origin = world_to_view_xy((pose["x_m"], pose["y_m"]))
        vector = world_yaw_to_view_vector(heading, 0.30)
        point = (origin[0] + vector[0], origin[1] + vector[1])
        job = node["job"]
        node["navigation"] = navigation_text(job)
        self._log(node["path"], self._rr.Points2D(
            [point], colors=[color], radii=0.075, labels=[f"J{job_id}/V1"],
            show_labels=state == "localizing",
        ), self._rr.AnyValues(
            status=state, detection=detection_text(job), navigation=node["navigation"],
            scene=scene_text(job), video_frame=job["frame_count"],
            capture=f"({pose['x_m']:.2f}, {pose['y_m']:.2f}) m / {math.degrees(pose['yaw_rad']):.1f} deg",
            capture_time_s=node["timestamp_s"], source=node["source"],
            reason=node["reason"], target_position=node["target_position"], target_source=node["target_source"],
        ))
        self._log(node["path"] + "/heading", self._rr.Arrows2D(
            origins=[origin], vectors=[vector], colors=[color], radii=0.009, show_labels=False,
        ))
        card = self._rr.Image(render_observation_card(node, color, font))
        self._log(node["path"], [card.buffer, card.format])
        self._log(f"world/jobs/J{job_id:06d}", [card.buffer, card.format])
        if job_id == self._focus:
            self._log("observations/focus", card)

    def _render_job_markers(self, nodes):
        """邻近任务在主图合并为一点，完整条目保留在索引中。"""
        active_states = {"localizing", "target", "localized",
                         "approaching", "returning", "complete"}
        active = {key for key, node in nodes.items() if node["state"] in active_states}
        recent = [key for key in nodes if key not in active][-RECENT_FINISHED_JOBS:]
        candidates = [key for key in nodes if key in active or key in recent or key == self._focus]
        candidates.sort(key=lambda key: (key != self._focus, key not in active))
        shown = {}
        nearby = {}
        for key in candidates:
            pose = nodes[key]["pose"]
            xy = world_to_view_xy((pose["x_m"], pose["y_m"]))
            owner = next((other for other, pos in shown.items() if math.dist(pos, xy) < JOB_SPACING_M), None)
            if owner is None:
                shown[key] = xy
            else:
                nearby.setdefault(owner, []).append(key)
        # 只清上次仍可见、这一帧刚被合并或隐藏的点，旧任务的预览仍在。
        for key in self._visible_markers - shown.keys():
            self._log(f"world/jobs/J{key:06d}", self._rr.Points2D.from_fields(positions=[]))
        self._visible_markers = set(shown)
        for key, position in shown.items():
            node = nodes[key]
            path = f"world/jobs/J{key:06d}"
            state = node["state"]
            label = f"J{key}"
            if nearby.get(key):
                label += f" +{len(nearby[key])}"
            focus = key == self._focus
            radius = 8 if focus else 5 if key in active else 3
            self._log(path, self._rr.Points2D(
                [position], colors=[NODE_COLORS[state]], radii=self._rr.Radius.ui_points(radius),
                labels=[label], show_labels=focus or bool(nearby.get(key)), draw_order=40,
            ), self._rr.AnyValues(
                status=state, detection=detection_text(node["job"]),
                nearby_jobs=", ".join(f"J{other}" for other in nearby.get(key, ())) or "none",
            ))

    def _index_text(self, nodes):
        lines = [f"**{len(nodes)} captures**", "",
                 "| Capture | Source | State | Hot62 R3 | Image |", "| --- | --- | --- | --- | --- |"]
        rows = sorted(nodes.items(), key=lambda item: (item[0] != self._focus, -item[1]["timestamp_s"]))
        for key, node in rows:
            state = f"**{node['state']}**" if key == self._focus else node["state"]
            lines.append(f"| [J{key}](recording://world/jobs/J{key:06d}) | "
                         f"{node['source']} #{node['job']['frame_count']} | {state} | {detection_text(node['job'])} | "
                         f"[view](recording://{node['path']}) [raw](recording://{node['path']}/rgb) |")
        lines.extend(["", NODE_LEGEND, "", "World +N: nearby captures. Click a link to preview in Selection."])
        return "\n".join(lines)
