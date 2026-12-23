"""Hot62 固定类别与导航目标。推理进程和任务入口共用一张类别表。"""

import json
from pathlib import Path
from typing import Optional, Tuple

from robot_nav.interfaces.types import SearchMode, TargetSearchGoal


_CATALOG = json.loads(Path(__file__).with_name("targets.json").read_text(encoding="utf-8"))
_OBJECTS = _CATALOG["objects"]
_SCENES = _CATALOG["scenes"]
# 数组下标从 0 开始，类别表的 H01–H62 从 1 开始。按编号读取，不依赖 JSON 键顺序。
OBJECT_NAMES: Tuple[str, ...] = tuple(_OBJECTS[f"H{i:02d}"]["name"] for i in range(1, len(_OBJECTS) + 1))
SCENE_NAMES = {code: entry["zh"].split("/")[0] for code, entry in _SCENES.items()}


def resolve_goal(target: str, mode: SearchMode, object_class: Optional[str]) -> TargetSearchGoal:
    """物体搜索只接纳指定类别。场景用允许的场景编号判断成功，关联物体只引导探索。"""
    if mode is SearchMode.OBJECT:
        query = object_class or target
        code = _lookup(_OBJECTS, query)
        if code is None:
            raise RuntimeError(f"Hot62 不支持物体“{query}”，请使用 targets.json 中的物体名称或 H01–H62 编号。")
        return TargetSearchGoal(target, mode, object_classes=(_OBJECTS[code]["name"],))

    code = _lookup(_SCENES, target)
    if code is not None:
        scene_ids = (code,)
    else:
        # 泛指卫生间时接受家用和公共两类，明确指定其中一类时只接受该类。
        group = _lookup(_CATALOG["scene_groups"], target)
        if group is None:
            raise RuntimeError(f"不支持场景“{target}”，请使用 targets.json 中的场景名称或 R01–R14 编号。")
        scene_ids = tuple(_CATALOG["scene_groups"][group]["scenes"])

    classes = tuple(dict.fromkeys(
        _OBJECTS[item]["name"] for scene in scene_ids for item in _SCENES[scene]["objects"]
    ))
    if not classes:
        raise RuntimeError(f"场景“{target}”的关联物体清单为空。")
    return TargetSearchGoal(target, mode, object_classes=classes, scene_ids=scene_ids)


def _lookup(entries, query: str) -> Optional[str]:
    """完整匹配编号、中英文名称或别名。英文名称可用空格代替下划线。"""
    key = _normalize(query)
    for code, entry in entries.items():
        names = (code, entry["name"], entry["zh"], *entry["zh"].split("/"), *entry.get("aliases", ()))
        if any(key == _normalize(name) for name in names):
            return code
    return None


def _normalize(name: str) -> str:
    return " ".join(name.replace("_", " ").split()).casefold()
