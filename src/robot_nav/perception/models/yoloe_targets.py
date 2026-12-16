"""常用目标的固定文本提示词与场景线索；不加载 PF 模型。"""

import json
from pathlib import Path


def text_prompts(class_texts):
    """只编码本轮目标；明确同义词使用固定名称，未收录的目标保留原文。"""
    catalog = json.loads(Path(__file__).with_name("yoloe_targets.json").read_text(encoding="utf-8"))
    vocabulary = {name.casefold(): name for name in catalog["vocabulary"]}
    aliases = {alias.casefold(): entry["text_prompt"]
               for entry in catalog["targets"] for alias in entry["aliases"]}
    prompts = []
    for target in class_texts:
        key = " ".join(target.split()).casefold()
        prompts.append(aliases.get(key, vocabulary.get(key, target)))
    # 清单若包含两个同义类别，不把同一个提示词绑定到不同的任务身份。
    duplicates = {name for name in prompts if prompts.count(name) > 1}
    return tuple(target if prompt in duplicates else prompt
                 for target, prompt in zip(class_texts, prompts))


def predefined_scene_objects(scene):
    """查找本地预设，缺少清单时在创建设备前终止场景搜索。"""
    catalog = json.loads(Path(__file__).with_name("yoloe_targets.json").read_text(encoding="utf-8"))
    key = " ".join(scene.split()).casefold()
    for entry in catalog["scenes"]:
        if key not in (alias.casefold() for alias in entry["aliases"]):
            continue
        objects = entry["objects"]
        if not isinstance(objects, list) or not objects or any(
                not isinstance(name, str) or not name.strip() for name in objects):
            raise RuntimeError(f"场景“{scene}”的预设线索物体必须是非空名称列表")
        return tuple(name.strip() for name in objects)
    supported = "、".join(entry["aliases"][0] for entry in catalog["scenes"])
    raise RuntimeError(
        f"场景“{scene}”没有预设线索物体。当前支持{supported}。"
        "如需添加场景，请在 src/robot_nav/perception/models/yoloe_targets.json 中补充 scenes 清单。"
    )
