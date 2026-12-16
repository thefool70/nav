"""robot-nav 启动入口：读取参数并分派仿真或真机导航。

本模块只做三件事：读取参数、按需读取凭据、把控制权交给 :mod:`~robot_nav.pipeline.launch`。
参数定义在 ``pipeline/cli.py``，装配在 ``pipeline/launch.py``，循环在 ``pipeline/navigation_loop.py``。
"""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Optional, Sequence

from robot_nav.interfaces.types import SearchMode
from robot_nav.perception.models.vlm_client import is_local_qwen
from robot_nav.pipeline.cli import parse_arguments
from robot_nav.pipeline.launch import run_entries


def main(argv: Optional[Sequence[str]] = None) -> int:
    """解析运行环境并启动所选入口。"""
    parser, args = parse_arguments(argv)

    # 本机 Ollama 无需凭据，也不读取或转发终端中遗留的云端密钥。
    api_key = ""
    if (not args.preflight_only and args.search_mode == SearchMode.SCENE.value
            and not is_local_qwen(args.vlm_endpoint, args.vlm_model, args.vlm_api_format)):
        api_key = _resolve_vlm_api_key()
        if not api_key:
            parser.error(
                "场景确认缺少视觉模型凭据：设置 ROBOT_NAV_VLM_API_KEY，"
                "或先用 opencode auth login 登录 OpenCode Go"
            )
    return run_entries(args, api_key)


def _resolve_vlm_api_key() -> str:
    """优先读取项目环境变量，否则复用 OpenCode Go 本地凭据。"""
    environment_key = os.environ.get("ROBOT_NAV_VLM_API_KEY", "").strip()
    if environment_key:
        return environment_key

    xdg_data_home = os.environ.get("XDG_DATA_HOME", "").strip()
    data_home = (
        Path(xdg_data_home).expanduser()
        if xdg_data_home
        else Path.home() / ".local" / "share"
    )
    auth_path = data_home / "opencode" / "auth.json"
    try:
        auth_payload = json.loads(auth_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError):
        return ""

    if not isinstance(auth_payload, dict):
        return ""
    credential = auth_payload.get("opencode-go")
    if not isinstance(credential, dict) or credential.get("type") != "api":
        return ""
    api_key = credential.get("key")
    return api_key.strip() if isinstance(api_key, str) else ""


if __name__ == "__main__":
    raise SystemExit(main())
