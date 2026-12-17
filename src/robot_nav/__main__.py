"""机器人导航命令行入口。"""

from __future__ import annotations

from typing import Optional, Sequence

from robot_nav.pipeline.cli import parse_arguments


def main(argv: Optional[Sequence[str]] = None) -> int:
    """解析运行环境并启动所选入口。"""
    args = parse_arguments(argv)
    # --help 只需命令行定义，无需导入平台和 RGB-D 依赖。
    from robot_nav.pipeline.launch import run_entries

    return run_entries(args)


if __name__ == "__main__":
    raise SystemExit(main())
