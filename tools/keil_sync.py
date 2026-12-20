#!/usr/bin/env python3
"""从对应板的 CubeMX 编译清单同步 Keil 工程。"""

from pathlib import Path
from runpy import run_path


if __name__ == "__main__":
    board_dir = Path(__file__).resolve().parents[1]
    sync = run_path(str(board_dir.parent / "f407_gimbal" / "tools" / "keil_sync_common.py"))
    raise SystemExit(sync["main"](str(board_dir)))
