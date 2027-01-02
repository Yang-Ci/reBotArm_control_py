#!/usr/bin/env python3
"""案例 13 · 用 config/rebotarm.yaml 选择 B601-RS 或 B601-DM。

默认执行真机静态与动态辨识，现场分别确认 START 和 DYNAMIC。
--check-only 只预演，不连接设备。--static --check-only 只检查随包的静态计划。
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from reBotArm_control_py._examples.b601_identification import main as identify


def main(argv=None):
    return identify(None, __file__, argv)


if __name__ == "__main__":
    raise SystemExit(main())
