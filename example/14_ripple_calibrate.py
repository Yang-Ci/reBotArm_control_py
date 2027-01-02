#!/usr/bin/env python3
"""案例 14 · 双向齿槽力矩标定。默认使能真机并自动运动，离线检查加 --check-only。"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from reBotArm_control_py._examples.b601_calibration import main as run


def main(argv=None):
    return run(argv, calibrating=True)


if __name__ == "__main__":
    raise SystemExit(main())
