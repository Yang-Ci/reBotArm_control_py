#!/usr/bin/env python3
"""案例 13 · B601-DM 空夹爪静态、动态辨识和参数导出。

固定使用 DM。自动选择机型请运行 13_gravity_identification.py。
默认真机两阶段采集，--check-only 仅预演。--all --auto-real 跳过现场输入确认。
--fit 和 --fit-dynamic 仅离线拟合。
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from reBotArm_control_py._examples.b601_identification import main as identify


def main(argv=None):
    return identify("dm", __file__, argv)


if __name__ == "__main__":
    raise SystemExit(main())
