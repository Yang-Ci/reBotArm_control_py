#!/usr/bin/env python3
"""案例 13 · B601-RS 空夹爪静态、动态辨识和参数导出。

无参数仅预览。--all --dry-run 检查静态和动态计划，不连接设备。
--static、--dynamic 或 --all 会使能并执行采集。--auto-real 会跳过现场输入确认。
--fit 和 --fit-dynamic 仅离线拟合。
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from reBotArm_control_py._examples.b601_identification import main as identify


def main(argv=None):
    return identify("rs", __file__, argv)


if __name__ == "__main__":
    raise SystemExit(main())
