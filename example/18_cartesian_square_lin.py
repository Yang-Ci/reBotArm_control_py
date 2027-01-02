#!/usr/bin/env python3
"""案例 18 · B601 正面与水平面直线画矩形，对应 PolicyIK 15。

默认按 rebotarm.yaml 连接真机、使能并自动运动。--check-only 仅检查，--sim 使用 MuJoCo。
有匹配的本机调参时自动使用 MIT，否则沿用硬件配置。
    python example/18_cartesian_square_lin.py --check-only
    python example/18_cartesian_square_lin.py --arm rs --policyik-full --check-only
    python example/18_cartesian_square_lin.py --arm rs --policyik-full --no-local-pair --check-only
    python example/18_cartesian_square_lin.py --arm dm --sim
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from reBotArm_control_py._examples.b601_drawing import main as run


def main(argv=None):
    return run("rectangle", argv)


if __name__ == "__main__":
    raise SystemExit(main())
