#!/usr/bin/env python3
"""案例 17 · B601 TCP 连续画圆和定尖绕点，对应 PolicyIK 12。

默认按 rebotarm.yaml 连接真机、使能并自动运动。--check-only 仅检查，--sim 使用 MuJoCo。
有匹配的本机调参时自动使用 MIT，否则沿用硬件配置。
    python example/17_tcp_point_orbit.py --check-only
    python example/17_tcp_point_orbit.py --arm rs --policyik-full --check-only
    python example/17_tcp_point_orbit.py --arm rs --policyik-full --no-local-pair --check-only
    python example/17_tcp_point_orbit.py --arm dm --sim
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from reBotArm_control_py._examples.b601_drawing import main as run


def main(argv=None):
    return run("orbit", argv)


if __name__ == "__main__":
    raise SystemExit(main())
