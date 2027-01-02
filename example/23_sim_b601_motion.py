#!/usr/bin/env python3
"""案例 23 · B601-RS / DM 的离线闭环示例。只使用内存传输和 MuJoCo。

从仓库根目录执行
    python example/23_sim_b601_motion.py  # 使用 config/rebotarm.yaml 选定的机型
    python example/23_sim_b601_motion.py --arm rs
    python example/23_sim_b601_motion.py --arm dm
    python example/23_sim_b601_motion.py --arm dm --mode mit --identified-urdf /path/to/dm.urdf

真实硬件有自己的时钟。离线示例用 sim.step() 手动推进仿真，每次推进一个控制周期。
"""
import argparse
import sys
from pathlib import Path

import numpy as np
import pinocchio as pin

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from reBotArm_control_py._resources import hardware_config_path
from reBotArm_control_py.actuator import load_cfg
from reBotArm_control_py.controllers import RebotArmEndPose
from reBotArm_control_py.kinematics import pad_q_for_model
from reBotArm_control_py.simulation.plant import SimulatedArm
from reBotArm_control_py.trajectory import MotionLimits


def demonstrate(arm, mode=None, identified_urdf=None, identified_npz=None, *, hw_yaml=None):
    # 六个关节的单位均为 rad。为两个机型选择分别验证过的演示位姿。
    sign = 1. if arm == "rs" else -1.
    start = sign * np.array([.15, .77, 1.24, -.25, .25, -.22])
    near = start + sign * np.array([.12, .08, -.1, .07, -.1, .13])
    far = start + sign * np.array([.60, .30, -.35, .40, .32, -.28])
    other = start + sign * np.array([-.30, .10, .15, -.15, .14, .25])
    sim = SimulatedArm(arm, start, hw_yaml=hw_yaml)
    ctrl = RebotArmEndPose(
        sim, arm_control_mode=mode, identified_urdf=identified_urdf, identified_npz=identified_npz,
        limits=MotionLimits(velocity=1., acceleration=2.5, jerk=20.),
    )
    frame = sim.model.getFrameId(sim.end_effector_frame)
    data = sim.model.createData()

    def pose(q):
        pin.framesForwardKinematics(sim.model, data, pad_q_for_model(sim.model, q, 6))
        tcp = data.oMf[frame]
        return np.r_[tcp.translation, pin.rpy.matrixToRpy(tcp.rotation)]  # m、rad

    def require(ok):
        if not ok:
            raise RuntimeError(ctrl.last_error or "控制器中止")

    def advance(seconds):
        for _ in range(round(seconds * sim.rate)):
            sim.step()
            require(sim.control_loop_active)

    def finish(name, accepted):
        require(accepted)
        for _ in range(round(15. * sim.rate)):
            if not ctrl.is_moving():
                break
            sim.step()
        require(ctrl.wait_until_idle(0))
        measured = pose(sim.data.qpos)
        print(f"{name:<14} t={sim.data.time:6.3f} s   TCP / m  {measured[:3].round(5)}")

    ctrl.start()
    try:
        print(f"MuJoCo  B601-{arm.upper()}  {(mode or sim.arm_control_mode).upper()}  {sim.rate:g} Hz")
        advance(.2)
        finish("原有 IK 接口", ctrl.move_to_ik(*pose(near)))
        finish("原有位姿轨迹", ctrl.move_to_traj(*pose(start), duration=1.5))
        finish("平滑位姿", ctrl.move_to_pose(*pose(near)))
        finish("改变姿态的直线", ctrl.move_linear_pose(*pose(start), duration=1.6))
        xyz = pose(start)[:3] + [.025, -.03, .035]
        finish("保持姿态的直线", ctrl.move_linear_pose(*xyz, duration=1.5))
        require(ctrl.move_to_pose(*pose(far)))
        advance(.45)  # 上一段仍在运动，切换目标
        finish("连续切换目标", ctrl.move_to_pose(*pose(other)))
        finish("连续关节路点", ctrl.follow_joint_trajectory([start, near, start]))
        advance(1.)
        print(f"离线保持完成，共 {sim.writes} 个控制包。")
    finally:
        ctrl.end(home=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm", choices=("rs", "dm"), help="本次覆盖 config/rebotarm.yaml 选定的机型")
    parser.add_argument("--mode", choices=("mit", "posvel"), help="默认使用对应机型的 YAML 配置")
    parser.add_argument("--identified-urdf", type=Path, help="外部固定夹爪辨识 URDF，仅 MIT")
    parser.add_argument("--identified-npz", type=Path, help="静态或与 URDF 配套的两阶段 NPZ，仅 MIT")
    args = parser.parse_args(argv)
    config = hardware_config_path(f"rebotarm_{args.arm}.yaml" if args.arm else None)
    cfg = load_cfg(config)
    arm = {"gripper_end": "rs", "end_link": "dm"}.get(cfg["end_effector_frame"])
    if arm is None or (args.arm and args.arm != arm):
        parser.error("请使用匹配机型的 control_py B601 配置")
    mode = args.mode or cfg["arm_control_mode"]
    if (args.identified_urdf or args.identified_npz) and mode != "mit":
        parser.error("使用外部辨识前馈需要明确指定 --mode mit")
    demonstrate(arm, mode, args.identified_urdf, args.identified_npz, hw_yaml=config)


if __name__ == "__main__":
    main()
