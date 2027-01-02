# reBotArm Control

<p align="center">
  <strong>
    <a href="./README_zh.md">简体中文</a> &nbsp;|&nbsp;
    <a href="./README.md">English</a> &nbsp;|&nbsp;
    <a href="./README_JP.md">日本語</a>&nbsp;|&nbsp;
    <a href="./README_Fr.md">français</a>&nbsp;|&nbsp;
    <a href="./README_es.md">Español</a>
  </strong>
</p>

Python control for the B601-RS and B601-DM arms. The SDK supports six-axis motion, gripper control, forward and inverse kinematics, smooth trajectories, gravity compensation and identified dynamics.

[Examples](example/README.md) · [Hardware and identification](docs/b601_hardware.md) · [Motion guide in Chinese](docs/b601_motion_zh.md) · [Models](urdf/README.md)

## 1. Select the arm

Set `hardware_yaml` in [config/rebotarm.yaml](config/rebotarm.yaml). Both arms ship with their standard URDF and meshes.

| Arm | Configuration | Transport | Default motion mode |
|---|---|---|---|
| B601-RS | [rebotarm_rs.yaml](config/rebotarm_rs.yaml) | RobStride CAN | MIT |
| B601-DM | [rebotarm_dm.yaml](config/rebotarm_dm.yaml) | Damiao serial bridge | POS_VEL |

## 2. Run the offline example

Run the following command from the repository root with uv and Python 3.11. It uses MuJoCo to demonstrate IK, straight lines, target changes and joint waypoints without connecting to hardware.

```bash
uv run --frozen --python 3.11 --extra simulation python example/23_sim_b601_motion.py
```

Append `--arm rs` or `--arm dm` to override the selection for a single run. For a browser view, try the [MeshCat examples](example/README.md#simulation).

## 3. Choose an example

| Goal | Entry point |
|---|---|
| Solve forward or inverse kinematics | [Example 05](example/05_fk.py) · [Example 06](example/06_ik.py) |
| Move to a target with a smooth trajectory | [Example 08](example/08_ik_trajectory.py) |
| Try gravity compensation, hand guiding or impedance | [Examples 09–12](docs/b601_hardware.md) |
| Identify or load model parameters | [Example 13 for RS and DM](example/13_gravity_identification.py) · [Import PolicyIK results](example/16_import_policyik_calibration.py) · [External identification](docs/b601_motion_zh.md#4-使用自己的辨识文件) |
| Follow circles, pivots or rectangles | [Examples 17 and 18](docs/b601_shapes_zh.md) |

**Read the [hardware guide](docs/b601_hardware.md) before connecting an arm.** Example 02 writes motor zero points. The `--preflight` option in examples 11 and 12 accesses hardware. Example 13 asks for confirmation before each acquisition stage. Examples 14, 15, 17 and 18 enable motors and move the arm by default and may return home on exit. Use `--check-only` for offline checks. Example 16 only imports files.

[RS tutorial](https://wiki.seeedstudio.com/rebot_arm_b601_rs_pinocchio_meshcat/) · [DM tutorial](https://wiki.seeedstudio.com/rebot_arm_b601_dm_pinocchio_meshcat/)
