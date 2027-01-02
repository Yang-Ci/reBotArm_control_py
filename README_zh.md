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

用同一套 Python 接口控制 B601-RS 和 B601-DM。支持六轴运动、夹爪、正逆运动学、平滑轨迹、重力补偿和外部辨识参数。

[全部案例](example/README.md) · [运动控制](docs/b601_motion_zh.md) · [硬件与辨识](docs/b601_hardware_zh.md) · [标定与调参](docs/b601_calibration_zh.md) · [模型说明](urdf/README.md)

## 1. 选择机型

在 [config/rebotarm.yaml](config/rebotarm.yaml) 中设置 `hardware_yaml`。标准 URDF 和网格已随仓库提供。

| 机型 | 配置文件 | 通信方式 | 默认运动模式 |
|---|---|---|---|
| B601-RS | [rebotarm_rs.yaml](config/rebotarm_rs.yaml) | RobStride CAN | MIT |
| B601-DM | [rebotarm_dm.yaml](config/rebotarm_dm.yaml) | 达妙串口桥接 | POS_VEL |

## 2. 先跑一次离线仿真

在仓库根目录使用 uv 和 Python 3.11。下面的示例只使用 MuJoCo，依次演示 IK、直线运动、途中换目标和连续路点。

```bash
uv run --frozen --python 3.11 --extra simulation python example/23_sim_b601_motion.py
```

在命令末尾加 `--arm rs` 或 `--arm dm` 可临时选择机型。想看图形界面，可以运行 [MeshCat 示例](example/README.md#simulation)。

## 3. 选择要完成的动作

| 目标 | 入口 |
|---|---|
| 计算正解或逆解 | [案例 05](example/05_fk.py) · [案例 06](example/06_ik.py) |
| 用平滑轨迹到达目标位姿 | [案例 08](example/08_ik_trajectory.py) · [接口与单位](docs/b601_motion_zh.md) |
| 重力补偿、手动拖动与阻抗 | [案例 09–12 的硬件说明](docs/b601_hardware_zh.md) |
| 识别或导入动力学参数 | [案例 13 自动选择 RS 或 DM](example/13_gravity_identification.py) · [案例 16 迁移 PolicyIK 参数](docs/b601_calibration_zh.md#已经跑过其他本地-policyik-标定) · [外部辨识](docs/b601_motion_zh.md#4-使用自己的辨识文件) |
| 画圆、定尖和画矩形 | [案例 17、18](docs/b601_shapes_zh.md) |

**真机操作前请先阅读[硬件说明](docs/b601_hardware_zh.md)。** 案例 02 会写入零点。案例 11、12 的 `--preflight` 会访问硬件。案例 13 默认分阶段确认后采集，14、15、17、18 默认使能真机并自动运动，退出时可能自动回零。离线检查加 `--check-only`。16 只导入文件，不连接设备。

[RS 官方教程](https://wiki.seeedstudio.com/cn/rebot_arm_b601_rs_pinocchio_meshcat/) · [DM 官方教程](https://wiki.seeedstudio.com/cn/rebot_arm_b601_dm_pinocchio_meshcat/)
