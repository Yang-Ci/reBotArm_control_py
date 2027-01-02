# B601 案例 / Examples

[快速上手](../README_zh.md) · [Quick start](../README.md) · [机型选择](../config/rebotarm.yaml) · [硬件说明](../docs/b601_hardware_zh.md) · [Hardware guide](../docs/b601_hardware.md)

所有案例都在本目录，按两位数编号。01、11、12 请选与机械臂对应的 RS 或 DM 脚本。13–18 通过 [rebotarm.yaml](../config/rebotarm.yaml) 选择机型。请在仓库根目录运行命令，首次使用建议从[仿真](#simulation)开始。

Choose the RS or DM script for 01, 11 and 12. Examples 13–18 read the model from [rebotarm.yaml](../config/rebotarm.yaml). Run commands from the repository root. Start with [simulation](#simulation).

**案例 02 会写入关节零点，07–12 无参数启动时可能使能电机。13 默认分阶段确认后采集，14、15、17、18 默认使能真机并自动运动。** 11、12 的 `--preflight` 会访问硬件。离线预演请用表中列出的选项。

**Example 02 writes motor zero points. Examples 07–12 can enable motors on startup. Example 13 asks for confirmation before each acquisition stage. Examples 14, 15, 17 and 18 enable motors and move the arm by default.** In 11 and 12, `--preflight` accesses hardware. Use the offline options listed below.

## 基础控制与运动 / Control and motion

| 编号 | 功能 / Purpose | 入口 / File | 运行方式 / Mode |
|---|---|---|---|
| 01 | 单电机 / Single motor | [01_rs_motor.py](01_rs_motor.py) · [01_dm_motor.py](01_dm_motor.py) | 真机 / Hardware |
| 02 | 校准零点并读角度 / Set zero and read angles | [02_zero_and_read.py](02_zero_and_read.py) | 写入零点 / Writes zero |
| 03 | 关节 MIT / Joint MIT | [03_mit_control.py](03_mit_control.py) | 真机 / Hardware |
| 04 | 位置与速度 / Position and velocity | [04_pos_vel_control.py](04_pos_vel_control.py) | 真机 / Hardware |
| 05 | 正运动学 / FK | [05_fk.py](05_fk.py) | 离线 / Offline |
| 06 | 逆运动学 / IK | [06_ik.py](06_ik.py) | 离线 / Offline |
| 07 | 点到点 IK / Point-to-point IK | [07_ik_control.py](07_ik_control.py) | 真机 / Hardware · `--check-only` |
| 08 | 平滑轨迹 / Smooth IK trajectory | [08_ik_trajectory.py](08_ik_trajectory.py) | 真机 / Hardware · `--check-only` |

在案例 08 中离线规划轨迹。Plan a trajectory offline with example 08.

```bash
uv run --frozen --python 3.11 python example/08_ik_trajectory.py --check-only 0.3 0 0.4
```

## 重力补偿与手动引导 / Gravity and hand guiding

| 编号 | 功能 / Purpose | 入口 / File | 离线检查选项 / Offline option |
|---|---|---|---|
| 09 | 重力补偿 / Gravity compensation | [09_gravity_compensation.py](09_gravity_compensation.py) | `--check-only` |
| 10 | 末端速度锁止 / Velocity lock | [10_gravity_compensation_lock.py](10_gravity_compensation_lock.py) | `--check-only` |
| 11 | 手动拖动和阻尼 / Hand-guided damping | [11_rs_hand_guided_damping.py](11_rs_hand_guided_damping.py) · [11_dm_hand_guided_damping.py](11_dm_hand_guided_damping.py) | `--dry-run` |
| 12 | 笛卡尔阻抗 / Cartesian impedance | [12_rs_cartesian_impedance.py](12_rs_cartesian_impedance.py) · [12_dm_cartesian_impedance.py](12_dm_cartesian_impedance.py) | `--dry-run` |

## 参数辨识与标定 / Identification and calibration

**本机新标定走 13 → 14 → 15 → 17 或 18，跳过 16。** 已在 PolicyIK 为同一台机械臂做过标定和调参，且保留了原始辨识 URDF 时，可走 16 → 17 或 18。只想画图时，可以直接用 17 或 18。

For a new calibration, run 13 → 14 → 15, then 17 or 18. Skip 16. To reuse PolicyIK results from the same arm, import them with 16 using the original identified URDF. Drawing also works without calibration.

| 编号 | 功能 / Purpose | 入口 / File | 离线使用 / Offline use |
|---|---|---|---|
| 13 | 静态和动态辨识 / Static and dynamic identification | [13_gravity_identification.py](13_gravity_identification.py) | `--check-only` |
| 14 | 齿槽力矩标定 / Cogging calibration | [14_ripple_calibrate.py](14_ripple_calibrate.py) | `--check-only` |
| 15 | MIT 调参 / MIT tuning | [15_mit_autotune.py](15_mit_autotune.py) | `--check-only` |
| 16 | 可选，导入 PolicyIK 文件 / Optional file import | [16_import_policyik_calibration.py](16_import_policyik_calibration.py) | `--check-only` 只核对 / Validate without saving |

13 无参数运行时按 `START`、`DYNAMIC` 分阶段确认。两阶段检查和采集需要[配套的 Hopcan 仓库](../docs/b601_hardware_zh.md#动态阶段准备)。只检查随包静态计划可用 `--static --check-only`。原来的 [RS](13_rs_gravity_identification.py) 和 [DM](13_dm_gravity_identification.py) 入口仍固定对应机型。

14、15 标定时自动使用 MIT（RS 250 Hz，DM 200 Hz）。14 读取本机辨识 URDF，15 优先读取 14 的齿槽 URDF。缺少齿槽文件时，15 可用 13 的模型做双速摩擦校验和增益调参。下方命令仅做离线检查。

Example 13 prompts for `START` and `DYNAMIC`. Both stages require a [compatible Hopcan checkout](../docs/b601_hardware.md#dm-identification). Use `--static --check-only` to preview just the bundled plan. The older RS and DM entry points still select a fixed model.

Examples 14 and 15 select MIT for calibration (RS 250 Hz, DM 200 Hz). Example 15 prefers the cogging model from 14 and can also use the fit from 13. The commands below are offline checks.

```bash
uv run --frozen --python 3.11 --extra identification python example/13_gravity_identification.py --check-only
uv run --frozen --python 3.11 python example/14_ripple_calibrate.py --check-only
uv run --frozen --python 3.11 python example/15_mit_autotune.py --check-only
```

真机运行时，去掉对应命令的 `--check-only`，一次只运行一个案例。预演不会生成标定文件。自定义路径或 [Hopcan 导出的辨识 URDF](../docs/b601_motion_zh.md#4-使用自己的辨识文件) 可用 `--identified-urdf` 指定。随包的 DM 固定夹爪参考模型无法用于标定。

For live calibration, remove `--check-only` from one command at a time. Previews write no calibration files. Use `--identified-urdf` to select a custom fit or a compatible Hopcan export. The bundled DM fixed-gripper reference cannot be used for calibration.

[16 迁移参数](../docs/b601_calibration_zh.md#已经跑过其他本地-policyik-标定) 只读写文件。默认读取同级 `Rebot-PolicyIK/config/rebotarm_{rs,dm}.yaml` 和本机原始辨识 URDF，核对后另存为 `*.policyik.urdf` 和 `*.policyik.mit.yaml`。加 `--check-only` 只核对，不写文件。

Example 16 never connects to hardware. It checks the selected PolicyIK configuration against the original fit and saves a separate pair by default. Pass `--check-only` to validate without writing.

[DM 辨识与续采](../docs/b601_hardware_zh.md#dm-参数辨识) · [DM identification](../docs/b601_hardware.md#dm-identification) · [标定与调参 / Calibration guide](../docs/b601_calibration_zh.md) · [DM 采样计划 / DM sampling plan](../third_party/hopcan_static/README.md#dm-plan)

## 画圆与画矩形 / Circles and rectangles

**17、18 默认连接真机并自动运动，无需先标定。** 有匹配的本机模型和调参文件时自动使用 MIT，否则沿用硬件配置（RS 默认 MIT，DM 默认 POS_VEL）。`--check-only` 只检查路径，`--sim` 运行 MuJoCo 仿真。

**Examples 17 and 18 move hardware by default.** A matching local model and profile select MIT. Otherwise the configured mode applies (RS MIT, DM POS_VEL). Use `--check-only` for path checks or `--sim` for MuJoCo.

| 编号 | 功能 / Purpose | 入口 / File | 离线使用 / Offline use |
|---|---|---|---|
| 17 | 画圆与定尖 / Circle and fixed TCP | [17_tcp_point_orbit.py](17_tcp_point_orbit.py) | `--check-only` · `--sim` |
| 18 | 直线矩形 / Cartesian rectangle | [18_cartesian_square_lin.py](18_cartesian_square_lin.py) | `--check-only` · `--sim` |

```bash
uv run --frozen --python 3.11 python example/17_tcp_point_orbit.py --check-only
uv run --frozen --python 3.11 python example/18_cartesian_square_lin.py --check-only
```

[绘图步骤 / Drawing guide](../docs/b601_shapes_zh.md)

## Simulation

19–22 使用 MeshCat 在浏览器中显示运动，23 使用 MuJoCo 验证闭环运动。五个案例均可离线运行。

Examples 19–22 use MeshCat in the browser. Example 23 runs closed-loop motion in MuJoCo. All five run offline.

| 编号 | 功能 / Purpose | 入口 / File |
|---|---|---|
| 19 | 正运动学 / Forward kinematics | [19_sim_fk.py](19_sim_fk.py) |
| 20 | 逆运动学 / Inverse kinematics | [20_sim_ik.py](20_sim_ik.py) |
| 21 | 轨迹跟踪 / Trajectory tracking | [21_sim_trajectory.py](21_sim_trajectory.py) |
| 22 | 画爱心并写 LOVE / Heart and LOVE | [22_sim_heart_love.py](22_sim_heart_love.py) |
| 23 | RS 与 DM 闭环运动 / Closed-loop motion | [23_sim_b601_motion.py](23_sim_b601_motion.py) |

```bash
uv run --frozen --python 3.11 python example/22_sim_heart_love.py
uv run --frozen --python 3.11 --extra simulation python example/23_sim_b601_motion.py
```
