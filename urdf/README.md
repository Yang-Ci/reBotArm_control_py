# B601 模型与坐标约定

两款标准模型来自 [Seeed-Projects/reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm/tree/main/reBot_Arm_description)。仓库只存放官方命名的 `reBot_Arm_RS.urdf` 和 `reBot_Arm_DM.urdf`。SDK 加载器兼容原来的 `ReBot_Arm_*.urdf` 文件名以及 `Rebot_Arm_description` 和 `reBot_Arm_description` 两种目录拼写。[文件清单](source.json)记录来源提交和逐文件 SHA-256。[官方硬件许可证](SOURCE_LICENSE.txt)为 CERN-OHL-W-2.0。原有标定文件的出处和许可单独保留。

在 [config/rebotarm.yaml](../config/rebotarm.yaml) 中选择 `hardware_yaml: "rebotarm_rs.yaml"` 或 `hardware_yaml: "rebotarm_dm.yaml"`。停止控制程序后再切换机型或更新模型，重新启动后生效。日常使用直接读取本地文件。

| 约定 | [RS](RS/urdf/reBot_Arm_RS.urdf) | [DM](DM/urdf/reBot_Arm_DM.urdf) |
| --- | --- | --- |
| 运动控制 | RobStride 六轴，默认 MIT | Damiao 六轴，默认 POS_VEL |
| J2、J3 命令范围 | [0, 3.14] rad | [−3.14, 0] rad |
| 官方 TCP | `gripper_end` | `end_link` |
| 总质量，含底座 | 6.5503 kg | 4.9291 kg |
| 单指质量、行程 | 55.9 g，50 mm | 55.9 g，50 mm |
| 单指 URDF 速度、力上限 | 0.024 m/s，32 N | 0.024 m/s，32 N |
| Pinocchio 中两滑动轴 | `gripper_joint1`、`gripper_joint2`，同号 | `finger_left`、`finger_right`，反号 |
| 可视、碰撞、去重后的网格数 | 42、40、42 | 45、10、55 |

两款 URDF 均包含六个机械臂旋转轴 `joint1` 至 `joint6`、两个夹指滑动轴和一个无质量的显示齿轮 `pinion_joint`。在支持 URDF 联动的查看器里，左指移动 `s` 米时，齿轮绕局部 −X 轴旋转 `118.110641345 × s` 弧度。齿轮惯量已计入掌部。

SDK 调用 `load_robot_model` 将齿轮锁在零位，保留两根滑动轴，得到 `nq = nv = 8`。六轴控制器和固定工具辨识仍只使用前六轴。夹爪电机角度不能直接填到以米为单位的夹指滑动轴。请使用 `pad_q_for_model` 和 `get_end_effector_frame_id` 处理关节输入与末端坐标系。

普通运动使用闭合空夹爪计算六轴动力学。碰撞检查包括两个夹指的全行程包络。Hopcan 的六轴固定工具辨识版将末端和夹爪惯量并入 link6，末端固定帧名均为 `end_link`。导入时按安装变换核对实际 TCP，规划和碰撞始终使用上面的官方几何。

`RS/identified` 与 `DM/identified` 中的历史标定、旧网格和 CSV 保留给原来的工具。当前运动模型只引用 [清单](source.json) 列出的资源。新版 RS 的 J1 轴心已校正。仅对可识别的完整旧模型启用旧标定兼容处理。历史重力回归仍用对应坐标系，`rebot_rs_step.urdf` 是供原关节动力学配置读取的坐标修正版。禁止把旧标定改名当作新 Hopcan 输出。

## 更新和核验

在 SDK 仓库根目录、已安装 Git 和项目 `simulation` 依赖的环境中执行以下命令。工具从官方 `main` 取同一提交中的两个标准 URDF、所引用的网格和许可证，在临时目录检查关节、限位、可视化、碰撞以及 Pinocchio 与 MuJoCo 的计算结果。两款都通过后才替换文件并更新清单。保留本地标定和历史网格。若轴向、惯量或 TCP 有变化，使用旧标定前应重新核对。

```bash
python tools/sync_b601_models.py --latest
```

仅核对本地文件可运行 `python tools/sync_b601_models.py --check`，无需联网。若本地已有包含清单所记提交的官方 Git 仓库，还可直接与该提交核对，无需切换分支。

```bash
python tools/sync_b601_models.py ../reBot-DevArm --check
```

可加 `--policy ../Rebot-PolicyIK` 对照相同版本的 PolicyIK 模型。指定本地官方仓库并省略 `--check` 会按清单中的提交恢复模型。
