# Hopcan static identification

The RS scripts, hardware configuration and fixed-gripper model come from [hopcan/Parameter-Identification, static stage](https://github.com/hopcan/Parameter-Identification/tree/b7fda9b10dbfb496b41e1b132d32cc1034b23375/Static-Parameter-Identification) at `b7fda9b10dbfb496b41e1b132d32cc1034b23375`. See the [Hopcan MIT license](LICENSE) and the [Seeed model source](https://github.com/Seeed-Projects/reBot-DevArm/tree/a5dc7d8b2c822d90ede0bb0dd4796822a998216d/Rebot_Arm_description/RS).

The [RS and DM plans](https://github.com/hopcan/Parameter-Identification/pull/2) are copied from [09b459c](https://github.com/Yang-Ci/Parameter-Identification/commit/09b459c6d04ff07aa17a2f429ac450f03486683c). They keep the sampling order and ±0.10 rad approaches clipped 0.06 rad inside the joint limits.

| Model | Zero-based order | Source index | Change to the sampling target |
| --- | --- | --- | --- |
| RS | 32 | 44 | J3 +0.06 rad |
| RS | 81 | 38 | J3 +0.06 rad |
| DM | 93 | 69 | J5 +0.16 rad |

## RS plan

Start a new session after changing plans. Example 13 checks the plan digest before resuming.

Example 13 runs the original collection and fitting entry points as separate processes. It snapshots the [100-pose plan](results/hardware_rs/rs_hw_static_plan.csv) into each session and inherits Hopcan’s default count and speed settings. The SDK supplies the RS configuration, Python helpers and fixed-gripper URDF. This subset omits meshes, DM runtime files and measured datasets. Use the example wrapper for session checks and output handling. Running the upstream collector directly can immediately enable the motors and move the arm.

The SDK keeps this directory separate from the external dynamic checkout. The upstream fitter copies output into a sibling `Dynamic-Parameter-Identification` directory if present. Example 13 passes the fitted NPZ from its own session explicitly, so the user's data stays local and the external checkout stays clean.

## DM plan

The [DM plan](results/hardware_dm/dm_hw_static_plan.csv) is for the full external Hopcan checkout. Example 13 only collects RS data. To preview all 101 DM targets offline, run this from the control_py repository root with the Hopcan dependencies installed.

```bash
python ~/hopcan-b601/Static-Parameter-Identification/src/play_hw_static_plan.py \
  --model dm --check-only --margin 0.06 \
  --file third_party/hopcan_static/results/hardware_dm/dm_hw_static_plan.csv
```

For external DM collection, select this CSV with Hopcan’s `--plan` option. The collector samples 100 poses by default. Check the transfer from order 92 to the positive approach at order 93 on the actual assembly. Independent DM joint commands can follow a different path from the synchronized preview.
