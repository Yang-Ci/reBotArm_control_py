# Hopcan static identification

The shared scripts, RS and DM hardware configurations and fixed-gripper models come from [hopcan/Parameter-Identification, static stage](https://github.com/hopcan/Parameter-Identification/tree/b7fda9b10dbfb496b41e1b132d32cc1034b23375/Static-Parameter-Identification) at `b7fda9b10dbfb496b41e1b132d32cc1034b23375`. See the [Hopcan MIT license](LICENSE) and Seeed's [RS](https://github.com/Seeed-Projects/reBot-DevArm/tree/a5dc7d8b2c822d90ede0bb0dd4796822a998216d/Rebot_Arm_description/RS) and [DM](https://github.com/Seeed-Projects/reBot-DevArm/tree/a5dc7d8b2c822d90ede0bb0dd4796822a998216d/Rebot_Arm_description/DM) model sources.

The [RS and DM plans](https://github.com/hopcan/Parameter-Identification/pull/2) are copied from [09b459c](https://github.com/Yang-Ci/Parameter-Identification/commit/09b459c6d04ff07aa17a2f429ac450f03486683c). They keep the sampling order and ±0.10 rad approaches clipped 0.06 rad inside the joint limits.

| Model | Zero-based order | Source index | Change to the sampling target |
| --- | --- | --- | --- |
| RS | 32 | 44 | J3 +0.06 rad |
| RS | 81 | 38 | J3 +0.06 rad |
| DM | 93 | 69 | J5 +0.16 rad |

## RS plan

Start a new session after changing plans. [RS example 13](../../example/13_rs_gravity_identification.py) checks the plan digest before resuming.

Example 13 runs the original collection and fitting entry points as separate processes. It snapshots the [100-pose plan](results/hardware_rs/rs_hw_static_plan.csv) into each session and inherits Hopcan’s default count and speed settings. The SDK supplies the RS configuration, Python helpers and fixed-gripper URDF. This subset omits meshes and measured datasets. Use the example wrapper for session checks and output handling. Running the upstream collector directly can immediately enable the motors and move the arm.

The SDK keeps this directory separate from the external dynamic checkout. The upstream fitter copies output into a sibling `Dynamic-Parameter-Identification` directory if present. Example 13 passes the fitted NPZ from its own session explicitly, so the user's data stays local and the external checkout stays clean.

## DM plan

[DM example 13](../../example/13_dm_gravity_identification.py) uses the [101-pose plan](results/hardware_dm/dm_hw_static_plan.csv), [DM configuration](config/rebotDM.yaml) and [fixed-gripper model](reBot-B601_DM_fixend/urdf/reBot-DevArm_fixend.urdf). The bundled DM YAML differs from the pinned source only in trailing whitespace. The collector and fitter use the shared upstream scripts.

The SDK selects the same 100 poses as the upstream default, including the adjusted pose at `order=93`. It saves the selected rows in each batch and previews the forward and reverse approaches and transfers. The 101-row plan also works in the external Hopcan checkout.

```bash
uv run --frozen --python 3.11 python example/13_dm_gravity_identification.py --dry-run
```

See [DM identification](../../docs/b601_hardware.md#dm-identification) for the full workflow. To preview all 101 candidates with the external Hopcan dependencies installed, run this from the control_py repository root.

```bash
python ~/hopcan-b601/Static-Parameter-Identification/src/play_hw_static_plan.py \
  --model dm --check-only --margin 0.06 \
  --file third_party/hopcan_static/results/hardware_dm/dm_hw_static_plan.csv
```

For external DM collection, select this CSV with Hopcan’s `--plan` option. The collector samples 100 poses by default. Check the transfer from order 92 to the positive approach at order 93 on the actual assembly. Independent DM joint commands can follow a different path from the synchronized preview.
