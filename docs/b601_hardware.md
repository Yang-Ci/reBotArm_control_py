# B601 hardware control and identification

[Quick start](../README.md) · [Examples](../example/README.md) · [Motion guide in Chinese](b601_motion_zh.md)

Run commands from the repository root. For offline use, start with the [MuJoCo example](../example/23_sim_b601_motion.py).

Examples 13–18 use [rebotarm.yaml](../config/rebotarm.yaml) to select RS or DM. [Example 13](../example/13_gravity_identification.py) defaults to two-stage hardware identification. Confirm `START` for static measurements and `DYNAMIC` for dynamic measurements. The full workflow requires a compatible [Hopcan checkout](#dm-identification). Use `--check-only` to preview both stages or `--static --check-only` for just the bundled plan. The legacy `--dry-run` option alone previews the static plan.

[14 cogging calibration](../example/14_ripple_calibrate.py) and [15 MIT tuning](../example/15_mit_autotune.py) select MIT (RS 250 Hz, DM 200 Hz). **Both enable motors and move the arm by default.** After 13 saves its two-stage fit, use `--check-only` for [offline planning](../example/README.md#参数辨识与标定--identification-and-calibration).

After 13 → 14 → 15, go directly to 17 or 18. [Example 16](../example/16_import_policyik_calibration.py) is optional. It imports existing PolicyIK results for the same arm and saves a separate model and MIT profile by default. It never opens a hardware connection. Use `--check-only` to validate without saving. See the [calibration guide](b601_calibration_zh.md).

RS examples 7, 8, 9, 10, 11 and 12 use the model and MIT profile selected in [the local configuration](b601_calibration_zh.md#案例-789101112-共用本机参数) at `calibration/rs/interactive.yaml`. **Running these examples without arguments enables the hardware.** Before hand guiding, support the unloaded arm and prepare a support at home.

In RS examples 9–12, stop the arm and clear the entire return path before pressing `q` or Ctrl+C. The controller follows a direct quintic return to 0° on all six axes. It skips the full path preflight and checks each proposed step against the collision model before sending it. A blocked step can pause the return partway through. To confirm home, every axis must report a position within ±1° after the first complete set of zero commands and no later than 0.5 s after that write. The controller disables immediately on confirmation.

[Example 17](../example/17_tcp_point_orbit.py) draws circles or pivots about a fixed TCP. [Example 18](../example/18_cartesian_square_lin.py) follows four straight edges. **Both enable the arm and move automatically by default.** Read the [setup guide](b601_shapes_zh.md) first. Use `--check-only` for offline planning, `--sim` for MuJoCo and `--policyik-full` for the complete paths.

An RS MIT pair pinned in `calibration/rs/interactive.yaml` takes priority. Otherwise, both models use MIT when the local files from 15 or 16 match. With no matching pair, the configured control mode applies. Pass `--no-local-pair` to skip discovery. A manual selection using `--identified-urdf` and `--mit-profile` must validate before connecting.

`RebotArmEndPose` retains `start()`, `move_to_ik()`, `move_to_traj()` and `end()`. Point-to-point IK now follows a synchronized, jerk-limited path checked against the floor and robot geometry. `move_to_pose()` accepts a free-orientation target with `position_only=True`. `move_linear_pose()` keeps the current orientation when RPY is omitted. Use `follow_joint_trajectory()` for explicit waypoints. A successful submission accepts a plan. Check `wait_until_idle(timeout)` for measured arrival and `last_error` for a rejection or fault. Positions are in metres, angles in radians and times in seconds.

The default modes are RS MIT and DM POS_VEL. DM requires explicit `--mode mit` for torque feedforward. Pass `--identified-urdf FILE` for a matching external Hopcan fixed-tool model and optionally `--identified-npz FILE` for its two-stage archive. The new controller defaults to official nominal inertias. For RS hand guiding without a local pair, examples 9–12 look for `calibration/rs/default.urdf` and fall back to the bundled 121-pose fit with hardware gains.

**Offline validation only.** Hardware examples below may open a bus, enable motors or return home. The new `simulation.preflight` uses caller-supplied angles and has no hardware transport. The existing examples' `--preflight` accesses hardware.

## B601-DM guidance and impedance

Examples 11 and 12 include a [reference fit](../urdf/DM/identified/) for a B601-DM with the stock empty gripper. No separate calibration download is needed. Verify the selected path and settings offline first.

```bash
.venv/bin/python example/11_dm_hand_guided_damping.py --dry-run
.venv/bin/python example/12_dm_cartesian_impedance.py --dry-run
.venv/bin/python example/12_dm_cartesian_impedance.py --hand-guided --dry-run
```

An explicit `--params FILE` takes priority over a local `calibration/dm/dm_real_identified_params.npz`, followed by the bundled fit. Keep the matching `ReBot_Arm_DM_fixed_gripper.urdf` beside the NPZ. An incomplete local pair or failed validation stops startup before connecting. Move both local files away to restore the bundled fit. For the original URDF, add `--dm-urdf` to example 11 or to example 12 with `--hand-guided`.

**Example 12 defaults to an isolated bench with a 5.0 N·m added torque limit. Never move the arm by hand in this mode.** Use `--hand-guided` for manual operation. Verify the arm's zero positions, gripper and load, provide independent support and clear the return path. Use `--preflight` for a read-only hardware check. During a live run, the motors are enabled even with impedance off.

## DM identification

[Example 13 for DM](../example/13_dm_gravity_identification.py) uses the original empty-gripper B601-DM. It reads the serial channel from [rebotarm_dm.yaml](../config/rebotarm_dm.yaml) independently of the global arm selection. Override the port and the default 921600 baud with `--channel` and `--baudrate`. The RS entry point still uses CAN.

Preview the bundled static plan or both stages offline. The second command needs a local [Hopcan checkout](https://github.com/hopcan/Parameter-Identification/tree/b7fda9b10dbfb496b41e1b132d32cc1034b23375). Pass the repository root or its dynamic directory with `--hopcan-dir`.

```bash
uv run --frozen --python 3.11 python example/13_gravity_identification.py --arm dm --static --check-only
uv run --frozen --python 3.11 --extra identification python example/13_gravity_identification.py --arm dm --check-only --hopcan-dir ~/hopcan-b601
```

The static collector takes 100 paired poses from [101 candidates](../third_party/hopcan_static/README.md#dm-plan). Training and validation use 3,454 and 1,326 commands respectively. The preview checks command limits, approach poses, interpolated transfers and self-collisions. Independent DM joint tracking may differ from the preview.

**Hardware modes access the serial port.** Use `--check-disabled` for read-only feedback checks. Review [the collection and recovery instructions](b601_hardware_zh.md#dm-参数辨识) before enabling motion. Use `--static` for static collection, `--dynamic` with local static parameters, or `--all` for both. Live acquisition uses Hopcan's motor driver. Confirm each stage at the terminal. Adding `--auto-real` to `--all` skips both confirmations. Keep the workspace clear and the emergency stop within reach.

**Dynamic acquisition writes to motor RAM.** Before enabling the motors for each training or validation run, Hopcan writes the POS_VEL speed and position gains from its dynamic `config/rebotDM.yaml` and checks the readback. Both `--dry-run` and `--check-disabled` skip these writes.

Sessions go to `logs/dm_gravity_identification/`. Preview a previous session with `--resume DIR --check-only`. Use only records from the same arm, zero and payload. `--fit CSV`, `--fit-dynamic TRAIN.npz VAL.npz --static-params STATIC.npz` and `--export-urdf FUSED.npz` process existing records without connecting hardware.

The static fit produces `calibration/dm/dm_static_robust_wls.npz`. Two-stage fits that pass the checks produce `ReBot_Arm_DM_identified.urdf`, `dm_real_identified_params.npz` and a matching fixed-gripper reference for examples 11 and 12. The NPZ preserves the independent gravity and bias fit. If excitation is insufficient, inspect the session report. The program leaves candidate results in the session and does not install them. Examples 17 and 18 also run without calibration.

For example, replaying the DM hardware records included with Hopcan `b7fda9b` gives full rank (48/48) but a normalized condition number of about 713. This exceeds that version's threshold of 500 and receives a `POOR` grade. Check `data_sufficiency` in your own session's `dm_real_report.json`.

## Current RS model

After takeover, RS examples 11 and 12 use streamed encoder feedback for startup, hand guiding and regular homing. The target rates are 250 Hz for six-axis MIT writes and 100 Hz for feedback, gravity and Cartesian torque updates. The terminal reports measured rates on exit. The `stream.phases` section of the adjacent `.home.json` file also records maximum intervals. The impedance CSV contains one row per processed guidance sample.

With a matched local URDF and MIT profile, RS example 11 adds cogging compensation when damping is ON. RS example 12 adds cogging compensation and assists motion back toward the spring reference using the fitted friction model. These terms ramp in over 100 ms and share the existing added torque limit with the original task. They are inactive during startup, OFF and homing. The [guidance log fields](b601_calibration_zh.md#手拖补偿和日志) separate these terms from gravity.

With that profile, example 12 increases damping during fast returns in the default `mass` mode. When the tool rises on a diagonal return, the controller uses the inertia model to estimate how much horizontal forces accelerate it upward. It gives vertical braking priority within the existing torque budget. With joint springs on, J3 receives extra friction compensation during slow returns. J3 and J4 each use their own angular error and the tool pose error to adjust spring assistance and damping. Sliding compensation fades to zero at rest while cogging compensation remains active. The `fixed` mode keeps constant damping. The `release` command only marks the log.

Use the panel or enter `on` and `off` while guiding. Example 12 sets its spring reference when you switch from OFF to ON. Crossing a joint boundary keeps the selected mode and reference. The controller blocks outward task torque at that joint and retains inward restoring torque. The panel identifies the affected joints. Check `stream.mode_events` in the same JSON file for recent switch commands and boundary changes.

The current RS URDF uses measured masses and centers of mass. The model totals 6.5503 kg. Each gripper finger weighs 55.9 g and has 0–50 mm of travel. [URDF source](../urdf/RS/urdf/reBot_Arm_RS.urdf)

## RS gravity calibration

Use `--resume SESSION --check-only` with [Example 13](../example/13_rs_gravity_identification.py) to check saved progress offline. With the arm supported and disabled, other controllers stopped and the workspace clear, run `--check-disabled --channel can0` separately for signed motor angles. This opens CAN and temporarily switches active reporting on and off without enabling the motors, commanding motion or writing zero points.

For one attended run, use `--all --auto-real` in a local terminal. **The motors may enable and move without further input.** The arm must start in its normal supported position with an empty gripper. Before launching each batch, the wrapper checks disabled feedback, stillness, faults, temperature and the approach from the measured arm pose. It no longer compares all seven motor positions to a fixed zero window. The run ends after static identification, dynamic training, validation and model export. It does not run the ripple calibration, MIT tuning or drawing examples. Resume only on the same unit with the original zero points and configuration.

Unless a local default is set, examples 11 and 12 load the bundled `urdf/RS/identified/ReBot_Arm_RS_121.urdf` by default, including gravity, six joint offsets and inertia. [Example 13](../example/13_rs_gravity_identification.py) uses the [Hopcan scripts](../third_party/hopcan_static/README.md) with the revised [100-pose plan](../third_party/hopcan_static/results/hardware_rs/rs_hw_static_plan.csv) to fit an individual B601-RS with its stock empty gripper. Preview the plan offline with `.venv/bin/python example/13_rs_gravity_identification.py --dry-run`. Review the [collection instructions](b601_hardware_zh.md#示例-13--rs-静力学与动力学两阶段辨识) before any hardware run. In interactive mode, enter `START` for one pass of 100 poses. Each pose yields two measurements. If any pairs are missing, the SDK saves progress and stops. Use `--resume` on the same arm to rerun the original plan and fill in the missing pairs. The collector enables all seven motors and can automatically restart after cooldown. Keep the workspace clear and the emergency stop attended throughout. The upstream script bypasses SDK temperature monitoring.

Example 13 automatically exports a single extended URDF after fitting. Use `calibration/rs_gravity.urdf` for a new static fit or `calibration/rs/ReBot_Arm_RS_identified.urdf` for a two-stage fit. By default, both workflows keep the NPZ as well. Use `--output calibration/my_rs.urdf` to publish only the URDF. Existing exports are never overwritten.

To make a verified fit the local default for both examples, run the `install` command printed by example 13. For a static fit, run `install -Dm644 calibration/rs_gravity.urdf calibration/rs/default.urdf` from the repository root. This replaces the local default. Alternatively, add `--output calibration/rs/default.urdf` to the first fit. Explicit model options take priority, followed by the model and gains selected in `calibration/rs/interactive.yaml`. Without that selection, RS examples 9, 10, 11 and 12 use `calibration/rs/default.urdf` or the bundled fit with hardware gains. Invalid selected files stop startup.

The bundled [121-pose URDF](../urdf/RS/identified/ReBot_Arm_RS_121.urdf) is ready to use. Check both examples offline with the commands below. To regenerate a copy in `calibration/rs/`, run `.venv/bin/python example/13_rs_gravity_identification.py --export-urdf`. To convert an existing fit, pass its NPZ path after `--export-urdf`. Converting a two-stage fit requires the Hopcan checkout described below.

```bash
.venv/bin/python example/11_rs_hand_guided_damping.py --dry-run
.venv/bin/python example/12_rs_cartesian_impedance.py --dry-run
```

Copy just the URDF to another SDK installation. The six-axis fixed-gripper model needs no external meshes. The `<rebot_identification>` extension preserves the independent gravity fit, six joint offsets and inertia data. Standard URDF readers ignore the extension and cannot reproduce the full gravity compensation. Examples 11 and 12 check the model and checksum before connecting to CAN. If the default URDF is missing or invalid, startup stops before connecting to CAN. Use `--urdf FILE` to select another extended URDF, `--gravity-model static-121` for the original bundled NPZ or `--gravity-npz FILE` for a custom static NPZ.

### Optional two-stage identification

Both stages of example 13 are based on [Hopcan Parameter-Identification at b7fda9b](https://github.com/hopcan/Parameter-Identification/tree/b7fda9b10dbfb496b41e1b132d32cc1034b23375). The [static subset](../third_party/hopcan_static/README.md) ships with the SDK. The dynamic stage uses a local checkout. If you already have one, skip the clone and pass its root or its `Dynamic-Parameter-Identification` subdirectory to `--hopcan-dir`.

Both stages use the same six-axis, fixed-gripper RS model and [Hopcan MIT collection gains](../third_party/hopcan_static/config/rebotRS.yaml). The dynamic collector takes its configuration from the selected dynamic checkout. Example 13 checks the model and configuration hashes for both stages, as well as the dynamic scripts and trajectories. Repeat the offline preview after updating Hopcan. The RS static plan raises J3 by 0.06 rad at poses 33 and 82 (`order=32` and `order=81`) to improve wrist clearance on the negative approach. It keeps all 100 poses in the same order, with the original approach offsets and speeds. Check physical clearance before collection, especially at zero, where the model leaves about 0.79 mm. Transfers and returns use a 0.40 rad/s interpolation limit. The final approach keeps Hopcan’s 0.30 rad/s cap. The separate three-second driver sequence before disabling still commands J3 and J4 to +0.30 and +0.10 rad on RS. Start a new session when changing plans. The bundled historical fit is unchanged. The `--speed` multiplier applies only to the dynamic stage.

```bash
uv sync --extra identification --locked
git clone --branch main https://github.com/hopcan/Parameter-Identification.git ~/hopcan-b601
.venv/bin/python example/13_rs_gravity_identification.py --dynamic --check-only
```

Use `--dynamic` to keep the bundled 121-pose gravity fit, add `--static-params FILE` to reuse a personal fit, or use `--all` to measure both on the same arm. `--static` retains the original static-only workflow. Review the full workspace and return path before hardware use. Interactive mode asks for `DYNAMIC` before collection. Using `--all --auto-real` skips both operator prompts. Both modes automatically re-enable between training and validation. Maintain independent support, a clear workspace and emergency-stop supervision throughout.

Preview and collection copy Hopcan’s five-segment training CSV (3082 points) and validation CSV (1390 points) unchanged. The upstream plan already omits the fourth excitation and both transitions where the gripper housing could contact the upper arm. For recordings matching the old 3482-point plan, `--fit-dynamic` removes that motion before filtering and differentiates each retained block separately. The raw recordings remain unchanged. See `preprocessing.json` in the new session for the excluded indices and block lengths.

Use `--urdf calibration/rs/ReBot_Arm_RS_identified.urdf` in examples 11 and 12. The original `--params calibration/rs` option still loads the fused NPZ. Both use the embedded static gravity fit. Example 12 also uses the fitted inertia for mass-based damping. Friction feedforward stays off. Neither the external checkout nor SciPy is required to load the result.
