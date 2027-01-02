"""Use Hopcan's pinned excitation trajectories and keep acquisition records per session."""

from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

import numpy as np

from . import PROJECT_ROOT, dm_identification, rs_training_plan
from .hopcan import CONFIGS, DM_FILES, RS_FILES, verified_bytes
from .hopcan_session import BatchRestCheckFailed, check_dm_path
from .rs_urdf_export import publish
from reBotArm_control_py.dynamics.hopcan_rs import FUSED_NAME, bind_fused_rs_model
from reBotArm_control_py.dynamics.static_rs import (
    STATIC_RS_FITS, load_custom_rs_gravity, read_rs_fit, step_gravity,
)

DYNAMIC_DIR = "Dynamic-Parameter-Identification"
SPLITS = ("train", "val")
SCRIPTS = {
    "src/export_identified_urdf.py": "9a6d7b450edae2171221dd85f3e6853e6a8671951cceb4d915a4ec1f2c66d3fe",
    "src/collect_hardware_dynamic.py": "b309c92d630b20232f6a173e94c0760524b540c8fbbb6cc46fabd006353ac6a6",
    "src/identify_dynamics.py": "66d80ca9b986543f85c5c1c14f05dd2e6bc3e8df329d8d54b4cd8a56b616a977",
    "src/rebotArm_handle.py": "351c675f4a5f7972215cb613effee0b05b2c90ed0d5f7c98b0667d583f95342a",
}
# 648c71e differs only in the legacy RS trajectory rejection. Never accept it on RS.
DM_PREVIOUS_COLLECTOR = "1ab69a2633b8669c11ae3f85765f24cba6a3f5a8a66dc10dc3c9132d864e82ed"
DM_PLANS = {
    "train": "6592c459b964cd22753214a26015450fc4ae253d2aa26a4f70502f9219938f74",
    "val": "20b39d09073796fe4a78fc70a8b2c87f5fbbab125a004a63633d5bcdc9a38201",
}


def dynamic_directory(path):
    if path is None:
        home = Path.home() / "hopcan-b601"
        sibling = PROJECT_ROOT.parent / "Parameter-Identification"
        path = Path(os.environ.get("HOPCAN") or (home if home.is_dir() or not sibling.is_dir() else sibling))
    root = path.expanduser().resolve()
    return root / DYNAMIC_DIR if (root / DYNAMIC_DIR).is_dir() else root


def verify_sources(source, arm, *, collector_dir=None):
    inputs = (CONFIGS[arm], "src/collect_hardware_dynamic.py", "src/rebotArm_handle.py")
    plans = DM_PLANS if arm == "dm" else rs_training_plan.PLAN_DIGESTS
    files = dict(DM_FILES if arm == "dm" else RS_FILES)
    files.update(SCRIPTS)
    files.update({f"result/generate_traj/{arm}_{s}_traj.csv": d for s, d in plans.items()})
    for name, expected in files.items():
        path = source / name
        if arm == "dm" and name == "src/collect_hardware_dynamic.py" and path.is_file():
            if _digest(path) == DM_PREVIOUS_COLLECTOR:
                expected = DM_PREVIOUS_COLLECTOR
        raw = verified_bytes(path, expected)
        if collector_dir is not None and name in inputs:
            target = collector_dir / name
            target.parent.mkdir(exist_ok=True)
            target.write_bytes(raw)


def write_plan(args, split, path):
    if args.arm == "rs":
        return rs_training_plan.write_plan(args.hopcan_dir, split, path)
    source = args.hopcan_dir / f"result/generate_traj/dm_{split}_traj.csv"
    with path.open("xb") as stream:
        stream.write(verified_bytes(source, DM_PLANS[split]))
    return np.loadtxt(path, delimiter=",", skiprows=1)


def collector(args, capture, split, output, trajectory):
    return [sys.executable, "src/collect_hardware_dynamic.py", "--model", args.arm,
            *capture.transport, "--split", split, "--speed", str(args.speed),
            "--traj", str(trajectory.resolve()), "--out", str(output)]


def preview(args, capture, model, env):
    try:
        import scipy.signal  # noqa: F401
        from motorbridge import RID_KP_ASR, RID_KI_ASR, RID_KP_APR, RID_KI_APR  # noqa: F401
    except ImportError as exc:
        raise ValueError(f"动态辨识依赖缺失，请运行 uv sync --extra identification · {exc}") from exc
    arm = args.arm
    if args.fit_dynamic:
        verify_sources(args.hopcan_dir, arm)
        return
    if arm == "dm":
        print("DM 动态真机采集会在使能前将 POS_VEL 增益写入电机 RAM 并回读核对。离线预演不会写入。")
    print("轨迹预览只核对指令，实机跟踪偏差可能改变部件间隙。", flush=True)
    with TemporaryDirectory(prefix=f"{arm}-preview-") as tmp:
        verify_sources(args.hopcan_dir, arm, collector_dir=Path(tmp))
        print(f"Hopcan · {args.hopcan_dir} · SHA-256 校验通过 · "
              f"动态采集增益 {args.hopcan_dir / CONFIGS[arm]}", flush=True)
        for split in SPLITS:
            trajectory = Path(tmp) / f"{arm}_{split}_traj.csv"
            plan = write_plan(args, split, trajectory)
            q = plan[:, 1:]
            if (not np.isfinite(plan).all() or np.any(np.diff(plan[:, 0]) <= 0)
                    or np.max(np.abs(q[[0, -1]])) > 1e-6):
                raise ValueError(f"动态轨迹 {split} 时间或起止条件不符")
            print(f"{split} · {len(q)} 点 · J1–J6 指令范围 °",
                  np.round(np.degrees([q.min(0), q.max(0)]), 1), flush=True)
            if arm == "dm":
                check_dm_path(q, capture.cfg["urdf_path"], stage=split)
            else:
                if np.any(q < model.lowerPositionLimit) or np.any(q > model.upperPositionLimit):
                    raise ValueError(f"动态轨迹 {split} 不符合本地 RS 关节范围")
                if args.dry_run:
                    distance = rs_training_plan.inspect_fold(q, capture.cfg["urdf_path"])
                    print(f"{split} · 动态指令及插值抽检未发现模型碰撞。历史重叠的 "
                          f"{len(rs_training_plan.FOLD_PAIRS)} 对网格在指令点的最小间距 "
                          f"{distance*1000.:.1f} mm，仅指夹爪座与连杆。", flush=True)
            subprocess.run(collector(args, capture, split, Path(tmp) / f"{split}.csv", trajectory)
                           + ["--dry-run"], cwd=tmp, env=env, check=True)


def check_records(path, split, arm, expected=None):
    with np.load(path, allow_pickle=False) as rec:
        if (rec["model"].tolist() != arm or rec["split"].tolist() != split
                or rec["names"].tolist() != [f"joint{i}" for i in range(1, 7)]):
            raise ValueError(f"需要 {arm.upper()} 实机 {split} 六轴记录 · {path}")
        t = rec["time"]
        if (t.ndim != 1 or t.size <= 200 or not np.isfinite(t).all() or np.any(np.diff(t) <= 0)):
            raise ValueError(f"{split} 时间戳异常或样本不足")
        for key in ("qpos", "qvel", "tau", "q_des"):
            a = rec[key]
            if a.shape != (len(t), 6) or not np.isfinite(a).all():
                raise ValueError(f"{split} 的 {key} 数据无效")
        q = rec["q_des"]
        if np.max(np.abs(q[[0, -1]])) > 1e-6 or (expected is not None and not np.array_equal(q, expected)):
            raise ValueError(f"{split} 轨迹未完成或与计划不一致")


def _verified_split(batch, split, arm, expected):
    log = (batch / "collector.log").read_text(encoding="utf-8")
    if "收到 Ctrl+C" in log or "[采集完成]" not in log or "finish" not in log.splitlines():
        raise RuntimeError(f"{split} 采集未完整结束，停止后续运动和拟合")
    record = batch / f"{arm}_{split}_real_records.npz"
    check_records(record, split, arm, expected)
    return record


def _digest(path):
    return sha256(path.read_bytes()).hexdigest()


def _split_info(args, batch, split, previous):
    """Bind a completed recording to its session, command file and static model."""
    arm = args.arm
    return dict(run=batch.parent.name, channel=args.channel, speed=args.speed,
                **({"baudrate": args.baudrate} if arm == "dm" else {}),
                gravity=_digest(batch.parent / f"{arm}_gravity.npz"),
                plan=_digest(batch / f"{arm}_{split}_traj.csv"),
                log=_digest(batch / "collector.log"),
                record=_digest(batch / f"{arm}_{split}_real_records.npz"),
                train=_digest(previous[0]) if previous else None)


def collect_dynamic(args, folder, capture):
    arm = args.arm
    print("动态激励将自动运行 train 和 val，两段之间回零失能、复查、自动再使能。")
    print(f"仅原装空夹爪 {arm.upper()}。复核整段扫掠空间、回程、承托、防坠和线缆，固定底座，清场并全程值守急停。")
    print("原脚本绕过 SDK 温控和运动保护。Ctrl+C 会尝试回零，不能替代急停。")
    automatic = getattr(args, "auto_real", False)
    if not sys.stdin.isatty() or (not automatic and
            input("确认动态激励现场就绪，输入 DYNAMIC 开始：").strip() != "DYNAMIC"):
        raise RuntimeError("动态采集已取消，已有静态参数保留")
    session = folder.parent
    if automatic and (session / "auto_val.json").exists() and not (session / "auto_train.json").exists():
        raise ValueError("已有验证记录但缺少对应训练记录，请核对会话")
    records = []
    for split in SPLITS:
        verify_sources(args.hopcan_dir, arm)
        batch = folder / split
        batch.mkdir()
        output = batch / f"{arm}_{split}_real_records.csv"
        trajectory = batch / f"{arm}_{split}_traj.csv"
        plan = write_plan(args, split, trajectory)
        checkpoint = session / f"auto_{split}.json"
        if automatic and checkpoint.is_file():
            saved = json.loads(checkpoint.read_text(encoding="utf-8"))
            info = saved["data"]
            run = info["run"]
            if not run.startswith("dynamic_") or Path(run).name != run:
                raise ValueError("动态记录目录无效")
            original = session / run / split
            if (info != _split_info(args, original, split, records)
                    or info["gravity"] != _digest(folder / f"{arm}_gravity.npz")
                    or info["plan"] != _digest(trajectory)):
                raise ValueError(f"{split} 已保存的参数、路线或记录不一致，未启动")
            record = _verified_split(original, split, arm, plan[:, 1:])
            if saved["postcheck_passed"] is not True:
                capture.wait_until_ready()
            print(f"{split} 已核验，沿用本会话记录，不重复运动。", flush=True)
        else:
            rest_error = None
            try:
                with TemporaryDirectory(prefix=f"{arm}-collector-") as tmp:
                    verify_sources(args.hopcan_dir, arm, collector_dir=Path(tmp))
                    cmd = collector(args, capture, split, output, trajectory)
                    capture.run_motion(batch, cmd, Path(tmp))
            except BatchRestCheckFailed as exc:
                if not automatic:
                    raise
                rest_error = exc
            record = _verified_split(batch, split, arm, plan[:, 1:])
            if automatic:
                data = _split_info(args, batch, split, records)
                with checkpoint.open("x", encoding="utf-8") as stream:
                    json.dump(dict(data=data, postcheck_passed=rest_error is None,
                                   reason=str(rest_error) if rest_error else None), stream, ensure_ascii=False)
            if rest_error is not None:
                print(f"{split} 记录已核验并保留，本次停止。", flush=True)
                raise rest_error
        records.append(record)
    return records


def snapshot_gravity(model, source, dest, *, builtin, arm):
    with source.open("rb") as stream:
        raw = stream.read(1024 * 1024 + 1)
    if builtin and sha256(raw).hexdigest() != STATIC_RS_FITS["static-121"][1]:
        raise ValueError("内置 121 静力学文件校验失败")
    dest.write_bytes(raw)
    if arm == "dm":
        dm_identification.validate_static(model, dest)
    else:
        load_custom_rs_gravity(model, dest)
    return dest


def fit_dynamic(args, model, gravity, records, folder, output, env):
    """Use only this session's gravity and independent train/val measurements."""
    arm = args.arm
    verify_sources(args.hopcan_dir, arm)
    if len(records) != 2 or records[0].samefile(records[1]):
        raise ValueError("需要独立的训练、验证两组实机记录")
    for path, split in zip(records, SPLITS):
        check_records(path, split, arm)
    if arm == "rs":
        inputs, preprocessing = rs_training_plan.fit_inputs(args.hopcan_dir, records, folder)
    else:
        inputs = records
        # Match the pinned Hopcan DM real-data pipeline and its paired exports.
        preprocessing = ["--vel-mode", "diff", "--trim-edges", "15", "--filter-cutoff", "5"]
    cmd = [sys.executable, "src/identify_dynamics.py", "--model", arm, "--mode", "real",
           "--static-params", str(gravity), "--train", str(inputs[0]), "--val", str(inputs[1]),
           "--torque-key", "tau", *preprocessing, "--output-dir", str(folder), "--no-plot"]
    subprocess.run(cmd, cwd=args.hopcan_dir, check=True, env=env)
    report_path = folder / f"{arm}_real_report.json"
    report = json.loads(report_path.read_text(encoding="utf-8"))
    diag = report["data_sufficiency"]
    if (not report["physical_feasibility_sdp"] or not report["inertia_spd_check"]["all_spd"]
            or diag["rank"] < diag["n_params"] or not np.isfinite(report["val_metrics"]["overall"]["rmse_nm"])):
        raise ValueError(f"动力学秩、正定性或验证集检查未通过，请查看 {report_path}")
    result = folder / (FUSED_NAME if arm == "rs" else dm_identification.FUSED_NAME)
    static, _ = read_rs_fit(gravity)
    fused, digest = read_rs_fit(result)
    for field, value in (("idx_g", static["idx_g"]), ("pi_g", static["pi_hat"][:len(static["idx_g"])]),
                         ("offset", static["offset"]), ("has_offset", static["has_offset"])):
        if not np.array_equal(fused["static_" + field], value):
            raise ValueError("融合文件未保留选定的静力学重力参数")
    if not diag["sufficient"]:
        if arm == "dm":
            # Keep the candidate in the acquisition session, outside the automatic SDK lookup.
            candidate = folder / dm_identification.URDF_NAME
            dm_identification.export(model, result, candidate, args.hopcan_dir, env, digest)
        raise ValueError(f"Hopcan 报告数据激励不足（{diag['grade']}），只保留会话结果，未安装。请查看 {report_path}")
    if arm == "dm":
        dm_identification.export(model, result, output, args.hopcan_dir, env, digest)
        return
    # The upstream two-stage NPZ omits pi_true_b. Preserve its original file
    # and tag the SDK copy when the pivot set alone would imply legacy frames.
    if step_gravity(static["idx_g"], static) and not step_gravity(fused["static_idx_g"]):
        fused["static_frame"] = np.array("step")
        result = folder / "rs_fused_step.npz"
        with result.open("xb") as stream:
            np.savez(stream, **fused)
        digest = _digest(result)
    bind_fused_rs_model(model, fused)
    publish(model, result, output, env, hopcan=args.hopcan_dir, expected_digest=digest)
