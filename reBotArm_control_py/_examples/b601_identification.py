"""Shared Hopcan command line for examples 13, with independent RS and DM fits."""

import argparse
import csv
from datetime import datetime
from pathlib import Path
import shlex
import subprocess
import sys

import numpy as np
import pinocchio as pin
import yaml

from . import PROJECT_ROOT as ROOT, dm_identification as dm, hopcan_dynamic as dynamic
from . import rs_urdf_export as rs
from .b601_hardware import hardware_options, resolve_hardware
from .hopcan import CONFIGS, ENV, JOINTS, REVISION, STATIC_DIR, fixed_template
from .hopcan_session import Capture, StaticPlan, TARGETS, read_pairs, save_pairs
from reBotArm_control_py.dynamics.identified_rs import (
    DEFAULT_RS_IDENTIFICATION, bind_identified_rs_model, load_identified_rs_model,
)
from reBotArm_control_py.dynamics.static_rs import STATIC_RS_FITS, load_custom_rs_gravity, load_rs_static_gravity, read_rs_fit
from reBotArm_control_py.kinematics import load_robot_model


RS_STATIC = DEFAULT_RS_IDENTIFICATION.parent / "rs_static_121.npz"
DM_STATIC = ROOT / "calibration" / "dm" / dm.STATIC_NAME


def fit(arm, pairs, work, output, native):
    model = pin.buildReducedModel(native, [7, 8], pin.neutral(native)) if arm == "dm" else native
    if not len(pairs):
        raise ValueError("没有有效姿态")
    q = pairs[:, :, 1:7]
    if (np.abs(q[:, 0] - q[:, 1]).max() >= .06 or np.any(q < model.lowerPositionLimit)
            or np.any(q > model.upperPositionLimit) or np.any(np.abs(pairs[:, :, 7:13]) > model.effortLimit)):
        raise ValueError(f"双向角差过大或反馈超出 {arm.upper()} 模型范围")
    positions = q.mean(axis=1)
    if len(np.unique(positions, axis=0)) != len(pairs):
        raise ValueError("存在重复姿态")
    data, zero = model.createData(), np.zeros(6)
    columns = [10 * i + j for i in range(6) for j in range(4)]
    design = np.vstack([pin.computeJointTorqueRegressor(model, data, p, zero, zero)[:, columns]
                        for p in positions])
    if np.linalg.matrix_rank(np.column_stack([design, np.tile(np.eye(6), (len(pairs), 1))])) != 16:
        raise ValueError("姿态覆盖不足，无法辨识 10 个重力基参数及 6 个偏置")
    dataset = work / "input.csv"
    save_pairs(dataset, pairs)
    subprocess.run([sys.executable, "src/identify_static.py", "--model", arm,
                    "--method", "robust_wls", "--data-path", str(dataset),
                    "--results-dir", str(work)], check=True, env=ENV, cwd=STATIC_DIR)
    result = work / f"{arm}_static_robust_wls.npz"
    if arm == "dm":
        custom = dm.save_static(native, result, output)
        curves = [("dm", custom)]
    else:
        custom, digest = load_custom_rs_gravity(model, result)
        curves = [("static-121", load_rs_static_gravity(model, "static-121")), ("custom", custom)]
    measured = pairs[:, :, 7:13].mean(axis=1)
    print(f"{len(pairs)} 姿态训练集 RMSE（N·m），不代表独立验证或悬停效果")
    with (work / "comparison.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["model", "overall", *JOINTS])
        for name, gravity in curves:
            errors = np.asarray([gravity(p) for p in positions]) - measured
            rms = np.sqrt(np.mean(errors ** 2, axis=0))
            overall = np.sqrt(np.mean(rms ** 2))
            writer.writerow([name, overall, *rms])
            print(f"{name} · 总体 {overall:.5f} · J1–J6 {rms.round(5)}")
    if arm == "rs":
        rs.publish(model, result, output, ENV, expected_digest=digest)


def parse_args(arm, argv):
    # The two motor families have different transport and export options. Resolve
    # the hardware before building that part of the CLI, even for offline checks.
    common = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    selectable = arm is None
    config = None
    if selectable:
        hardware_options(common)
        choice, _ = common.parse_known_args(argv)
        arm, config = choice.arm, choice.config
    arm, config, hardware, _ = resolve_hardware(arm, config)
    label = arm.upper()
    parser = argparse.ArgumentParser(
        description=f"13 · B601-{label} 原装空夹爪。默认真机静态和动态采集，分阶段确认。离线预演加 --check-only。",
        parents=[common], allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check-disabled", action="store_true",
                      help="连接设备检查七轴失能反馈，不使能、不运动、不写零点")
    mode.add_argument("--collect", "--static", action="store_true", help=f"{label} 双向静态采集，100 组")
    mode.add_argument("--all", action="store_true", help="静态和动态两阶段辨识（默认）")
    parser.add_argument("--auto-real", action="store_true",
                        help="与 --all 一起在现场终端启动真机，静态和动态间不询问，导出后退出")
    mode.add_argument("--dynamic", action="store_true",
                      help="动态激励训练及验证，默认使用" + ("本机 DM 静态 NPZ" if arm == "dm" else "内置 121 姿态重力"))
    if arm == "rs":
        mode.add_argument("--export-urdf", nargs="?", type=Path, metavar="NPZ", const=RS_STATIC,
                          help="已有静态或融合 NPZ 离线转成扩展 URDF，省略 NPZ 使用内置 121 版")
    else:
        mode.add_argument("--export-urdf", type=Path, metavar="NPZ", help="离线转换已有 DM 两阶段实机 NPZ")
        parser.add_argument("--baudrate", "--baud", type=int, default=921600, help="DM 串口波特率，默认 921600")
    parser.add_argument("--channel", default=hardware["channel"],
                        help=f"临时指定通信通道，当前配置为 {hardware['channel']}")
    mode.add_argument("--fit", type=Path, metavar="CSV", help=f"只拟合已有的 Hopcan {label} 双向数据，不连接设备")
    mode.add_argument("--fit-dynamic", nargs=2, type=Path, metavar=("TRAIN", "VAL"),
                      help=f"离线融合已有 Hopcan {label} 训练和验证记录 NPZ，不连接设备")
    parser.add_argument("--check-only", action="store_true", help="只预演所选阶段，默认检查静态和动态，不连接设备")
    parser.add_argument("--dry-run", action="store_true", help="兼容原预演命令，单独使用时仅检查静态计划")
    parser.add_argument("--resume", type=Path, metavar="DIR", help="续采静态会话，可与 --all 合用")
    parser.add_argument("--static-params", type=Path, help="为动态阶段指定本机静力学 NPZ")
    parser.add_argument("--hopcan-dir", type=Path,
                        help="Hopcan 仓库或动力学子目录。默认查找 HOPCAN、~/hopcan-b601 或同级 Parameter-Identification")
    parser.add_argument("--speed", type=float, default=.5, help="动态轨迹倍速，默认 0.5，最大 1")
    parser.add_argument("--output", type=Path, help=(
        ("DM 静态只输出 .npz。两阶段可选 " if arm == "dm" else "RS 静态和两阶段均可选 ")
        + ".npz（同时导出 URDF）或 .urdf（仅导出 URDF）。--export-urdf 只能指定 .urdf"))
    args = parser.parse_args(argv)
    args.arm, args.config, args.hardware = arm, config, hardware
    args.selectable = selectable
    # A plain --resume continues the original static-only workflow. --all is
    # kept on the printed resume command for a two-stage session.
    if not any((args.all, args.collect, args.dynamic, args.fit, args.fit_dynamic, args.export_urdf,
                args.check_disabled, args.resume, args.dry_run, args.auto_real)):
        args.all = True
    args.dry_run = args.dry_run or args.check_only
    if not args.channel.strip() or (arm == "dm" and args.baudrate <= 0):
        parser.error("请核对通信通道和波特率")
    if args.auto_real and (not args.all or args.dry_run):
        parser.error("--auto-real 仅用于 --all 真机辨识，不可与离线预览合用")
    if args.check_disabled and (args.resume or args.dry_run or args.output):
        parser.error("--check-disabled 单独使用，可指定 --channel，不可与预览、续采或输出合用")
    if args.resume and (args.dynamic or args.fit or args.fit_dynamic or args.export_urdf):
        parser.error("--resume 仅用于静态采集或 --all")
    if args.static_params and not (args.dynamic or args.fit_dynamic):
        parser.error("--static-params 仅用于 --dynamic 或 --fit-dynamic")
    if not 0 < args.speed <= 1:
        parser.error("--speed 必须在 (0, 1] 内")
    if args.dry_run and (args.fit or args.fit_dynamic or args.export_urdf):
        parser.error("离线拟合与轨迹预览请选择一种")
    args.hopcan_dir = dynamic.dynamic_directory(args.hopcan_dir)
    return args


def export_existing(args, native):
    source = args.export_urdf.expanduser().resolve()
    fit, digest = read_rs_fit(source)
    builtin = args.arm == "rs" and source == RS_STATIC.resolve()
    if builtin and digest != STATIC_RS_FITS["static-121"][1]:
        raise ValueError("内置 121 静力学文件校验失败")
    exporter = dm if args.arm == "dm" else rs
    name = "ReBot_Arm_RS_121.urdf" if builtin else exporter.urdf_path(source).name
    output = (args.output or ROOT / "calibration" / args.arm / name).expanduser().absolute()
    if (output.suffix != ".urdf" or output.exists() or output.is_symlink()
            or ROOT / "urdf" in output.resolve().parents):
        raise ValueError("请用 --output 指定 urdf 目录外的新 .urdf 路径")
    hopcan = None
    if "two_stage" in fit:
        dynamic.verify_sources(args.hopcan_dir, args.arm)
        hopcan = args.hopcan_dir
    output.parent.mkdir(parents=True, exist_ok=True)
    if args.arm == "dm":
        dm.export(native, source, output, hopcan, ENV, digest)
    else:
        rs.publish(load_identified_rs_model(native), source, output, ENV, hopcan=hopcan, expected_digest=digest)


def validate_output(args, output, use_dynamic):
    if ROOT / "urdf" in output.resolve().parents:
        raise ValueError("不能覆盖标准模型，请在 urdf 目录外保存本机辨识结果")
    if args.arm == "dm":
        dm.check_destination(output, dynamic=use_dynamic)
    elif (output.suffix not in (".npz", ".urdf") or output.exists() or rs.urdf_path(output).exists()
          or output.is_symlink() or rs.urdf_path(output).is_symlink()):
        raise ValueError("请用 --output 指定新的 .urdf 或 .npz 文件，不覆盖已有导出")


def run(args, script):
    arm = args.arm
    capture = Capture(args)
    print(f"B601-{arm.upper()} · 配置 {args.config} · 通道 {args.channel}", flush=True)
    if args.check_disabled:
        print("仅检查七轴失能反馈，不使能、不发运动指令、不写零点。", flush=True)
        hottest = capture.check_disabled(report=True)
        if hottest >= 60:
            raise RuntimeError(f"最高温度 {hottest:g} °C，未低于 60°C。单次检查结束，不会自动启动。")
        print("本次失能检查通过，已退出。实际采集前仍会复查七轴。")
        return
    native = load_robot_model(capture.cfg["urdf_path"])
    if args.export_urdf:
        export_existing(args, native)
        return
    use_dynamic = bool(args.all or args.dynamic or args.fit_dynamic)
    use_static = bool(args.collect or args.all or args.resume or args.fit)
    preview = args.dry_run or not (use_static or use_dynamic)
    if not preview and not (args.fit or args.fit_dynamic or args.auto_real):
        print("真机辨识 · 现场确认后将使能并自动运动。仅离线预演请加 --check-only。", flush=True)
    if args.auto_real:
        if not sys.stdin.isatty():
            raise RuntimeError("自动真机辨识须从现场终端启动")
        print("自动真机辨识 · 静态 → 动态训练和验证 → 导出。通过检查后自动使能，须全程值守急停。")
    if arm == "dm":
        model = native
        dm.reference()
        default = dm.DM_PARAMS if use_dynamic else DM_STATIC
    else:
        fixed = pin.buildModelFromXML(fixed_template(STATIC_DIR))
        model = bind_identified_rs_model(native, fixed, np.zeros(6))
        default = ROOT / "calibration" / ("rs/" + dynamic.FUSED_NAME if use_dynamic else "rs_gravity.npz")
    output = (args.output or default).expanduser().absolute()
    source = (args.static_params or (DM_STATIC if arm == "dm" else RS_STATIC)).expanduser().resolve()
    if use_static or not use_dynamic:
        plan = StaticPlan(capture)
        print(f"Hopcan {REVISION[:7]} · {arm.upper()} 固定夹爪六轴 · 静态采集配置 {STATIC_DIR / CONFIGS[arm]}")
        if not args.fit:
            plan.check()
        if preview:
            if args.resume:
                saved = plan.resume_samples(args.resume.expanduser().resolve())
                print(f"续采预览 · 已采 {len(saved)}/{len(TARGETS)}，还差 {len(TARGETS) - len(saved)} 个静态目标")
            print(plan.path)
    if use_dynamic:
        print("动态辨识锁定静态重力 ·", "本轮实测结果" if args.all else source, flush=True)
        if not args.all:
            if arm == "dm":
                if source.is_file():
                    dm.validate_static(model, source)
                elif preview and not args.static_params:
                    print("仅预览轨迹。采集动态数据前请使用 --all 或提供本机 --static-params。")
                else:
                    raise ValueError(f"未找到 DM 静态参数 {source}。请先用 --static 采集或 --fit 拟合，"
                                     "也可以用 --static-params 指定已有的本机静态 NPZ。")
            else:
                load_custom_rs_gravity(model, source)
        dynamic.preview(args, capture, model, ENV)
    exporter = dm if arm == "dm" else rs
    target = output if arm == "dm" and not use_dynamic else exporter.urdf_path(output)
    if preview:
        print(f"离线预览 · 未连接设备 · 计划输出 {target}")
        return
    validate_output(args, output, use_dynamic)
    output.parent.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    if args.resume:
        work = args.resume.expanduser().resolve()
    else:
        work = ROOT / "logs" / f"{arm}_gravity_identification" / stamp
        work.mkdir(parents=True)
    print("会话目录", work, flush=True)
    base = [sys.executable, str(Path(script).resolve())]
    if args.selectable:
        base.extend(["--config", args.config])
    channel = ["--channel", args.channel]
    if arm == "dm":
        channel += ["--baudrate", str(args.baudrate)]
    params = ["--output", str(output)]
    dyn_options = ["--hopcan-dir", str(args.hopcan_dir), "--speed", str(args.speed)]
    if use_static:
        if args.fit:
            pairs = read_pairs(args.fit.expanduser())
        else:
            resume = base + ["--resume", str(work)] + channel + params
            if args.all:
                resume += ["--all", *dyn_options]
            if args.auto_real:
                resume.append("--auto-real")
            print("同机续采命令（自动使能）" if args.auto_real else "同机续采命令", shlex.join(resume))
            pairs = plan.collect(work, bool(args.resume), auto_real=args.auto_real)
        results = work / ("fit_" + stamp)
        results.mkdir()
        source = results / f"{arm}_gravity.npz" if args.all else output
        fit(arm, pairs, results, source, model)
    if use_dynamic:
        folder = work / ("dynamic_" + stamp)
        folder.mkdir()
        gravity = dynamic.snapshot_gravity(model, source, folder / f"{arm}_gravity.npz", arm=arm,
                                           builtin=arm == "rs" and not args.all and args.static_params is None)
        reuse = ["--static-params", str(gravity), *dyn_options, *params]
        if args.fit_dynamic:
            records = [p.expanduser().resolve() for p in args.fit_dynamic]
        else:
            if not args.auto_real:
                print("复用本轮静态结果的动态采集命令", shlex.join(base + ["--dynamic", *channel, *reuse]))
            records = dynamic.collect_dynamic(args, folder, capture)
        if not args.auto_real:
            print("仅重新拟合（不连接设备）", shlex.join(base + ["--fit-dynamic", *map(str, records), *reuse]),
                  flush=True)
        dynamic.fit_dynamic(args, model, gravity, records, folder, output, ENV)
        if args.auto_real:
            print(f"辨识完成，已停止。模型 {target}")


def main(arm, script, argv=None):
    try:
        run(parse_args(arm, argv), script)
        return 0
    except (KeyboardInterrupt, EOFError, OSError, ValueError, TypeError, KeyError, RuntimeError, yaml.YAMLError,
            subprocess.CalledProcessError) as exc:
        print(f"未完成 · {exc or '已中断'}", file=sys.stderr)
        return 1
