#!/usr/bin/env python3
"""案例 16 · 可选。导入本机在 PolicyIK 中完成的齿槽标定和 MIT 调参。

默认按 rebotarm.yaml 选机型，核对后另存文件。--check-only 只核对。
全程不连接机械臂。已经用 control_py 的 13、14、15 完成标定可跳过本例。
"""
import argparse
from hashlib import sha256
import os
from pathlib import Path
import sys
import tempfile

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from reBotArm_control_py._examples import IDENTIFIED_URDFS, PROJECT_ROOT
from reBotArm_control_py._examples.b601_hardware import (
    hardware_options, resolve_hardware, verify_calibration_source,
)
from reBotArm_control_py.actuator import RebotArm
from reBotArm_control_py.calibration.profile import MITProfile
from reBotArm_control_py.controllers import RebotArmEndPose


def _publish(files, arm, profile):
    """Publish a verified pair without replacing earlier results, including on Windows."""
    directory = files[0][0].parent
    directory.mkdir(parents=True, exist_ok=True)
    created = []
    with tempfile.TemporaryDirectory(dir=directory) as folder:
        try:
            for path, data in files:
                if path.is_file() and not path.is_symlink() and path.read_bytes() == data:
                    continue
                tmp = Path(folder) / path.name
                tmp.write_bytes(data)
                os.link(tmp, path)
                created.append((tmp, path))
            urdf, output = (path for path, _ in files)
            loaded = RebotArmEndPose(arm, identified_urdf=urdf, arm_control_mode="mit", mit_profile=output)
            if loaded._drive.profile != profile:
                raise ValueError("导入后的配置与原参数不符")
        except BaseException:
            for tmp, path in reversed(created):
                if path.exists() and tmp.samefile(path):
                    path.unlink()
            raise


def convert(source_config, identified, output_prefix=None, apply=False, *, hardware=None):
    config_file, identified = (Path(p).expanduser() for p in (source_config, identified))
    with config_file.open("rb") as stream:
        raw = stream.read(65537)
    if len(raw) > 65536:
        raise ValueError("配置文件过大")
    cfg = yaml.safe_load(raw)
    if not isinstance(cfg, dict) or cfg.get("arm") not in ("rs", "dm"):
        raise ValueError("请提供 PolicyIK 的 B601 配置 YAML")
    variant, hw_path, _, rate = hardware or resolve_hardware(cfg["arm"])
    if variant != cfg["arm"]:
        raise ValueError(f"当前机型是 {variant.upper()}，PolicyIK 配置属于 {cfg['arm'].upper()}，停止导入")
    directory = config_file.parent / cfg["calibration_dir"]
    models = list(directory.glob("*.urdf"))
    if len(models) != 1:
        raise ValueError(f"需要 calibration_dir 下唯一的 *.urdf 文件，实际找到 {len(models)} 个")
    source = models[0]
    if cfg["end_effector_frame"] != ("gripper_end" if variant == "rs" else "end_link"):
        raise ValueError("末端坐标系不一致")
    arm = RebotArm(hw_path, rate=rate)
    tuned = RebotArmEndPose(arm, identified_urdf=source, arm_control_mode="mit")
    base_sha, data = verify_calibration_source(identified, source, tuned)
    profile = MITProfile.from_policyik(cfg, tuned)
    prefix = Path(output_prefix).expanduser() if output_prefix else identified.with_suffix(".policyik")
    urdf, output = Path(f"{prefix}.urdf"), Path(f"{prefix}.mit.yaml")
    if urdf.resolve() in (source.resolve(), identified.resolve()) or output.resolve() == config_file.resolve():
        raise ValueError("输出不能与输入同名")
    print(f"原始辨识 {identified}  {base_sha[:12]}\n"
          f"齿槽模型 {source}  {profile.urdf_sha256[:12]}\n"
          f"调参来源 {config_file}  {sha256(raw).hexdigest()[:12]}")
    for j, terms in enumerate(tuned.dynamics.ripple_terms):
        orders = [int(k) for k, _, _ in terms if k > 0]
        print(f"J{j+1}  Kp/Kd {profile.kp[j]:g}/{profile.kd[j]:g}  摩擦 {profile.friction_scale[j]:g}"
              f"  阶次 {orders}  倍率 {profile.ripple_scale[j]}  提前 {profile.ripple_lead_s[j]*1000:g} ms")
    files = [(urdf, data), (output, profile.encode())]
    for path, content in files:
        if path.is_symlink() or (path.exists() and path.read_bytes() != content):
            raise ValueError(f"已有不同的文件，请另选 --output-prefix，{path}")
    if apply:
        _publish(files, arm, profile)
        print("已保存并回读齿槽模型和 MIT 调参文件。")
    else:
        print("仅核对，未写入。去掉 --check-only 可另存一套独立参数。")
    print(f"--identified-urdf {urdf} --mit-profile {output}")
    return urdf, output


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    hardware_options(p)
    p.add_argument("--source-config", type=Path, help="PolicyIK 调参 YAML，默认读取同级 Rebot-PolicyIK/config")
    p.add_argument("--identified-urdf", type=Path, help="同一台设备的原始辨识 URDF，默认用案例 13 的本机输出")
    p.add_argument("--output-prefix", type=Path, help="输出前缀，默认在原始辨识名后附加 .policyik")
    action = p.add_mutually_exclusive_group()
    action.add_argument("--check-only", action="store_true", help="只核对文件和机型，不写入")
    action.add_argument("--apply", action="store_true", help="核对通过后另存（默认，兼容原命令）")
    args = p.parse_args(argv)
    try:
        hardware = resolve_hardware(args.arm, args.config)
        variant = hardware[0]
        source = args.source_config or PROJECT_ROOT.parent / "Rebot-PolicyIK" / "config" / f"rebotarm_{variant}.yaml"
        identified = args.identified_urdf or IDENTIFIED_URDFS[variant]
        print(f"B601-{variant.upper()} · 迁移已有 PolicyIK 标定文件，全程不连接设备。", flush=True)
        if not source.expanduser().is_file():
            raise ValueError(f"未找到 {source}。可用 --source-config 指定 PolicyIK 配置。"
                             "已用 control_py 完成 13–15 的用户可跳过 16。")
        if not identified.expanduser().is_file():
            raise ValueError(f"未找到 {identified}。请用 --identified-urdf 指定当时用于标定的原始辨识模型。")
        convert(source, identified, args.output_prefix, not args.check_only, hardware=hardware)
    except (ValueError, TypeError, KeyError, RuntimeError, OSError, yaml.YAMLError) as exc:
        print(f"未完成导入，{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
