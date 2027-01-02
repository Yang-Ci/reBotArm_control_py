"""B601-DM fit validation and export in Hopcan's fixed-gripper formats."""

from hashlib import sha256
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

import numpy as np

from . import IDENTIFIED_URDFS
from .hopcan import DM_FILES, DM_URDF, STATIC_DIR, verified_bytes
from reBotArm_control_py.dynamics.identified_dm import DM_PARAMS, DM_REFERENCE, load_dm_guidance_model
from reBotArm_control_py.dynamics.motion import MotionDynamics
from reBotArm_control_py.dynamics.static_rs import read_rs_fit


FUSED_NAME = DM_PARAMS.name
STATIC_NAME = "dm_static_robust_wls.npz"
URDF_NAME = IDENTIFIED_URDFS["dm"].name


def urdf_path(output):
    return output.with_name(URDF_NAME) if output.name == FUSED_NAME else output.with_suffix(".urdf")


def reference():
    return verified_bytes(STATIC_DIR / DM_URDF, DM_FILES[DM_URDF])


def validate_static(native, path):
    """Check the DM base columns, CAD, bias, axis order and numerical values."""
    dyn = MotionDynamics(native, identified_npz=path)
    if dyn.variant != "dm":
        raise ValueError("需要 B601-DM 静态参数")
    return dyn


def _install(outputs):
    """Publish each verified file without replacing an existing calibration."""
    created = []
    try:
        for src, target in outputs:
            if target.name == DM_REFERENCE and target.is_file() and target.read_bytes() == src.read_bytes():
                continue
            os.link(src, target)
            created.append((src, target))
    except BaseException:
        for src, target in reversed(created):
            if target.exists() and src.samefile(target):
                target.unlink()
        raise


def check_destination(output, *, dynamic):
    if output.exists() or output.is_symlink():
        raise ValueError(f"请为本轮 DM 数据指定新的输出路径，保留已有文件 {output}")
    if not dynamic:
        if output.suffix != ".npz" or output.name == FUSED_NAME:
            raise ValueError("DM 静态辨识输出重力 NPZ。请用 --all 完成两阶段辨识并导出 URDF。")
        return
    target = urdf_path(output)
    if (output.suffix not in (".npz", ".urdf") or target.exists() or target.is_symlink()
            or target.name == DM_REFERENCE):
        raise ValueError("请指定新的 .npz 或 .urdf，不能覆盖已有文件或固定夹爪参考模型")
    if output.suffix == ".npz":
        ref = output.with_name(DM_REFERENCE)
        if ref.is_symlink() or (ref.exists() and ref.read_bytes() != reference()):
            raise ValueError(f"已有不同的 DM 参考模型，请更换输出目录 · {ref}")
        if (output.parent == DM_PARAMS.parent.resolve() and output.name != FUSED_NAME
                and not DM_PARAMS.is_file()):
            raise ValueError(f"自定义 NPZ 请另选目录，本机默认文件为 {DM_PARAMS}")


def save_static(native, path, output):
    fit = validate_static(native, path)
    if output != path:
        with TemporaryDirectory(dir=output.parent) as folder:
            staged = Path(folder) / STATIC_NAME
            staged.write_bytes(path.read_bytes())
            if sha256(staged.read_bytes()).hexdigest() != fit.npz_sha256:
                raise ValueError("DM 静态参数在校验后发生变化")
            _install([(staged, output)])
    print(f"DM 静态重力 NPZ 已核对 · {output} · {fit.npz_sha256[:12]}")
    return fit.gravity


def export(native, source, output, hopcan, env, expected_digest):
    """Validate the two-stage archive and the exported URDF together before publishing."""
    check_destination(output, dynamic=True)
    fit, digest = read_rs_fit(source)
    if digest != expected_digest:
        raise ValueError("DM 动力学文件在校验后发生变化")
    if (fit.get("model", np.array("")).item() != "dm" or fit.get("mode", np.array("")).item() != "real"
            or not fit.get("two_stage", np.array(False)).item()):
        raise ValueError("需要 Hopcan 两阶段 DM 实机 NPZ，单独的静态重力文件不能导出动力学 URDF")
    target = urdf_path(output)
    with TemporaryDirectory(dir=output.parent, prefix=".dm-export-") as tmp:
        directory = Path(tmp)
        fixed = directory / DM_REFERENCE
        fixed.write_bytes(reference())
        archive = directory / FUSED_NAME
        archive.write_bytes(source.read_bytes())
        if sha256(archive.read_bytes()).hexdigest() != digest:
            raise ValueError("DM 参数在导出期间发生变化")
        load_dm_guidance_model(native, archive)
        # Hopcan accepts pickled data. Only pass the numeric fields its exporter needs.
        fields = ("two_stage", "base_cols", "beta_inertial", "static_idx_g", "static_pi_g", "fv", "fc")
        numeric = directory / "input.npz"
        np.savez(numeric, **{k: fit[k] for k in fields})
        urdf = directory / URDF_NAME
        subprocess.run([sys.executable, "src/export_identified_urdf.py", "--model", "dm",
                        "--urdf", str(fixed), "--params", str(numeric), "--out", str(urdf)],
                       check=True, cwd=hopcan, env=env)
        MotionDynamics(native, identified_urdf=urdf, identified_npz=archive)
        outputs = [(urdf, target)]
        if output.suffix == ".npz":
            outputs.extend([(fixed, output.with_name(DM_REFERENCE)), (archive, output)])
        _install(outputs)
    print(f"DM 动力学 URDF 与两阶段参数已回读验证 · {target}")
    if output.suffix == ".npz":
        print(f"保留独立重力、偏置和惯量 · {output}")
