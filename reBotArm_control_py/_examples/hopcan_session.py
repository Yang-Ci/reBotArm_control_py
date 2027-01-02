"""Stationary feedback checks and foreground Hopcan acquisition for B601 arms."""

from contextlib import ExitStack
import csv
from datetime import datetime
from hashlib import sha256
import io
import json
import re
import signal
import subprocess
import sys
import time

import numpy as np
import yaml

from .hopcan import ENV, JOINTS, PLAN_HASHES, STATIC_DIR, static_config, verified_bytes
from reBotArm_control_py.actuator import load_cfg
from reBotArm_control_py.trajectory.collision import CollisionChecker


class RestCheckFailed(RuntimeError):
    """Fresh disabled feedback failed the stillness check."""


class BatchRestCheckFailed(RestCheckFailed):
    """The collector completed but the post-run rest check failed."""


HEADER = ["timestamp"] + [prefix + name for prefix in ("", "t_", "dir_") for name in JOINTS]
PLAN_HEADER = ["order", "source_index"] + ["q_" + name for name in JOINTS]
TARGETS = set(range(1, 101))


def check_rest(history, *, report=False):
    """Check motion over the window, independent of each motor's absolute angle."""
    span = np.ptp(history, axis=0)

    def describe(j):
        label = "J7（夹爪）" if j == 6 else f"J{j+1}"
        return f"{label} 末次 {history[-1][j]:+.4f}°，波动 {span[j]:.4f}°"

    if report:
        for j in range(len(span)):
            print(describe(j), flush=True)
    bad = np.flatnonzero(span >= .25)
    if bad.size:
        details = "，".join(describe(j) for j in bad)
        raise RestCheckFailed(f"未停稳，七轴波动须小于 0.25°。{details}。已停止，请核对设备与承托。")


class Capture:
    """Use the exact channel, wire protocol and seven motors of the selected collector."""

    def __init__(self, args):
        self.arm = args.arm
        self.channel = args.channel
        self.baudrate = getattr(args, "baudrate", None)
        self.cfg = load_cfg(f"rebotarm_{self.arm}.yaml")
        if self.arm == "dm":
            expected = [(n, n + 16, "4340P" if n <= 3 else "4310") for n in range(1, 8)]
            actual = [(j.motor_id, j.feedback_id, j.model) for j in self.cfg["joints"]]
            if actual != expected or any(j.vendor != "damiao" for j in self.cfg["joints"]):
                raise ValueError("请核对 DM 七轴电机型号和反馈 ID，须与 Hopcan 的原装配置一致")
            self.transport = ["--transport", "serial", "--channel", self.channel,
                              "--baudrate", str(self.baudrate)]
        else:
            self.transport = ["--transport", "pcan", "--channel", self.channel]

    def check_disabled(self, *, report=False, entry=None):
        """Check seven fresh disabled motors, without enabling or writing zero points."""
        from motorbridge import Controller

        if entry is not None:
            guard = CollisionChecker(self.cfg["urdf_path"])
        dm = self.arm == "dm"
        if dm:
            from .rs_hand_guidance import check_dm_status
        motors, history = [], []
        hottest = 0.
        with ExitStack() as cleanup:
            bus = (Controller.from_dm_serial(self.channel, self.baudrate) if dm
                   else Controller(self.channel))
            cleanup.callback(bus.close)
            if dm:
                for j in self.cfg["joints"]:
                    motors.append(bus.add_damiao_motor(j.motor_id, j.feedback_id, j.model))
            else:
                for i in range(1, 8):
                    motor = bus.add_robstride_motor(i, 0xfd, "rs-06" if i <= 3 else "rs-00")
                    motors.append(motor)
                    cleanup.callback(motor.robstride_set_active_report, False)
                    motor.robstride_set_active_report(True)
            for _ in range(10):
                previous = [m.get_state_snapshot() for m in motors]
                if dm:
                    for motor in motors:
                        motor.request_feedback()
                deadline = time.monotonic() + .35
                while True:
                    batch = [m.get_state_snapshot() for m in motors]
                    if all(s and s.feedback_age_s < .05 and
                           (not p or s.feedback_sequence > p.feedback_sequence)
                           for s, p in zip(batch, previous)):
                        break
                    if time.monotonic() >= deadline:
                        raise RuntimeError("无法确认七轴新反馈和失能状态")
                    time.sleep(.002)
                angles = []
                for i, (motor, snapshot) in enumerate(zip(motors, batch), 1):
                    s = snapshot.state
                    if dm:
                        check_dm_status(self.cfg["joints"][i-1], s, False, False)
                        hottest = max(hottest, s.t_rotor)
                    elif (s.status_code != 0 or (s.arbitration_id & 0x3fffff) != i * 256 + 253
                          or s.fault_code or motor.robstride_get_fault_report()[0]):
                        raise RuntimeError(f"J{i} 状态、地址或故障异常，无法确认失能")
                    if not np.isfinite([s.pos, s.vel, s.torq, s.t_mos]).all() or s.t_mos <= 0:
                        raise RuntimeError(f"J{i} 反馈异常，温度 {s.t_mos} °C")
                    hottest = max(hottest, s.t_mos)
                    angles.append(np.degrees(s.pos))
                history.append(angles)
                time.sleep(.025)
        check_rest(history, report=report)
        if entry is not None and not guard.edge_clear(np.deg2rad(angles[:6]), entry):
            raise RuntimeError("从实测姿态到本批起点的路径存在模型碰撞，未启动采集器")
        print("确认七轴失能，角度 °", np.round(angles, 2), "温度 °C", [s.state.t_mos for s in batch])
        return hottest

    def wait_until_ready(self, *, entry=None):
        """Only retry heat automatically. Recheck all axes before enabling."""
        deadline = time.monotonic() + 600
        while True:
            hottest = self.check_disabled(entry=entry)
            if time.monotonic() >= deadline:
                raise RuntimeError("冷却等待超时，停止本轮采集")
            if hottest < 60:
                return
            print(f"最高温度 {hottest:g} °C，失能冷却中。低于 60°C 且复查通过后自动启动，请保持净空。", flush=True)
            time.sleep(10)

    def run_motion(self, folder, cmd, source, *, entry=None):
        # Both pinned dynamic splits start at zero.
        self.wait_until_ready(entry=np.zeros(6) if entry is None else entry)
        interrupted = False
        status = None

        def on_interrupt(*_):
            # The foreground child gets the same terminal SIGINT. Let its finally
            # block finish instead of subprocess.run killing it during the return.
            nonlocal interrupted
            interrupted = True

        # Write directly to disk so a terminal output error cannot close the
        # collector's stdout pipe during a move.
        log_path = folder / "collector.log"
        with log_path.open("xb") as log, log_path.open("rb") as monitor:
            previous = signal.signal(signal.SIGINT, on_interrupt)
            try:
                with subprocess.Popen(cmd, cwd=source, env=ENV, stdout=log, stderr=subprocess.STDOUT) as child:
                    while child.poll() is None:
                        print(monitor.read().decode("utf-8", errors="replace"), end="", flush=True)
                        time.sleep(.15)
                    print(monitor.read().decode("utf-8", errors="replace"), end="", flush=True)
                    status = child.wait()
            finally:
                signal.signal(signal.SIGINT, previous)
                try:
                    self.check_disabled()
                except RestCheckFailed as exc:
                    if status == 0 and not interrupted:
                        raise BatchRestCheckFailed(str(exc)) from exc
                    raise
        if interrupted or status:
            raise RuntimeError(f"本批中断或异常退出（{status}），保留原始记录，不继续运动")


def read_pairs(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream)
        if next(reader, None) != HEADER:
            raise ValueError(f"{path} 需要 Hopcan 六轴双向静态 CSV")
        data = np.asarray(list(reader), dtype=float)
    if len(data) == 0:
        return np.empty((0, 2, 19))
    if (data.ndim != 2 or data.shape[1] != 19 or len(data) % 2 or not np.isfinite(data).all()
            or not np.all(data[:, 13:].reshape(-1, 2, 6) == [[-1], [1]])):
        raise ValueError(f"{path} 记录不完整、非有限或双向顺序错误")
    return data.reshape(-1, 2, 19)


def accept_batch(rows, folder, accepted):
    # Raw CSV does not carry k. Upstream only prints k for completed/skipped pairs.
    log = (folder / "collector.log").read_text(encoding="utf-8")
    events = re.findall(r"^k=(\d+) (成对写入|dir=[^\n]*跳过整对)", log, re.M)
    successes = [int(k) for k, event in events if event == "成对写入"]
    pairs = read_pairs(folder / "raw.csv")
    if ("收到 Ctrl+C" in log or not re.search(r"^finish$", log, re.M)
            or [int(k) for k, _ in events] != list(range(len(rows)))
            or len(successes) != len(pairs) or f"[采集] 完成 {len(pairs)} 个位姿" not in log):
        raise ValueError("原脚本未完成本批或记录与日志不符")
    for k, pair in zip(successes, pairs):
        row = rows[k]
        pose = int(row["pose_id"])
        if pose in accepted:
            continue
        q = pair[:, 1:7]
        target = [float(row["q_" + name]) for name in JOINTS]
        if np.abs(q - target).max() >= .35 or np.abs(q[0] - q[1]).max() >= .06:
            print(f"跳过姿态 {pose}，实测与指令或双向角差过大")
            continue
        accepted[pose] = pair


def save_pairs(path, pairs):
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(HEADER)
        for pair in pairs:
            writer.writerows(pair)


def save_progress(work, accepted):
    save_pairs(work / "merged.csv", (accepted[k] for k in sorted(accepted)))
    missing = sorted(TARGETS - accepted.keys())
    (work / "missing.txt").write_text(" ".join(map(str, missing)))
    print(f"已采 {len(accepted)}/{len(TARGETS)} · 缺少 {len(missing)} 个，详见 missing.txt", flush=True)
    return missing


def checked_samples(folder, rows):
    """Bind a data-only checkpoint to the actual plan, ordered pairs and terminal log."""
    with (folder / "plan.csv").open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames != PLAN_HEADER or list(reader) != [
                {key: row[key] for key in PLAN_HEADER} for row in rows]:
            raise ValueError("本批 plan.csv 与静态采集路线不符")
    if not (folder / "collector.log").read_text(encoding="utf-8").rstrip().endswith("\nfinish"):
        raise ValueError("本批没有正常结束的采集日志")
    samples = {}
    accept_batch(rows, folder, samples)
    digests = {name: sha256((folder / name).read_bytes()).hexdigest()
               for name in ("plan.csv", "raw.csv", "collector.log")}
    return samples, digests


def save_samples_only(folder, rows, accepted, reason):
    """Persist verified samples without certifying that the arm was parked."""
    samples, digests = checked_samples(folder, rows)
    with (folder / "samples_only.json").open("x", encoding="utf-8") as f:
        json.dump(dict(postcheck_passed=False, reason=reason, sha256=digests,
                       pose_ids=sorted(samples)), f, ensure_ascii=False, indent=2)
        f.write("\n")
    for pose, pair in samples.items():
        accepted.setdefault(pose, pair)
    save_progress(folder.parent, accepted)
    print("已保存本批有效数据。下次续采跳过已收齐的批次。", flush=True)


def check_dm_path(points, urdf, *, stage):
    """Check command geometry only. POS_VEL axes need not move in perfect synchrony."""
    guard = CollisionChecker(urdf)
    joints = yaml.safe_load(static_config("dm"))["joints"][:6]
    lower, upper = (np.array([j[key] for j in joints]) for key in ("posmin", "posmax"))
    before = np.zeros(6)
    for i, point in enumerate(points):
        if (not np.isfinite(point).all() or np.any(point < np.maximum(guard.low, lower))
                or np.any(point > np.minimum(guard.high, upper))):
            raise ValueError(f"DM {stage} 指令 {i} 超出模型或采集器限位")
        if not guard.edge_clear(before, point):
            raise ValueError(f"DM {stage} 指令 {i} 或进入该点的插值路径存在模型碰撞")
        before = point
    print(f"DM {stage} · 指令及插值路径未检出模型碰撞。实机独立关节的运动路径可能不同。", flush=True)


class StaticPlan:
    """Snapshot exactly the targets the upstream collector will run, in collector order."""

    def __init__(self, capture):
        self.capture = capture
        arm = capture.arm
        self.path = STATIC_DIR / f"results/hardware_{arm}/{arm}_hw_static_plan.csv"
        raw = verified_bytes(self.path, PLAN_HASHES[arm])
        reader = csv.DictReader(io.StringIO(raw.decode("utf-8")))
        rows = sorted(reader, key=lambda r: int(r["order"]))
        if reader.fieldnames != PLAN_HEADER or len(rows) != (101 if arm == "dm" else 100):
            raise ValueError("意外的静态采样计划")
        self.identity = f"{PLAN_HASHES[arm]} {capture.channel}"
        if arm == "dm":
            self.identity += f" serial {capture.baudrate}"
            # Mirror Hopcan's np.linspace(..., dtype=int) default. Keep original order IDs
            # for diagnostics and dense one-based pose IDs for completion and resume.
            indices = np.linspace(0, len(rows) - 1, len(TARGETS), dtype=int)
            rows = [rows[i] for i in indices]
            text = io.StringIO()
            writer = csv.DictWriter(text, PLAN_HEADER, lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
            raw = text.getvalue().encode("utf-8")
        self.raw = raw
        self.rows = [dict(row, pose_id=str(i)) for i, row in enumerate(rows, 1)]
        q = np.array([[float(r["q_" + j]) for j in JOINTS] for r in rows])
        self.entry = q[0] + .10
        config = yaml.safe_load(static_config(arm))["joints"][:6]
        if arm == "dm":
            low, high = (np.array([j[key] for j in config]) for key in ("posmin", "posmax"))
            plus, minus = (np.clip(q + sign * .10, low + .06, high - .06) for sign in (1, -1))
            if np.any(plus - q < .03) or np.any(q - minus < .03):
                raise ValueError("DM 计划的双向预偏移量不足，未启动")
            self.entry = plus[0]
            self.commands = np.vstack([np.stack([plus, q, minus, q], axis=1).reshape(-1, 6),
                                       np.zeros(6)])

    def check(self):
        if self.capture.arm == "dm":
            print("DM · 原计划 101 个位置，按 Hopcan 默认抽取 100 个，含 order=93 的 J5 修正。")
            check_dm_path(self.commands, self.capture.cfg["urdf_path"], stage="静态双向采样及回零")
        else:
            print("Hopcan RS 100 个姿态 · order=32 和 order=81 的 J3 各增加 0.06 rad · 转场和回零插值峰速 0.40 rad/s，接近目标最高 0.30 rad/s")
            print("RS 净空提示 · 零位模型间隙约 0.79 mm，真机采集前请核实零位、双向接近和转场净空。")

    def run_collector(self, folder):
        plan = folder / "plan.csv"
        with plan.open("xb") as stream:
            stream.write(self.raw)
        cmd = [sys.executable, "src/rebot_arm_collect_data.py", "--model", self.capture.arm,
               *self.capture.transport, "--plan", str(plan), "--out", str(folder / "raw.csv")]
        if self.capture.arm == "dm":
            cmd.extend(["--max-poses", "0"])  # Already selected the same 100 rows above.
        self.capture.run_motion(folder, cmd, STATIC_DIR, entry=self.entry)

    def resume_samples(self, work):
        """Read only checkpointed batches. Never assume an orphaned raw CSV is complete."""
        if (work / "session.txt").read_text() != self.identity:
            raise ValueError("采集路线、机型或通信参数与原会话不一致，请新建会话，不要混用不同计划的采样数据")
        accepted = {}
        partial_batches = []
        for folder in sorted(work.iterdir()):
            partial = folder / "samples_only.json"
            if not partial.is_file() and not (folder / "complete").is_file():
                continue
            name = folder.name.split("_")[-1]
            if name != "base1" or (folder / "plan.csv").read_bytes() != self.raw:
                raise ValueError("批次与本次静态采样计划不一致")
            rows = self.rows
            if partial.is_file():
                info = json.loads(partial.read_text(encoding="utf-8"))
                samples, digests = checked_samples(folder, rows)
                if (info.get("postcheck_passed") is not False or info.get("sha256") != digests
                        or info.get("pose_ids") != sorted(samples)):
                    raise ValueError(f"{name} 采样文件与保存的记录不符")
                for pose, pair in samples.items():
                    accepted.setdefault(pose, pair)
                partial_batches.append(name)
            else:
                accept_batch(rows, folder, accepted)
        if partial_batches:
            print(f"已恢复历史批次 {', '.join(partial_batches)} 的有效样本。原批后复查记录保留。")
        return accepted

    def collect_round(self, work, accepted):
        """Run the pinned 100-pose plan once per invocation."""
        rows = self.rows
        folder = work / (datetime.now().strftime("%Y%m%d%H%M%S%f") + "_base1")
        folder.mkdir()
        try:
            self.run_collector(folder)
        except BatchRestCheckFailed as exc:
            save_samples_only(folder, rows, accepted, str(exc))
            raise
        accept_batch(rows, folder, accepted)
        (folder / "complete").touch()
        save_progress(work, accepted)

    def collect(self, work, resume, *, auto_real=False):
        if not resume:
            (work / "session.txt").write_text(self.identity)
        accepted = self.resume_samples(work)
        if accepted.keys() == TARGETS:
            return np.stack([accepted[k] for k in sorted(accepted)])
        print(f"仅适用原装空夹爪 B601-{self.capture.arm.upper()}。原脚本将使能七轴，夹爪归零，自动运动并尝试回零失能。")
        print("请核对零位和路线，固定底座，备好零位承托和独立防坠，检查线缆，清空全程及回程。")
        print("原脚本直接操作电机，不经过案例 11/12 的 SDK 温控和运动保护。")
        print("现场须有人值守急停。Ctrl+C 会尝试回零，不能替代硬件急停。续采须为同一台、同一配置。")
        print(f"{self.capture.channel} · 已采 {len(accepted)}/{len(TARGETS)} · 本次按 Hopcan 原顺序采集一轮 100 个姿态。")
        if not sys.stdin.isatty() or (not auto_real and input("现场就绪后输入 START 开始，其他输入暂停：").strip() != "START"):
            raise RuntimeError("采集已暂停")
        self.collect_round(work, accepted)
        if accepted.keys() != TARGETS:
            raise RuntimeError(f"本轮已结束，缺少姿态 {sorted(TARGETS - accepted.keys())}。"
                               f"已保存进度，检查后可用 --resume {work} 重跑原计划。")
        return np.stack([accepted[k] for k in sorted(accepted)])
