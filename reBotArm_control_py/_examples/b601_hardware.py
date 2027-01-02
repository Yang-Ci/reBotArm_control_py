"""Share B601 hardware and calibration selection across examples 13–18."""
from hashlib import sha256
from pathlib import Path
import xml.etree.ElementTree as ET

from reBotArm_control_py._resources import hardware_config_path
from reBotArm_control_py.actuator import load_cfg
from reBotArm_control_py.dynamics.motion import MotionDynamics
from reBotArm_control_py.dynamics.rs_urdf import TAG


def hardware_options(parser):
    machine = parser.add_mutually_exclusive_group()
    machine.add_argument("--arm", choices=("rs", "dm"), help="临时覆盖 config/rebotarm.yaml 选择的机型")
    machine.add_argument("--config", help="临时指定本仓库的硬件 YAML 文件")


def resolve_hardware(arm=None, config=None):
    """Resolve the selector once. Never infer the variant from a filename."""
    if arm:
        path = hardware_config_path(f"rebotarm_{arm}.yaml")
    elif config is not None:
        path = Path(config).expanduser()
        path = path.resolve() if path.is_file() else hardware_config_path(path)
    else:
        path = hardware_config_path()
    cfg = load_cfg(str(path))
    variant = {"gripper_end": "rs", "end_link": "dm"}.get(cfg["end_effector_frame"])
    if variant is None or (arm and arm != variant):
        raise ValueError(f"请使用匹配机型的 B601 硬件配置，当前文件 {path}")
    # Explicit --config retains its custom rate. Standard selection matches --arm.
    rate = cfg["rate"] if config is not None else {"rs": 250., "dm": 200.}[variant]
    return variant, str(path), cfg, rate


def _base_model(path, digest):
    """Both files passed the SDK parser. Compare everything except the ripple and its checksum."""
    with path.open("rb") as stream:
        raw = stream.read(1024 * 1024 + 1)
    if sha256(raw).hexdigest() != digest:
        raise ValueError(f"校验时文件已变化 {path}")
    root = ET.fromstring(raw)
    for joint in root.findall("joint"):
        for tag in joint.findall("torque_ripple"):
            joint.remove(tag)
    for element in root.findall(TAG):
        element.attrib.pop("sha256", None)
    return ET.canonicalize(ET.tostring(root, encoding="unicode"), strip_text=True), raw


def verify_calibration_source(identified, calibrated, ctrl):
    """A valid model/profile pair can still belong to an earlier identification run."""
    base = MotionDynamics(ctrl._model, identified)
    model, data = _base_model(calibrated, ctrl.dynamics.urdf_sha256)
    if model != _base_model(identified, base.urdf_sha256)[0]:
        raise ValueError(f"标定模型与 {identified} 不一致，不会合并不同批次的参数")
    return base.urdf_sha256, data
