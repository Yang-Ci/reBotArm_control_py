"""Pinned B601 inputs shared by both stages of Hopcan identification."""
from hashlib import sha256
import os
import xml.etree.ElementTree as ET

from . import PROJECT_ROOT


REVISION = "b7fda9b10dbfb496b41e1b132d32cc1034b23375"
STATIC_DIR = PROJECT_ROOT / "third_party/hopcan_static"
RS_CONFIG = "config/rebotRS.yaml"
RS_URDF = "reBot-B601-RS_fixend/urdf/ReBot_Arm_RS_sim.urdf"
DM_CONFIG = "config/rebotDM.yaml"
DM_URDF = "reBot-B601_DM_fixend/urdf/reBot-DevArm_fixend.urdf"
DM_STATIC_CONFIG_HASH = "8d330ec1b5d5958f324f68e3c24ad0867ff04b303e036873c00102660a667862"
CONFIGS = {"dm": DM_CONFIG, "rs": RS_CONFIG}
PLAN_HASHES = {
    "rs": "add9aeba27664039c5c1b951d15795283753c4234bbc596b703e65466ab3963e",
    "dm": "08f57187ccf783ef27912d9b3f05bdcd34c6a6437713f2152c836020cc24bd98",
}
DM_FILES = {
    DM_CONFIG: "578d4e0d6c60c6931bf6ac83f30ee59f8e768ddf79c542a4cacc602718f83326",
    DM_URDF: "175429e1f9eac2340b58fba1ebf08c117e5add841c4e5ce19df3dfa3a70b0a06",
}
RS_FILES = {
    RS_CONFIG: "107c76dc19ebe0425e0dccc56ace257e68328e44f973b55537cbb5a00ec5112a",
    RS_URDF: "aa8956b07cabd7755e4fd02c26baa0345ad073012c1c76068bc4893ae3a91563",
}


JOINTS = [f"joint{i}" for i in range(1, 7)]
ENV = dict(os.environ, MPLBACKEND="Agg", OPENBLAS_NUM_THREADS="1", PYTHONUNBUFFERED="1",
           PYTHONDONTWRITEBYTECODE="1", PYTHONIOENCODING="utf-8")


def verified_bytes(path, expected):
    raw = path.read_bytes() if path.is_file() else b""
    if sha256(raw).hexdigest() != expected:
        if STATIC_DIR in path.parents:
            raise ValueError(f"静态文件缺失或 SHA-256 校验失败 · {path}。"
                             f"请核对本仓库 third_party/hopcan_static 与 Hopcan {REVISION[:7]}。")
        raise ValueError(f"文件缺失或 SHA-256 校验失败 · {path}。请核对 hopcan/Parameter-Identification "
                         f"的 main 分支（{REVISION[:7]}）和 --hopcan-dir 路径，参见 docs/b601_hardware_zh.md 示例 13。")
    return raw


def static_config(arm):
    # The bundled DM YAML has trailing spaces stripped. Its settings match the upstream file.
    key = CONFIGS[arm]
    digest = DM_STATIC_CONFIG_HASH if arm == "dm" else RS_FILES[key]
    return verified_bytes(STATIC_DIR / key, digest)


def fixed_template(directory):
    """Use Hopcan's six-axis CAD data without requiring its external mesh tree."""
    root = ET.fromstring(verified_bytes(directory / RS_URDF, RS_FILES[RS_URDF]))
    for material in root.findall("material"):
        root.remove(material)
    for link in root.findall("link"):
        for shape in link.findall("visual") + link.findall("collision"):
            link.remove(shape)
    return ET.tostring(root, encoding="unicode")
