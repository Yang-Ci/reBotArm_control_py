"""Private support for the numbered B601 scripts in the source tree."""
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
EXAMPLE_DIR = PROJECT_ROOT / "example"

# Default two-stage exports shared by identification (13) and calibration (14/15).
IDENTIFIED_URDFS = {
    arm: PROJECT_ROOT / "calibration" / arm / f"ReBot_Arm_{arm.upper()}_identified.urdf"
    for arm in ("rs", "dm")
}
