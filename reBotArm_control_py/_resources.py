"""Resolve the same relative assets in a checkout, editable install or wheel."""
from functools import lru_cache
from pathlib import Path

import yaml

_PACKAGE = Path(__file__).resolve().parent
ASSETS = _PACKAGE / "_assets"
if not ASSETS.is_dir():
    ASSETS = _PACKAGE.parent


@lru_cache(maxsize=8)
def _parse_yaml(text: str) -> dict:
    # Key the cache by content: RS and DM selectors can have identical size
    # and timestamps, including two writes in a single filesystem clock tick.
    data = yaml.safe_load(text) or {}
    if not isinstance(data, dict):
        raise ValueError("Expected a YAML mapping")
    return data


def hardware_config_path(hw_yaml: str | Path | None = None) -> Path:
    """Resolve both explicit hardware profiles and the common YAML selector."""
    config_dir = ASSETS / "config"
    if hw_yaml is None:
        selector = config_dir / "rebotarm.yaml"
        hw_yaml = _parse_yaml(selector.read_text(encoding="utf-8")).get("hardware_yaml")
        if not hw_yaml:
            raise ValueError("hardware_yaml not set in rebotarm.yaml")
    path = config_dir / hw_yaml
    if not path.is_file():
        raise FileNotFoundError(f"Hardware config not found: {path}")
    return path


def hardware_config(hw_yaml: str | Path | None = None) -> dict:
    """Read-only cached source mapping. Copy before exposing any mutable data."""
    path = hardware_config_path(hw_yaml)
    return _parse_yaml(path.read_text(encoding="utf-8"))
