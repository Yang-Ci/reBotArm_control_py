"""Dynamics 机器人模型模块 — 基于 Pinocchio 的动力学计算。

模型由 kinematics.robot_model 统一加载，此处只管理重力配置。
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import numpy as np
import pinocchio as pin

from ..kinematics.robot_model import _resolve_urdf, load_robot_model

EARTH_GRAVITY: tuple[float, float, float] = (0.0, 0.0, -9.81)
ZERO_GRAVITY: tuple[float, float, float] = (0.0, 0.0, 0.0)


@lru_cache(maxsize=1)
def _default_model(path: str, modified_ns: int, size: int) -> pin.Model:
    return load_robot_model(path)


def load_dynamics_model(urdf_path: str | Path | None = None) -> pin.Model:
    if urdf_path is not None:
        return load_robot_model(urdf_path)
    # Reuse only the current profile's model, including after a URDF refresh.
    path, _ = _resolve_urdf()
    stat = Path(path).stat()
    return _default_model(path, stat.st_mtime_ns, stat.st_size)


def get_default_gravity() -> np.ndarray:
    return np.array(EARTH_GRAVITY)


def set_gravity(model: pin.Model, gravity: tuple[float, float, float] | np.ndarray) -> None:
    g = np.asarray(gravity, dtype=float)
    model.gravity = pin.Motion(g)


def get_gravity(model: pin.Model) -> np.ndarray:
    g = model.gravity
    return np.array([g.linear.x, g.linear.y, g.linear.z])


def neutral_configuration(model: pin.Model | None = None) -> np.ndarray:
    if model is None:
        model = load_dynamics_model()
    return pin.neutral(model)


def create_data(model: pin.Model) -> pin.Data:
    return pin.Data(model)


def random_configuration(model: pin.Model | None = None) -> np.ndarray:
    if model is None:
        model = load_dynamics_model()
    return pin.randomConfiguration(model)
