"""23-DoF topology & actuator SSOT loader (configs/robot_topology.yaml)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_TOPOLOGY_PATH = REPO_ROOT / "configs/robot_topology.yaml"
DEFAULT_NOMINAL_ACTUATORS_PATH = REPO_ROOT / "configs/actuators/nominal_actuators.yaml"


@dataclass(frozen=True)
class RobotTopology:
    real_names: tuple[str, ...]
    real_mjcf_names: tuple[str, ...]
    policy_names: tuple[str, ...]
    policy_mjcf_names: tuple[str, ...]
    real_to_policy_perm: np.ndarray  # policy_vec = real_vec[real_to_policy_perm]
    policy_to_real_perm: np.ndarray  # real_vec = policy_vec[policy_to_real_perm]
    soft_limits_policy: np.ndarray   # (23, 2) [lo, hi]
    default_pos_policy: np.ndarray   # (23,)
    actuator_types_policy: tuple[str, ...]
    mit_torque_limits_policy: np.ndarray  # (23,)
    external_gear_ratio: float

    def real_to_policy(self, real_vec: np.ndarray) -> np.ndarray:
        return real_vec[self.real_to_policy_perm]

    def policy_to_real(self, policy_vec: np.ndarray) -> np.ndarray:
        return policy_vec[self.policy_to_real_perm]

    def clamp_soft_limits(self, target_policy: np.ndarray) -> np.ndarray:
        return np.clip(target_policy, self.soft_limits_policy[:, 0], self.soft_limits_policy[:, 1])


def load_topology(
    topology_path: Path = DEFAULT_TOPOLOGY_PATH,
    nominal_path: Path = DEFAULT_NOMINAL_ACTUATORS_PATH,
) -> RobotTopology:
    topo: dict[str, Any] = yaml.safe_load(Path(topology_path).read_text(encoding="utf-8"))
    nom: dict[str, Any] = yaml.safe_load(Path(nominal_path).read_text(encoding="utf-8"))

    joints = sorted(topo["joints"], key=lambda j: int(j["real_idx"]))
    real_names = tuple(j["name"] for j in joints)
    real_mjcf = tuple(j["mjcf_name"] for j in joints)
    by_short = {j["name"]: j for j in joints}

    policy_names = tuple(topo["policy_joint_order"])
    policy_mjcf = tuple(by_short[n]["mjcf_name"] for n in policy_names)

    r2p = np.array([by_short[n]["real_idx"] for n in policy_names], dtype=np.int64)
    p2r = np.empty_like(r2p)
    for p_idx, r_idx in enumerate(r2p):
        p2r[r_idx] = p_idx

    soft_limits = np.array(
        [by_short[n]["soft_limit_rad"] for n in policy_names], dtype=np.float32
    )
    default_pos = np.array(
        [by_short[n]["default_pos_rad"] for n in policy_names], dtype=np.float32
    )
    act_types = tuple(by_short[n]["actuator"] for n in policy_names)
    torque_limits = np.array(
        [
            float(nom["actuators"][t]["mit_limits"]["t_max"])
            if t != "DSPOWER_SERVO"
            else float(nom["actuators"][t]["stall_torque_nm"])
            for t in act_types
        ],
        dtype=np.float32,
    )
    return RobotTopology(
        real_names=real_names,
        real_mjcf_names=real_mjcf,
        policy_names=policy_names,
        policy_mjcf_names=policy_mjcf,
        real_to_policy_perm=r2p,
        policy_to_real_perm=p2r,
        soft_limits_policy=soft_limits,
        default_pos_policy=default_pos,
        actuator_types_policy=act_types,
        mit_torque_limits_policy=torque_limits,
        external_gear_ratio=float(topo["robot"]["external_gear_ratio"]),
    )
