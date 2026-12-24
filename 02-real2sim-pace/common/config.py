"""SSOT configuration loader and calibration persistence for Pikachu V038 PACE."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import math
from pathlib import Path
from typing import Any, Sequence

import yaml

PACE_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = PACE_DIR.parent

TOPOLOGY_PATH = REPO_ROOT / "configs" / "robot_topology.yaml"
NOMINAL_ACTUATORS_PATH = REPO_ROOT / "configs" / "actuators" / "nominal_actuators.yaml"
IDENTIFIED_PACE_PATH = REPO_ROOT / "configs" / "actuators" / "identified_pace.yaml"
PACE_CFG_PATH = PACE_DIR / "configs" / "pace_v038.yaml"
CALIBRATION_PATH = PACE_DIR / "configs" / "joint_calibration.yaml"


@dataclass
class JointCalibration:
    """Calibration state for one joint (direction + stop-based mechanical zero offset)."""

    direction: int = 1
    external_ratio: float = 1.0
    calibration_mode: str = "fixture_zero"
    ref_stop_name: str = ""
    ref_urdf_rad: float = 0.0
    motor_at_ref_rad: float = 0.0
    motor_zero_rad: float = 0.0
    hardware_zero_written: bool = False
    verified_direction: bool = False
    verified_zero: bool = False
    calibrated_at: str | None = None
    note: str = ""

    @property
    def is_verified(self) -> bool:
        return bool(self.verified_direction and self.verified_zero)

    def to_dict(self) -> dict[str, Any]:
        return {
            "direction": int(self.direction),
            "external_ratio": float(self.external_ratio),
            "calibration_mode": str(self.calibration_mode),
            "ref_stop_name": str(self.ref_stop_name),
            "ref_urdf_rad": round(float(self.ref_urdf_rad), 6),
            "motor_at_ref_rad": round(float(self.motor_at_ref_rad), 6),
            "motor_zero_rad": round(float(self.motor_zero_rad), 6),
            "hardware_zero_written": bool(self.hardware_zero_written),
            "verified_direction": bool(self.verified_direction),
            "verified_zero": bool(self.verified_zero),
            "calibrated_at": self.calibrated_at,
            "note": str(self.note),
        }


@dataclass(frozen=True)
class MitLimits:
    p_max: float
    v_max: float
    t_max: float
    kp_max: float = 500.0
    kd_max: float = 5.0


@dataclass(frozen=True)
class JointRecord:
    """Unified SSOT specification for one Pikachu V038 joint."""

    real_idx: int
    name: str
    mjcf_name: str
    group: str
    bus: str
    channel: int
    actuator: str
    tx_id: int | None
    rx_id: int | None
    servo_id: int | None
    mit_limits: MitLimits | None
    xml_axis: tuple[int, int, int]
    positive_motion_zh: str
    xml_range_rad: tuple[float, float]
    safe_range_rad: tuple[float, float]
    chirp_center_rad: float
    chirp_amp_rad: float
    twin_l3_amp_rad: float
    chirp_freq_hz: tuple[float, float]
    test_kp: float
    test_kd: float
    test_torque_nm: float
    test_vel_rad_s: float
    default_pos_rad: float
    recommended_cal_method: str
    recommended_ref_urdf_rad: float
    cal_guide_zh: str
    calibration: JointCalibration

    @property
    def is_dm_motor(self) -> bool:
        return self.tx_id is not None and self.actuator.startswith("DM")

    @property
    def id_label(self) -> str:
        if self.tx_id is not None and self.rx_id is not None:
            return f"0x{self.tx_id:02X}/0x{self.rx_id:02X}"
        if self.servo_id is not None:
            return f"SERVO#{self.servo_id}"
        return "-"

    @property
    def xml_range_deg(self) -> tuple[float, float]:
        return (math.degrees(self.xml_range_rad[0]), math.degrees(self.xml_range_rad[1]))

    @property
    def safe_range_deg(self) -> tuple[float, float]:
        return (math.degrees(self.safe_range_rad[0]), math.degrees(self.safe_range_rad[1]))

    @property
    def chirp_center_deg(self) -> float:
        return math.degrees(self.chirp_center_rad)

    @property
    def chirp_amp_deg(self) -> float:
        return math.degrees(self.chirp_amp_rad)


@dataclass(frozen=True)
class PaceWorkspaceConfig:
    topology: dict[str, Any]
    nominal_actuators: dict[str, Any]
    pace_cfg: dict[str, Any]
    calibration_raw: dict[str, Any]
    joints: tuple[JointRecord, ...]
    by_name: dict[str, JointRecord]
    by_mjcf: dict[str, JointRecord]
    by_tx_id: dict[int, JointRecord]

    @property
    def runtime(self) -> dict[str, Any]:
        return self.pace_cfg["runtime"]

    @property
    def safety(self) -> dict[str, Any]:
        return self.pace_cfg["safety"]

    @property
    def stages(self) -> dict[str, Any]:
        return self.pace_cfg["stages"]

    @property
    def groups(self) -> dict[str, list[str]]:
        return self.pace_cfg["groups"]

    @property
    def buses(self) -> dict[str, Any]:
        return self.topology["buses"]

    def get_joint(self, key: str | int) -> JointRecord:
        if isinstance(key, int):
            if key in self.by_tx_id:
                return self.by_tx_id[key]
            raise KeyError(f"Unknown tx_id: 0x{key:02X}")
        raw = str(key).strip()
        if raw in self.by_name:
            return self.by_name[raw]
        if raw in self.by_mjcf:
            return self.by_mjcf[raw]
        # Accept hex ID like "0x11" or "11"
        low = raw.lower()
        try:
            hex_val = int(low, 16) if (low.startswith("0x") or len(low) == 2) else -1
            if hex_val in self.by_tx_id:
                return self.by_tx_id[hex_val]
        except ValueError:
            pass
        raise KeyError(f"未找到关节标识: {key!r}")

    def resolve_joints(
        self,
        *,
        group: str | None = None,
        joints: Sequence[str] | None = None,
        dm_only: bool = False,
    ) -> list[JointRecord]:
        out: list[JointRecord] = []
        seen: set[str] = set()
        if joints:
            for item in joints:
                for token in str(item).split(","):
                    tok = token.strip()
                    if not tok:
                        continue
                    if tok in self.groups:
                        for name in self.groups[tok]:
                            j = self.get_joint(name)
                            if j.name not in seen:
                                seen.add(j.name)
                                out.append(j)
                    else:
                        j = self.get_joint(tok)
                        if j.name not in seen:
                            seen.add(j.name)
                            out.append(j)
        elif group:
            if group not in self.groups:
                raise KeyError(f"未知关节组: {group!r}，可选: {sorted(self.groups.keys())}")
            for name in self.groups[group]:
                j = self.get_joint(name)
                if j.name not in seen:
                    seen.add(j.name)
                    out.append(j)
        else:
            out = list(self.joints)

        if dm_only:
            out = [j for j in out if j.is_dm_motor]
        return out


def load_pace_config(
    *,
    topology_path: Path = TOPOLOGY_PATH,
    nominal_path: Path = NOMINAL_ACTUATORS_PATH,
    pace_cfg_path: Path = PACE_CFG_PATH,
    calibration_path: Path = CALIBRATION_PATH,
) -> PaceWorkspaceConfig:
    """Load and cross-validate all 4 SSOT YAML files."""
    topo = yaml.safe_load(topology_path.read_text(encoding="utf-8"))
    nom = yaml.safe_load(nominal_path.read_text(encoding="utf-8"))["actuators"]
    pace = yaml.safe_load(pace_cfg_path.read_text(encoding="utf-8"))
    cal_raw = yaml.safe_load(calibration_path.read_text(encoding="utf-8"))

    pace_joints = pace["joints"]
    cal_joints = cal_raw.get("joints", {})

    records: list[JointRecord] = []
    by_name: dict[str, JointRecord] = {}
    by_mjcf: dict[str, JointRecord] = {}
    by_tx_id: dict[int, JointRecord] = {}

    for item in topo["joints"]:
        name = str(item["name"])
        if name not in pace_joints:
            raise ValueError(f"pace_v038.yaml 缺少关节定义: {name}")
        pj = pace_joints[name]
        mjcf_name = str(item.get("mjcf_name") or pj["mjcf_name"])
        if mjcf_name != pj["mjcf_name"]:
            raise ValueError(
                f"关节 {name} 的 mjcf_name 不一致: topology={mjcf_name} vs pace={pj['mjcf_name']}"
            )

        act_name = str(item["actuator"])
        act_spec = nom[act_name]
        mit_raw = act_spec.get("mit_limits")
        mit_limits = (
            MitLimits(
                p_max=float(mit_raw["p_max"]),
                v_max=float(mit_raw["v_max"]),
                t_max=float(mit_raw["t_max"]),
                kp_max=float(mit_raw["kp_range"][1]),
                kd_max=float(mit_raw["kd_range"][1]),
            )
            if mit_raw is not None
            else None
        )

        cdict = cal_joints.get(name, {})
        direction = int(cdict.get("direction", item.get("direction", 1)))
        if direction not in (-1, 1):
            raise ValueError(f"关节 {name} 的 direction 必须为 +1 或 -1，收到 {direction}")

        external_ratio = float(
            item.get("external_ratio", topo.get("robot", {}).get("external_gear_ratio", 1.0))
        )
        if not math.isfinite(external_ratio) or external_ratio <= 0.0:
            raise ValueError(f"关节 {name} 的 external_ratio 必须为正数，收到 {external_ratio}")

        cal = JointCalibration(
            direction=direction,
            external_ratio=external_ratio,
            calibration_mode=str(cdict.get("calibration_mode", pj["recommended_cal_method"])),
            ref_stop_name=str(cdict.get("ref_stop_name", "")),
            ref_urdf_rad=float(
                cdict.get("ref_urdf_rad", math.radians(float(pj["recommended_ref_urdf_deg"])))
            ),
            motor_at_ref_rad=float(cdict.get("motor_at_ref_rad", 0.0)),
            motor_zero_rad=float(cdict.get("motor_zero_rad", item.get("zero_offset_rad", 0.0))),
            hardware_zero_written=bool(cdict.get("hardware_zero_written", False)),
            verified_direction=bool(cdict.get("verified_direction", False)),
            verified_zero=bool(cdict.get("verified_zero", False)),
            calibrated_at=cdict.get("calibrated_at"),
            note=str(cdict.get("note", "")),
        )

        xml_lo_deg, xml_hi_deg = pj["xml_range_deg"]
        sync_to_xml = bool(pace.get("safety", {}).get("sync_safe_limits_to_xml", False))
        safe_lo_deg, safe_hi_deg = (xml_lo_deg, xml_hi_deg) if sync_to_xml else pj["safe_range_deg"]
        if not (xml_lo_deg <= safe_lo_deg < safe_hi_deg <= xml_hi_deg + 1e-6):
            raise ValueError(
                f"关节 {name} 的 safe_range_deg={pj['safe_range_deg']} 超出 xml_range_deg={pj['xml_range_deg']}"
            )

        rec = JointRecord(
            real_idx=int(item["real_idx"]),
            name=name,
            mjcf_name=mjcf_name,
            group=str(item["group"]),
            bus=str(item["bus"]),
            channel=int(item.get("channel", topo["buses"].get(str(item["bus"]), {}).get("channel", 0))),
            actuator=act_name,
            tx_id=int(item["tx_id"]) if "tx_id" in item else None,
            rx_id=int(item["rx_id"]) if "rx_id" in item else None,
            servo_id=int(item["servo_id"]) if "servo_id" in item else None,
            mit_limits=mit_limits,
            xml_axis=tuple(int(v) for v in pj["xml_axis"]),  # type: ignore[arg-type]
            positive_motion_zh=str(pj["positive_motion_zh"]),
            xml_range_rad=(math.radians(float(xml_lo_deg)), math.radians(float(xml_hi_deg))),
            safe_range_rad=(math.radians(float(safe_lo_deg)), math.radians(float(safe_hi_deg))),
            chirp_center_rad=math.radians(float(pj["chirp_center_deg"])),
            chirp_amp_rad=math.radians(float(pj["chirp_amp_deg"])),
            twin_l3_amp_rad=math.radians(float(pj.get("twin_l3_amp_deg", pj["chirp_amp_deg"]))),
            chirp_freq_hz=(float(pj["chirp_freq_hz"][0]), float(pj["chirp_freq_hz"][1])),
            test_kp=float(pj["test_kp"]),
            test_kd=float(pj["test_kd"]),
            test_torque_nm=float(pj["test_torque_nm"]),
            test_vel_rad_s=float(pj["test_vel_rad_s"]),
            default_pos_rad=float(item.get("default_pos_rad", 0.0)),
            recommended_cal_method=str(pj["recommended_cal_method"]),
            recommended_ref_urdf_rad=math.radians(float(pj["recommended_ref_urdf_deg"])),
            cal_guide_zh=str(pj["cal_guide_zh"]),
            calibration=cal,
        )
        records.append(rec)
        by_name[name] = rec
        by_mjcf[mjcf_name] = rec
        if rec.tx_id is not None:
            by_tx_id[rec.tx_id] = rec

    return PaceWorkspaceConfig(
        topology=topo,
        nominal_actuators=nom,
        pace_cfg=pace,
        calibration_raw=cal_raw,
        joints=tuple(records),
        by_name=by_name,
        by_mjcf=by_mjcf,
        by_tx_id=by_tx_id,
    )


def save_calibration_file(
    cfg: PaceWorkspaceConfig,
    *,
    calibration_path: Path = CALIBRATION_PATH,
    notes: str | None = None,
) -> Path:
    """Persist current calibration states cleanly to joint_calibration.yaml."""
    now_str = datetime.now(timezone.utc).astimezone().strftime("%Y-%m-%d %H:%M:%S %z")
    payload = {
        "metadata": {
            "robot_model": cfg.pace_cfg.get("robot_model", "pikachu_v038"),
            "schema_version": 1,
            "last_updated": now_str,
            "notes": notes
            if notes is not None
            else cfg.calibration_raw.get("metadata", {}).get("notes", ""),
        },
        "joints": {j.name: j.calibration.to_dict() for j in cfg.joints},
    }
    header = (
        "# =============================================================================\n"
        "# Pikachu V038 23-DoF 实机关节方向与机械限位偏置零点标定档案\n"
        "# 公式: q_robot = direction * (q_motor - motor_zero_rad)\n"
        "#       motor_zero_rad = motor_at_ref_rad - direction * ref_urdf_rad\n"
        "# =============================================================================\n\n"
    )
    calibration_path.parent.mkdir(parents=True, exist_ok=True)
    calibration_path.write_text(
        header + yaml.safe_dump(payload, allow_unicode=True, sort_keys=False),
        encoding="utf-8",
    )
    return calibration_path


def sync_calibration_to_topology(
    cfg: PaceWorkspaceConfig,
    *,
    topology_path: Path = TOPOLOGY_PATH,
) -> int:
    """Sync verified direction & motor_zero_rad back to configs/robot_topology.yaml.

    Preserves file formatting by targeted line-wise replacement of each verified joint's
    `direction:` and `zero_offset_rad:` fields.
    """
    import re

    text = topology_path.read_text(encoding="utf-8")
    updated = 0
    lines = text.splitlines(keepends=True)
    new_lines: list[str] = []
    for line in lines:
        matched_joint: JointRecord | None = None
        for j in cfg.joints:
            if f'name: "{j.name}"' in line and j.calibration.is_verified:
                matched_joint = j
                break
        if matched_joint is not None:
            cal = matched_joint.calibration
            line = re.sub(r"direction:\s*-?\d+", f"direction: {int(cal.direction)}", line)
            line = re.sub(
                r"zero_offset_rad:\s*-?\d+(?:\.\d+)?",
                f"zero_offset_rad: {cal.motor_zero_rad:.6f}",
                line,
            )
            updated += 1
        new_lines.append(line)
    topology_path.write_text("".join(new_lines), encoding="utf-8")
    return updated
