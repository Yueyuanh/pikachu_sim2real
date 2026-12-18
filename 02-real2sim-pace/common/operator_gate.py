"""A fresh on-site record is mandatory before opening the motion acquisition path."""
from datetime import datetime, timezone
from pathlib import Path
import yaml

REQUIRED_CHECKS = (
    "torso_rigidly_supported", "passive_joints_fixed_at_chirp_centers",
    "physical_estop_tested", "motor_watchdog_tested", "normal_disable_supported",
    "workspace_and_cables_clear", "digital_twin_acceptance_reviewed",
)


def validate_operator_record(path: Path | None):
    if path is None:
        raise ValueError("实机采集需 --safety-record；请先完成现场检查记录")
    record = yaml.safe_load(path.read_text())
    checked = datetime.fromisoformat(str(record["checked_at"]))
    if checked.tzinfo is None or not 0 <= (datetime.now(timezone.utc) - checked).total_seconds() <= 86400:
        raise ValueError("安全检查记录须包含时区，并在最近 24 小时内完成")
    if not str(record.get("operator", "")).strip():
        raise ValueError("安全记录缺少现场操作人")
    missing = [k for k in REQUIRED_CHECKS if record.get(k) is not True]
    if missing:
        raise ValueError(f"现场检查尚未完成：{missing}")
    return record
