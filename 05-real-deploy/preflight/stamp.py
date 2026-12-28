"""SHA-256 preflight pass stamp (`05-real-deploy/preflight/preflight_pass.json`).

Any modification to topology, actuator specs, safety rules, calibration, scene.xml,
policy_meta.yaml, or any of the 4 ONNX models automatically invalidates the stamp.
"""

from __future__ import annotations

from datetime import datetime
import hashlib
import json
from pathlib import Path
from typing import Any

import yaml

from runtime._paths import DEPLOY_DIR, REPO_ROOT
from runtime.config import DeployConfig, load_deploy_config

STAMP_PATH = DEPLOY_DIR / "preflight" / "preflight_pass.json"


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def compute_tracked_hashes(cfg: DeployConfig) -> dict[str, str]:
    meta_path = cfg.bundle_dir / "policy_meta.yaml"
    meta: dict[str, Any] = (
        yaml.safe_load(meta_path.read_text(encoding="utf-8")) or {}
        if meta_path.is_file()
        else {}
    )
    scene_rel = meta.get("scene_xml", "scene.xml")
    ctrls = meta.get("controllers", {}) if isinstance(meta.get("controllers"), dict) else {}

    def _ctrl_path(name: str) -> Path:
        rel = ctrls.get(name, {}).get("onnx_path", f"models/{name}.onnx")
        return (cfg.bundle_dir / rel).resolve()

    tracked = [
        REPO_ROOT / "configs" / "robot_topology.yaml",
        REPO_ROOT / "configs" / "actuators" / "nominal_actuators.yaml",
        REPO_ROOT / "configs" / "deploy" / "deploy_safety.yaml",
        REPO_ROOT / "02-real2sim-pace" / "configs" / "joint_calibration.yaml",
        REPO_ROOT / "digital_twin" / "configs" / "real2twin_mapping.yaml",
        meta_path,
        (cfg.bundle_dir / scene_rel).resolve(),
        _ctrl_path("biped"),
        _ctrl_path("crawl"),
        _ctrl_path("transition_down"),
        _ctrl_path("transition_up"),
    ]
    hashes: dict[str, str] = {}
    for p in tracked:
        rel = str(p.resolve().relative_to(REPO_ROOT.resolve()))
        hashes[rel] = _sha256(p) if p.is_file() else "MISSING"
    return hashes


def incomplete_stages(stages: dict[str, dict[str, Any]]) -> list[str]:
    """Only optional manual checks can be recorded as explicitly skipped."""
    missing = []
    for name in ("L0", "L1", "L2", "L3"):
        row = stages.get(name, {})
        if row.get("passed") is True and not row.get("skipped"):
            continue
        if name in ("L1", "L2") and row.get("passed") is False and row.get("skipped") is True:
            continue
        missing.append(name)
    return missing


def write_stamp(
    cfg: DeployConfig | None = None,
    *,
    stages: dict[str, dict[str, Any]],
    stamp_path: Path = STAMP_PATH,
    notes: str = "",
) -> dict[str, Any]:
    cfg = cfg or load_deploy_config()
    payload = {
        "schema_version": 1,
        "generated_at": datetime.now().isoformat(timespec="seconds"),
        "bundle_id": cfg.bundle_id,
        "pace_version": cfg.pace_version,
        "stages": stages,
        "all_required_passed": not incomplete_stages(stages),
        "hashes": compute_tracked_hashes(cfg),
        "notes": notes,
    }
    stamp_path.parent.mkdir(parents=True, exist_ok=True)
    stamp_path.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
    return payload


def verify_stamp(
    cfg: DeployConfig | None = None,
    *,
    stamp_path: Path = STAMP_PATH,
    require_all_stages: bool = True,
) -> tuple[bool, dict[str, Any]]:
    cfg = cfg or load_deploy_config()
    if not stamp_path.is_file():
        return False, {"reason": f"未找到签章文件 {stamp_path.name}"}
    try:
        doc = json.loads(stamp_path.read_text(encoding="utf-8"))
    except Exception as exc:
        return False, {"reason": f"签章文件损坏: {exc}"}

    current = compute_tracked_hashes(cfg)
    saved = doc.get("hashes", {})
    mismatched = [k for k, v in current.items() if saved.get(k) != v]
    if mismatched:
        return False, {
            "reason": f"配置或模型已被改动，签章失效: {', '.join(mismatched[:4])}",
            "mismatched": mismatched,
            "stamp": doc,
        }
    failed = incomplete_stages(doc.get("stages", {}))
    if require_all_stages and (failed or not doc.get("all_required_passed")):
        return False, {
            "reason": f"尚有未通过阶段: {', '.join(failed)}",
            "failed_stages": failed,
            "stamp": doc,
        }
    return True, {"reason": "OK", "stamp": doc}
