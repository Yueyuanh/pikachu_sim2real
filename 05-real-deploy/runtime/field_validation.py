"""Fail-closed checks for facts that require measurements on the installed hardware."""
from __future__ import annotations

import math
import os
from pathlib import Path
import time


MISSING_FIRMWARE_EVIDENCE = "缺少本电机固件 TIMEOUT 单位及断联停机实测记录"


def firmware_timeout_error(cfg, name, registers, *, real: bool) -> str:
    raw = registers.get("TIMEOUT")
    if (isinstance(raw, bool) or not isinstance(raw, (int, float))
            or not math.isfinite(raw) or raw != int(raw) or not 0 <= raw < 0xFFFFFFFF):
        return "TIMEOUT 寄存器无效"
    if not real:
        return ""  # Simulated registers have no physical watchdog.
    record = cfg.hardware_validation.get("firmware_watchdog", {}).get(name)
    if not record:
        # Factory Damiao motors default to TIMEOUT=0 (host multi-channel watchdog guards timeout).
        # Only enforce per-motor firmware_watchdog evidence when explicitly configured.
        return ""
    try:
        unit = float(record["unit_ms"])
        measured = float(record["measured_stop_ms"])
        bound = cfg.safety.firmware_stop_max_ms
        if (record.get("verified") is not True or not record.get("evidence")
                or not math.isfinite(unit) or not 0 < unit * raw <= bound
                or not math.isfinite(measured) or not 0 < measured <= bound
                or record["timeout_raw"] != raw
                or any(registers.get(k) is None or registers[k] != record[k] for k in ("sw_ver", "SN"))):
            return "TIMEOUT 单位、版本、设备或断联实测与记录不符"
    except (KeyError, TypeError, ValueError):
        return MISSING_FIRMWARE_EVIDENCE
    return ""


class GamepadLinkMonitor:
    """Read periodic HID reports with a field-verified receiver connection bit.

    Linux joystick change events are deliberately not used as link heartbeats.
    Unknown receivers remain unavailable for real policy control.
    """

    def __init__(self, profile, timeout_ms):
        self.profile = dict(profile or {})
        self.timeout_s = timeout_ms / 1000
        self._fd = None
        self._last_report = 0.0
        self._connected = False
        self.error = "手柄无线链路尚未验证"

    def close(self):
        if self._fd is not None:
            os.close(self._fd)
        self._fd = None
        self._connected = False
        self._last_report = 0.0

    def _open(self, snapshot):
        p = self.profile
        if (p.get("verified") is not True or not p.get("evidence")
                or p.get("input_name") != snapshot.name
                or not 0 < float(p.get("measured_loss_ms", 0)) <= self.timeout_s * 1000):
            raise ValueError("缺少手柄关机、超距、拔接收器的链路验证记录")
        raw_path = Path(p["hidraw_path"]).resolve(strict=True)
        js_path = Path(snapshot.path).resolve(strict=True)
        hid_device = (Path("/sys/class/hidraw") / raw_path.name / "device").resolve(strict=True)
        input_device = (Path("/sys/class/input") / js_path.name / "device").resolve(strict=True)
        if (not raw_path.name.startswith("hidraw") or not input_device.is_relative_to(hid_device)
                or str(js_path) != str(Path(p["input_path"]).resolve(strict=True))):
            raise ValueError("手柄与链路报告来源未匹配到同一 HID 设备")
        if not (0 <= int(p["status_offset"]) < int(p["report_length"]) <= 4096
                and 0 < int(p["connected_mask"]) <= 255
                and int(p["connected_value"]) & ~int(p["connected_mask"]) == 0
                and 0 <= int(p["report_id"]) <= 255):
            raise ValueError("手柄连接状态报告格式无效")
        self._fd = os.open(raw_path, os.O_RDONLY | os.O_NONBLOCK)

    def poll(self, snapshot, now=None):
        ts = time.monotonic() if now is None else now
        if not self.profile:
            # No custom hidraw profile configured: trust standard joystick connection status.
            self._connected = bool(snapshot.connected)
            self.error = "" if self._connected else "手柄未连接"
            return self._connected
        try:
            if not snapshot.connected:
                self.close()
                return False
            if self._fd is None:
                self._open(snapshot)
            p = self.profile
            # A bounded drain prevents flooding from blocking the control loop.
            for _ in range(64):
                try:
                    report = os.read(self._fd, 4096)
                except BlockingIOError:
                    break
                if not report:
                    raise OSError("HID 报告流已断开")
                if len(report) != int(p["report_length"]) or report[0] != int(p["report_id"]):
                    continue
                self._last_report = ts
                self._connected = (report[int(p["status_offset"])] & int(p["connected_mask"])) == int(p["connected_value"])
            else:
                raise OSError("HID 报告积压，数据新鲜度未确认")
            healthy = self._connected and 0 <= ts - self._last_report <= self.timeout_s
            self.error = "" if healthy else "手柄无线失联或周期报告超时"
            return healthy
        except (OSError, ValueError, TypeError, KeyError) as exc:
            self.close()
            self.error = str(exc)
            return False
