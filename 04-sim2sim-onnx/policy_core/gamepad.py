"""Linux joystick reader & GameSir mapping (pure Python, reusable in Stage 05)."""

from __future__ import annotations

import fcntl
import glob
import os
import struct
import time
from dataclasses import dataclass, replace
from pathlib import Path

import yaml

DEFAULT_GAMEPAD_CONFIG_PATH = Path(__file__).resolve().parents[1] / "config/gamepad.yaml"

_EVENT = struct.Struct("IhBB")
_JS_EVENT_BUTTON = 0x01
_JS_EVENT_AXIS = 0x02
_JS_EVENT_INIT = 0x80


def find_battery_percent(input_device: Path, power_root: Path) -> int | None:
    try:
        input_device = input_device.resolve(strict=True)
        usb_device = next(
            p
            for p in (input_device, *input_device.parents)
            if (p / "idVendor").exists() and (p / "idProduct").exists()
        )
        for entry in power_root.iterdir():
            supply = entry.resolve(strict=True)
            if (
                supply.is_relative_to(usb_device)
                and (supply / "type").read_text().strip() == "Battery"
            ):
                value = int((supply / "capacity").read_text().strip())
                if 0 <= value <= 100:
                    return value
    except (OSError, ValueError, StopIteration):
        pass
    return None


@dataclass(frozen=True)
class GamepadSnapshot:
    connected: bool = False
    name: str = ""
    path: str = ""
    axes: tuple[float, ...] = ()
    buttons: tuple[bool, ...] = ()
    battery_percent: int | None = None
    error: str = ""


class LinuxGamepad:
    def __init__(self, device: str | None = None) -> None:
        self._explicit = device
        self.path = device or ""
        self._fd: int | None = None
        self._axes: list[float] = []
        self._buttons: list[bool] = []
        self._name = ""
        self._battery: int | None = None
        self._next_probe = 0.0
        self._next_battery = 0.0
        self._error = "等待接收机"

    def _candidate_paths(self) -> list[str]:
        if self._explicit:
            return [self._explicit]
        candidates: list[str] = []
        seen_real: set[str] = set()
        for path in sorted(glob.glob("/dev/input/by-id/*-joystick")):
            if path.endswith("-event-joystick"):
                continue
            real = os.path.realpath(path)
            if not Path(real).name.startswith("js"):
                continue
            if real not in seen_real:
                seen_real.add(real)
                candidates.append(path)
        for path in sorted(glob.glob("/dev/input/js*")):
            real = os.path.realpath(path)
            if real not in seen_real:
                seen_real.add(real)
                candidates.append(path)
        return candidates

    def _open(self) -> None:
        candidates = self._candidate_paths()
        if not candidates:
            self._error = "未检测到手柄接收机"
            return
        last_error = "未检测到兼容的手柄设备"
        for path in candidates:
            try:
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
            except OSError as exc:
                last_error = f"{Path(path).name}: {exc.strerror or exc}"
                continue
            try:
                axes_buf = bytearray(1)
                btns_buf = bytearray(1)
                name_buf = bytearray(128)
                fcntl.ioctl(fd, 0x80016A11, axes_buf, True)
                fcntl.ioctl(fd, 0x80016A12, btns_buf, True)
                try:
                    fcntl.ioctl(fd, 0x80806A13, name_buf, True)
                    name = name_buf.split(b"\x00", 1)[0].decode("utf-8", "replace").strip()
                except OSError:
                    name = Path(path).name
            except OSError as exc:
                os.close(fd)
                last_error = f"{Path(path).name}: {exc.strerror or exc}"
                continue
            n_axes, n_btns = int(axes_buf[0]), int(btns_buf[0])
            if n_axes < 3 or n_btns < 4:
                os.close(fd)
                continue
            self.path = path
            self._fd = fd
            self._axes = [0.0] * n_axes
            self._buttons = [False] * n_btns
            self._name = name or "Gamepad"
            self._error = ""
            self._next_battery = 0.0
            return
        self._error = last_error

    def refresh(self) -> None:
        """Close current handle and force immediate rescan on next poll."""
        self.close()
        self._error = ""
        self._next_probe = 0.0

    def close(self) -> None:
        if self._fd is not None:
            try:
                os.close(self._fd)
            except OSError:
                pass
            self._fd = None
        self._axes.clear()
        self._buttons.clear()
        self._battery = None

    def poll(self) -> GamepadSnapshot:
        now = time.monotonic()
        if self._fd is None:
            if now >= self._next_probe:
                self._next_probe = now + 1.0
                self._open()
            if self._fd is None:
                return GamepadSnapshot(connected=False, error=self._error)
        assert self._fd is not None
        while True:
            try:
                raw = os.read(self._fd, _EVENT.size)
            except BlockingIOError:
                break
            except OSError as exc:
                self.close()
                self._error = str(exc)
                return GamepadSnapshot(connected=False, error=self._error)
            if len(raw) < _EVENT.size:
                break
            _ts, value, ev_type, number = _EVENT.unpack(raw)
            ev_type &= ~_JS_EVENT_INIT
            if ev_type == _JS_EVENT_AXIS and number < len(self._axes):
                self._axes[number] = max(-1.0, min(1.0, value / 32767.0))
            elif ev_type == _JS_EVENT_BUTTON and number < len(self._buttons):
                self._buttons[number] = bool(value)

        if now >= self._next_battery:
            self._next_battery = now + 10.0
            try:
                real = Path(self.path).resolve(strict=True)
                sys_dev = Path("/sys/class/input") / real.name / "device"
                self._battery = find_battery_percent(sys_dev, Path("/sys/class/power_supply"))
            except OSError:
                self._battery = None

        return GamepadSnapshot(
            connected=True,
            name=self._name,
            path=self.path,
            axes=tuple(self._axes),
            buttons=tuple(self._buttons),
            battery_percent=self._battery,
        )


@dataclass(frozen=True)
class DriveMapping:
    forward_axis: int = 1
    lateral_axis: int = 0
    turn_axis: int = 2
    deadzone: float = 0.12
    filter_alpha: float = 0.30
    fraction: float = 0.75
    turn_fraction: float | None = None
    ramp_seconds: float = 0.8


def _clamp_float(value: object, lo: float, hi: float, fallback: float) -> float:
    try:
        v = float(value)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return fallback
    if v != v:  # NaN check
        return fallback
    return max(lo, min(hi, v))


def load_drive_mapping(
    path: str | Path | None = None,
    *,
    base: DriveMapping | None = None,
) -> tuple[DriveMapping, bool]:
    """Load persisted gamepad tuning from YAML; return (mapping, loaded_flag)."""
    defaults = base or DriveMapping()
    cfg_path = Path(path) if path is not None else DEFAULT_GAMEPAD_CONFIG_PATH
    if not cfg_path.is_file():
        return defaults, False
    try:
        raw = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
    except Exception:
        return defaults, False
    if not isinstance(raw, dict):
        return defaults, False
    updated = replace(
        defaults,
        deadzone=_clamp_float(raw.get("deadzone"), 0.0, 0.45, defaults.deadzone),
        filter_alpha=_clamp_float(raw.get("filter_alpha"), 0.05, 1.0, defaults.filter_alpha),
        fraction=_clamp_float(raw.get("fraction"), 0.1, 1.0, defaults.fraction),
        ramp_seconds=_clamp_float(raw.get("ramp_seconds"), 0.05, 5.0, defaults.ramp_seconds),
    )
    return updated, True


def save_drive_mapping(
    mapping: DriveMapping,
    path: str | Path | None = None,
) -> Path:
    """Persist gamepad deadzone & low-pass filter settings to local YAML."""
    cfg_path = Path(path) if path is not None else DEFAULT_GAMEPAD_CONFIG_PATH
    cfg_path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "deadzone": round(_clamp_float(mapping.deadzone, 0.0, 0.45, 0.12), 4),
        "filter_alpha": round(_clamp_float(mapping.filter_alpha, 0.05, 1.0, 0.30), 4),
        "fraction": round(_clamp_float(mapping.fraction, 0.1, 1.0, 0.75), 4),
        "ramp_seconds": round(_clamp_float(mapping.ramp_seconds, 0.05, 5.0, 0.8), 4),
    }
    text = (
        "# 手柄高级参数（由界面「保存到本地」自动维护）\n"
        "# deadzone: 死区范围 [0.0, 0.45]\n"
        "# filter_alpha: 一阶低通滤波系数 (50 Hz 基准) [0.05, 1.0]，越小越平滑，1.0 为直通\n"
        + yaml.safe_dump(payload, sort_keys=False, allow_unicode=True)
    )
    cfg_path.write_text(text, encoding="utf-8")
    return cfg_path.resolve()


class DriveGate:
    """Require neutral on connection/unblock, apply deadzone + LPF + slew limiter."""

    def __init__(self, mapping: DriveMapping | None = None) -> None:
        self.mapping = mapping or DriveMapping()
        self.armed = False
        self.active = False
        self.filtered_target = [0.0, 0.0, 0.0]
        self.speed = [0.0, 0.0, 0.0]

    def reset(self) -> None:
        self.armed = False
        self.active = False
        self.filtered_target[:] = [0.0, 0.0, 0.0]
        self.speed[:] = [0.0, 0.0, 0.0]

    def update_tuning(
        self,
        *,
        deadzone: float | None = None,
        filter_alpha: float | None = None,
        ramp_seconds: float | None = None,
    ) -> DriveMapping:
        """Update deadzone, LPF coefficient, and/or trapezoidal ramp duration without disarming."""
        m = self.mapping
        new_dz = m.deadzone if deadzone is None else _clamp_float(deadzone, 0.0, 0.45, m.deadzone)
        new_alpha = (
            m.filter_alpha
            if filter_alpha is None
            else _clamp_float(filter_alpha, 0.05, 1.0, m.filter_alpha)
        )
        new_ramp = (
            m.ramp_seconds
            if ramp_seconds is None
            else _clamp_float(ramp_seconds, 0.05, 5.0, m.ramp_seconds)
        )
        self.mapping = replace(m, deadzone=new_dz, filter_alpha=new_alpha, ramp_seconds=new_ramp)
        return self.mapping

    def step(self, snapshot: GamepadSnapshot, enabled: bool, blocked: bool, limits, dt: float):
        m = self.mapping
        valid = snapshot.connected and max(m.forward_axis, m.lateral_axis, m.turn_axis) < len(snapshot.axes)
        if not enabled or blocked or not valid:
            was_active = self.active
            self.reset()
            return (0.0, 0.0, 0.0) if was_active else None
        axes = (
            -snapshot.axes[m.forward_axis],
            -snapshot.axes[m.lateral_axis],
            -snapshot.axes[m.turn_axis],
        )
        dz = _clamp_float(m.deadzone, 0.0, 0.45, 0.12)
        alpha = _clamp_float(m.filter_alpha, 0.05, 1.0, 0.30)
        eff_alpha = 1.0 if alpha >= 1.0 or dt <= 0.0 else 1.0 - (1.0 - alpha) ** (dt / 0.02)
        if not self.armed:
            if all(abs(v) <= dz for v in axes):
                self.armed = True
            return None
        if not self.active and all(abs(v) <= dz for v in axes):
            return None
        self.active = True
        fracs = (
            m.fraction,
            m.fraction,
            m.fraction if m.turn_fraction is None else m.turn_fraction,
        )
        for i, raw in enumerate(axes):
            if dz >= 1.0:
                mag = 0.0
            else:
                mag = max(0.0, (abs(raw) - dz) / (1.0 - dz))
            norm = mag if raw > 0 else -mag
            lo, hi = limits[i]
            frac = fracs[i]
            raw_target = frac * (hi * norm if norm >= 0 else -lo * norm)
            ft = self.filtered_target[i] + eff_alpha * (raw_target - self.filtered_target[i])
            if raw_target == 0.0 and abs(ft) < 1e-4:
                ft = 0.0
            self.filtered_target[i] = ft
            rate = frac * max(abs(lo), abs(hi)) / m.ramp_seconds
            self.speed[i] += max(-rate * dt, min(rate * dt, ft - self.speed[i]))
            self.speed[i] = max(lo, min(hi, self.speed[i]))
        result = tuple(self.speed)
        if all(v == 0.0 for v in self.speed) and all(v == 0.0 for v in self.filtered_target):
            self.active = False
        return result


class GamepadActions:
    """One-shot actions: LT emergency stop, RT shutdown, LB posture toggle, hold RB 1.5s startup."""

    def __init__(self, startup_hold: float = 1.5) -> None:
        self.startup_hold = startup_hold
        self.previous: tuple[bool, ...] = ()
        self.ready = False
        self.rb_started: float | None = None
        self.rb_fired = False

    def step(self, snapshot: GamepadSnapshot, enabled: bool, now: float) -> str | None:
        buttons = snapshot.buttons
        if not snapshot.connected or len(buttons) <= 9:
            self.previous = ()
            self.ready = False
            self.rb_started = None
            self.rb_fired = False
            return None
        prev = self.previous or (False,) * len(buttons)
        self.previous = buttons
        if buttons[8] and not prev[8]:
            self.ready = False
            self.rb_started = None
            self.rb_fired = False
            return "stop"
        if not enabled:
            self.ready = False
            self.rb_started = None
            self.rb_fired = False
            return None
        if not self.ready:
            if not any(buttons[i] for i in (1, 6, 7, 8, 9)):
                self.ready = True
            return None
        if buttons[9] and not prev[9]:
            self.rb_started = None
            return "shutdown"
        if buttons[6] and not prev[6]:
            return "posture"
        if buttons[1] and not prev[1]:
            return "reset"
        if buttons[7]:
            if self.rb_started is None:
                self.rb_started = now
            if not self.rb_fired and now - self.rb_started >= self.startup_hold:
                self.rb_fired = True
                return "startup"
        else:
            self.rb_started = None
            self.rb_fired = False
        return None


@dataclass(frozen=True)
class GamepadCommand:
    """Processed gamepad output from Python backend (reusable in Stage 05)."""

    snapshot: GamepadSnapshot
    velocity_cmd: tuple[float, float, float] | None
    action: str | None
    armed: bool
    active: bool


class GamepadCommandBackend:
    """UI-free Python backend: reads Linux joystick and emits processed commands.

    Stage 04 (Viser / native MuJoCo / headless) and Stage 05 (real robot control)
    share this class so the browser never parses or processes gamepad inputs.
    """

    def __init__(
        self,
        device: str | None = None,
        mapping: DriveMapping | None = None,
        startup_hold: float = 1.5,
        reader: LinuxGamepad | None = None,
        config_path: str | Path | None = None,
    ) -> None:
        self.config_path = Path(config_path) if config_path is not None else DEFAULT_GAMEPAD_CONFIG_PATH
        if mapping is None and config_path is not None:
            mapping, self.loaded_from_file = load_drive_mapping(self.config_path)
        else:
            self.loaded_from_file = False
        self._reader = reader if reader is not None else LinuxGamepad(device=device)
        self._gate = DriveGate(mapping=mapping)
        self._actions = GamepadActions(startup_hold=startup_hold)

    @property
    def mapping(self) -> DriveMapping:
        return self._gate.mapping

    def update_tuning(
        self,
        *,
        deadzone: float | None = None,
        filter_alpha: float | None = None,
        ramp_seconds: float | None = None,
    ) -> DriveMapping:
        return self._gate.update_tuning(
            deadzone=deadzone,
            filter_alpha=filter_alpha,
            ramp_seconds=ramp_seconds,
        )

    def save_config(self, path: str | Path | None = None) -> Path:
        return save_drive_mapping(self._gate.mapping, path or self.config_path)

    @property
    def armed(self) -> bool:
        return self._gate.armed

    @property
    def active(self) -> bool:
        return self._gate.active

    def poll_command(
        self,
        enabled: bool,
        blocked: bool,
        limits,
        dt: float,
        now: float | None = None,
    ) -> GamepadCommand:
        ts = time.monotonic() if now is None else now
        snapshot = self._reader.poll()
        action = self._actions.step(snapshot, enabled, ts)
        if action == "stop":
            self._gate.reset()
            velocity_cmd: tuple[float, float, float] | None = (0.0, 0.0, 0.0)
        else:
            velocity_cmd = self._gate.step(snapshot, enabled, blocked, limits, dt)
        return GamepadCommand(
            snapshot=snapshot,
            velocity_cmd=velocity_cmd,
            action=action,
            armed=self._gate.armed,
            active=self._gate.active,
        )

    def reset(self) -> None:
        self._gate.reset()

    def refresh(self) -> None:
        """Reset drive gate (require neutral) and force immediate device rescan."""
        self._gate.reset()
        self._reader.refresh()

    def close(self) -> None:
        self._reader.close()
