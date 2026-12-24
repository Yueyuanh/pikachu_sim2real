"""HiPNUC IMU (HI13/HI91/HI83) real-time serial driver + Mock IMU for Digital Twin.

Features:
  - Reuses the official HiPNUC Python `Decoder` from `sensors/hipnuc-imu/products/python/src/hipnuc`
    directly via `importlib` (without requiring `pyserial` or `modbus`).
  - Uses `pyserial` when installed, and transparently falls back to Linux stdlib `termios`
    + `os.open` + `select` so it works out-of-the-box inside `mjlab_pikachu/.venv`.
  - Includes a built-in fallback HI91 (`0x5A 0xA5`) binary frame parser if `sensors/hipnuc-imu`
    is absent.
  - Applies configurable sensor-to-`base_link` mounting rotation (`mount_rpy_deg`) and one-click
    relative yaw zeroing (`zero_yaw()`).
"""

from __future__ import annotations

from binascii import crc_hqx
import importlib.util
import math
import os
from pathlib import Path
import select
import struct
import sys
import termios
import threading
import time
import types
from typing import Any, Sequence

import numpy as np

from .state_bus import (
    ImuReading,
    euler_rpy_to_quat,
    quat_conj,
    quat_mul,
    quat_normalize,
    quat_rotate_vec,
    quat_to_euler_rpy,
)

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
HIPNUC_SRC_DIR = REPO_ROOT / "sensors" / "hipnuc-imu" / "products" / "python" / "src" / "hipnuc"

_BAUD_MAP = {
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
    230400: termios.B230400,
    460800: termios.B460800,
    921600: termios.B921600,
}


def _load_official_hipnuc_decoder() -> Any | None:
    """Load official HiPNUC `Decoder` cleanly without importing serial/modbus."""
    models_py = HIPNUC_SRC_DIR / "models.py"
    decoder_py = HIPNUC_SRC_DIR / "decoder.py"
    if not (models_py.is_file() and decoder_py.is_file()):
        return None
    try:
        pkg_name = "_pikachu_hipnuc_vendor"
        if pkg_name not in sys.modules:
            pkg = types.ModuleType(pkg_name)
            pkg.__path__ = [str(HIPNUC_SRC_DIR)]  # type: ignore[attr-defined]
            sys.modules[pkg_name] = pkg

        for mod_short, fpath in (("models", models_py), ("decoder", decoder_py)):
            full_name = f"{pkg_name}.{mod_short}"
            if full_name not in sys.modules:
                spec = importlib.util.spec_from_file_location(full_name, fpath)
                if spec is None or spec.loader is None:
                    return None
                mod = importlib.util.module_from_spec(spec)
                sys.modules[full_name] = mod
                spec.loader.exec_module(mod)
        return sys.modules[f"{pkg_name}.decoder"].Decoder
    except Exception:
        return None


class _FallbackHi91Decoder:
    """Minimal pure-Python HiPNUC HI91 (`0x5A 0xA5`, tag `0x91`, 76-byte payload) decoder."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, chunk: bytes, *, received_time_ns: int | None = None) -> list[dict[str, Any]]:
        self._buf.extend(chunk)
        out: list[dict[str, Any]] = []
        while len(self._buf) >= 8:
            idx = self._buf.find(b"\x5a\xa5")
            if idx < 0:
                self._buf.clear()
                break
            if idx > 0:
                del self._buf[:idx]
            if len(self._buf) < 6:
                break
            plen = struct.unpack_from("<H", self._buf, 2)[0]
            crc_rx = struct.unpack_from("<H", self._buf, 4)[0]
            total_len = 6 + plen
            if plen > 512:
                del self._buf[:2]
                continue
            if len(self._buf) < total_len:
                break
            frame = bytes(self._buf[:total_len])
            crc_calc = crc_hqx(frame[6:], crc_hqx(frame[:4], 0))
            if crc_calc != crc_rx:
                del self._buf[:2]
                continue
            del self._buf[:total_len]
            payload = frame[6:]
            if plen >= 76 and payload[0] == 0x91:
                temp = float(struct.unpack_from("<b", payload, 3)[0])
                acc = struct.unpack_from("<3f", payload, 12)
                gyr = struct.unpack_from("<3f", payload, 24)
                eul = struct.unpack_from("<3f", payload, 48)
                quat = struct.unpack_from("<4f", payload, 60)
                out.append(
                    {
                        "type": "HI91",
                        "device_time_ms": struct.unpack_from("<I", payload, 8)[0],
                        "temperature_c": temp,
                        "acceleration_m_s2": tuple(v * 9.8 for v in acc),
                        "angular_velocity_rad_s": tuple(math.radians(v) for v in gyr),
                        "euler_rad": tuple(math.radians(v) for v in eul),
                        "quaternion_wxyz": tuple(float(v) for v in quat),
                    }
                )
        return out


class _PosixSerialPort:
    """Zero-dependency Linux serial reader using stdlib `termios` + `os.open`."""

    def __init__(self, port: str, baudrate: int) -> None:
        if baudrate not in _BAUD_MAP:
            raise ValueError(f"Unsupported POSIX baudrate: {baudrate}")
        self.port = port
        self.baudrate = baudrate
        self._fd: int | None = None

    def open(self) -> None:
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attrs = termios.tcgetattr(fd)
            # Raw 8N1 mode
            attrs[0] &= ~(
                termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
                | termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON
            )
            attrs[1] &= ~termios.OPOST
            attrs[2] &= ~(termios.CSIZE | termios.PARENB)
            attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
            attrs[3] &= ~(
                termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN
            )
            baud = _BAUD_MAP[self.baudrate]
            attrs[4] = baud
            attrs[5] = baud
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIFLUSH)
        except Exception:
            os.close(fd)
            raise
        self._fd = fd

    def read(self, size: int = 512, timeout_s: float = 0.05) -> bytes:
        if self._fd is None:
            return b""
        rlist, _, _ = select.select([self._fd], [], [], timeout_s)
        if not rlist:
            return b""
        try:
            return os.read(self._fd, size)
        except BlockingIOError:
            return b""

    def close(self) -> None:
        if self._fd is not None:
            try:
                os.close(self._fd)
            except OSError:
                pass
            self._fd = None


def parse_hipnuc_bytes(raw: bytes) -> list[dict[str, Any]]:
    """Decode raw HiPNUC serial bytes into normalized dict samples (for tests & tools)."""
    decoder_cls = _load_official_hipnuc_decoder()
    if decoder_cls is not None:
        dec = decoder_cls()
        samples = dec.feed(raw)
        out: list[dict[str, Any]] = []
        for s in samples:
            out.append(
                {
                    "type": s.type,
                    "quaternion_wxyz": s.quaternion_wxyz,
                    "euler_rad": s.euler_rad,
                    "angular_velocity_rad_s": s.angular_velocity_rad_s,
                    "acceleration_m_s2": s.acceleration_m_s2,
                    "temperature_c": s.temperature_c,
                }
            )
        return out
    return _FallbackHi91Decoder().feed(raw)


class BaseImuSource:
    """Common thread-safe interface for real HiPNUC serial IMU and mock IMU."""

    def __init__(
        self,
        *,
        mount_rpy_deg: Sequence[float] = (0.0, 0.0, 0.0),
        zero_yaw_on_connect: bool = True,
    ) -> None:
        self._lock = threading.Lock()
        self._mount_rpy_deg = [float(v) for v in mount_rpy_deg]
        self._q_mount = euler_rpy_to_quat(*(math.radians(v) for v in self._mount_rpy_deg))
        self._yaw_offset_rad: float = 0.0
        self._zero_yaw_on_connect = bool(zero_yaw_on_connect)
        self._yaw_initialized = False
        self._raw_quat_wxyz = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self._latest = ImuReading()

    def start(self) -> bool:
        raise NotImplementedError

    def stop(self) -> None:
        raise NotImplementedError

    def set_mount_rpy_deg(self, roll_deg: float, pitch_deg: float, yaw_deg: float) -> None:
        with self._lock:
            self._mount_rpy_deg = [float(roll_deg), float(pitch_deg), float(yaw_deg)]
            self._q_mount = euler_rpy_to_quat(
                math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg)
            )

    def get_mount_rpy_deg(self) -> tuple[float, float, float]:
        with self._lock:
            return (self._mount_rpy_deg[0], self._mount_rpy_deg[1], self._mount_rpy_deg[2])

    def zero_yaw(self) -> None:
        """Set current heading as Yaw = 0° in robot base_link frame."""
        with self._lock:
            q_body = quat_mul(self._raw_quat_wxyz, self._q_mount)
            _, _, yaw = quat_to_euler_rpy(q_body)
            self._yaw_offset_rad = float(yaw)
            self._yaw_initialized = True

    def _transform_sample(
        self,
        raw_quat_wxyz: Sequence[float],
        raw_gyro: Sequence[float],
        raw_acc: Sequence[float],
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Map sensor-frame quat/gyro/acc into robot `base_link` frame with relative yaw."""
        for label, value, shape in (("quaternion", raw_quat_wxyz, (4,)),
                                    ("gyro", raw_gyro, (3,)), ("acc", raw_acc, (3,))):
            array = np.asarray(value, dtype=np.float64)
            if array.shape != shape or not np.isfinite(array).all():
                raise ValueError(f"IMU {label} missing or non-finite")
        if abs(float(np.linalg.norm(raw_quat_wxyz)) - 1.0) > 0.05:
            raise ValueError("IMU raw quaternion norm invalid")
        q_raw = quat_normalize(raw_quat_wxyz)
        self._raw_quat_wxyz = q_raw
        q_body_abs = quat_normalize(quat_mul(q_raw, self._q_mount))
        if self._zero_yaw_on_connect and not self._yaw_initialized:
            _, _, yaw0 = quat_to_euler_rpy(q_body_abs)
            self._yaw_offset_rad = float(yaw0)
            self._yaw_initialized = True
        q_yaw_inv = euler_rpy_to_quat(0.0, 0.0, -self._yaw_offset_rad)
        q_body = quat_normalize(quat_mul(q_yaw_inv, q_body_abs))
        euler = quat_to_euler_rpy(q_body)
        # Rotate body-frame gyro & acc from sensor axes into base_link axes: v_body = R_mount^T * v_imu
        q_m_inv = quat_conj(self._q_mount)
        gyro_b = quat_rotate_vec(q_m_inv, np.asarray(raw_gyro, dtype=np.float64))
        acc_b = quat_rotate_vec(q_m_inv, np.asarray(raw_acc, dtype=np.float64))
        return q_body, euler, gyro_b, acc_b

    def get_latest(self) -> ImuReading:
        with self._lock:
            r = self._latest
            return ImuReading(
                connected=r.connected,
                source=r.source,
                timestamp_s=r.timestamp_s,
                rate_hz=r.rate_hz,
                quat_wxyz=r.quat_wxyz.copy(),
                euler_rpy_rad=r.euler_rpy_rad.copy(),
                gyro_rad_s=r.gyro_rad_s.copy(),
                acc_m_s2=r.acc_m_s2.copy(),
                temperature_c=r.temperature_c,
                packet_count=r.packet_count,
                error=r.error,
            )


class HipnucSerialImuDriver(BaseImuSource):
    """Real HiPNUC HI13/HI91/HI83 background serial reader (zero pyserial dependency)."""

    def __init__(
        self,
        port: str = "/dev/usb_imu",
        baudrate: int = 115200,
        *,
        mount_rpy_deg: Sequence[float] = (0.0, 0.0, 0.0),
        zero_yaw_on_connect: bool = True,
    ) -> None:
        super().__init__(mount_rpy_deg=mount_rpy_deg, zero_yaw_on_connect=zero_yaw_on_connect)
        self.port = port
        self.baudrate = int(baudrate)
        self._stop_ev = threading.Event()
        self._thread: threading.Thread | None = None
        self._serial: _PosixSerialPort | None = None

    def _resolve_port(self) -> str:
        # Only auto-probe if explicitly configured as "auto"; never hijack unrelated ttyUSB/ttyACM ports.
        if self.port.strip().lower() == "auto":
            for cand in ("/dev/usb_imu", "/dev/ttyUSB0", "/dev/ttyUSB1"):
                if os.path.exists(cand):
                    return cand
            return "/dev/usb_imu"
        return self.port

    def start(self) -> bool:
        if self._thread is not None and self._thread.is_alive():
            return True
        port_path = self._resolve_port()
        if not os.path.exists(port_path):
            with self._lock:
                self._latest = ImuReading(
                    connected=False,
                    source="hipnuc_serial",
                    error=f"未检测到 IMU 串口 ({port_path})",
                )
            return False
        sp = _PosixSerialPort(port_path, self.baudrate)
        try:
            sp.open()
        except Exception as exc:
            with self._lock:
                self._latest = ImuReading(
                    connected=False,
                    source="hipnuc_serial",
                    error=f"无法打开 IMU 串口 {port_path} @ {self.baudrate}: {exc}",
                )
            return False

        self._serial = sp
        self.port = port_path
        self._stop_ev.clear()
        with self._lock:
            self._latest = ImuReading(
                connected=False,
                source="hipnuc_serial",
                error=f"已打开 {port_path}，等待 IMU 数据...",
            )
        self._thread = threading.Thread(target=self._run_loop, name="hipnuc-imu-rx", daemon=True)
        self._thread.start()
        return True

    def stop(self) -> None:
        self._stop_ev.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._serial is not None:
            self._serial.close()
            self._serial = None
        with self._lock:
            self._latest.connected = False

    def _run_loop(self) -> None:
        try:
            dec_cls = _load_official_hipnuc_decoder()
            decoder = dec_cls() if dec_cls is not None else _FallbackHi91Decoder()
            use_official = dec_cls is not None

            start_t = time.monotonic()
            last_pkt_t = 0.0
            rate_t0 = start_t
            rate_cnt = 0
            rate_hz = 0.0
            pkt_total = 0
            last_device_time = None

            while not self._stop_ev.is_set() and self._serial is not None:
                try:
                    chunk = self._serial.read(512, timeout_s=0.05)
                except OSError as exc:
                    with self._lock:
                        self._latest.connected = False
                        self._latest.error = f"IMU 读取中断: {exc}"
                    break
                except Exception as exc:
                    with self._lock:
                        self._latest.connected = False
                        self._latest.error = f"IMU 串口异常: {exc}"
                    break

                now = time.monotonic()
                if not chunk:
                    if pkt_total == 0 and (now - start_t) >= 2.0:
                        with self._lock:
                            self._latest.connected = False
                            self._latest.error = f"未收到 IMU 数据 ({self.port})"
                    elif pkt_total > 0 and (now - last_pkt_t) >= 1.5:
                        with self._lock:
                            self._latest.connected = False
                            self._latest.rate_hz = 0.0
                            self._latest.error = "IMU 数据超时中断"
                    continue

                try:
                    samples = decoder.feed(chunk)
                except Exception as exc:
                    with self._lock:
                        self._latest.error = f"IMU 解码忽略异常帧: {exc}"
                    continue

                if not samples and pkt_total == 0 and (now - start_t) >= 2.0:
                    with self._lock:
                        self._latest.connected = False
                        self._latest.error = f"串口非 HiPNUC 数据或波特率不匹配 ({self.port})"
                    continue

                for s in samples:
                    if use_official:
                        device_time = s.values.get("device_time_s")
                        q_raw = s.quaternion_wxyz
                        eul_raw = s.euler_rad
                        gyro_raw = s.angular_velocity_rad_s
                        acc_raw = s.acceleration_m_s2
                        temp_c = float(s.temperature_c) if s.temperature_c is not None else 0.0
                    else:
                        device_time = s.get("device_time_ms")
                        q_raw = s.get("quaternion_wxyz")
                        eul_raw = s.get("euler_rad")
                        gyro_raw = s.get("angular_velocity_rad_s")
                        acc_raw = s.get("acceleration_m_s2")
                        temp_c = float(s.get("temperature_c") or 0.0)

                    try:
                        with self._lock:
                            q_b, eul_b, gyro_b, acc_b = self._transform_sample(q_raw, gyro_raw, acc_raw)
                    except (TypeError, ValueError, IndexError) as exc:
                        with self._lock:
                            self._latest.connected = False
                            self._latest.error = f"IMU 原始帧无效: {exc}"
                        continue

                    if device_time is not None:
                        if not math.isfinite(device_time):
                            with self._lock:
                                self._latest.connected = False
                                self._latest.error = "IMU 设备时钟无效"
                            continue
                        if device_time == last_device_time:
                            # Replayed packets must not refresh the sample heartbeat.
                            with self._lock:
                                self._latest.error = "IMU 设备时钟未更新"
                            continue
                        last_device_time = device_time
                    pkt_total += 1
                    last_pkt_t = now
                    rate_cnt += 1
                    dt_rate = now - rate_t0
                    if dt_rate >= 0.5:
                        rate_hz = rate_cnt / dt_rate
                        rate_t0 = now
                        rate_cnt = 0

                    with self._lock:
                        self._latest = ImuReading(
                            connected=True,
                            source="hipnuc_serial",
                            timestamp_s=now,
                            rate_hz=rate_hz,
                            quat_wxyz=q_b,
                            euler_rpy_rad=eul_b,
                            gyro_rad_s=gyro_b,
                            acc_m_s2=acc_b,
                            temperature_c=temp_c,
                            packet_count=pkt_total,
                            error="",
                        )
        except Exception as exc:
            with self._lock:
                self._latest.connected = False
                self._latest.error = f"IMU 接收线程已安全停止: {exc}"
        finally:
            if self._serial is not None:
                self._serial.close()
                self._serial = None


class MockImuDriver(BaseImuSource):
    """Offline synthetic IMU for testing orientation mapping without physical hardware."""

    def __init__(
        self,
        *,
        mount_rpy_deg: Sequence[float] = (0.0, 0.0, 0.0),
        animate: bool = True,
    ) -> None:
        super().__init__(mount_rpy_deg=mount_rpy_deg, zero_yaw_on_connect=False)
        self.animate = animate
        self._manual_rpy_deg = [0.0, 0.0, 0.0]
        self._t0 = time.monotonic()
        self._running = False
        self._pkt = 0

    def set_manual_rpy_deg(self, roll_deg: float, pitch_deg: float, yaw_deg: float) -> None:
        with self._lock:
            self._manual_rpy_deg = [float(roll_deg), float(pitch_deg), float(yaw_deg)]

    def start(self) -> bool:
        self._t0 = time.monotonic()
        self._running = True
        return True

    def stop(self) -> None:
        self._running = False

    def get_latest(self) -> ImuReading:
        now = time.monotonic()
        t = now - self._t0
        with self._lock:
            if self.animate:
                r = math.radians(self._manual_rpy_deg[0] + 5.0 * math.sin(0.8 * t))
                p = math.radians(self._manual_rpy_deg[1] + 4.0 * math.cos(0.6 * t))
                y = math.radians(self._manual_rpy_deg[2] + 8.0 * math.sin(0.35 * t))
            else:
                r, p, y = (math.radians(v) for v in self._manual_rpy_deg)
            q_raw = euler_rpy_to_quat(r, p, y)
            q_b, eul_b, gyro_b, acc_b = self._transform_sample(q_raw, (0.0, 0.0, 0.0), (0.0, 0.0, 9.81))
            self._pkt += 1
            return ImuReading(
                connected=self._running,
                source="mock_imu",
                timestamp_s=now,
                rate_hz=100.0 if self._running else 0.0,
                quat_wxyz=q_b,
                euler_rpy_rad=eul_b,
                gyro_rad_s=gyro_b,
                acc_m_s2=acc_b,
                temperature_c=31.0,
                packet_count=self._pkt,
                error="",
            )
