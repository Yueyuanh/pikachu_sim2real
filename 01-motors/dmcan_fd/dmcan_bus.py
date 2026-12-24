"""Dual-channel Damiao USB2CANFD_D transport and multi-channel motor controller.

Wraps `libdmcan.so` (bundled in `01-motors/dm-motor-sdk/third_party/dmcan`) via
ctypes with zero external Python dependencies beyond numpy, and reuses the
verified Damiao CAN frame encoding/decoding from `01-motors/dm_control_python_v1`.

Design goals:
  - One physical `USB2CANFD_D` handle can drive ch0 (can_lower), ch1 (can_upper),
    or both channels simultaneously without opening the adapter twice.
  - Exposes raw CAN frame TX/RX hooks (including hardware microsecond timestamps)
    so `01-motors/sysid_free` can log exact wire frames and register replies.
  - Exposes `DMCanFDController` with a `DM_CAN.MotorControl`-compatible API plus
    channel-aware `addMotor(motor, channel=...)` and `controlMIT_batch(...)`.
  - Allows injecting a fake/mock transport in unit tests with zero hardware.
"""

from __future__ import annotations

from collections import deque
import ctypes
from dataclasses import dataclass
import os
from pathlib import Path
import platform
import struct
import sys
import threading
import time
from typing import Callable, Iterable, Optional, Sequence

import numpy as np

# Reuse verified Damiao motor enums, limits, and pack/unpack helpers
_MOTORS_DIR = Path(__file__).resolve().parent.parent
_DM_CTRL_DIR = _MOTORS_DIR / "dm_control_python_v1"
if str(_DM_CTRL_DIR) not in sys.path:
    sys.path.insert(0, str(_DM_CTRL_DIR))

from DM_CAN import (  # noqa: E402
    Control_Type,
    DM_Motor_Type,
    DM_variable,
    Motor,
    float_to_uint,
    uint8s_to_float,
    uint8s_to_uint32,
    uint_to_float,
)

# ---------------------------------------------------------------------------
# Constants & Device IDs
# ---------------------------------------------------------------------------

DMCAN_VID = 0x34B7
DMCAN_PID_DUAL = 0x6632     # USB2CANFD_D (2 channels)
DMCAN_PID_SINGLE = 0x6877   # USB2CANFD_S (1 channel)

DMCAN_DEVICE_TYPE_NAMES = {
    0: "USB2CANFD_S",
    1: "USB2CANFD_D",
    2: "LINKX4C",
    3: "UNKNOWN",
}
DMCAN_DEVICE_CHANNELS = {
    0: 1,
    1: 2,
    2: 4,
    3: 0,
}

DMCAN_EVENT_RX_FRAME = 1 << 0
DMCAN_EVENT_TX_COMPLETED = 1 << 1
DMCAN_EVENT_TX_ON_BUS = 1 << 2
DMCAN_EVENT_CHANNEL_ERROR = 1 << 3

DMCAN_MODULE_FEATURE_CAN_RES_SW = 1 << 0
DMCAN_SEND_PROFILE_THROUGHPUT = 0
DMCAN_SEND_PROFILE_LOW_LATENCY = 1

DMCAN_STATUS_NAMES = {
    0: "DMCAN_OK",
    1: "DMCAN_ERR_INVALID_ARG",
    2: "DMCAN_ERR_NOT_OPEN",
    3: "DMCAN_ERR_DEVICE_NOT_FOUND",
    4: "DMCAN_ERR_NO_MEMORY",
    5: "DMCAN_ERR_IO",
    6: "DMCAN_ERR_UNSUPPORTED",
    7: "DMCAN_ERR_INTERNAL",
    8: "DMCAN_ERR_REENTRANT",
}

_UINT32_RIDS = frozenset({7, 8, 9, 10, 13, 14, 15, 16, 17, 18, 19, 20, 35, 36, 54, 55, 56})


class DMCanFDError(RuntimeError):
    """Error raised by the USB2CANFD transport layer."""


# ---------------------------------------------------------------------------
# ctypes mirror of dmcan_types.h (v2.1.0)
# ---------------------------------------------------------------------------


class _DmcanVersion(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("major", ctypes.c_uint8),
        ("minor", ctypes.c_uint8),
        ("build", ctypes.c_uint8),
    ]


class _DmcanFirmwareInfo(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("device", ctypes.c_int),
        ("version", _DmcanVersion),
        ("version_valid", ctypes.c_bool),
        ("build_id", ctypes.c_char * 40),
        ("build_id_valid", ctypes.c_bool),
    ]


class _DmcanChannelCanInfo(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("canfd", ctypes.c_bool),
        ("non_iso", ctypes.c_bool),
        ("retrans", ctypes.c_bool),
        ("can_baudrate", ctypes.c_uint32),
        ("canfd_baudrate", ctypes.c_uint32),
        ("can_sp", ctypes.c_float),
        ("canfd_sp", ctypes.c_float),
    ]


class _DmcanRxFrame(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("can_id", ctypes.c_uint32),
        ("timestamp", ctypes.c_uint64),
        ("channel", ctypes.c_uint8),
        ("ext", ctypes.c_uint8),
        ("rtr", ctypes.c_uint8),
        ("canfd", ctypes.c_uint8),
        ("brs", ctypes.c_uint8),
        ("esi", ctypes.c_uint8),
        ("ack", ctypes.c_uint8),
        ("dlen", ctypes.c_uint8),
        ("payload", ctypes.c_uint8 * 64),
    ]


class _DmcanEvent(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("channel", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 3),
        ("frame", ctypes.POINTER(_DmcanRxFrame)),
        ("error", ctypes.c_void_p),
        ("uart", ctypes.c_void_p),
        ("reserved2", ctypes.c_void_p * 1),
    ]


_EventCallbackType = ctypes.CFUNCTYPE(
    None,
    ctypes.c_void_p,
    ctypes.POINTER(_DmcanEvent),
    ctypes.c_void_p,
)


class _DmcanSubscribeConfig(ctypes.Structure):
    _fields_ = [
        ("events", ctypes.c_uint32),
        ("channel_mask", ctypes.c_uint32),
        ("callback", _EventCallbackType),
        ("user_data", ctypes.c_void_p),
    ]


class _DmcanFrame(ctypes.Structure):
    _fields_ = [
        ("can_id", ctypes.c_uint32),
        ("canfd", ctypes.c_bool),
        ("ext", ctypes.c_bool),
        ("rtr", ctypes.c_bool),
        ("brs", ctypes.c_bool),
        ("dlen", ctypes.c_uint8),
        ("payload", ctypes.c_uint8 * 64),
    ]


_LIB_CACHE: Optional[ctypes.CDLL] = None
_LIB_LOCK = threading.Lock()


def _default_libdmcan_candidates() -> list[Path]:
    sdk_lib = _MOTORS_DIR / "dm-motor-sdk" / "third_party" / "dmcan" / "lib" / "linux"
    arch = platform.machine().lower()
    cands: list[Path] = []
    env_path = os.environ.get("DMCAN_LIBRARY_PATH")
    if env_path:
        cands.append(Path(env_path))
    if arch in ("aarch64", "arm64"):
        cands.append(sdk_lib / "arm64" / "libdmcan.so")
    cands.append(sdk_lib / "libdmcan.so")
    cands.append(Path("/opt/dmc/lib/libdmcan.so"))
    return cands


def load_libdmcan(path: Optional[str | Path] = None) -> ctypes.CDLL:
    """Load and bind `libdmcan.so` (cached process-wide)."""
    global _LIB_CACHE
    with _LIB_LOCK:
        if _LIB_CACHE is not None and path is None:
            return _LIB_CACHE

        candidates = [Path(path)] if path is not None else _default_libdmcan_candidates()
        chosen: Optional[Path] = None
        for cand in candidates:
            if cand.is_file():
                chosen = cand
                break
        if chosen is None:
            tried = ", ".join(str(p) for p in candidates)
            raise DMCanFDError(f"未找到 libdmcan.so，已查找: {tried}")

        lib = ctypes.CDLL(str(chosen))
        _bind_libdmcan(lib)
        # Silence noisy stdout info logs unless user overrides DMCAN_LOG_LEVEL
        if "DMCAN_LOG_LEVEL" not in os.environ:
            lib.dmcan_set_log_level(4)  # error only
        if path is None:
            _LIB_CACHE = lib
        return lib


def _bind_libdmcan(lib: ctypes.CDLL) -> None:
    c_vp = ctypes.c_void_p
    c_u8 = ctypes.c_uint8
    c_u16 = ctypes.c_uint16
    c_u32 = ctypes.c_uint32
    c_int = ctypes.c_int
    c_bool = ctypes.c_bool

    lib.dmcan_context_create.argtypes = [ctypes.POINTER(c_vp)]
    lib.dmcan_context_create.restype = None

    lib.dmcan_context_destroy.argtypes = [c_vp]
    lib.dmcan_context_destroy.restype = None

    lib.dmcan_set_log_level.argtypes = [c_int]
    lib.dmcan_set_log_level.restype = None

    lib.dmcan_get_last_error.argtypes = []
    lib.dmcan_get_last_error.restype = c_int

    lib.dmcan_find_devices.argtypes = [c_vp]
    lib.dmcan_find_devices.restype = c_int

    lib.dmcan_device_get.argtypes = [c_vp, ctypes.POINTER(c_vp), c_int]
    lib.dmcan_device_get.restype = c_bool

    lib.dmcan_device_is_present.argtypes = [c_vp, ctypes.POINTER(c_bool)]
    lib.dmcan_device_is_present.restype = c_bool

    lib.dmcan_device_get_info.argtypes = [
        c_vp,
        ctypes.POINTER(c_int),
        ctypes.POINTER(c_int),
        ctypes.POINTER(c_int),
        ctypes.POINTER(ctypes.c_char_p),
    ]
    lib.dmcan_device_get_info.restype = None

    lib.dmcan_device_set_uart_auto_open.argtypes = [c_vp, c_bool]
    lib.dmcan_device_set_uart_auto_open.restype = c_bool

    lib.dmcan_device_open.argtypes = [c_vp]
    lib.dmcan_device_open.restype = c_bool

    lib.dmcan_device_close.argtypes = [c_vp]
    lib.dmcan_device_close.restype = None

    lib.dmcan_device_get_firmware_info.argtypes = [c_vp, ctypes.POINTER(_DmcanFirmwareInfo)]
    lib.dmcan_device_get_firmware_info.restype = c_bool

    lib.dmcan_device_enable_channel.argtypes = [c_vp, c_u8]
    lib.dmcan_device_enable_channel.restype = c_bool

    lib.dmcan_device_disable_channel.argtypes = [c_vp, c_u8]
    lib.dmcan_device_disable_channel.restype = c_bool

    lib.dmcan_device_get_channel_baudrate.argtypes = [
        c_vp,
        c_u8,
        ctypes.POINTER(_DmcanChannelCanInfo),
    ]
    lib.dmcan_device_get_channel_baudrate.restype = c_bool

    lib.dmcan_device_set_channel_baudrate.argtypes = [
        c_vp,
        c_u8,
        ctypes.POINTER(_DmcanChannelCanInfo),
    ]
    lib.dmcan_device_set_channel_baudrate.restype = c_bool

    lib.dmcan_device_get_module_features.argtypes = [c_vp, ctypes.POINTER(c_u16)]
    lib.dmcan_device_get_module_features.restype = c_bool

    lib.dmcan_device_enable_can_res.argtypes = [c_vp, c_u8, c_bool]
    lib.dmcan_device_enable_can_res.restype = c_bool

    lib.dmcan_device_set_send_profile.argtypes = [c_vp, c_int]
    lib.dmcan_device_set_send_profile.restype = c_bool

    lib.dmcan_device_subscribe.argtypes = [
        c_vp,
        ctypes.POINTER(_DmcanSubscribeConfig),
        ctypes.POINTER(c_vp),
    ]
    lib.dmcan_device_subscribe.restype = c_bool

    lib.dmcan_device_unsubscribe.argtypes = [c_vp, c_vp]
    lib.dmcan_device_unsubscribe.restype = c_bool

    lib.dmcan_device_send_can.argtypes = [
        c_vp,
        c_u8,
        c_u32,
        c_bool,
        c_bool,
        c_bool,
        c_bool,
        c_u8,
        ctypes.POINTER(c_u8),
    ]
    lib.dmcan_device_send_can.restype = c_bool

    lib.dmcan_device_send_can_batch.argtypes = [
        c_vp,
        c_u8,
        ctypes.POINTER(_DmcanFrame),
        c_u32,
    ]
    lib.dmcan_device_send_can_batch.restype = c_bool


# ---------------------------------------------------------------------------
# URI helpers & Device enumeration
# ---------------------------------------------------------------------------


def is_dmcan_uri(port: str) -> bool:
    return isinstance(port, str) and port.strip().lower().startswith("dmcan://")


def format_dmcan_uri(selector: int | str = 0, channel: int = 0) -> str:
    return f"dmcan://{selector}/ch{int(channel)}"


def parse_dmcan_uri(uri: str) -> tuple[str, int]:
    """Parse `dmcan://<index|sn|auto>/ch<N>` into `(selector, channel)`."""
    if not is_dmcan_uri(uri):
        raise ValueError(f"不是有效的 dmcan URI: {uri!r}")
    body = uri.strip()[len("dmcan://") :]
    if "/" not in body:
        return body or "0", 0
    sel, ch_part = body.split("/", 1)
    ch_part = ch_part.strip().lower()
    if ch_part.startswith("ch"):
        ch_part = ch_part[2:]
    try:
        ch = int(ch_part)
    except ValueError as exc:
        raise ValueError(f"无效的通道号: {uri!r}") from exc
    if not (0 <= ch <= 3):
        raise ValueError(f"通道号超出范围 (0..3): {ch}")
    return (sel.strip() or "0"), ch


def _check_linux_usb_access(vid: int, pid: int) -> tuple[bool, str]:
    """Check whether any matching `/dev/bus/usb/BBB/DDD` node is RW accessible."""
    sys_usb = Path("/sys/bus/usb/devices")
    if not sys_usb.is_dir():
        return True, ""
    vid_hex = f"{vid:04x}"
    pid_hex = f"{pid:04x}"
    found_node = ""
    for dev_dir in sys_usb.iterdir():
        try:
            v_file = dev_dir / "idVendor"
            p_file = dev_dir / "idProduct"
            if not (v_file.is_file() and p_file.is_file()):
                continue
            if v_file.read_text().strip().lower() != vid_hex:
                continue
            if p_file.read_text().strip().lower() != pid_hex:
                continue
            busnum = int((dev_dir / "busnum").read_text().strip())
            devnum = int((dev_dir / "devnum").read_text().strip())
            node = f"/dev/bus/usb/{busnum:03d}/{devnum:03d}"
            found_node = node
            if os.access(node, os.R_OK | os.W_OK):
                return True, node
        except OSError:
            continue
    if found_node:
        return False, found_node
    return True, ""


def enumerate_dmcan_devices() -> list[dict]:
    """Enumerate present Damiao USB2CANFD devices without opening them."""
    try:
        lib = load_libdmcan()
    except DMCanFDError:
        return []

    ctx = ctypes.c_void_p()
    lib.dmcan_context_create(ctypes.byref(ctx))
    if not ctx.value:
        return []
    devices: list[dict] = []
    try:
        count = int(lib.dmcan_find_devices(ctx))
        for idx in range(max(count, 0)):
            handle = ctypes.c_void_p()
            if not lib.dmcan_device_get(ctx, ctypes.byref(handle), idx) or not handle.value:
                continue
            present = ctypes.c_bool(False)
            if not lib.dmcan_device_is_present(handle, ctypes.byref(present)) or not present.value:
                continue
            dtype = ctypes.c_int(3)
            pid = ctypes.c_int(0)
            vid = ctypes.c_int(0)
            sn_ptr = ctypes.c_char_p()
            lib.dmcan_device_get_info(
                handle,
                ctypes.byref(dtype),
                ctypes.byref(pid),
                ctypes.byref(vid),
                ctypes.byref(sn_ptr),
            )
            ch_count = DMCAN_DEVICE_CHANNELS.get(dtype.value, 0)
            if ch_count <= 0:
                continue
            sn = sn_ptr.value.decode("utf-8", "replace") if sn_ptr.value else ""
            access, usb_node = _check_linux_usb_access(vid.value, pid.value)
            devices.append(
                {
                    "index": idx,
                    "type": DMCAN_DEVICE_TYPE_NAMES.get(dtype.value, "UNKNOWN"),
                    "channels": ch_count,
                    "vid": vid.value,
                    "pid": pid.value,
                    "usb": f"{vid.value:04x}:{pid.value:04x}",
                    "serial": sn,
                    "access": access,
                    "usb_node": usb_node,
                }
            )
        return devices
    finally:
        lib.dmcan_context_destroy(ctx)


def enumerate_dmcan_channels() -> list[dict]:
    """Return one port-like descriptor dict per channel of each online USB2CANFD."""
    aliases = {0: "can_lower", 1: "can_upper"}
    out: list[dict] = []
    for dev in enumerate_dmcan_devices():
        selector = dev["serial"] if dev["serial"] else str(dev["index"])
        for ch in range(dev["channels"]):
            uri = format_dmcan_uri(selector, ch)
            out.append(
                {
                    "device": uri,
                    "backend": "dmcan_fd",
                    "description": f"DaMiao {dev['type']} CH{ch}",
                    "adapter": dev["type"],
                    "channel": ch,
                    "device_index": dev["index"],
                    "usb": dev["usb"],
                    "usable": bool(dev["access"]),
                    "access": bool(dev["access"]),
                    "alias": aliases.get(ch, f"ch{ch}"),
                    "location": dev["usb_node"],
                    "serial": dev["serial"],
                }
            )
    return out


# ---------------------------------------------------------------------------
# Low-level dual-channel USB2CANFD transport
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class RxCanFrame:
    channel: int
    can_id: int
    data: bytes
    hw_timestamp_us: int
    host_time_s: float


class DMCanFDAdapter:
    """Thread-safe wrapper around a single USB2CANFD_D device (1 or 2 channels)."""

    def __init__(
        self,
        channels: Sequence[int] = (0,),
        *,
        serial: str = "",
        device_index: Optional[int] = None,
        canfd: bool = False,
        brs: bool = False,
        nominal_bitrate: int = 1_000_000,
        data_bitrate: int = 5_000_000,
        enable_termination: bool = True,
        low_latency: bool = True,
        settle_ms: int = 1200,
        rx_queue_maxlen: int = 8192,
    ) -> None:
        uniq = sorted({int(c) for c in channels})
        if not uniq or any(not (0 <= c <= 3) for c in uniq):
            raise ValueError(f"无效通道列表: {channels!r}")
        self.channels = uniq
        self.serial = serial.strip()
        self.device_index = device_index
        self.canfd = bool(canfd)
        self.brs = bool(brs and canfd)
        self.nominal_bitrate = int(nominal_bitrate)
        self.data_bitrate = int(data_bitrate)
        self.enable_termination = bool(enable_termination)
        self.low_latency = bool(low_latency)
        self.settle_ms = int(settle_ms)

        self._lib: Optional[ctypes.CDLL] = None
        self._ctx: Optional[ctypes.c_void_p] = None
        self._dev: Optional[ctypes.c_void_p] = None
        self._sub: Optional[ctypes.c_void_p] = None
        self._cb_ref = None
        self._enabled_channels: list[int] = []
        self._opened = False
        self._tx_lock = threading.Lock()
        self._rx_queue: deque[RxCanFrame] = deque(maxlen=rx_queue_maxlen)
        self.device_type: str = ""
        self.device_serial: str = ""
        self.channel_count: int = 0
        self.tx_count: int = 0
        self.rx_count: int = 0
        self.tx_errors: int = 0
        self.bus_errors: int = 0

    def _err_msg(self, action: str) -> str:
        code = int(self._lib.dmcan_get_last_error()) if self._lib is not None else -1
        name = DMCAN_STATUS_NAMES.get(code, f"ERR_{code}")
        hint = ""
        if code == 5:
            hint = "（请确认已安装 99-dmcan.rules / 99-pikachu-usb.rules 并重新插拔设备，且未被其他进程占用）"
        return f"{action} 失败: {name}({code}){hint}"

    def open(self) -> None:
        if self._opened:
            return
        lib = load_libdmcan()
        self._lib = lib

        ctx = ctypes.c_void_p()
        lib.dmcan_context_create(ctypes.byref(ctx))
        if not ctx.value:
            raise DMCanFDError("dmcan_context_create 失败")
        self._ctx = ctx

        try:
            count = int(lib.dmcan_find_devices(ctx))
            if count <= 0:
                raise DMCanFDError("未检测到在线达妙 USB2CANFD 设备（请检查 USB 连接）")

            chosen = None
            chosen_type = 3
            chosen_sn = ""
            for idx in range(count):
                handle = ctypes.c_void_p()
                if not lib.dmcan_device_get(ctx, ctypes.byref(handle), idx) or not handle.value:
                    continue
                present = ctypes.c_bool(False)
                if not lib.dmcan_device_is_present(handle, ctypes.byref(present)) or not present.value:
                    continue
                dtype = ctypes.c_int(3)
                pid = ctypes.c_int(0)
                vid = ctypes.c_int(0)
                sn_ptr = ctypes.c_char_p()
                lib.dmcan_device_get_info(
                    handle, ctypes.byref(dtype), ctypes.byref(pid), ctypes.byref(vid), ctypes.byref(sn_ptr)
                )
                ch_n = DMCAN_DEVICE_CHANNELS.get(dtype.value, 0)
                if ch_n <= 0:
                    continue
                sn = sn_ptr.value.decode("utf-8", "replace") if sn_ptr.value else ""
                if self.serial:
                    if sn != self.serial:
                        continue
                elif self.device_index is not None:
                    if idx != self.device_index:
                        continue
                chosen = handle
                chosen_type = dtype.value
                chosen_sn = sn
                break

            if chosen is None:
                target = self.serial or (f"index={self.device_index}" if self.device_index is not None else "any")
                raise DMCanFDError(f"未找到匹配的 USB2CANFD 设备 ({target})")

            self._dev = chosen
            self.device_type = DMCAN_DEVICE_TYPE_NAMES.get(chosen_type, "UNKNOWN")
            self.device_serial = chosen_sn
            self.channel_count = DMCAN_DEVICE_CHANNELS.get(chosen_type, 0)

            for ch in self.channels:
                if ch >= self.channel_count:
                    raise DMCanFDError(
                        f"设备 {self.device_type} 仅支持 {self.channel_count} 个通道，无法打开 ch{ch}"
                    )

            # Do not hijack onboard CDC UART (/dev/ttyACM*)
            lib.dmcan_device_set_uart_auto_open(chosen, False)

            # Subscribe before open so no early frames are missed
            mask = 0
            for ch in self.channels:
                mask |= 1 << ch

            def _on_event(_dev_ptr, ev_ptr, _user_data):
                if not ev_ptr:
                    return
                ev = ev_ptr.contents
                if ev.type == DMCAN_EVENT_RX_FRAME and ev.frame:
                    fr = ev.frame.contents
                    dlen = min(int(fr.dlen), 64)
                    raw = bytes(fr.payload[:dlen])
                    self._rx_queue.append(
                        RxCanFrame(
                            channel=int(fr.channel),
                            can_id=int(fr.can_id),
                            data=raw,
                            hw_timestamp_us=int(fr.timestamp),
                            host_time_s=time.monotonic(),
                        )
                    )
                    self.rx_count += 1
                elif ev.type == DMCAN_EVENT_CHANNEL_ERROR:
                    self.bus_errors += 1

            self._cb_ref = _EventCallbackType(_on_event)
            sub_cfg = _DmcanSubscribeConfig(
                events=DMCAN_EVENT_RX_FRAME | DMCAN_EVENT_CHANNEL_ERROR,
                channel_mask=mask,
                callback=self._cb_ref,
                user_data=None,
            )
            sub_handle = ctypes.c_void_p()
            if not lib.dmcan_device_subscribe(chosen, ctypes.byref(sub_cfg), ctypes.byref(sub_handle)):
                raise DMCanFDError(self._err_msg("dmcan_device_subscribe"))
            self._sub = sub_handle

            if not lib.dmcan_device_open(chosen):
                raise DMCanFDError(self._err_msg("dmcan_device_open"))
            self._opened = True

            # Check firmware version early: libdmcan v2.1.0 requires V2.0.0+ firmware.
            # V1 firmware replies ASCII "app v1.x.x.x", which v2 parses with major > 20.
            fw = _DmcanFirmwareInfo()
            if lib.dmcan_device_get_firmware_info(chosen, ctypes.byref(fw)):
                build_str = fw.build_id.split(b"\x00", 1)[0].decode("ascii", "replace")
                is_v1 = (fw.version_valid and (fw.version.major < 2 or fw.version.major > 20)) or (
                    "v1." in build_str.lower()
                )
                if is_v1:
                    raise DMCanFDError(
                        f"检测到 {self.device_type} (SN={self.device_serial}) 运行老版 V1 固件 "
                        f"([{build_str}] / raw V{fw.version.major}.{fw.version.minor}.{fw.version.build})，"
                        "当前 libdmcan v2.1.0 需要 V2.0.0 及以上固件！请先使用达妙上位机将模块升级至 V2 固件。"
                    )

            # Configure baudrate only when needed (skip slow 1.2s settle if already matching)
            need_settle = False
            target_data_baud = self.data_bitrate if self.canfd else self.nominal_bitrate
            for ch in self.channels:
                cur = _DmcanChannelCanInfo()
                cur_ok = lib.dmcan_device_get_channel_baudrate(chosen, ch, ctypes.byref(cur))
                matches = (
                    cur_ok
                    and bool(cur.canfd) == self.canfd
                    and int(cur.can_baudrate) == self.nominal_bitrate
                    and (not self.canfd or int(cur.canfd_baudrate) == target_data_baud)
                    and bool(cur.retrans)
                )
                if not matches:
                    info = _DmcanChannelCanInfo(
                        canfd=self.canfd,
                        non_iso=False,
                        retrans=True,
                        can_baudrate=self.nominal_bitrate,
                        canfd_baudrate=target_data_baud,
                        can_sp=0.75,
                        canfd_sp=0.75,
                    )
                    if not lib.dmcan_device_set_channel_baudrate(chosen, ch, ctypes.byref(info)):
                        raise DMCanFDError(self._err_msg(f"set_channel_baudrate(ch{ch})"))
                    need_settle = True

            if need_settle and self.settle_ms > 0:
                time.sleep(self.settle_ms / 1000.0)

            for ch in self.channels:
                if not lib.dmcan_device_enable_channel(chosen, ch):
                    raise DMCanFDError(self._err_msg(f"enable_channel(ch{ch})"))
                self._enabled_channels.append(ch)

            if self.enable_termination:
                features = ctypes.c_uint16(0)
                if lib.dmcan_device_get_module_features(chosen, ctypes.byref(features)):
                    if features.value & DMCAN_MODULE_FEATURE_CAN_RES_SW:
                        for ch in self._enabled_channels:
                            lib.dmcan_device_enable_can_res(chosen, ch, True)

            if self.low_latency:
                lib.dmcan_device_set_send_profile(chosen, DMCAN_SEND_PROFILE_LOW_LATENCY)

        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        lib = self._lib
        dev = self._dev
        if lib is not None and dev is not None:
            if self._sub is not None:
                try:
                    lib.dmcan_device_unsubscribe(dev, self._sub)
                except Exception:
                    pass
                self._sub = None
            for ch in self._enabled_channels:
                try:
                    lib.dmcan_device_disable_channel(dev, ch)
                except Exception:
                    pass
            self._enabled_channels.clear()
            if self._opened:
                try:
                    lib.dmcan_device_close(dev)
                except Exception:
                    pass
        self._opened = False
        self._dev = None
        if lib is not None and self._ctx is not None:
            try:
                lib.dmcan_context_destroy(self._ctx)
            except Exception:
                pass
        self._ctx = None
        self._cb_ref = None

    @property
    def is_open(self) -> bool:
        return self._opened

    def send_frame(self, channel: int, can_id: int, data: bytes | bytearray | Sequence[int]) -> None:
        if not self._opened or self._lib is None or self._dev is None:
            raise DMCanFDError("USB2CANFD 设备未打开")
        raw = bytes(data)
        dlen = len(raw)
        if not self.canfd and dlen > 8:
            raise ValueError(f"经典 CAN 帧长度不能超过 8 字节 (got {dlen})")
        buf = (ctypes.c_uint8 * max(dlen, 1))(*raw)
        if not self._tx_lock.acquire(timeout=0.002):
            raise DMCanFDError("CAN TX lock timeout")
        try:
            inhibit = getattr(self, "motion_inhibit", None)
            is_motion = can_id != 0x7FF and raw != bytes([0xFF] * 7 + [0xFD])
            if inhibit is not None and inhibit.is_set() and is_motion:
                raise DMCanFDError("Motion transmission inhibited")
            ok = self._lib.dmcan_device_send_can(
                self._dev,
                int(channel),
                int(can_id),
                self.canfd,
                False,
                False,
                self.brs,
                dlen,
                buf,
            )
            if not ok:
                self.tx_errors += 1
                raise DMCanFDError(self._err_msg(f"send_can(ch{channel}, 0x{can_id:X})"))
            self.tx_count += 1
        finally:
            self._tx_lock.release()

    def send_batch(self, channel: int, frames: Sequence[tuple[int, bytes | bytearray]]) -> None:
        if not frames:
            return
        if not self._opened or self._lib is None or self._dev is None:
            raise DMCanFDError("USB2CANFD 设备未打开")
        arr = (_DmcanFrame * len(frames))()
        for i, (can_id, payload) in enumerate(frames):
            raw = bytes(payload)
            dlen = len(raw)
            fr = arr[i]
            fr.can_id = int(can_id)
            fr.canfd = self.canfd
            fr.ext = False
            fr.rtr = False
            fr.brs = self.brs
            fr.dlen = dlen
            for j, b in enumerate(raw):
                fr.payload[j] = b
        if not self._tx_lock.acquire(timeout=0.002):
            raise DMCanFDError("CAN TX lock timeout")
        try:
            inhibit = getattr(self, "motion_inhibit", None)
            if inhibit is not None and inhibit.is_set() and any(cid != 0x7FF for cid, _ in frames):
                raise DMCanFDError("Motion transmission inhibited")
            ok = self._lib.dmcan_device_send_can_batch(
                self._dev, int(channel), arr, len(frames)
            )
            if not ok:
                self.tx_errors += len(frames)
                raise DMCanFDError(self._err_msg(f"send_can_batch(ch{channel}, n={len(frames)})"))
            self.tx_count += len(frames)
        finally:
            self._tx_lock.release()

    def drain_rx(self) -> list[RxCanFrame]:
        out: list[RxCanFrame] = []
        q = self._rx_queue
        while True:
            try:
                out.append(q.popleft())
            except IndexError:
                break
        return out


# ---------------------------------------------------------------------------
# High-level multi-channel Damiao motor controller (DM_CAN compatible)
# ---------------------------------------------------------------------------


class DMCanFDController:
    """Multi-channel Damiao controller backed by `DMCanFDAdapter` (or a test mock).

    API is intentionally compatible with `DM_CAN.MotorControl` so `01-motors/test`
    and `01-motors/sysid_free` can operate uniformly on dual-channel USB2CANFD_D.
    """

    Limit_Param = [
        [12.5, 30, 10],      # DM4310
        [12.5, 50, 10],      # DM4310_48V
        [12.5, 8, 28],       # DM4340
        [12.5, 10, 28],      # DM4340_48V
        [12.5, 45, 20],      # DM6006
        [12.5, 45, 40],      # DM8006
        [12.5, 45, 54],      # DM8009
        [12.5, 25, 200],     # DM10010L
        [12.5, 20, 200],     # DM10010
        [12.5, 280, 1],      # DMH3510
        [12.5, 45, 10],      # DMH6215
        [12.5, 45, 10],      # DMG6220
        [12.5, 30, 10],      # DM4310P (10:1)
        [12.566, 50, 5],     # DM3507  (7:1)
    ]

    def __init__(
        self,
        adapter: DMCanFDAdapter,
        *,
        on_tx: Optional[Callable[[int, int, bytes, float, float], None]] = None,
        on_rx: Optional[Callable[[RxCanFrame], None]] = None,
    ) -> None:
        self.adapter = adapter
        self.on_tx = on_tx
        self.on_rx = on_rx
        self.Limit_Param = [list(row) for row in self.Limit_Param]
        # Maps keyed by (channel, id) so identical IDs on different channels never collide
        self.tx_motors_map: dict[tuple[int, int], Motor] = {}
        self.rx_motors_map: dict[tuple[int, int], Motor] = {}
        self.motor_channel: dict[int, int] = {}  # id(motor) -> channel
        self._lock = threading.Lock()
        self.max_feedback_age_s: float | None = None
        self._param_requested_at: dict[tuple[int, int], float] = {}

    def addMotor(self, motor: Motor, channel: int = 0) -> bool:
        ch = int(channel)
        self.tx_motors_map[(ch, motor.SlaveID)] = motor
        if motor.MasterID != 0:
            self.rx_motors_map[(ch, motor.MasterID)] = motor
        self.motor_channel[id(motor)] = ch
        return True

    def channel_of(self, motor: Motor) -> int:
        return self.motor_channel.get(id(motor), 0)

    def change_limit_param(self, motor_type: DM_Motor_Type, PMAX: float, VMAX: float, TMAX: float) -> None:
        self.Limit_Param[int(motor_type)][0] = float(PMAX)
        self.Limit_Param[int(motor_type)][1] = float(VMAX)
        self.Limit_Param[int(motor_type)][2] = float(TMAX)

    def close(self) -> None:
        self.adapter.close()

    def _send(self, channel: int, can_id: int, data: bytes) -> None:
        t0 = time.monotonic()
        self.adapter.send_frame(channel, can_id, data)
        t1 = time.monotonic()
        if self.on_tx is not None:
            self.on_tx(channel, can_id, data, t0, t1)

    def _send_batch(self, channel: int, frames: Sequence[tuple[int, bytes]]) -> None:
        if not frames:
            return
        t0 = time.monotonic()
        self.adapter.send_batch(channel, frames)
        t1 = time.monotonic()
        if self.on_tx is not None:
            for can_id, data in frames:
                self.on_tx(channel, can_id, data, t0, t1)

    def _encode_mit_bytes(
        self, motor: Motor, kp: float, kd: float, q: float, dq: float, tau: float
    ) -> bytes:
        Q_MAX, DQ_MAX, TAU_MAX = self.Limit_Param[int(motor.MotorType)]
        q_uint = float_to_uint(q, -Q_MAX, Q_MAX, 16)
        dq_uint = float_to_uint(dq, -DQ_MAX, DQ_MAX, 12)
        kp_uint = float_to_uint(kp, 0.0, 500.0, 12)
        kd_uint = float_to_uint(kd, 0.0, 5.0, 12)
        tau_uint = float_to_uint(tau, -TAU_MAX, TAU_MAX, 12)
        return bytes(
            [
                (q_uint >> 8) & 0xFF,
                q_uint & 0xFF,
                (dq_uint >> 4) & 0xFF,
                (((dq_uint & 0xF) << 4) | ((kp_uint >> 8) & 0xF)) & 0xFF,
                kp_uint & 0xFF,
                (kd_uint >> 4) & 0xFF,
                (((kd_uint & 0xF) << 4) | ((tau_uint >> 8) & 0xF)) & 0xFF,
                tau_uint & 0xFF,
            ]
        )

    def _dispatch_frame(self, fr: RxCanFrame) -> None:
        if self.on_rx is not None:
            self.on_rx(fr)
        data = fr.data
        age = time.monotonic() - fr.host_time_s
        if not 0 <= age or (self.max_feedback_age_s is not None and age > self.max_feedback_age_s):
            return
        if len(data) < 6:
            return
        # Check parameter reply first (0x33 read / 0x55 write)
        if len(data) >= 8 and data[2] in (0x33, 0x55):
            slave_id = data[0] | (data[1] << 8)
            motor = self.tx_motors_map.get((fr.channel, slave_id))
            if motor is not None:
                rid = data[3]
                if fr.host_time_s < self._param_requested_at.get((id(motor), rid), 0.0):
                    return
                raw4 = data[4:8]
                val = uint8s_to_uint32(*raw4) if rid in _UINT32_RIDS else uint8s_to_float(*raw4)
                motor.temp_param_dict[rid] = val
                return

        motor = self.rx_motors_map.get((fr.channel, fr.can_id))
        if motor is None:
            motor = self.tx_motors_map.get((fr.channel, data[0] & 0x0F))
        if motor is None:
            return

        err = (data[0] >> 4) & 0x0F
        q_uint = (data[1] << 8) | data[2]
        dq_uint = (data[3] << 4) | (data[4] >> 4)
        tau_uint = ((data[4] & 0x0F) << 8) | data[5]
        t_mos = float(data[6]) if len(data) > 6 else 0.0
        t_rotor = float(data[7]) if len(data) > 7 else 0.0

        Q_MAX, DQ_MAX, TAU_MAX = self.Limit_Param[int(motor.MotorType)]
        q = uint_to_float(q_uint, -Q_MAX, Q_MAX, 16)
        dq = uint_to_float(dq_uint, -DQ_MAX, DQ_MAX, 12)
        tau = uint_to_float(tau_uint, -TAU_MAX, TAU_MAX, 12)
        motor.recv_data(q, dq, tau, err=err, t_mos=t_mos, t_rotor=t_rotor, received_at=fr.host_time_s)

    def recv(self) -> int:
        with self._lock:
            frames = self.adapter.drain_rx()
            for fr in frames:
                self._dispatch_frame(fr)
        return len(frames)

    def send_special(self, motor: Motor, cmd: int, *, wait_s: float = 0.0) -> None:
        ch = self.channel_of(motor)
        payload = bytes([0xFF] * 7 + [cmd & 0xFF])
        self._send(ch, motor.SlaveID, payload)
        if wait_s > 0:
            time.sleep(wait_s)
            self.recv()

    def enable(self, motor: Motor) -> None:
        self.send_special(motor, 0xFC, wait_s=0.02)

    def disable(self, motor: Motor) -> None:
        self.send_special(motor, 0xFD, wait_s=0.02)

    def clear_fault(self, motor: Motor) -> None:
        self.send_special(motor, 0xFB, wait_s=0.02)

    def set_zero_position(self, motor: Motor) -> None:
        self.send_special(motor, 0xFE, wait_s=0.05)

    def refresh_motor_status(self, motor: Motor, recv_now: bool = True) -> None:
        ch = self.channel_of(motor)
        can_id_l = motor.SlaveID & 0xFF
        can_id_h = (motor.SlaveID >> 8) & 0xFF
        payload = bytes([can_id_l, can_id_h, 0xCC, 0x00, 0x00, 0x00, 0x00, 0x00])
        self._send(ch, 0x7FF, payload)
        if recv_now:
            time.sleep(0.002)
            self.recv()

    def refresh_batch(self, motors: Sequence[Motor]) -> None:
        by_ch: dict[int, list[tuple[int, bytes]]] = {}
        for m in motors:
            ch = self.channel_of(m)
            payload = bytes([m.SlaveID & 0xFF, (m.SlaveID >> 8) & 0xFF, 0xCC, 0, 0, 0, 0, 0])
            by_ch.setdefault(ch, []).append((0x7FF, payload))
        for ch, frames in by_ch.items():
            self._send_batch(ch, frames)

    def controlMIT(
        self,
        motor: Motor,
        kp: float,
        kd: float,
        q: float,
        dq: float,
        tau: float,
        recv_now: bool = True,
    ) -> None:
        ch = self.channel_of(motor)
        payload = self._encode_mit_bytes(motor, kp, kd, q, dq, tau)
        self._send(ch, motor.SlaveID, payload)
        if recv_now:
            time.sleep(0.001)
            self.recv()

    def controlMIT_batch(
        self, commands: Sequence[tuple[Motor, float, float, float, float, float]]
    ) -> None:
        """Send a batch of MIT commands grouped by channel in one USB submission per channel."""
        by_ch: dict[int, list[tuple[int, bytes]]] = {}
        for motor, kp, kd, q, dq, tau in commands:
            ch = self.channel_of(motor)
            payload = self._encode_mit_bytes(motor, kp, kd, q, dq, tau)
            by_ch.setdefault(ch, []).append((motor.SlaveID, payload))
        for ch, frames in by_ch.items():
            self._send_batch(ch, frames)

    def read_motor_param(self, motor: Motor, RID: int | DM_variable, timeout_s: float = 0.08):
        rid = int(RID)
        ch = self.channel_of(motor)
        motor.temp_param_dict.pop(rid, None)
        payload = bytes([motor.SlaveID & 0xFF, (motor.SlaveID >> 8) & 0xFF, 0x33, rid, 0, 0, 0, 0])
        for _ in range(2):
            self._param_requested_at[(id(motor), rid)] = time.monotonic()
            self._send(ch, 0x7FF, payload)
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                self.recv()
                if rid in motor.temp_param_dict:
                    return motor.temp_param_dict[rid]
                time.sleep(0.0003)
        return None

    def change_motor_param(self, motor: Motor, RID: int | DM_variable, data) -> bool:
        rid = int(RID)
        ch = self.channel_of(motor)
        motor.temp_param_dict.pop(rid, None)
        if rid in _UINT32_RIDS:
            raw4 = struct.pack("<I", int(data) & 0xFFFFFFFF)
        else:
            raw4 = struct.pack("<f", float(data))
        payload = bytes([motor.SlaveID & 0xFF, (motor.SlaveID >> 8) & 0xFF, 0x55, rid]) + raw4
        self._send(ch, 0x7FF, payload)
        deadline = time.monotonic() + 0.08
        while time.monotonic() < deadline:
            self.recv()
            if rid in motor.temp_param_dict:
                return True
            time.sleep(0.0005)
        return False

    def switchControlMode(self, motor: Motor, control_mode: Control_Type) -> bool:
        rid = int(DM_variable.CTRL_MODE)
        target = int(control_mode)
        if self.change_motor_param(motor, rid, target):
            return motor.temp_param_dict.get(rid) == target
        return False
