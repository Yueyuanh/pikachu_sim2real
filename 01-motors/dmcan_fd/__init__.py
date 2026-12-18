"""Shared dual-channel Damiao USB2CANFD_D driver (libdmcan.so ctypes wrapper)."""

from .dmcan_bus import (
    DMCAN_PID_DUAL,
    DMCAN_PID_SINGLE,
    DMCAN_VID,
    DMCanFDAdapter,
    DMCanFDController,
    DMCanFDError,
    RxCanFrame,
    enumerate_dmcan_channels,
    enumerate_dmcan_devices,
    format_dmcan_uri,
    is_dmcan_uri,
    load_libdmcan,
    parse_dmcan_uri,
)

__all__ = [
    "DMCAN_VID",
    "DMCAN_PID_DUAL",
    "DMCAN_PID_SINGLE",
    "DMCanFDError",
    "RxCanFrame",
    "DMCanFDAdapter",
    "DMCanFDController",
    "load_libdmcan",
    "enumerate_dmcan_devices",
    "enumerate_dmcan_channels",
    "is_dmcan_uri",
    "parse_dmcan_uri",
    "format_dmcan_uri",
]
