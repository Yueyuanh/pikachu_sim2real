#!/usr/bin/env python3
"""Read and print raw HiPNUC HI13/HI91 IMU frames directly from serial port.

Zero third-party serial dependencies (uses Linux termios via digital_twin.core.imu_driver).
Shows both the raw chip fields (main_status / coord mode / raw euler / raw quat / acc / gyro)
and the standard FLU (ZYX) RPY decoded from raw_quat_wxyz, with optional --mount-rpy preview.

Examples:
    python3 scripts/read_imu_raw.py
    python3 scripts/read_imu_raw.py --port /dev/usb_imu --baudrate 115200 --hz 10
    python3 scripts/read_imu_raw.py --mount-rpy 0,0,90
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import time

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from digital_twin.core.imu_driver import (  # noqa: E402
    _FallbackHi91Decoder,
    _PosixSerialPort,
    _load_official_hipnuc_decoder,
)
from digital_twin.core.state_bus import (  # noqa: E402
    euler_rpy_to_quat,
    quat_conj,
    quat_mul,
    quat_normalize,
    quat_rotate_vec,
    quat_to_euler_rpy,
)

_COORD_NAMES = {
    0: "ENU (X=East/Right, Y=North/Fwd, Z=Up)",
    4: "ROS/FLU (X=Fwd, Y=Left, Z=Up)",
}


def _parse_rpy(text: str | None) -> tuple[float, float, float] | None:
    if not text:
        return None
    parts = [float(x.strip()) for x in text.split(",")]
    if len(parts) != 3:
        raise ValueError("--mount-rpy must have 3 comma-separated degrees, e.g. 0,0,90")
    return (parts[0], parts[1], parts[2])


def main() -> int:
    parser = argparse.ArgumentParser(description="Read raw HiPNUC IMU frames from serial.")
    parser.add_argument("--port", default="/dev/usb_imu", help="Serial device path (default: /dev/usb_imu)")
    parser.add_argument("--baudrate", type=int, default=115200, help="Baudrate (default: 115200)")
    parser.add_argument("--hz", type=float, default=10.0, help="Terminal print rate in Hz (default: 10)")
    parser.add_argument("--count", type=int, default=0, help="Stop after N printed frames (0 = continuous)")
    parser.add_argument(
        "--mount-rpy",
        default=None,
        help="Optional preview mount_rpy_deg (roll,pitch,yaw), e.g. 0,0,90",
    )
    args = parser.parse_args()

    mount_rpy = _parse_rpy(args.mount_rpy)
    q_mount = (
        euler_rpy_to_quat(*(math.radians(v) for v in mount_rpy))
        if mount_rpy is not None
        else None
    )

    dec_cls = _load_official_hipnuc_decoder()
    use_official = dec_cls is not None
    decoder = dec_cls() if use_official else _FallbackHi91Decoder()

    sp = _PosixSerialPort(args.port, args.baudrate)
    sp.open()
    print(
        f"[IMU RAW] Opened {args.port} @ {args.baudrate} bps "
        f"(decoder={'official_hipnuc' if use_official else 'fallback_hi91'})"
    )
    if mount_rpy is not None:
        print(f"[IMU RAW] Previewing mount_rpy_deg={mount_rpy}")
    print("Press Ctrl+C to exit.\n")

    print_period = 1.0 / max(args.hz, 0.5)
    last_print = 0.0
    rate_t0 = time.monotonic()
    rate_cnt = 0
    rate_hz = 0.0
    printed = 0

    try:
        while True:
            chunk = sp.read(512, timeout_s=0.05)
            if not chunk:
                continue
            samples = decoder.feed(chunk)
            if not samples:
                continue

            now = time.monotonic()
            rate_cnt += len(samples)
            dt_rate = now - rate_t0
            if dt_rate >= 1.0:
                rate_hz = rate_cnt / dt_rate
                rate_cnt = 0
                rate_t0 = now

            if now - last_print < print_period:
                continue
            last_print = now

            s = samples[-1]
            if use_official:
                vals = s.values
                pkt_type = s.type
                main_status = int(vals.get("main_status", 0))
                flags = vals.get("status_flags", [])
                eul_raw = s.euler_rad or (0.0, 0.0, 0.0)
                q_raw = s.quaternion_wxyz or (1.0, 0.0, 0.0, 0.0)
                acc_raw = s.acceleration_m_s2 or (0.0, 0.0, 0.0)
                gyr_raw = s.angular_velocity_rad_s or (0.0, 0.0, 0.0)
                temp_c = float(s.temperature_c) if s.temperature_c is not None else 0.0
            else:
                pkt_type = s.get("type", "HI91")
                main_status = 0
                flags = []
                eul_raw = s.get("euler_rad", (0.0, 0.0, 0.0))
                q_raw = s.get("quaternion_wxyz", (1.0, 0.0, 0.0, 0.0))
                acc_raw = s.get("acceleration_m_s2", (0.0, 0.0, 0.0))
                gyr_raw = s.get("angular_velocity_rad_s", (0.0, 0.0, 0.0))
                temp_c = float(s.get("temperature_c", 0.0))

            coord_bits = main_status & 0x07
            coord_str = _COORD_NAMES.get(coord_bits, f"UNKNOWN({coord_bits})")
            eul_raw_deg = [math.degrees(x) for x in eul_raw]
            q_zyx_deg = [math.degrees(x) for x in quat_to_euler_rpy(np.asarray(q_raw, dtype=np.float64))]
            gyr_deg = [math.degrees(x) for x in gyr_raw]

            print(
                f"[{pkt_type} | {rate_hz:5.1f}Hz | status=0x{main_status:04x} {coord_str} | T={temp_c:.1f}C | flags={flags}]\n"
                f"  chip_euler_deg (上位机显示) : [{eul_raw_deg[0]:+7.2f}, {eul_raw_deg[1]:+7.2f}, {eul_raw_deg[2]:+7.2f}]\n"
                f"  raw_quat_wxyz  (原始四元数) : [{q_raw[0]:+.4f}, {q_raw[1]:+.4f}, {q_raw[2]:+.4f}, {q_raw[3]:+.4f}]\n"
                f"  quat->FLU_rpy  (数字孪生直接): roll={q_zyx_deg[0]:+7.2f}°  pitch={q_zyx_deg[1]:+7.2f}°  yaw={q_zyx_deg[2]:+7.2f}°\n"
                f"  raw_acc (m/s^2)             : [{acc_raw[0]:+7.3f}, {acc_raw[1]:+7.3f}, {acc_raw[2]:+7.3f}]\n"
                f"  raw_gyro (deg/s)            : [{gyr_deg[0]:+7.2f}, {gyr_deg[1]:+7.2f}, {gyr_deg[2]:+7.2f}]"
            )

            if q_mount is not None:
                q_body = quat_normalize(quat_mul(quat_normalize(q_raw), q_mount))
                b_rpy = [math.degrees(x) for x in quat_to_euler_rpy(q_body)]
                q_m_inv = quat_conj(q_mount)
                acc_b = quat_rotate_vec(q_m_inv, np.asarray(acc_raw, dtype=np.float64))
                gyr_b = [math.degrees(x) for x in quat_rotate_vec(q_m_inv, np.asarray(gyr_raw, dtype=np.float64))]
                print(
                    f"  [mount {mount_rpy}] FLU_rpy : roll={b_rpy[0]:+7.2f}°  pitch={b_rpy[1]:+7.2f}°  yaw={b_rpy[2]:+7.2f}°\n"
                    f"  [mount {mount_rpy}] acc_b   : [{acc_b[0]:+7.3f}, {acc_b[1]:+7.3f}, {acc_b[2]:+7.3f}]  "
                    f"gyro_b(deg/s): [{gyr_b[0]:+6.2f}, {gyr_b[1]:+6.2f}, {gyr_b[2]:+6.2f}]"
                )
            print()

            printed += 1
            if args.count > 0 and printed >= args.count:
                break
    except KeyboardInterrupt:
        print("\n[IMU RAW] Stopped.")
    finally:
        sp.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
