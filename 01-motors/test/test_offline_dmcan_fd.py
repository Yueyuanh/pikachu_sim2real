#!/usr/bin/env python3
"""Offline unit tests for shared dual-channel USB2CANFD driver and 01-motors/test."""

from __future__ import annotations

from collections import deque
from pathlib import Path
import struct
import subprocess
import sys
import time
import unittest

_TEST_DIR = Path(__file__).resolve().parent
_MOTORS_DIR = _TEST_DIR.parent
for _p in (str(_TEST_DIR), str(_MOTORS_DIR), str(_MOTORS_DIR / "dm_control_python_v1")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from DM_CAN import Control_Type, DM_Motor_Type, DM_variable, Motor, float_to_uint, uint_to_float  # noqa: E402
from _common import create_test_motors, format_err, resolve_motor_gains, send_mit_all  # noqa: E402
from dmcan_fd import (  # noqa: E402
    DMCanFDController,
    RxCanFrame,
    enumerate_dmcan_devices,
    format_dmcan_uri,
    is_dmcan_uri,
    load_libdmcan,
    parse_dmcan_uri,
)


class FakeDMCanFDAdapter:
    """In-memory dual-channel USB2CANFD simulator (ch0 + ch1)."""

    def __init__(self, motors_by_key: dict[tuple[int, int], tuple[int, DM_Motor_Type]]):
        # motors_by_key: (channel, tx_id) -> (rx_id, mtype)
        self.motors = motors_by_key
        self.q = {k: 0.0 for k in motors_by_key}
        self.err = {k: 0 for k in motors_by_key}
        self.ctrl_mode = {k: 1 for k in motors_by_key}
        self.rx_queue: deque[RxCanFrame] = deque()
        self.tx_log: list[tuple[int, int, bytes]] = []
        self.batch_calls: list[tuple[int, int]] = []
        self.closed = False
        self._hw_ts = 1000

    def _limits(self, mtype: DM_Motor_Type) -> tuple[float, float, float]:
        if mtype == DM_Motor_Type.DM3507:
            return (12.566, 50.0, 5.0)
        return (12.5, 30.0, 10.0)

    def _push_status(self, ch: int, tx_id: int) -> None:
        rx_id, mtype = self.motors[(ch, tx_id)]
        pmax, vmax, tmax = self._limits(mtype)
        q_u = float_to_uint(self.q[(ch, tx_id)], -pmax, pmax, 16)
        dq_u = float_to_uint(0.0, -vmax, vmax, 12)
        tau_u = float_to_uint(0.0, -tmax, tmax, 12)
        id_hi = (tx_id >> 4) & 0xF
        state_nibble = (self.err[(ch, tx_id)] | id_hi) & 0xF
        d0 = (state_nibble << 4) | (tx_id & 0xF)
        payload = bytes(
            [
                d0,
                (q_u >> 8) & 0xFF,
                q_u & 0xFF,
                (dq_u >> 4) & 0xFF,
                ((dq_u & 0xF) << 4) | ((tau_u >> 8) & 0xF),
                tau_u & 0xFF,
                28,
                26,
            ]
        )
        self._hw_ts += 250
        self.rx_queue.append(
            RxCanFrame(
                channel=ch,
                can_id=rx_id,
                data=payload,
                hw_timestamp_us=self._hw_ts,
                host_time_s=time.monotonic(),
            )
        )

    def send_frame(self, channel: int, can_id: int, data: bytes) -> None:
        raw = bytes(data)
        self.tx_log.append((channel, can_id, raw))
        if can_id == 0x7FF:
            tx_id = raw[0] | (raw[1] << 8)
            key = (channel, tx_id)
            if key not in self.motors:
                return
            rx_id, mtype = self.motors[key]
            cmd = raw[2]
            if cmd == 0xCC:
                self._push_status(channel, tx_id)
            elif cmd == 0x33:
                rid = raw[3]
                pmax, vmax, tmax = self._limits(mtype)
                vals = {
                    int(DM_variable.MST_ID): rx_id,
                    int(DM_variable.ESC_ID): tx_id,
                    int(DM_variable.CTRL_MODE): self.ctrl_mode[key],
                    int(DM_variable.PMAX): pmax,
                    int(DM_variable.VMAX): vmax,
                    int(DM_variable.TMAX): tmax,
                    int(DM_variable.Gr): 7.0 if mtype == DM_Motor_Type.DM3507 else 10.0,
                    int(DM_variable.sub_ver): 7020,
                }
                val = vals.get(rid, 0)
                is_u32 = rid in {7, 8, 9, 10, 13, 14, 15, 16, 17, 18, 19, 20, 35, 36, 54, 55, 56}
                packed = struct.pack("<I" if is_u32 else "<f", val)
                self._hw_ts += 250
                self.rx_queue.append(
                    RxCanFrame(
                        channel=channel,
                        can_id=rx_id,
                        data=bytes([tx_id & 0xFF, (tx_id >> 8) & 0xFF, 0x33, rid]) + packed,
                        hw_timestamp_us=self._hw_ts,
                        host_time_s=time.monotonic(),
                    )
                )
            elif cmd == 0x55:
                rid = raw[3]
                if rid == int(DM_variable.CTRL_MODE):
                    self.ctrl_mode[key] = struct.unpack("<I", raw[4:8])[0]
                self._hw_ts += 250
                self.rx_queue.append(
                    RxCanFrame(
                        channel=channel,
                        can_id=rx_id,
                        data=bytes([tx_id & 0xFF, (tx_id >> 8) & 0xFF, 0x55, rid]) + raw[4:8],
                        hw_timestamp_us=self._hw_ts,
                        host_time_s=time.monotonic(),
                    )
                )
            return

        key = (channel, can_id)
        if key not in self.motors:
            return
        if raw[:7] == bytes([0xFF] * 7):
            if raw[7] == 0xFC:
                self.err[key] = 1
            elif raw[7] in (0xFD, 0xFB):
                self.err[key] = 0
            self._push_status(channel, can_id)
        else:
            _, mtype = self.motors[key]
            pmax, _, _ = self._limits(mtype)
            q_u = (raw[0] << 8) | raw[1]
            q_des = uint_to_float(q_u, -pmax, pmax, 16)
            self.q[key] = q_des
            self._push_status(channel, can_id)

    def send_batch(self, channel: int, frames: list[tuple[int, bytes]]) -> None:
        self.batch_calls.append((channel, len(frames)))
        for can_id, data in frames:
            self.send_frame(channel, can_id, data)

    def drain_rx(self) -> list[RxCanFrame]:
        out = list(self.rx_queue)
        self.rx_queue.clear()
        return out

    def close(self) -> None:
        self.closed = True


class DualUSB2CANFDTests(unittest.TestCase):
    def test_uri_helpers(self):
        self.assertTrue(is_dmcan_uri("dmcan://0/ch0"))
        self.assertFalse(is_dmcan_uri("/dev/ttyACM0"))
        self.assertEqual(parse_dmcan_uri("dmcan://0/ch1"), ("0", 1))
        self.assertEqual(parse_dmcan_uri("dmcan://SN1234/ch0"), ("SN1234", 0))
        self.assertEqual(format_dmcan_uri(0, 1), "dmcan://0/ch1")
        with self.assertRaises(ValueError):
            parse_dmcan_uri("dmcan://0/ch9")

    def test_libdmcan_loads_and_enumerates_readonly(self):
        lib = load_libdmcan()
        self.assertIsNotNone(lib)
        devs = enumerate_dmcan_devices()
        self.assertIsInstance(devs, list)

    def test_dual_channel_controller_routing_and_batch(self):
        fake = FakeDMCanFDAdapter(
            {
                (0, 0x11): (0xA1, DM_Motor_Type.DM4310P),
                (0, 0x12): (0xA2, DM_Motor_Type.DM4310),
                (1, 0x33): (0xC3, DM_Motor_Type.DM3507),
            }
        )
        ctrl = DMCanFDController(fake)
        entries = create_test_motors("both", channel="0") + create_test_motors("33", channel="1")
        self.assertEqual([e.channel for e in entries], [0, 0, 1])
        for e in entries:
            ctrl.addMotor(e.motor, channel=e.channel)

        # Register read on both channels
        for e in entries:
            pmax = ctrl.read_motor_param(e.motor, DM_variable.PMAX)
            expected = 12.566 if e.model_name == "DM3507" else 12.5
            self.assertAlmostEqual(pmax, expected, places=3)
            self.assertTrue(ctrl.switchControlMode(e.motor, Control_Type.MIT))

        # Batch MIT across ch0 (2 motors) and ch1 (1 motor)
        cmds = [
            (entries[0].motor, 8.0, 0.8, 0.25, 0.0, 0.0),
            (entries[1].motor, 8.0, 0.8, -0.35, 0.0, 0.0),
            (entries[2].motor, 4.0, 0.3, 0.45, 0.0, 0.0),
        ]
        send_mit_all(ctrl, cmds)
        n = ctrl.recv()
        self.assertEqual(n, 3)
        self.assertEqual(fake.batch_calls, [(0, 2), (1, 1)])
        self.assertAlmostEqual(entries[0].motor.getPosition(), 0.25, places=3)
        self.assertAlmostEqual(entries[1].motor.getPosition(), -0.35, places=3)
        self.assertAlmostEqual(entries[2].motor.getPosition(), 0.45, places=3)
        self.assertEqual(entries[2].motor.getTempMos(), 28.0)

        ctrl.close()
        self.assertTrue(fake.closed)

    def test_topology_groups_and_channel_override(self):
        legs = create_test_motors("legs", channel="auto")
        upper = create_test_motors("upper", channel="auto")
        full = create_test_motors("full", channel="auto")
        self.assertEqual(len(legs), 10)
        self.assertEqual(len(upper), 10)
        self.assertEqual(len(full), 20)
        self.assertTrue(all(e.bus_name == "can_lower" for e in legs))
        self.assertTrue(all(e.bus_name == "can_upper" for e in upper))

        forced = create_test_motors("all", channel="1")
        self.assertEqual([e.channel for e in forced], [1, 1, 1])

    def test_error_formatting_and_dm3507_gain_guard(self):
        self.assertIn("待机/叠加", format_err(0x1, 0x11))
        self.assertIn("待机/叠加", format_err(0x3, 0x33))
        self.assertIn("过流", format_err(0xA, 0x11))
        m3507 = create_test_motors("33")[0].motor
        self.assertEqual(resolve_motor_gains(m3507, 10.0, 1.0), (4.0, 0.3))

    def test_cli_help_smoke(self):
        for script in (
            "test_01_read_status.py",
            "test_02_mit_damping.py",
            "test_03_mit_sine.py",
            "test_04_rate_benchmark.py",
        ):
            r = subprocess.run(
                [sys.executable, str(_TEST_DIR / script), "--help"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(r.returncode, 0, msg=f"{script}: {r.stderr}")
            self.assertIn("--backend", r.stdout)
            self.assertIn("--channel", r.stdout)


if __name__ == "__main__":
    unittest.main()
