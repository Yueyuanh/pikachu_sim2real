"""Focused offline servo tests using captured DSPower register replies."""
import os
import select
import threading
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

import yaml

from digital_twin.core.dspower import Calibration, JOINTS, SLOW, ServoBridge, ds
from digital_twin.core.hardware_bridge import MockHardwareMirror
from digital_twin.core.mjlab_backend import MjlabDigitalTwinBackend
from digital_twin.core.state_bus import MJCF_TO_IDX, TwinMode

ROOT = Path(__file__).resolve().parents[2]


class CapturedBus:
    def __init__(self):
        self.writes = []
        self.status = {}
        self.values = {}
        for line in (ROOT / "01-motors/dspower/records/20261221_id1.txt").read_text().splitlines():
            if line.startswith("TX "):
                request = bytes.fromhex(line[3:])
            if line.startswith("RX ") and request[4] == 2:
                self.values[request[5]] = bytes.fromhex(line[3:])[5:-1]

    def query(self, sid, addr, size):
        data = bytes([sid]) if addr == 5 else self.values[addr]
        assert len(data) == size
        return self.status.get(sid, 0), data

    def send(self, frame):
        self.writes.append(frame)
        if frame[5] == 40:
            self.values[40] = frame[6:7]
        if frame[5] == 42:
            self.values[42] = frame[6:8]


def populate(bridge):
    bridge._bus = CapturedBus()
    for sid in JOINTS:
        for cursor in range(len(SLOW)):
            bridge._sample(sid, cursor)
        bridge.cal[sid] = Calibration(sid, 2048)


class ServoTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cfg = yaml.safe_load((ROOT / "digital_twin/configs/twin_config.yaml").read_text())
        cls.backend = MjlabDigitalTwinBackend(cfg, hw_mirror=MockHardwareMirror())

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.b = self.backend.servos = ServoBridge(writable=True, calibration_file=Path(tmp.name) / "c.yaml")
        self.backend.clear_estop()
        self.backend.set_mode(TwinMode.SYNC_MIRROR)
        populate(self.b)
        self.bus = self.b._bus
        self.sid = next(iter(JOINTS))

    def test_mirror(self):
        for sid in JOINTS:
            self.bus.values[56] = (2048 + sid * 10).to_bytes(2, "big")
            self.b._sample(sid, 0)
        snap = self.backend.step()
        self.assertEqual(snap.hw_summary.online_total, 0)
        for sid, joint in JOINTS.items():
            i = MJCF_TO_IDX[joint["mjcf_name"]]
            self.assertTrue(snap.joint_online[i])
            self.assertAlmostEqual(math.degrees(snap.joint_pos[i]), sid * 10 * 360 / 4096)
            self.assertAlmostEqual(snap.joint_target[i], 0)
            self.assertEqual(snap.joint_temp_mos[i], 23)
            self.assertEqual(len(self.b.frames[sid].raw), 28)
        self.assertFalse(self.bus.writes)

    def test_calibration(self):
        self.bus.values[40] = bytes([0])
        self.b._sample(self.sid, 0)
        self.b.cal.clear()
        self.bus.values[56] = (1170).to_bytes(2, "big")
        self.b.calibrate(self.sid)
        c = ServoBridge(calibration_file=self.b.path).cal[self.sid]
        self.assertEqual(c.angle(1170), 0)
        self.assertEqual(c.ticks(0), 1170)
        self.assertFalse(self.bus.writes)

    def test_signed_offset_from_one_sample(self):
        self.bus.values[40] = bytes([0])
        self.b.cal.clear()
        for sid, angle in zip(JOINTS, (-30.0, 5.0, 15.0)):
            self.b._sample(sid, 0)
            self.b.calibrate(sid, offset_deg=angle)
        saved = ServoBridge(calibration_file=self.b.path).cal
        for sid, angle in zip(JOINTS, (-30.0, 5.0, 15.0)):
            self.assertEqual(saved[sid].angle(2051), angle)
            self.assertEqual(saved[sid].ticks(angle), 2051)
            self.assertAlmostEqual(saved[sid].angle(saved[sid].ticks(0)), 0, delta=0.05)
        self.assertFalse(self.bus.writes)

    def test_calibration_interlocks(self):
        with self.assertRaises(ValueError):
            self.b.calibrate(self.sid)
        self.bus.values[40] = bytes([0])
        self.b._sample(self.sid, 0)
        for bad in (float("nan"), 350.0):
            with self.assertRaises(ValueError):
                self.b.calibrate(self.sid, offset_deg=bad)
        self.assertFalse(self.b.path.exists())
        self.assertFalse(self.bus.writes)

    def test_stall(self):
        self.b.command(self.backend, self.sid, 1)
        self.assertEqual(self.bus.writes[-1], ds.packet(self.sid, 3, 42, 8, 11, 3, 232))
        self.bus.status[self.sid] = 0x10
        self.b._sample(self.sid, 0)
        self.assertIn("堵转", self.b.alarms[self.sid])
        self.assertEqual(self.bus.writes[-1], ds.packet(self.sid, 3, 40, 0))
        self.bus.status.clear()
        self.b._sample(self.sid, 0)
        with self.assertRaises(ValueError):
            self.b.command(self.backend, self.sid, 0)
        self.b.clear(self.sid)
        self.assertFalse(self.b.claimed)
        self.assertEqual(len(self.bus.writes), 2)

    def test_unconfirmed_release(self):
        self.b.command(self.backend, self.sid, 1)
        with patch.object(self.bus, "send", side_effect=OSError("拔线")):
            self.b.release()
        self.assertIn("失能未确认", self.b.alarms[self.sid])
        with self.assertRaises(ValueError):
            self.b.clear(self.sid)
        self.bus.values[40] = bytes([0])
        self.b._sample(self.sid, 0)
        self.b.clear(self.sid)
        self.assertFalse(self.b.unconfirmed)

    def test_interlocks(self):
        self.b.writable = False
        with self.assertRaises(ValueError):
            self.b.command(self.backend, self.sid, 1)
        self.b.writable = True
        with self.assertRaises(ValueError):
            self.b.command(self.backend, self.sid, 20)
        self.b.cal.clear()
        with self.assertRaises(ValueError):
            self.b.command(self.backend, self.sid, 1)
        self.assertFalse(self.bus.writes)

    def test_estop(self):
        self.b.command(self.backend, self.sid, 1)
        self.backend.trigger_estop()
        self.assertEqual(self.bus.writes[-1], ds.packet(self.sid, 3, 40, 0))
        with self.assertRaises(ValueError):
            self.b.command(self.backend, self.sid, 1)
        self.assertEqual(len(self.bus.writes), 2)

    def test_torque_and_mode(self):
        self.bus.values[40] = b"\0"
        self.b._sample(self.sid, 0)
        self.b.torque(self.backend, self.sid, True)
        self.assertEqual(self.bus.writes[-1], ds.packet(self.sid, 3, 40, 1))
        self.backend.set_mode(TwinMode.IN_AIR)
        self.assertEqual(self.bus.writes[-1], ds.packet(self.sid, 3, 40, 0))
        self.assertFalse(self.b.claimed)

    def test_serial_disconnect_and_recovery(self):
        master, slave = os.openpty()
        stop, drop = threading.Event(), threading.Event()
        writes = []

        def respond():
            buf = bytearray()
            while not stop.is_set():
                if not select.select([master], [], [], 0.02)[0]:
                    continue
                buf.extend(os.read(master, 128))
                while len(buf) >= 4 and len(buf) >= buf[3] + 4:
                    frame = buf[:buf[3]+4]
                    del buf[:len(frame)]
                    if frame[4] != 2:
                        writes.append(frame)
                        continue
                    sid = frame[2]
                    if drop.is_set() and sid == self.sid:
                        continue
                    status, data = self.bus.query(sid, frame[5], frame[6])
                    body = bytes([sid, len(data)+2, status]) + data
                    os.write(master, b"\xff\xf5" + body + bytes([~sum(body) & 255]))

        def wait_for(condition):
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                if condition():
                    return
                time.sleep(0.01)
            self.fail("虚拟串口状态超时")

        reader = ServoBridge(calibration_file=self.b.path)
        worker = threading.Thread(target=respond)
        worker.start()
        try:
            with patch.dict(ds.BUS, port=os.ttyname(slave)):
                reader.connect()
                wait_for(lambda: all(len(f.raw) == 28 for f in reader.frames.values()))
                drop.set()
                wait_for(lambda: not reader.frames[self.sid].online)
                self.assertTrue(all(f.online for k, f in reader.frames.items() if k != self.sid))
                drop.clear()
                wait_for(lambda: reader.frames[self.sid].online)
                self.assertIn("中断", reader.alarms[self.sid])
        finally:
            reader.close()
            stop.set()
            worker.join()
            os.close(master)
            os.close(slave)
        self.assertFalse(writes)

    def test_full_robot_hud(self):
        from digital_twin.ui.viser_app import format_hud_payload, body_part

        joints = self.backend.pace_cfg.joints
        indices = [MJCF_TO_IDX[j.mjcf_name] for j in joints]

        def hud():
            return format_hud_payload(self.backend.step(), fps=60, pace_applied=False,
                                      motor_indices=indices)

        self.backend.hw_mirror.start()
        try:
            for sid in JOINTS:
                self.bus.values[56] = (2048 + sid * 10).to_bytes(2, "big")
                self.b._sample(sid, 0)
            result = hud()
            self.assertEqual(result["hw_meta"], "23/23")
            self.assertEqual(result["channels"]["head"], [3, 3])
            self.assertEqual(result["channels"]["tail"], [2, 2])
            for i, j in enumerate(joints):
                if j.is_dm_motor:
                    continue
                self.assertEqual(body_part(j), j.name.split("_")[0])
                expected = round(j.servo_id * 10 * 360 / 4096, 2)
                self.assertEqual(result["motors"]["rows"][i][:2], ["on", expected])
                self.assertEqual(result["plot"]["q"][i], expected)
                self.assertIsNone(result["plot"]["tau"][i])
            self.b.cal.pop(self.sid)
            i = indices.index(MJCF_TO_IDX[JOINTS[self.sid]["mjcf_name"]])
            result = hud()
            self.assertEqual(result["plot"]["q"][i], 0.0)
            self.assertTrue(result["motors"]["rows"][i][9])
            self.assertIsNone(result["plot"]["q_des"][i])
            self.assertEqual(result["motors"]["rows"][i][7], 2048 + self.sid * 10)
            self.assertFalse(self.bus.writes)
        finally:
            self.backend.hw_mirror.stop()

    def test_unmapped_follows_without_writes(self):
        self.b.cal.clear()
        self.bus.values[40] = bytes([0])
        starts = (1170, 2825, 1130)
        for sid, ticks in zip(JOINTS, starts):
            self.bus.values[56] = ticks.to_bytes(2, "big")
            self.b._sample(sid, 0)
        self.backend.step()
        for sid, ticks in zip(JOINTS, starts):
            self.bus.values[56] = (ticks - 50 * sid).to_bytes(2, "big")
            self.b._sample(sid, 0)
        snap = self.backend.step()
        for sid, j in JOINTS.items():
            idx = MJCF_TO_IDX[j["mjcf_name"]]
            self.assertTrue(snap.servo_feedback[idx]["preview"])
            self.assertAlmostEqual(snap.joint_pos[idx], -50 * sid * math.tau / 4096)
            self.assertEqual(snap.joint_target[idx], snap.joint_pos[idx])
            with self.assertRaises(ValueError):
                self.b.torque(self.backend, sid, True)
        self.assertFalse(self.b.path.exists())
        self.assertFalse(self.bus.writes)
