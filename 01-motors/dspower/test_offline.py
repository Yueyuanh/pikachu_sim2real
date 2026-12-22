"""Linux 伪串口模拟单颗舵机，绝不打开真实设备。"""
import os
import select
import subprocess
import sys
import threading
import unittest
from pathlib import Path

from ds_bus import packet

# 按协议表顺序构造独立样本。电压字节 0x4A 专门展示倍率歧义。
SAMPLE = {
    3: "011c", 5: "01", 6: "03", 9: "0000", 11: "0fff", 13: "50",
    14: "1d", 15: "09", 16: "03e8", 19: "00", 20: "fff6", 22: "0800",
    24: "0801", 26: "0802", 28: "01", 29: "01", 30: "05", 40: "00",
    42: "0800", 44: "03e8", 46: "0078", 48: "00", 56: "07ff", 58: "0000",
    62: "4a", 63: "1f", 64: "00", 65: "fffe",
}


class Offline(unittest.TestCase):
    def setUp(self):
        self.master, self.slave = os.openpty()
        self.ids = {1}
        self.writes = []
        self.bad = False
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self.respond, daemon=True)
        self.worker.start()

    def tearDown(self):
        self.stop.set()
        self.worker.join()
        os.close(self.master)
        os.close(self.slave)

    def respond(self):
        buf = bytearray()
        while not self.stop.is_set():
            if not select.select([self.master], [], [], 0.02)[0]:
                continue
            buf.extend(os.read(self.master, 128))
            while len(buf) >= 4 and len(buf) >= buf[3] + 4:
                frame = buf[:buf[3] + 4]
                del buf[:len(frame)]
                sid, _, op = frame[2:5]
                if sid not in self.ids or sum(frame[2:]) % 256 != 255:
                    continue
                if op == 3:
                    self.writes.append(frame.hex())
                    self.ids.remove(sid)
                    self.ids.add(frame[6])
                    continue  # 模拟写后无 ACK
                data = b""
                if op == 2:
                    addr = frame[5]
                    data = bytes([sid]) if addr == 5 else bytes.fromhex(SAMPLE[addr])
                body = bytes([sid, len(data) + 2, 0]) + data
                check = (255 - sum(body)) % 256
                os.write(self.master, frame + b"\xff\xf5" + body + bytes([check ^ self.bad]))

    def cli(self, script, *args, ok=True):
        result = subprocess.run(
            [sys.executable, str(Path(__file__).with_name(script + ".py")),
             "--port", os.ttyname(self.slave), *args],
            capture_output=True, text=True, timeout=6)
        self.assertEqual(result.returncode == 0, ok, result.stdout + result.stderr)
        return result.stdout + result.stderr

    def test_read(self):
        self.assertEqual(packet(1, 2, 56, 2).hex(), "ffff0104023802be")
        self.assertIn("在线 ID [1]", self.cli("scan", "--ids", "1"))
        output = self.cli("dump", "--ids", "1")
        for expected in ("28/28", "v1.28", "-10 计数", "2047 计数", "速度调整  -2"):
            self.assertIn(expected, output)
        self.assertIn("当前电流=120 mA", self.cli("watch", "--ids", "1", "--count", "1"))
        self.assertFalse(self.writes)
        print("【模拟串口样本，非实测】")
        print(output)

    def test_scan_dump(self):
        output = self.cli("scan", "--ids", "1", "2", "--dump", ok=False)
        self.assertIn("在线 ID [1]", output)
        self.assertEqual(output.count("28/28"), 1)
        self.assertIn("7.4 V（原值 74", output)
        self.assertIn("TTL 档", self.cli("scan", "--ids", "2", ok=False))
        self.assertFalse(self.writes)

    def test_echo_id_245(self):
        self.ids.add(245)
        self.assertIn("在线 ID [245]", self.cli("scan", "--ids", "245"))

    def test_change(self):
        args = ("--old", "1", "--new", "2")
        self.assertIn("仅预览", self.cli("set_id", *args))
        self.cli("set_id", *args, "--apply", ok=False)
        self.assertFalse(self.writes)
        self.assertIn("已验证", self.cli("set_id", *args, "--apply", "--single-servo"))
        self.assertEqual(self.writes, ["ffff0104030502f0"])

    def test_refuse(self):
        self.ids.add(2)
        args = ("--old", "1", "--apply", "--single-servo", "--new")
        self.cli("set_id", *args, "254", ok=False)
        self.assertIn("已被占用", self.cli("set_id", *args, "2", ok=False))
        self.bad = True
        self.assertIn("校验失败", self.cli("set_id", *args, "3", ok=False))
        self.assertFalse(self.writes)


if __name__ == "__main__":
    unittest.main()
