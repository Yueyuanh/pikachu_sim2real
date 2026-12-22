"""德晟 v4.01，单播诊断和 ID 写入。"""
import argparse
import time
from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parents[2] / "configs"
TOPOLOGY = yaml.safe_load((CONFIG / "robot_topology.yaml").read_text())
BUS = TOPOLOGY["buses"]["servo_bus"]
NOMINAL = yaml.safe_load((CONFIG / "actuators/nominal_actuators.yaml").read_text())
SERVOS = {j["servo_id"]: j["name"] for j in TOPOLOGY["joints"] if j["bus"] == "servo_bus"}
if BUS["protocol"] != NOMINAL["actuators"]["DSPOWER_SERVO"]["protocol"] or BUS["protocol"] != "dspower_v401":
    raise ValueError("请核对 DSPower 协议版本")


def parser(description, *, ids=True):
    p = argparse.ArgumentParser(description=description, allow_abbrev=False)
    p.add_argument("--port", default=BUS["port"])
    p.add_argument("--baud", type=int, default=BUS["baudrate"])
    p.add_argument("--trace", action="store_true", help="显示收发帧")
    if ids:
        p.add_argument("--ids", type=servo_id, nargs="+", default=list(SERVOS))
    return p


def servo_id(value):
    value = int(value)
    if not 1 <= value <= 250:
        raise ValueError("ID 限 1~250")
    return value


def status_text(status):
    labels = ["欠压", "过压", "过温", "过流", "堵转"]
    flags = [name for bit, name in enumerate(labels) if status & (1 << bit)]
    if status & 0xE0:
        flags.append("保留位异常")
    return f"0x{status:02X} " + ("、".join(flags) or "正常")


def packet(sid, op, *params):
    body = bytes([servo_id(sid), len(params) + 2, op, *params])
    return b"\xff\xff" + body + bytes([~sum(body) & 255])


class Bus:
    def __init__(self, port, trace=False):
        self.port = port
        self.trace = trace

    def send(self, frame):
        self.port.reset_input_buffer()
        if self.trace:
            print("TX", frame.hex(" ").upper())
        if self.port.write(frame) != len(frame):
            raise OSError("串口写入不完整")
        self.port.flush()

    def query(self, sid, address=None, size=0):
        request = packet(sid, 1) if address is None else packet(sid, 2, address, size)
        self.send(request)
        # 半双工适配器可能回显请求。按应答字头同步，限制总等待时间。
        deadline = time.monotonic() + 0.05
        buf = bytearray()
        while time.monotonic() < deadline:
            buf.extend(self.port.read(1))
            if buf == request:
                buf.clear()
                continue
            if request.startswith(buf):
                continue
            if buf.endswith(b"\xff\xf5"):
                break
        else:
            if buf:
                raise OSError(f"应答头异常 {buf.hex(' ')}")
            raise TimeoutError("无应答")
        reply = bytes(buf[-2:]) + self.port.read(size + 4)
        if self.trace:
            print("RX", reply.hex(" ").upper())
        if len(reply) != size + 6 or reply[2:4] != bytes([sid, size + 2]):
            raise OSError(f"应答 ID 或长度异常 {reply.hex(' ')}")
        if sum(reply[2:]) & 255 != 255:
            raise OSError(f"应答校验失败 {reply.hex(' ')}")
        return reply[4], reply[5:-1]


def run(args, task):
    import serial
    try:
        with serial.Serial(args.port, args.baud, timeout=0.05, write_timeout=0.5,
                           exclusive=True) as port:
            return task(Bus(port, args.trace), args)
    except (OSError, ValueError) as error:
        raise SystemExit(f"操作中止 ({args.port}) {error}") from error
    except KeyboardInterrupt:
        raise SystemExit(130)
