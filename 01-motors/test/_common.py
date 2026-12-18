"""01-motors/test 共用工具：SSOT 拓扑加载、双路 USB2CANFD / 串口双后端、安全失能与等宽表格输出。"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import sys
import time
import unicodedata

import yaml

# 允许从任意工作目录运行 01-motors/test/*.py 时直接导入 dmcan_fd 与 dm_control_python_v1
_MOTORS_DIR = Path(__file__).resolve().parent.parent
_REPO_ROOT = _MOTORS_DIR.parent
_DM_CTRL_DIR = _MOTORS_DIR / "dm_control_python_v1"
for _p in (str(_MOTORS_DIR), str(_DM_CTRL_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from DM_CAN import Control_Type, DM_Motor_Type, DM_variable, Motor, MotorControl  # noqa: E402
from dmcan_fd import DMCanFDAdapter, DMCanFDController, enumerate_dmcan_devices  # noqa: E402

TOPOLOGY_PATH = _REPO_ROOT / "configs" / "robot_topology.yaml"
ACTUATORS_PATH = _REPO_ROOT / "configs" / "actuators" / "nominal_actuators.yaml"

FAULT_CODE_DESC = {
    0x8: "超压",
    0x9: "欠压",
    0xA: "过流",
    0xB: "MOS过温",
    0xC: "线圈过温",
    0xD: "通信丢失",
    0xE: "过载",
}

CTRL_MODE_DESC = {
    1: "1(MIT)",
    2: "2(POS_VEL)",
    3: "3(VEL)",
    4: "4(POS_FORCE)",
}

BENCH_JOINTS = ("left_hip_pitch", "left_hip_roll", "left_arm_yaw")


@dataclass(frozen=True)
class MotorEntry:
    key: str
    joint_name: str
    model_name: str
    motor: Motor
    channel: int
    bus_name: str
    default_damping_kd: float
    default_sine_kp: float
    default_sine_kd: float

    @property
    def id_pair(self) -> str:
        return f"0x{self.motor.SlaveID:02X}/0x{self.motor.MasterID:02X}"

    @property
    def ch_label(self) -> str:
        return f"ch{self.channel}"

    @property
    def label(self) -> str:
        return f"{self.joint_name} [{self.ch_label} {self.id_pair} {self.model_name}]"


def _load_ssot() -> tuple[dict, dict]:
    topo = yaml.safe_load(TOPOLOGY_PATH.read_text(encoding="utf-8"))
    nom = yaml.safe_load(ACTUATORS_PATH.read_text(encoding="utf-8"))["actuators"]
    return topo, nom


def format_err(err: int, tx_id: int = 0) -> str:
    """解码达妙状态高四位（兼容 D[0]=(state<<4)|SlaveID 高四位叠加特性）。"""
    err = int(err) & 0xF
    id_hi = (int(tx_id) >> 4) & 0xF
    if err >= 0x8:
        desc = FAULT_CODE_DESC.get(err) or FAULT_CODE_DESC.get(err & ~id_hi) or "故障"
        return f"0x{err:X}({desc})"
    if err == 0:
        return "0x0(失能)"
    if id_hi and err == id_hi:
        return f"0x{err:X}(待机/叠加)" if (id_hi & 1) else f"0x{err:X}(失能)"
    if err in (1, 1 | id_hi):
        return f"0x{err:X}(使能)"
    return f"0x{err:X}(未知)"


def format_ctrl_mode(mode) -> str:
    if mode is None:
        return "-"
    return CTRL_MODE_DESC.get(int(mode), str(mode))


def display_width(text: str) -> int:
    """计算字符串在等宽终端中的真实显示宽度（中文/全角占 2 列，ASCII 占 1 列）。"""
    w = 0
    for ch in text:
        w += 2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1
    return w


def pad_cell(text: str, width: int, align: str = "left") -> str:
    pad = max(0, width - display_width(text))
    if align == "right":
        return " " * pad + text
    if align == "center":
        left = pad // 2
        return " " * left + text + " " * (pad - left)
    return text + " " * pad


def render_table(
    headers: list[str],
    rows: list[list[str]],
    aligns: list[str] | None = None,
    group_seps: set[int] | None = None,
) -> str:
    """渲染中英文列宽严格对齐的终端表格。"""
    n_cols = len(headers)
    if aligns is None:
        aligns = ["left"] * n_cols
    group_seps = group_seps or set()

    widths = [display_width(h) for h in headers]
    for r in rows:
        for i, cell in enumerate(r):
            widths[i] = max(widths[i], display_width(cell))

    def fmt_row(cells: list[str]) -> str:
        parts = []
        for i, cell in enumerate(cells):
            prefix = " | " if i in group_seps else ("  " if i > 0 else "")
            parts.append(prefix + pad_cell(cell, widths[i], aligns[i]))
        return "".join(parts)

    header_line = fmt_row(headers)
    sep_line = "-" * display_width(header_line)
    out = [header_line, sep_line]
    for r in rows:
        out.append(fmt_row(r))
    return "\n".join(out)


def default_can_port() -> str:
    """兼容老串口模式：优先 /dev/can_lower，回退 /dev/ttyACM0。"""
    for cand in ("/dev/can_lower", "/dev/ttyACM0", "/dev/ttyACM1"):
        if os.path.exists(cand):
            return cand
    return "/dev/ttyACM0"


def add_bus_args(parser: argparse.ArgumentParser) -> None:
    """为 01-motors/test 各脚本注册统一的双路 USB2CANFD（默认）与串口兼容参数。"""
    parser.add_argument(
        "--backend",
        choices=["dmcan", "serial"],
        default="dmcan",
        help="CAN 适配器后端：dmcan=双路 USB2CANFD_D（默认），serial=老款单路串口 USB2CAN",
    )
    parser.add_argument(
        "--channel",
        default="auto",
        choices=["auto", "0", "1"],
        help="USB2CANFD 通道：auto=按 robot_topology.yaml 分配(腿ch0/臂头ch1)，0 或 1=强制全部走该通道",
    )
    parser.add_argument("--sn", default="", help="USB2CANFD 设备序列号（留空选第一台在线设备）")
    parser.add_argument("--dev-index", type=int, default=None, help="多台 USB2CANFD 时按索引选择")
    parser.add_argument("--canfd", action="store_true", help="启用 CAN FD (1M/5M + BRS)；默认经典 CAN 1 Mbps")
    parser.add_argument("--no-term", action="store_true", help="关闭通道软件 120Ω 终端电阻（默认开启）")
    parser.add_argument("--settle-ms", type=int, default=1200, help="波特率切换后等待固件重载 ms (默认 1200)")
    parser.add_argument("--port", default=default_can_port(), help="仅 --backend serial 使用的串口路径")
    parser.add_argument("--baud", type=int, default=921600, help="仅 --backend serial 使用的串口波特率")


def _make_entry(j: dict, buses: dict, channel_override: int | None) -> MotorEntry:
    actuator = j["actuator"]
    mtype = getattr(DM_Motor_Type, actuator)
    bus_name = j["bus"]
    bus_cfg = buses.get(bus_name, {})
    if "channel" in j:
        default_ch = int(j["channel"])
    else:
        default_ch = int(bus_cfg.get("channel", 0 if bus_name == "can_lower" else 1))
    ch = default_ch if channel_override is None else channel_override
    is_3507 = mtype == DM_Motor_Type.DM3507
    return MotorEntry(
        key=f"{j['tx_id']:02x}",
        joint_name=j["name"],
        model_name=actuator,
        motor=Motor(mtype, int(j["tx_id"]), int(j["rx_id"])),
        channel=ch,
        bus_name=bus_name,
        default_damping_kd=0.2 if is_3507 else 0.5,
        default_sine_kp=4.0 if is_3507 else 8.0,
        default_sine_kd=0.3 if is_3507 else 0.8,
    )


def create_test_motors(selection: str = "all", channel: str = "auto") -> list[MotorEntry]:
    """根据 configs/robot_topology.yaml 构建测试电机列表。

    支持：
      - 台架快捷：all / bench (11+12+33)、both (11+12)
      - 部位分组：leg_l、leg_r、legs (ch0 10颗)、arm_l、arm_r、head、upper (ch1 10颗)、full (全机20颗)
      - 单颗或逗号列表：11、12、33、11,12,33、left_hip_pitch 等
    """
    topo, _ = _load_ssot()
    buses = topo["buses"]
    dm_joints = [j for j in topo["joints"] if j["actuator"] in ("DM4310", "DM4310P", "DM3507")]
    ch_override = None if channel == "auto" else int(channel)

    by_tx = {f"{j['tx_id']:02x}": j for j in dm_joints}
    by_name = {j["name"]: j for j in dm_joints}

    key = selection.strip().lower()
    if key in ("all", "bench"):
        chosen = [by_name[n] for n in BENCH_JOINTS]
    elif key == "both":
        chosen = [by_name["left_hip_pitch"], by_name["left_hip_roll"]]
    elif key == "legs":
        chosen = [j for j in dm_joints if j["bus"] == "can_lower"]
    elif key == "upper":
        chosen = [j for j in dm_joints if j["bus"] == "can_upper"]
    elif key == "full":
        chosen = dm_joints
    elif key in ("leg_l", "leg_r", "arm_l", "arm_r", "head"):
        chosen = [j for j in dm_joints if j["group"] == key]
    else:
        chosen = []
        for token in key.split(","):
            t = token.strip().lower().removeprefix("0x")
            if not t:
                continue
            if t in by_tx:
                chosen.append(by_tx[t])
            elif t in by_name:
                chosen.append(by_name[t])
            else:
                raise ValueError(
                    f"Unsupported --motor {selection!r}; expected TX ID (e.g. 11/12/33), "
                    "joint name, or group (both/all/legs/upper/full/leg_l/leg_r/arm_l/arm_r/head)"
                )
        if not chosen:
            raise ValueError(f"Empty --motor selection: {selection!r}")

    return [_make_entry(j, buses, ch_override) for j in chosen]


def resolve_motor_gains(
    motor: Motor,
    kp: float,
    kd: float,
    kp_3507: float | None = None,
    kd_3507: float | None = None,
) -> tuple[float, float]:
    """为小惯量 DM3507 自动提供更柔和的默认增益（避免与 DM4310 共用高增益时高频抖动）。"""
    if motor.MotorType == DM_Motor_Type.DM3507:
        eff_kp = min(kp, 4.0) if kp_3507 is None else kp_3507
        eff_kd = min(kd, 0.3) if kd_3507 is None else kd_3507
        return eff_kp, eff_kd
    return kp, kd


def describe_bus(args: argparse.Namespace, entries: list[MotorEntry]) -> str:
    channels = sorted({e.channel for e in entries})
    if args.backend == "dmcan":
        ch_str = ",".join(f"ch{c}" for c in channels)
        proto = "CANFD 1M/5M" if args.canfd else "CAN 1Mbps"
        sn_str = f" sn={args.sn}" if args.sn else ""
        return f"USB2CANFD ({ch_str}, {proto}, 120Ω={'关' if args.no_term else '开'}{sn_str})"
    return f"Serial {args.port} @ {args.baud} bps"


def open_controller(
    args: argparse.Namespace, entries: list[MotorEntry]
) -> DMCanFDController | MotorControl:
    """按参数打开双路 USB2CANFD（默认）或串口控制器，并按 SSOT 注册全部电机与限幅。"""
    _, nom = _load_ssot()
    if args.backend == "dmcan":
        channels = sorted({e.channel for e in entries})
        adapter = DMCanFDAdapter(
            channels=channels,
            serial=args.sn,
            device_index=args.dev_index,
            canfd=args.canfd,
            brs=args.canfd,
            nominal_bitrate=1_000_000,
            data_bitrate=5_000_000,
            enable_termination=not args.no_term,
            low_latency=True,
            settle_ms=args.settle_ms,
        )
        adapter.open()
        ctrl = DMCanFDController(adapter)
        for e in entries:
            lim = nom[e.model_name]["mit_limits"]
            ctrl.change_limit_param(e.motor.MotorType, lim["p_max"], lim["v_max"], lim["t_max"])
            ctrl.addMotor(e.motor, channel=e.channel)
        return ctrl

    import serial

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    ctrl_ser = MotorControl(ser)
    for e in entries:
        lim = nom[e.model_name]["mit_limits"]
        ctrl_ser.change_limit_param(e.motor.MotorType, lim["p_max"], lim["v_max"], lim["t_max"])
        ctrl_ser.addMotor(e.motor)
    return ctrl_ser


def send_mit_all(
    ctrl: DMCanFDController | MotorControl,
    commands: list[tuple[Motor, float, float, float, float, float]],
) -> None:
    """统一发送一批 MIT 指令（USB2CANFD 走硬件批量提交，串口逐帧下发）。"""
    if isinstance(ctrl, DMCanFDController):
        ctrl.controlMIT_batch(commands)
    else:
        for motor, kp, kd, q, dq, tau in commands:
            ctrl.controlMIT(motor, kp, kd, q, dq, tau, recv_now=False)


def refresh_all(
    ctrl: DMCanFDController | MotorControl,
    entries: list[MotorEntry],
) -> None:
    """统一发送一批状态刷新帧（0xCC）。"""
    if isinstance(ctrl, DMCanFDController):
        ctrl.refresh_batch([e.motor for e in entries])
    else:
        for e in entries:
            ctrl.refresh_motor_status(e.motor, recv_now=False)
            time.sleep(0.002)


def safe_disable_all(
    ctrl: DMCanFDController | MotorControl, entries: list[MotorEntry]
) -> None:
    """安全退出：先下发零力 MIT，再连续发送失能帧并关闭适配器。"""
    try:
        try:
            send_mit_all(ctrl, [(e.motor, 0.0, 0.0, 0.0, 0.0, 0.0) for e in entries])
        except Exception:
            pass
        time.sleep(0.02)
        for _ in range(2):
            for e in entries:
                try:
                    ctrl.disable(e.motor)
                except Exception:
                    pass
    finally:
        try:
            ctrl.close()
        except Exception:
            pass


__all__ = [
    "Control_Type",
    "DM_Motor_Type",
    "DM_variable",
    "Motor",
    "MotorControl",
    "DMCanFDAdapter",
    "DMCanFDController",
    "MotorEntry",
    "add_bus_args",
    "create_test_motors",
    "default_can_port",
    "describe_bus",
    "enumerate_dmcan_devices",
    "format_ctrl_mode",
    "format_err",
    "open_controller",
    "refresh_all",
    "render_table",
    "resolve_motor_gains",
    "safe_disable_all",
    "send_mit_all",
]
