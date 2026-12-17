"""01-motors/test 共用工具：路径加载、默认串口探测、电机对象工厂与安全失能封装。"""

from __future__ import annotations

import os
from pathlib import Path
import sys
import time

# 允许从任意工作目录运行 01-motors/test/*.py 时直接导入修复后的 DM_CAN
_MOTORS_DIR = Path(__file__).resolve().parent.parent
_DM_CTRL_DIR = _MOTORS_DIR / "dm_control_python"
if str(_DM_CTRL_DIR) not in sys.path:
    sys.path.insert(0, str(_DM_CTRL_DIR))

from DM_CAN import Control_Type, DM_Motor_Type, DM_variable, Motor, MotorControl  # noqa: E402

ERR_CODE_DESC = {
    0x0: "失能",
    0x1: "使能",
    0x8: "超压",
    0x9: "欠压",
    0xA: "过流",
    0xB: "MOS过温",
    0xC: "线圈过温",
    0xD: "通信丢失",
    0xE: "过载",
}


def format_err(err: int) -> str:
    return f"0x{err:X}({ERR_CODE_DESC.get(err, '未知')})"


def default_can_port() -> str:
    """优先使用 udev 固定映射 /dev/can_lower，未配置时回退 /dev/ttyACM0。"""
    for cand in ("/dev/can_lower", "/dev/ttyACM0", "/dev/ttyACM1"):
        if os.path.exists(cand):
            return cand
    return "/dev/can_lower"


def create_test_motors(selection: str = "both") -> list[tuple[str, Motor]]:
    """
    创建当前接入的测试电机列表：
      - 0x11 / 0xA1: left_hip_pitch (DM4310P)
      - 0x12 / 0xA2: left_hip_roll  (DM4310)
    """
    all_specs = {
        "11": ("left_hip_pitch [0x11/0xA1 DM4310P]", Motor(DM_Motor_Type.DM4310P, 0x11, 0xA1)),
        "12": ("left_hip_roll  [0x12/0xA2 DM4310 ]", Motor(DM_Motor_Type.DM4310, 0x12, 0xA2)),
    }
    key = selection.strip().lower()
    if key == "both":
        return [all_specs["11"], all_specs["12"]]
    if key in all_specs:
        return [all_specs[key]]
    raise ValueError(f"Unsupported --motor {selection!r}; expected one of: 11, 12, both")


def open_controller(port: str, baudrate: int, motors: list[tuple[str, Motor]]) -> MotorControl:
    import serial

    ser = serial.Serial(port, baudrate, timeout=0.05)
    ctrl = MotorControl(ser)
    for _, m in motors:
        ctrl.addMotor(m)
    return ctrl


def safe_disable_all(ctrl: MotorControl, motors: list[tuple[str, Motor]]) -> None:
    """安全退出：先下发零力 MIT，再连续发送失能帧并关闭串口。"""
    try:
        for _, m in motors:
            try:
                ctrl.controlMIT(m, 0.0, 0.0, 0.0, 0.0, 0.0, recv_now=False)
            except Exception:
                pass
        time.sleep(0.02)
        for _ in range(2):
            for _, m in motors:
                try:
                    ctrl.disable(m)
                except Exception:
                    pass
    finally:
        try:
            ctrl.close()
        except Exception:
            pass
