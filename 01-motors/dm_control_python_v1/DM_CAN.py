from enum import IntEnum
from struct import pack, unpack
import threading
import time
from time import sleep

import numpy as np


class Motor:
    def __init__(self, MotorType, SlaveID, MasterID):
        """
        define Motor object 定义电机对象
        :param MotorType: Motor type 电机类型 (DM_Motor_Type)
        :param SlaveID: CANID 电机发送 ID (TX)
        :param MasterID: MasterID 电机反馈 ID (RX)，建议不要设为 0
        """
        self.Pd = float(0)
        self.Vd = float(0)
        self.state_q = float(0)
        self.state_dq = float(0)
        self.state_tau = float(0)
        self.state_err = 0
        self.temp_mos = float(0)
        self.temp_rotor = float(0)
        self.rx_count = 0
        self.last_rx_time = 0.0

        self.SlaveID = SlaveID
        self.MasterID = MasterID
        self.MotorType = MotorType
        self.isEnable = False
        self.NowControlMode = Control_Type.MIT
        self.temp_param_dict = {}

    def recv_data(
        self,
        q: float,
        dq: float,
        tau: float,
        err: int = 0,
        t_mos: float = 0.0,
        t_rotor: float = 0.0,
        received_at: float | None = None,
    ):
        stamp = time.monotonic() if received_at is None else float(received_at)
        if not np.isfinite(stamp) or stamp <= self.last_rx_time or stamp > time.monotonic():
            return
        self.state_q = float(q)
        self.state_dq = float(dq)
        self.state_tau = float(tau)
        self.state_err = int(err)
        self.temp_mos = float(t_mos)
        self.temp_rotor = float(t_rotor)
        self.rx_count += 1
        self.last_rx_time = stamp

    def getPosition(self) -> float:
        """获取电机位置 (rad)"""
        return self.state_q

    def getVelocity(self) -> float:
        """获取电机速度 (rad/s)"""
        return self.state_dq

    def getTorque(self) -> float:
        """获取电机力矩 (N·m)"""
        return self.state_tau

    def getError(self) -> int:
        """获取反馈帧高 4 位状态/错误码 (0=失能, 1=使能, 8=超压, 9=欠压, A=过流, B=MOS过温, C=线圈过温, D=丢包, E=过载)"""
        return self.state_err

    def getTempMos(self) -> float:
        """获取驱动 MOS 温度 (°C)"""
        return self.temp_mos

    def getTempRotor(self) -> float:
        """获取电机线圈温度 (°C)"""
        return self.temp_rotor

    def getAgeMs(self) -> float:
        """获取距离最近一次有效反馈帧的时间 (ms)；尚未收到任何帧时返回 inf"""
        if self.last_rx_time <= 0.0:
            return float("inf")
        return (time.monotonic() - self.last_rx_time) * 1000.0

    def getParam(self, RID):
        """获取电机内部参数（需先调用 read_motor_param）"""
        return self.temp_param_dict.get(RID, None)


class MotorControl:
    # 模板仅作只读常量，每个 MotorControl 实例在 __init__ 中独立拷贝，避免双总线多线程相互覆写
    _SEND_DATA_FRAME_TEMPLATE = np.array(
        [
            0x55, 0xAA, 0x1E, 0x03, 0x01, 0x00, 0x00, 0x00,
            0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        ],
        dtype=np.uint8,
    )

    # 每种电机对应的 [PMAX(rad), VMAX(rad/s), TMAX(N·m)]
    # 顺序严格与 DM_Motor_Type 枚举值一一对应
    _DEFAULT_LIMIT_PARAM = [
        [12.5, 30.0, 10.0],    # 0:  DM4310
        [12.5, 50.0, 10.0],    # 1:  DM4310_48V
        [12.5, 8.0, 28.0],     # 2:  DM4340
        [12.5, 10.0, 28.0],    # 3:  DM4340_48V
        [12.5, 45.0, 20.0],    # 4:  DM6006
        [12.5, 45.0, 40.0],    # 5:  DM8006
        [12.5, 45.0, 54.0],    # 6:  DM8009
        [12.5, 25.0, 200.0],   # 7:  DM10010L
        [12.5, 20.0, 200.0],   # 8:  DM10010
        [12.5, 280.0, 1.0],    # 9:  DMH3510
        [12.5, 45.0, 10.0],    # 10: DMH6215
        [12.5, 45.0, 10.0],    # 11: DMG6220
        [12.5, 30.0, 10.0],    # 12: DM4310P
        [12.566, 50.0, 5.0],   # 13: DM3507
    ]

    def __init__(self, serial_device):
        """
        define MotorControl object 定义电机控制对象
        :param serial_device: serial.Serial 对象
        """
        self.serial_ = serial_device
        # 实例级发送缓冲区与限幅表，彻底消除双 USB2CAN 并发踩踏
        self.send_data_frame = self._SEND_DATA_FRAME_TEMPLATE.copy()
        self.Limit_Param = [row[:] for row in self._DEFAULT_LIMIT_PARAM]
        self._io_lock = threading.Lock()

        # 独立维护 TX(SlaveID) 与 RX(MasterID) 映射，同时保留 motors_map 兼容旧脚本
        self.tx_motors_map = {}
        self.rx_motors_map = {}
        self.motors_map = {}

        self.data_save = b""
        if not self.serial_.is_open:
            self.serial_.open()
        # 清空串口上电残留脏字节
        if hasattr(self.serial_, "reset_input_buffer"):
            self.serial_.reset_input_buffer()

    def close(self):
        """安全关闭串口"""
        with self._io_lock:
            if self.serial_ is not None and self.serial_.is_open:
                self.serial_.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()

    def controlMIT(
        self,
        DM_Motor: Motor,
        kp: float,
        kd: float,
        q: float,
        dq: float,
        tau: float,
        recv_now: bool = True,
    ):
        """
        MIT Control Mode Function 达妙电机 MIT 控制模式函数
        :param DM_Motor: Motor 对象
        :param kp: 位置刚度 [0, 500]
        :param kd: 速度阻尼 [0, 5]
        :param q:  期望位置 [-PMAX, PMAX] (rad)
        :param dq: 期望速度 [-VMAX, VMAX] (rad/s)
        :param tau: 前馈力矩 [-TMAX, TMAX] (N·m)
        :param recv_now: True 表示发完立即调用一次 recv()；批量 10 电机发帧时可设 False，发完一轮再统一 recv()
        """
        if DM_Motor.SlaveID not in self.tx_motors_map:
            raise KeyError(f"controlMIT ERROR: Motor SlaveID 0x{DM_Motor.SlaveID:02X} not registered")

        kp_uint = float_to_uint(kp, 0.0, 500.0, 12)
        kd_uint = float_to_uint(kd, 0.0, 5.0, 12)
        q_max, dq_max, tau_max = self.Limit_Param[int(DM_Motor.MotorType)]
        q_uint = float_to_uint(q, -q_max, q_max, 16)
        dq_uint = float_to_uint(dq, -dq_max, dq_max, 12)
        tau_uint = float_to_uint(tau, -tau_max, tau_max, 12)

        data_buf = np.zeros(8, dtype=np.uint8)
        data_buf[0] = (q_uint >> 8) & 0xFF
        data_buf[1] = q_uint & 0xFF
        data_buf[2] = (dq_uint >> 4) & 0xFF
        data_buf[3] = ((dq_uint & 0x0F) << 4) | ((kp_uint >> 8) & 0x0F)
        data_buf[4] = kp_uint & 0xFF
        data_buf[5] = (kd_uint >> 4) & 0xFF
        data_buf[6] = ((kd_uint & 0x0F) << 4) | ((tau_uint >> 8) & 0x0F)
        data_buf[7] = tau_uint & 0xFF

        self.__send_data(DM_Motor.SlaveID, data_buf)
        if recv_now:
            self.recv()

    def control_delay(
        self,
        DM_Motor: Motor,
        kp: float,
        kd: float,
        q: float,
        dq: float,
        tau: float,
        delay: float,
    ):
        """MIT 控制并延时"""
        self.controlMIT(DM_Motor, kp, kd, q, dq, tau)
        sleep(delay)

    def control_Pos_Vel(self, motor: Motor, P_desired: float, V_desired: float, recv_now: bool = True):
        """位置速度控制模式 (CAN ID = SlaveID + 0x100)"""
        if motor.SlaveID not in self.tx_motors_map:
            raise KeyError(f"control_Pos_Vel ERROR: Motor SlaveID 0x{motor.SlaveID:02X} not registered")
        motorid = 0x100 + motor.SlaveID
        data_buf = np.zeros(8, dtype=np.uint8)
        data_buf[0:4] = float_to_uint8s(P_desired)
        data_buf[4:8] = float_to_uint8s(V_desired)
        self.__send_data(motorid, data_buf)
        if recv_now:
            self.recv()

    def control_Vel(self, motor: Motor, Vel_desired: float, recv_now: bool = True):
        """速度控制模式 (CAN ID = SlaveID + 0x200)"""
        if motor.SlaveID not in self.tx_motors_map:
            raise KeyError(f"control_Vel ERROR: Motor SlaveID 0x{motor.SlaveID:02X} not registered")
        motorid = 0x200 + motor.SlaveID
        data_buf = np.zeros(8, dtype=np.uint8)
        data_buf[0:4] = float_to_uint8s(Vel_desired)
        self.__send_data(motorid, data_buf)
        if recv_now:
            self.recv()

    def control_pos_force(self, motor: Motor, Pos_des: float, Vel_des: float, i_des: float, recv_now: bool = True):
        """力位混合控制模式 (CAN ID = SlaveID + 0x300)"""
        if motor.SlaveID not in self.tx_motors_map:
            raise KeyError(f"control_pos_force ERROR: Motor SlaveID 0x{motor.SlaveID:02X} not registered")
        motorid = 0x300 + motor.SlaveID
        data_buf = np.zeros(8, dtype=np.uint8)
        data_buf[0:4] = float_to_uint8s(Pos_des)
        vel_uint = np.uint16(LIMIT_MIN_MAX(Vel_des, 0.0, 10000.0))
        ides_uint = np.uint16(LIMIT_MIN_MAX(i_des, 0.0, 10000.0))
        data_buf[4] = vel_uint & 0xFF
        data_buf[5] = (vel_uint >> 8) & 0xFF
        data_buf[6] = ides_uint & 0xFF
        data_buf[7] = (ides_uint >> 8) & 0xFF
        self.__send_data(motorid, data_buf)
        if recv_now:
            self.recv()

    def enable(self, motor: Motor):
        """使能电机（MIT 模式下发送 0xFC）"""
        self.__control_cmd(motor, np.uint8(0xFC))
        sleep(0.05)
        self.recv()
        motor.isEnable = True

    def enable_old(self, motor: Motor, ControlMode):
        """兼容旧版固件按模式偏移使能"""
        data_buf = np.array([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC], dtype=np.uint8)
        enable_id = ((int(ControlMode) - 1) << 8) + motor.SlaveID
        self.__send_data(enable_id, data_buf)
        sleep(0.05)
        self.recv()
        motor.isEnable = True

    def disable(self, motor: Motor):
        """失能电机（发送 0xFD）"""
        self.__control_cmd(motor, np.uint8(0xFD))
        sleep(0.05)
        self.recv()
        motor.isEnable = False

    def set_zero_position(self, motor: Motor):
        """保存当前位置为电机机械零位（发送 0xFE）"""
        self.__control_cmd(motor, np.uint8(0xFE))
        sleep(0.05)
        self.recv()

    def clear_error(self, motor: Motor):
        """清除电机报错状态（发送 0xFB）"""
        self.__control_cmd(motor, np.uint8(0xFB))
        sleep(0.05)
        self.recv()

    def recv(self) -> int:
        """读取并解析串口缓冲区中的所有反馈帧，返回本轮解析到的帧数"""
        with self._io_lock:
            raw = self.serial_.read_all()
            if not raw and not self.data_save:
                return 0
            data_recv = self.data_save + raw
            packets = self.__extract_packets(data_recv)

        count = 0
        for packet in packets:
            data = packet[7:15]
            can_id = (packet[6] << 24) | (packet[5] << 16) | (packet[4] << 8) | packet[3]
            cmd = packet[1]
            if self.__process_packet(data, can_id, cmd):
                count += 1
        return count

    def recv_set_param_data(self) -> int:
        """读取并解析参数读写应答帧（保留 data_save，且不丢弃混在缓冲区中的普通电机状态帧）"""
        with self._io_lock:
            raw = self.serial_.read_all()
            if not raw and not self.data_save:
                return 0
            data_recv = self.data_save + raw
            packets = self.__extract_packets(data_recv)

        count = 0
        for packet in packets:
            data = packet[7:15]
            can_id = (packet[6] << 24) | (packet[5] << 16) | (packet[4] << 8) | packet[3]
            cmd = packet[1]
            if self.__process_set_param_packet(data, can_id, cmd):
                count += 1
            else:
                # 防止多电机操作时，参数等待阶段把其它电机的状态反馈帧误丢
                self.__process_packet(data, can_id, cmd)
        return count

    def __resolve_rx_motor(self, can_id: int, data: bytes):
        # 优先使用独立的 rx_motors_map (MasterID) 精确匹配，避免与 SlaveID 混淆
        motor = self.rx_motors_map.get(can_id)
        if motor is not None:
            return motor
        # 仅当用户把 MasterID 设为 0 时才回退到 data[0] 低 4 位查找
        if can_id == 0x00:
            low_nibble = data[0] & 0x0F
            return self.tx_motors_map.get(low_nibble)
        return None

    def __process_packet(self, data: bytes, can_id: int, cmd: int) -> bool:
        if cmd != 0x11:
            return False
        motor = self.__resolve_rx_motor(can_id, data)
        if motor is None:
            return False

        err = (data[0] >> 4) & 0x0F
        q_uint = (data[1] << 8) | data[2]
        dq_uint = (data[3] << 4) | (data[4] >> 4)
        tau_uint = ((data[4] & 0x0F) << 8) | data[5]
        t_mos = float(data[6])
        t_rotor = float(data[7])

        q_max, dq_max, tau_max = self.Limit_Param[int(motor.MotorType)]
        recv_q = uint_to_float(q_uint, -q_max, q_max, 16)
        recv_dq = uint_to_float(dq_uint, -dq_max, dq_max, 12)
        recv_tau = uint_to_float(tau_uint, -tau_max, tau_max, 12)
        motor.recv_data(recv_q, recv_dq, recv_tau, err=err, t_mos=t_mos, t_rotor=t_rotor)
        return True

    def __process_set_param_packet(self, data: bytes, can_id: int, cmd: int) -> bool:
        if cmd != 0x11 or data[2] not in (0x33, 0x55):
            return False

        # 参数应答帧的 data[0..1] 固定携带小端 SlaveID，借此与普通状态反馈帧严格区分
        slave_id = (data[1] << 8) | data[0]
        motor = self.tx_motors_map.get(slave_id)
        if motor is None:
            return False

        rid = data[3]
        if is_in_ranges(rid):
            num = uint8s_to_uint32(data[4], data[5], data[6], data[7])
        else:
            num = uint8s_to_float(data[4], data[5], data[6], data[7])
        motor.temp_param_dict[rid] = num
        return True

    def addMotor(self, motor: Motor) -> bool:
        """注册电机到控制器"""
        self.tx_motors_map[motor.SlaveID] = motor
        self.motors_map[motor.SlaveID] = motor
        if motor.MasterID != 0:
            self.rx_motors_map[motor.MasterID] = motor
            self.motors_map[motor.MasterID] = motor
        return True

    def __control_cmd(self, motor: Motor, cmd: np.uint8):
        data_buf = np.array([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, int(cmd)], dtype=np.uint8)
        self.__send_data(motor.SlaveID, data_buf)

    def __send_data(self, motor_id: int, data):
        with self._io_lock:
            self.send_data_frame[13] = motor_id & 0xFF
            self.send_data_frame[14] = (motor_id >> 8) & 0xFF
            self.send_data_frame[21:29] = data
            self.serial_.write(self.send_data_frame.tobytes())

    def __read_RID_param(self, motor: Motor, rid: int):
        can_id_l = motor.SlaveID & 0xFF
        can_id_h = (motor.SlaveID >> 8) & 0xFF
        data_buf = np.array([can_id_l, can_id_h, 0x33, rid & 0xFF, 0x00, 0x00, 0x00, 0x00], dtype=np.uint8)
        self.__send_data(0x7FF, data_buf)

    def __write_motor_param(self, motor: Motor, rid: int, data):
        can_id_l = motor.SlaveID & 0xFF
        can_id_h = (motor.SlaveID >> 8) & 0xFF
        data_buf = np.array([can_id_l, can_id_h, 0x55, rid & 0xFF, 0x00, 0x00, 0x00, 0x00], dtype=np.uint8)
        if not is_in_ranges(rid):
            data_buf[4:8] = float_to_uint8s(float(data))
        else:
            data_buf[4:8] = data_to_uint8s(int(data))
        self.__send_data(0x7FF, data_buf)

    def switchControlMode(self, motor: Motor, ControlMode) -> bool:
        """切换电机控制模式（写 RID=10 并等待回包确认）"""
        max_retries = 20
        retry_interval = 0.05
        rid = int(DM_variable.CTRL_MODE)
        motor.temp_param_dict.pop(rid, None)
        self.__write_motor_param(motor, rid, int(ControlMode))
        for _ in range(max_retries):
            sleep(retry_interval)
            self.recv_set_param_data()
            if rid in motor.temp_param_dict:
                ok = abs(motor.temp_param_dict[rid] - int(ControlMode)) < 0.1
                if ok:
                    motor.NowControlMode = ControlMode
                return ok
        return False

    def save_motor_param(self, motor: Motor):
        """保存电机参数至 Flash（写前自动失能）"""
        can_id_l = motor.SlaveID & 0xFF
        can_id_h = (motor.SlaveID >> 8) & 0xFF
        data_buf = np.array([can_id_l, can_id_h, 0xAA, 0x00, 0x00, 0x00, 0x00, 0x00], dtype=np.uint8)
        self.disable(motor)
        self.__send_data(0x7FF, data_buf)
        sleep(0.05)

    def change_limit_param(self, Motor_Type, PMAX: float, VMAX: float, TMAX: float):
        """动态修改指定型号的 MIT 映射幅值"""
        idx = int(Motor_Type)
        self.Limit_Param[idx][0] = float(PMAX)
        self.Limit_Param[idx][1] = float(VMAX)
        self.Limit_Param[idx][2] = float(TMAX)

    def refresh_motor_status(self, motor: Motor, recv_now: bool = True):
        """主动请求刷新单颗电机状态（不使能也可读回当前位置/温度/错误码）"""
        can_id_l = motor.SlaveID & 0xFF
        can_id_h = (motor.SlaveID >> 8) & 0xFF
        data_buf = np.array([can_id_l, can_id_h, 0xCC, 0x00, 0x00, 0x00, 0x00, 0x00], dtype=np.uint8)
        self.__send_data(0x7FF, data_buf)
        if recv_now:
            self.recv()

    def change_motor_param(self, motor: Motor, rid: int, data) -> bool:
        """修改电机内部寄存器参数并等待回包确认"""
        max_retries = 20
        retry_interval = 0.05
        rid = int(rid)
        motor.temp_param_dict.pop(rid, None)
        self.__write_motor_param(motor, rid, data)
        for _ in range(max_retries):
            sleep(retry_interval)
            self.recv_set_param_data()
            if rid in motor.temp_param_dict:
                return abs(motor.temp_param_dict[rid] - data) < 0.1
        return False

    def read_motor_param(self, motor: Motor, rid: int):
        """读取电机内部寄存器参数"""
        max_retries = 20
        retry_interval = 0.05
        rid = int(rid)
        motor.temp_param_dict.pop(rid, None)
        self.__read_RID_param(motor, rid)
        for _ in range(max_retries):
            sleep(retry_interval)
            self.recv_set_param_data()
            if rid in motor.temp_param_dict:
                return motor.temp_param_dict[rid]
        return None

    def __extract_packets(self, data: bytes):
        frames = []
        header = 0xAA
        tail = 0x55
        frame_length = 16
        i = 0
        n = len(data)

        while i <= n - frame_length:
            if data[i] == header and data[i + frame_length - 1] == tail:
                frames.append(data[i : i + frame_length])
                i += frame_length
            else:
                i += 1
        # 仅保留末尾不足一帧的残余字节，避免长时间堆积无效垃圾字节
        self.data_save = data[i:]
        return frames


def LIMIT_MIN_MAX(x: float, x_min: float, x_max: float) -> float:
    """将输入值安全限幅到 [x_min, x_max] 并返回（修复原版无 return 导致 uint16 回绕的严重 Bug）"""
    if x <= x_min:
        return float(x_min)
    if x >= x_max:
        return float(x_max)
    return float(x)


def float_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    x = LIMIT_MIN_MAX(x, x_min, x_max)
    span = x_max - x_min
    data_norm = (x - x_min) / span
    return int(round(data_norm * ((1 << bits) - 1)))


def uint_to_float(x: int, x_min: float, x_max: float, bits: int) -> float:
    span = x_max - x_min
    data_norm = float(x) / ((1 << bits) - 1)
    return float(data_norm * span + x_min)


def float_to_uint8s(value: float):
    return unpack("4B", pack("<f", float(value)))


def data_to_uint8s(value: int):
    if isinstance(value, (int, np.integer)) and (0 <= int(value) <= 0xFFFFFFFF):
        return unpack("4B", pack("<I", int(value)))
    raise ValueError(f"Value must be uint32 in [0, 0xFFFFFFFF], got {value!r}")


def is_in_ranges(number: int) -> bool:
    """判断寄存器 RID 是否为 uint32 整型（其余为 float）"""
    return (7 <= number <= 10) or (13 <= number <= 16) or (35 <= number <= 36)


def uint8s_to_uint32(byte1, byte2, byte3, byte4) -> int:
    return unpack("<I", bytes([byte1, byte2, byte3, byte4]))[0]


def uint8s_to_float(byte1, byte2, byte3, byte4) -> float:
    return unpack("<f", bytes([byte1, byte2, byte3, byte4]))[0]


def print_hex(data):
    print(" ".join(f"{byte:02X}" for byte in data))


def get_enum_by_index(index, enum_class):
    try:
        return enum_class(index)
    except ValueError:
        return None


class DM_Motor_Type(IntEnum):
    DM4310 = 0
    DM4310_48V = 1
    DM4340 = 2
    DM4340_48V = 3
    DM6006 = 4
    DM8006 = 5
    DM8009 = 6
    DM10010L = 7
    DM10010 = 8
    DMH3510 = 9
    DMH6215 = 10
    DMG6220 = 11
    DM4310P = 12
    DM3507 = 13


class DM_variable(IntEnum):
    UV_Value = 0
    KT_Value = 1
    OT_Value = 2
    OC_Value = 3
    ACC = 4
    DEC = 5
    MAX_SPD = 6
    MST_ID = 7
    ESC_ID = 8
    TIMEOUT = 9
    CTRL_MODE = 10
    Damp = 11
    Inertia = 12
    hw_ver = 13
    sw_ver = 14
    SN = 15
    NPP = 16
    Rs = 17
    LS = 18
    Flux = 19
    Gr = 20
    PMAX = 21
    VMAX = 22
    TMAX = 23
    I_BW = 24
    KP_ASR = 25
    KI_ASR = 26
    KP_APR = 27
    KI_APR = 28
    OV_Value = 29
    GREF = 30
    Deta = 31
    V_BW = 32
    IQ_c1 = 33
    VL_c1 = 34
    can_br = 35
    sub_ver = 36
    u_off = 50
    v_off = 51
    k1 = 52
    k2 = 53
    m_off = 54
    dir = 55
    p_m = 80
    xout = 81


class Control_Type(IntEnum):
    MIT = 1
    POS_VEL = 2
    VEL = 3
    Torque_Pos = 4
