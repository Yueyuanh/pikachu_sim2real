"""Independent DSPower TTL reader. Only an explicit operator action may claim a joint."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from importlib import import_module
import math
from pathlib import Path
import termios
import threading
import time

import yaml

from .state_bus import MJCF_TO_IDX, TwinMode

ds = import_module("01-motors.dspower.ds_bus")
registers = import_module("01-motors.dspower.registers")
JOINTS = {j["servo_id"]: j for j in ds.TOPOLOGY["joints"] if j["bus"] == "servo_bus"}
if (len(JOINTS) != ds.NOMINAL["actuators"]["DSPOWER_SERVO"]["count_on_robot"]
        or len({j["mjcf_name"] for j in JOINTS.values()}) != len(JOINTS)):
    raise ValueError("DSPower ID 或关节重复，请检查拓扑")
CAL_FILE = Path(__file__).resolve().parents[1] / "configs/dspower_calibration.yaml"
SIZES = {a: n for a, n, _, _ in registers.FIELDS}
LIVE = (0x38, 0x2A, 0x3A, 0x2E, 0x3E, 0x3F, 0x28)
SLOW = tuple(a for a in SIZES if a not in LIVE)
STALE = 0.5
HEAD_LOCK_JOINTS = ("head_pitch", "head_roll")
HEAD_LOCK_CMD_TOL_RAD = math.radians(0.5)
HEAD_LOCK_MEAS_TOL_RAD = math.radians(5.0)


def head_zero_lock_status(backend) -> dict:
    """Inspect whether head_pitch and head_roll are safely locked at 0 deg."""
    pitch_idx = MJCF_TO_IDX["head_pitch_joint"]
    roll_idx = MJCF_TO_IDX["head_roll_joint"]
    pitch_deg = math.degrees(float(backend.mj_data.qpos[backend._qpos_adrs[pitch_idx]]))
    roll_deg = math.degrees(float(backend.mj_data.qpos[backend._qpos_adrs[roll_idx]]))
    mode = backend.mode.value

    if backend.mode == TwinMode.IN_AIR:
        sim_flag = bool(getattr(backend, "_bam_sim_head_locked", False))
        cmd_ok = (abs(float(backend.manual_target_q[pitch_idx])) <= HEAD_LOCK_CMD_TOL_RAD
                  and abs(float(backend.manual_target_q[roll_idx])) <= HEAD_LOCK_CMD_TOL_RAD)
        locked = sim_flag and cmd_ok
        within_meas = (abs(pitch_deg) <= math.degrees(HEAD_LOCK_MEAS_TOL_RAD)
                       and abs(roll_deg) <= math.degrees(HEAD_LOCK_MEAS_TOL_RAD))
        return {
            "mode": mode,
            "locked": locked,
            "other_pd_active": False,
            "can_connected": True,
            "pitch_online": True,
            "roll_online": True,
            "pitch_deg": pitch_deg,
            "roll_deg": roll_deg,
            "armed_joints": list(HEAD_LOCK_JOINTS) if locked else [],
            "within_meas_tol": within_meas,
            "message": "仿真头部已锁定在 0°" if locked else "仿真未锁定头部 0°",
        }

    hw = backend.hw_mirror
    if hw is None:
        return {
            "mode": mode,
            "locked": False,
            "other_pd_active": False,
            "can_connected": False,
            "pitch_online": False,
            "roll_online": False,
            "pitch_deg": pitch_deg,
            "roll_deg": roll_deg,
            "armed_joints": [],
            "within_meas_tol": False,
            "message": "未配置 CAN 硬件桥",
        }

    snap = hw.get_snapshot()
    can_connected = bool(snap["summary"].connected)
    pitch_online = bool(snap["joint_online"][pitch_idx])
    roll_online = bool(snap["joint_online"][roll_idx])
    if can_connected:
        pitch_deg = math.degrees(float(snap["joint_pos"][pitch_idx]))
        roll_deg = math.degrees(float(snap["joint_pos"][roll_idx]))
    within_meas = (abs(pitch_deg) <= math.degrees(HEAD_LOCK_MEAS_TOL_RAD)
                   and abs(roll_deg) <= math.degrees(HEAD_LOCK_MEAS_TOL_RAD))

    pd_active = bool(hw.pd_active)
    cmds = hw.get_pd_commands() if pd_active else {}
    armed = sorted(cmds.keys())
    is_exact_head = (pd_active and set(cmds.keys()) == set(HEAD_LOCK_JOINTS))
    cmd_zero = is_exact_head and all(
        abs(float(cmds[n].q_des_rad)) <= HEAD_LOCK_CMD_TOL_RAD for n in HEAD_LOCK_JOINTS
    )
    locked = bool(can_connected and is_exact_head and cmd_zero)
    other_pd_active = bool(pd_active and not locked)
    if locked:
        msg = "head_pitch / head_roll 已使能锁定于 0°"
    elif other_pd_active:
        msg = f"存在其他 PD 控制 ({', '.join(armed)})，请先失能或仅锁定 head_pitch / head_roll 于 0°"
    elif not can_connected:
        msg = "CAN 未连接，可先在孪生同步镜像中连接 20 电机"
    elif not (pitch_online and roll_online):
        msg = "head_pitch 或 head_roll 离线"
    else:
        msg = "头部未锁定（允许使能 head_pitch / head_roll 保持在 0°）"

    return {
        "mode": mode,
        "locked": locked,
        "other_pd_active": other_pd_active,
        "can_connected": can_connected,
        "pitch_online": pitch_online,
        "roll_online": roll_online,
        "pitch_deg": pitch_deg,
        "roll_deg": roll_deg,
        "armed_joints": armed,
        "within_meas_tol": within_meas,
        "message": msg,
    }


def degrees_per_tick(sid):
    j = JOINTS[sid]
    counts = ds.NOMINAL["actuators"][j["actuator"]]["nominal_counts_per_turn"]
    if not math.isfinite(counts) or counts <= 0 or j["direction"] not in (-1, 1):
        raise ValueError("请检查舵机方向与每圈计数配置")
    return j["direction"] * 360.0 / counts


@dataclass(frozen=True)
class Calibration:
    """One measured encoder count at a known signed joint angle."""
    id: int
    anchor_ticks: int
    offset_deg: float = 0.0

    def __post_init__(self):
        if not (0 <= self.anchor_ticks <= 4095 and math.isfinite(self.offset_deg)
                and 0 <= self.ticks(0) <= 4095):
            raise ValueError("标定点或推算零点超出舵机计数范围")

    @property
    def scale(self):
        return degrees_per_tick(self.id)

    def angle(self, ticks):
        return self.offset_deg + (ticks - self.anchor_ticks) * self.scale

    def ticks(self, angle):
        return round(self.anchor_ticks + (angle - self.offset_deg) / self.scale)


@dataclass(frozen=True)
class Feedback:
    raw: dict[int, bytes] = field(default_factory=dict)
    timestamp: float = 0.0
    status: int = 0
    hz: float = 0.0
    error: str = "未连接"
    velocity: float = 0.0  # signed ticks/s, derived from position

    @property
    def online(self):
        return not self.error and time.monotonic() - self.timestamp < STALE

    def value(self, address):
        return int.from_bytes(self.raw[address], "big", signed=address in (0x14, 0x41))


class ServoBridge:
    def __init__(self, *, writable=False, calibration_file=CAL_FILE):
        self.calibration_error = False
        self.writable = writable
        self.path = calibration_file
        self.cal = {}
        self.preview_origin = {}
        self.bam_record = None
        self.frames = {sid: Feedback() for sid in JOINTS}
        self.alarms = {}
        self.events = deque(maxlen=12)
        self.claimed = set()
        self.unconfirmed = set()
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._worker = None
        self._bus = None
        self.message = "未连接"
        if self.path.exists():
            try:
                saved = yaml.safe_load(self.path.read_text()) or {}
                for sid, j in JOINTS.items():
                    record = saved.get(j["name"])
                    if record and record["id"] == sid:
                        self.cal[sid] = Calibration(**record)
            except (OSError, AttributeError, ValueError, TypeError, KeyError, yaml.YAMLError) as exc:
                self.cal.clear()
                self.calibration_error = True
                self.writable = False
                self.events.append(f"标定文件异常，已禁用控制 · {exc}")

    @property
    def connected(self):
        return self._bus is not None

    def connect(self):
        import serial

        with self._lock:
            if self.connected:
                return
            port = serial.Serial(ds.BUS["port"], ds.BUS["baudrate"], timeout=0.025,
                                 write_timeout=0.1, exclusive=True)
            self._bus = ds.Bus(port)
            self._stop.clear()
            self.message = f'{port.name} · {port.baudrate} · 轮询中'
            self._worker = threading.Thread(target=self._poll, daemon=True, name="DSPower")
            self._worker.start()

    def close(self):
        self._stop.set()
        if self._worker:
            self._worker.join(timeout=1)
        with self._lock:
            self.release()
            if self._bus:
                self._bus.port.close()
                self._bus = None
            self.frames = {sid: Feedback() for sid in JOINTS}
            self.preview_origin.clear()
            self.message = "未连接"

    def release(self, sid=None):
        """Never touch a servo that was only monitored."""
        if not self.claimed:
            return
        with self._lock:
            for key in tuple(self.claimed):
                if sid is not None and key != sid:
                    continue
                try:
                    self._disable(key)
                except OSError as exc:
                    self.unconfirmed.add(key)
                    self.alarms[key] = f"{self.alarms.get(key, '')} 失能未确认，请现场检查 {exc}"
                    self.events.append(f"ID {key} · 失能未确认")
                self.claimed.discard(key)

    def _write(self, sid, address, *data):
        self._bus.send(ds.packet(sid, 3, address, *data))
        # Leave room for a possible WRITE acknowledgement before the next READ.
        time.sleep(0.005)

    def _disable(self, sid):
        self._write(sid, 0x28, 0)
        _, data = self._bus.query(sid, 0x28, 1)
        if data != b"\0":
            raise OSError("失能未确认，请现场检查")

    def _fault(self, sid, message):
        if sid in self.unconfirmed:
            return
        if self.alarms.get(sid) != message:
            self.events.append(f"{time.strftime('%H:%M:%S')} · ID {sid} · {message}")
        self.alarms[sid] = message
        self.release(sid)

    def _poll(self):
        retry = dict.fromkeys(JOINTS, 0.0)
        cursor = dict.fromkeys(JOINTS, 0)
        while not self._stop.is_set():
            start = time.monotonic()
            for sid in JOINTS:
                if self._stop.is_set():
                    return
                if start < retry[sid]:
                    continue
                try:
                    self._sample(sid, cursor[sid])
                    cursor[sid] = (cursor[sid] + 1) % len(SLOW)
                except (OSError, termios.error) as error:
                    with self._lock:
                        if sid in self.claimed or self.frames[sid].timestamp:
                            self._fault(sid, f"反馈中断 {error}")
                        self.frames[sid] = Feedback(error=str(error))
                        self.preview_origin.pop(sid, None)
                    retry[sid] = time.monotonic() + 1
                    cursor[sid] = 0
            self._stop.wait(max(0, 1 / ds.BUS["target_rate_hz"] - (time.monotonic() - start)))

    def _sample(self, sid, cursor):
        prev = self.frames[sid]
        raw = prev.raw.copy()
        flags = 0
        # One additional configuration field per pass keeps all fields refreshed.
        for addr in (*LIVE, SLOW[cursor]):
            with self._lock:
                status, data = self._bus.query(sid, addr, SIZES[addr])
                if addr == 0x38:
                    position_time = time.monotonic()
                flags |= status
                if status:
                    self._fault(sid, ds.status_text(flags))
                raw[addr] = data
        now = time.monotonic()
        dt = now - prev.timestamp
        rate = velocity = 0.0
        if prev.timestamp and dt < STALE:
            velocity = (int.from_bytes(raw[0x38], "big") - prev.value(0x38)) / dt
            rate = 1 / dt if not prev.hz else 0.8 * prev.hz + 0.2 / dt
        frame = Feedback(raw, now, flags, rate, "", velocity)
        with self._lock:
            self.frames[sid] = frame
            record = self.bam_record
            if record and record.sid == sid and record.running:
                record.observe(self, frame, position_time)
            if 0x05 in raw and frame.value(0x05) != sid:
                self._fault(sid, "回读 ID 不匹配")
            if 0x0D in raw and frame.value(0x3F) >= frame.value(0x0D):
                self._fault(sid, "已达到舵机温度保护阈值")
            if sid in self.claimed and (not frame.value(0x28) or dt > STALE):
                self._fault(sid, "扭矩已关闭或反馈过期")

    def require(self, sid):
        f = self.frames[sid]
        if self._stop.is_set() or not self.connected:
            raise ValueError("DSPower 舵机串口未连接，请先在 3D 视图连接串口")
        if not f.online:
            raise ValueError(f"舵机 ID {sid} 离线或反馈超时（{f.error or '超过 0.5 s 无回包'}）")
        if f.status:
            raise ValueError(f"舵机 ID {sid} 存在硬件保护状态：{ds.status_text(f.status)}")
        if sid in self.alarms:
            raise ValueError(f"舵机 ID {sid} 有未解除的锁存保护：{self.alarms[sid]}（请在页面点击「解除保护」）")
        if not {5, 9, 11, 13, 0x1C}.issubset(f.raw):
            raise ValueError("等待读取 ID、限位、温度保护和工作模式")
        if f.value(5) != sid or f.value(0x1C) != 1:
            raise ValueError("ID 或舵机模式异常")
        return f

    def clear(self, sid):
        with self._lock:
            f = self.frames[sid]
            if sid in self.unconfirmed and (not f.online or f.value(0x28)):
                raise ValueError("请先确认扭矩已关")
            if not f.online or f.status or 13 not in f.raw or f.value(63) >= f.value(13):
                raise ValueError("反馈未恢复或保护仍在生效")
            self.unconfirmed.discard(sid)
            self.alarms.pop(sid, None)

    def calibrate(self, sid, *, offset_deg=0.0):
        with self._lock:
            if not self.writable:
                raise ValueError("当前仅监看，不能写入标定")
            f = self.require(sid)
            if sid in self.claimed or f.value(0x28):
                raise ValueError("请先支撑机构并关闭该关节扭矩")
            # Read both registers at the click, without changing any servo settings.
            for addr in (0x28, 0x38):
                status, data = self._bus.query(sid, addr, SIZES[addr])
                if status:
                    self._fault(sid, ds.status_text(status))
                    raise ValueError(ds.status_text(status))
                if addr == 0x28 and data != bytes([0]):
                    raise ValueError("请先关闭扭矩")
            cal = Calibration(sid, int.from_bytes(data, "big"), offset_deg)
            if not all(f.value(9) <= x <= f.value(11) for x in (cal.anchor_ticks, cal.ticks(0))):
                raise ValueError("标定点或推算零点超出舵机自身限位")
            records = {JOINTS[k]["name"]: vars(v) for k, v in {**self.cal, sid: cal}.items()}
            temp = self.path.with_suffix(".tmp")
            temp.write_text(yaml.safe_dump(records))
            temp.replace(self.path)
            self.cal[sid] = cal
            self.preview_origin.pop(sid, None)
            return cal

    def command(self, backend, sid, degrees):
        """One explicit slider commit. No motion queue or automatic retries."""
        allow_head_lock = (JOINTS[sid]["name"] == "head_yaw")
        with backend._mj_lock, self._lock:
            self._check_mode(backend, allow_head_lock=allow_head_lock)
            if self.bam_record:
                raise ValueError("请先停止 BAM 实验")
            self._move(backend, sid, degrees, enable=False)

    def _check_mode(self, backend, *, allow_head_lock=False):
        if (not self.writable or self.unconfirmed or backend.mode != TwinMode.SYNC_MIRROR
                or backend.estop_active or backend.sync_paused or backend.paused
                or backend._pace_remote_rig is not None):
            raise ValueError("仅允许本地控制模式下未暂停的独立同步镜像，关闭 PACE")
        if backend.hw_mirror is not None and backend.hw_mirror.pd_active:
            if not allow_head_lock or not head_zero_lock_status(backend)["locked"]:
                raise ValueError("存在其他 PD 控制；仅在辨识 head_yaw 时允许 head_pitch / head_roll 锁定于 0°")

    def _move(self, backend, sid, degrees, *, enable, max_drift_deg=0.5):
        f = self.require(sid)
        if sid not in self.cal:
            raise ValueError("请先完成零点或偏置标定")
        cal = self.cal[sid]
        j = JOINTS[sid]
        lo, hi = j["soft_limit_rad"]
        raw = cal.ticks(degrees)
        current, target = cal.angle(f.value(0x38)), cal.angle(raw)
        if not enable and not f.value(0x28):
            raise ValueError("舵机扭矩已关，请在现场确认并开启扭矩")
        if not 0 <= raw <= 4095 or not f.value(9) <= raw <= f.value(11) or not all(
                lo <= math.radians(v) <= hi for v in (current, degrees, target)):
            raise ValueError("超出拓扑软限位或设备限位")
        speed = float(backend.twin_cfg["pd_tuning"]["pose_max_speed_deg_s"])
        delta = abs(target - current)
        if delta > speed:
            raise ValueError(f"单次最多调整 {speed:g}°，请分步操作")
        q = backend.mj_data.qpos[backend._qpos_adrs].copy()
        for step in range(math.ceil(delta) + 1):
            q[MJCF_TO_IDX[j["mjcf_name"]]] = math.radians(
                current + (target - current) * step / max(1, math.ceil(delta)))
            ok, _, msg = backend.check_pose_interference(
                q, active_mjcf_names={j["mjcf_name"]}, use_xml_limits=False)
            if not ok:
                raise ValueError(msg)
        if not f.online:
            raise ValueError("反馈过期")
        # Recheck just before writing, including a fault raised since the last poll.
        status, data = self._bus.query(sid, 0x38, 2)
        if status:
            self._fault(sid, ds.status_text(status))
            raise ValueError(ds.status_text(status))
        if abs(cal.angle(int.from_bytes(data, "big")) - current) > max_drift_deg:
            raise ValueError("位置已变化，请待静止后重试")
        status, torque = self._bus.query(sid, 0x28, 1)
        if status or bool(torque[0]) == enable:
            self._fault(sid, ds.status_text(status) if status else "扭矩状态已变化")
            raise ValueError("请核实舵机保护和扭矩状态")
        self.claimed.add(sid)
        try:
            sent_at = time.monotonic()
            self._write(sid, 0x2A, *raw.to_bytes(2, "big"), *(1000).to_bytes(2, "big"))
            if enable:
                status, data = self._bus.query(sid, 0x2A, 2)
                if status or int.from_bytes(data, "big") != raw:
                    raise OSError("保持目标回读失败")
                self._write(sid, 0x28, 1)
            return sent_at
        except OSError as exc:
            self._fault(sid, str(exc))
            raise

    def torque(self, backend, sid, enable):
        allow_head_lock = (JOINTS[sid]["name"] == "head_yaw")
        with backend._mj_lock, self._lock:
            if not self.writable or not self.connected:
                raise ValueError("控制未开放或未连接")
            if not enable:
                self._disable(sid)
                self.claimed.discard(sid)
                return
            self._check_mode(backend, allow_head_lock=allow_head_lock)
            if self.bam_record:
                raise ValueError("请先停止 BAM 实验")
            f = self.require(sid)
            if sid not in self.cal or f.value(0x28):
                raise ValueError("请先标定，并确认当前扭矩已关闭")
            # Never re-enable a stored target far from the shaft position.
            self._move(backend, sid, self.cal[sid].angle(f.value(0x38)), enable=True)

    def ensure_bam_hold(self, backend, sid):
        """Hold/claim only the target servo at its current position when starting BAM."""
        other = self.claimed - {sid}
        if other:
            raise ValueError("存在其他已开启保持扭矩的舵机，请先关闭其他舵机扭矩")
        f = self.require(sid)
        if sid in self.claimed and f.value(0x28):
            return
        allow_head_lock = (JOINTS[sid]["name"] == "head_yaw")
        self._check_mode(backend, allow_head_lock=allow_head_lock)
        if sid not in self.cal:
            raise ValueError("请先完成零点或偏置标定")
        status, torque = self._bus.query(sid, 0x28, 1)
        if status:
            self._fault(sid, ds.status_text(status))
            raise ValueError(ds.status_text(status))
        is_on = bool(torque[0])
        if bool(f.value(0x28)) != is_on:
            raw = f.raw.copy()
            raw[0x28] = torque
            self.frames[sid] = Feedback(raw, f.timestamp, f.status, f.hz, f.error, f.velocity)
            f = self.frames[sid]
        cur_deg = self.cal[sid].angle(f.value(0x38))
        # Align 0x2A to current position before enabling (or taking over) torque.
        self._move(backend, sid, cur_deg, enable=not is_on)
        status, readback = self._bus.query(sid, 0x28, 1)
        if status or readback != b"\x01":
            self.release(sid)
            if status:
                self._fault(sid, ds.status_text(status))
            raise ValueError("自动开启单轴保持扭矩后回读未确认，请现场检查")
        raw = self.frames[sid].raw.copy()
        raw[0x28] = b"\x01"
        cur_f = self.frames[sid]
        self.frames[sid] = Feedback(raw, cur_f.timestamp, cur_f.status, cur_f.hz, cur_f.error, cur_f.velocity)

    def mirror(self, backend, targets):
        pd_on = bool(backend.hw_mirror and backend.hw_mirror.pd_active)
        head_locked = pd_on and head_zero_lock_status(backend)["locked"]
        for sid, j in JOINTS.items():
            idx = MJCF_TO_IDX[j["mjcf_name"]]
            f, cal = self.frames[sid], self.cal.get(sid)
            backend.mj_data.qvel[backend._qvel_adrs[idx]] = 0
            if not f.online or cal is None:
                targets[idx] = backend.mj_data.qpos[backend._qpos_adrs[idx]]
                if not f.online:
                    self.preview_origin.pop(sid, None)
                elif backend.mode == TwinMode.SYNC_MIRROR and (not pd_on or (head_locked and j["name"] == "head_yaw")):
                    # Relative visual feedback only. Never add this reference to self.cal.
                    ticks = f.value(0x38)
                    origin = self.preview_origin.setdefault(sid, ticks)
                    scale = math.radians(degrees_per_tick(sid))
                    lo, hi = j["soft_limit_rad"]
                    angle = j["default_pos_rad"] + (ticks - origin) * scale
                    targets[idx] = max(lo, min(hi, angle))
                    backend.mj_data.qpos[backend._qpos_adrs[idx]] = targets[idx]
                    backend.mj_data.qvel[backend._qvel_adrs[idx]] = f.velocity * scale
                continue
            backend.mj_data.qpos[backend._qpos_adrs[idx]] = math.radians(cal.angle(f.value(0x38)))
            backend.mj_data.qvel[backend._qvel_adrs[idx]] = math.radians(f.velocity * cal.scale)
            targets[idx] = math.radians(cal.angle(f.value(0x2A)))
