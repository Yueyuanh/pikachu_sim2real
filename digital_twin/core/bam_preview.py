"""DSPower single-axis experiments on the twin bridge."""
import math
import time
import threading
import uuid
from .bam.dynamics import Axis, profile

import mujoco
import numpy as np

from .dspower import HEAD_LOCK_JOINTS, JOINTS, ds, head_zero_lock_status
from .experiment_hooks import HoldPoseExperiment
from .pd_tuner import ACTUATOR_PD_LIMITS, JointPDCommand
from .state_bus import MJCF_TO_IDX, TwinMode

SPEC = ds.NOMINAL["actuators"]["DSPOWER_SERVO"]
RATE = ds.BUS["target_rate_hz"]
MODELS = ("m1", "m2", "m3", "m4", "m5", "m6")


def _handle_head_lock(b, data):
    enable = bool(data.get("enable", False))
    if b.mode == TwinMode.IN_AIR:
        if enable:
            for name in HEAD_LOCK_JOINTS:
                mjcf = f"{name}_joint"
                idx = MJCF_TO_IDX[mjcf]
                b.set_manual_joint(mjcf, 0.0)
                b.mj_data.qpos[b._qpos_adrs[idx]] = 0.0
                b.mj_data.qvel[b._qvel_adrs[idx]] = 0.0
            mujoco.mj_forward(b.mj_model, b.mj_data)
            b._bam_sim_head_locked = True
            msg = "仿真已将 head_pitch / head_roll 锁定在 0°"
        else:
            b._bam_sim_head_locked = False
            msg = "已释放仿真头部 0° 锁定"
        return dict(ok=True, head_lock=head_zero_lock_status(b), message=msg)

    if b.mode != TwinMode.SYNC_MIRROR:
        raise ValueError("请在数字孪生悬空固定或实机同步镜像模式下操作头部 0° 锁定")

    if not enable:
        with b.servos._lock:
            if b.servos.bam_record and b.servos.bam_record.running:
                b.servos.bam_record.state = "stopped"
                b.servos.bam_record.finish(b)
        msg = "已释放头部 0° 锁定"
        if b.hw_mirror is not None and b.hw_mirror.pd_active:
            msg = b.hw_mirror.disarm_pd_control(reason="BAM 释放 head_pitch / head_roll 0° 锁定")
        return dict(ok=True, head_lock=head_zero_lock_status(b), message=msg)

    if not b.servos.writable or b.estop_active or b.paused or b._pace_remote_rig is not None:
        raise ValueError("仅允许本地控制模式下未暂停、未急停且无 PACE 占用时锁定头部")
    if b.hw_mirror is None:
        raise ValueError("未配置 CAN 硬件桥")
    if data.get("safe") is not True:
        raise ValueError("请先勾选头部锁定安全确认")
    st = head_zero_lock_status(b)
    if st["locked"]:
        return dict(ok=True, head_lock=st, message="head_pitch / head_roll 已锁定于 0°")
    if st["other_pd_active"]:
        raise ValueError(st["message"])
    if not st["can_connected"]:
        raise ValueError("CAN 总线未连接，请先在数字孪生连接 20 电机")

    cmds = {}
    q_start = b.mj_data.qpos[b._qpos_adrs].copy()
    target_indices = []
    for name in HEAD_LOCK_JOINTS:
        j = b.pace_cfg.by_name[name]
        lim = ACTUATOR_PD_LIMITS.get(j.actuator, ACTUATOR_PD_LIMITS["DM4310"])
        prof = b.pd_tuner.profiles[name]
        kp = max(0.0, min(lim["kp_max_real"], float(prof.real_kp)))
        kd = max(lim["kd_min_real"] if kp > 0 else 0.0, min(lim["kd_max_real"], float(prof.real_kd)))
        idx = MJCF_TO_IDX[j.mjcf_name]
        target_indices.append(idx)
        cmds[name] = JointPDCommand(
            name=name,
            mjcf_name=j.mjcf_name,
            idx=idx,
            role="bam_head_lock",
            q_des_rad=0.0,
            kp=kp,
            kd=kd,
            tau_trip_nm=lim["tau_trip_nm"],
            vel_trip_rad_s=lim["vel_trip_rad_s"],
            use_xml_limits=False,
        )

    for step in range(11):
        alpha = step / 10.0
        q_chk = q_start.copy()
        for idx in target_indices:
            q_chk[idx] = q_start[idx] * (1.0 - alpha)
        ok_int, _, msg_int = b.check_pose_interference(
            q_chk,
            active_mjcf_names={f"{n}_joint" for n in HEAD_LOCK_JOINTS},
            use_xml_limits=False,
        )
        if not ok_int:
            raise ValueError(f"头部归零路径干涉拦截: {msg_int}")

    ok, msg = b.hw_mirror.arm_pd_control(cmds, ramp_s=1.5)
    if not ok:
        raise ValueError(msg)
    return dict(ok=True, head_lock=head_zero_lock_status(b), message=msg)


def request(b, data):
    with b._mj_lock:
        action = data["action"]
        if action == "info":
            return dict(ok=True, mode=b.mode.value, writable=b.servos.writable, rate=RATE, models=MODELS,
                        delay_ms=SPEC["estimated_delay_s"] * 1000,
                        spec=dict(stall_torque_nm=SPEC["stall_torque_nm"],
                                  nominal_speed_rad_s=SPEC["nominal_speed_rad_s"]),
                        head_lock=head_zero_lock_status(b),
                        joints=[dict(id=i, name=j["name"], loaded=j["name"] == "head_yaw",
                                     online=b.servos.frames[i].online, held=i in b.servos.claimed, calibrated=i in b.servos.cal,
                                     alarm=b.servos.alarms.get(i, ""),
                                     status_text=(ds.status_text(b.servos.frames[i].status) if b.servos.frames[i].status else ""),
                                     error=b.servos.frames[i].error,
                                     calibration=(dict(anchor_ticks=b.servos.cal[i].anchor_ticks,
                                                       offset_deg=b.servos.cal[i].offset_deg)
                                                  if i in b.servos.cal else None),
                                     limits=[math.degrees(x) for x in j["soft_limit_rad"]],
                                     center=math.degrees(b.mj_data.qpos[b._qpos_adrs[MJCF_TO_IDX[j["mjcf_name"]]]]))
                                for i, j in JOINTS.items()])
        if action == "clear_alarm":
            sid = int(data["id"])
            if sid not in JOINTS:
                raise ValueError(f"无效舵机 ID: {sid}")
            b.servos.clear(sid)
            return dict(ok=True, message=f"已解除 ID {sid}（{JOINTS[sid]['name']}）本地保护锁定")
        if action == "head_lock":
            return _handle_head_lock(b, data)
        if action == "drive":
            if b.mode != TwinMode.SYNC_MIRROR or b.estop_active or b.paused or b._pace_remote_rig:
                raise ValueError("实机采集需要孪生同步镜像，且无其他 PACE 控制")
            with b.servos._lock:
                if b.servos.bam_record or (b.bam and b.bam.running):
                    raise ValueError("已有实验正在进行")
                b.bam = Recording(b, data)
                b.servos.bam_record = b.bam
                threading.Thread(target=b.bam.execute, args=(b,), daemon=True).start()
        elif action == "start":
            if (b.mode != TwinMode.IN_AIR or b.paused or b.estop_active
                    or b._pace_remote_rig or not isinstance(b.active_experiment, HoldPoseExperiment)
                    or (b.hw_mirror and b.hw_mirror.pd_active) or b.servos.claimed):
                raise ValueError("请先在孪生中选择悬空固定、保持姿态，结束其他实验并确认未暂停或急停")
            if b.servos.bam_record or (b.bam and b.bam.running):
                raise ValueError("已有 BAM 实验在运行")
            if JOINTS[data["id"]]["name"] == "head_yaw" and getattr(b, "_bam_sim_head_locked", False):
                for name in HEAD_LOCK_JOINTS:
                    mjcf = f"{name}_joint"
                    idx = MJCF_TO_IDX[mjcf]
                    b.set_manual_joint(mjcf, 0.0)
                    b.mj_data.qpos[b._qpos_adrs[idx]] = 0.0
                    b.mj_data.qvel[b._qvel_adrs[idx]] = 0.0
                mujoco.mj_forward(b.mj_model, b.mj_data)
            b.bam = Preview(b, data)
        elif action not in ("stop", "status"):
            raise ValueError("未知 BAM 操作")
        p = b.bam
        if not p:
            return dict(ok=True, state="idle", samples=[], head_lock=head_zero_lock_status(b))
        with b.servos._lock:
            if action == "stop" and p.running:
                p.state = "stopped"
            if isinstance(p, Recording):
                if p.running and data.get("heartbeat") == p.run:
                    p.heartbeat = time.monotonic()
                if not p.running:
                    p.finish(b)
            return dict(ok=True, source=p.source, run=p.run, state=p.state, settings=p.settings,
                        inertia=p.inertia, samples=p.samples.copy(), error=getattr(p,"error",""),
                        commands=list(getattr(p,"commands", [])), head_lock=head_zero_lock_status(b))


class Preview(Axis):
    source = "SIMULATED"
    def __init__(self, b, data):
        def number(name, low, high):
            v = float(data[name])
            if not low <= v <= high:
                raise ValueError(f"{name} 范围为 {low} 至 {high}")
            return v

        joint = JOINTS[data["id"]]
        self.idx = MJCF_TO_IDX[joint["mjcf_name"]]
        self.lo, self.hi = joint["soft_limit_rad"]
        self.center = float(b.mj_data.qpos[b._qpos_adrs[self.idx]])
        self.amp = math.radians(number("amplitude", 0.5, 20))
        if self.source == "SIMULATED" and (self.center-self.amp < self.lo or self.center+self.amp > self.hi):
            raise ValueError("当前角度加减幅度超出软限位，请减小幅度或回到中位")
        self.freq = number("frequency", 0.1, 2)
        self.duration = number("duration", 2, 30)
        self.delay = number("delay_ms", 0, 100) / 1000
        self.wave = data["wave"]
        if self.wave not in (("step","stair") if self.source == "HARDWARE" else ("sine", "chirp", "step")) or data["model"] not in MODELS:
            raise ValueError("轨迹或摩擦模型无效")
        self.run = uuid.uuid4().hex
        if data["load"] not in ("mounted", "free"):
            raise ValueError("负载选项无效")
        adr = b._qvel_adrs[self.idx]
        self.inertia = float(b.mj_model.dof_armature[adr])
        if data["load"] == "mounted":
            unit = np.zeros(b.mj_model.nv)
            unit[adr] = 1
            result = np.zeros_like(unit)
            mujoco.mj_mulM(b.mj_model, b.mj_data, result, unit)
            self.inertia = float(result[adr])
        if not self.inertia > 0:
            raise ValueError("缺少有效惯量")
        self.settings = {k: data[k] for k in ("id","load","model","wave","amplitude","frequency","duration","delay_ms","current_ma","use_profile") if k in data}
        self.settings["center_deg"] = math.degrees(self.center)
        self.settings["head_locked"] = (joint["name"] == "head_yaw" and head_zero_lock_status(b)["locked"])
        # A fixed-base hinge has sinusoidal gravity torque. Probe a private copy only.
        gravity = [0., 0.]
        if data["load"] == "mounted":
            probe = mujoco.MjData(b.mj_model)
            probe.qpos[:] = b.mj_data.qpos
            for k, angle in enumerate((0., math.pi/2)):
                probe.qpos[b._qpos_adrs[self.idx]] = angle
                mujoco.mj_forward(b.mj_model, probe)
                gravity[k] = -float(probe.qfrc_bias[adr])
        self.settings["gravity"] = gravity
        params = {}
        if data.get("use_profile"):
            saved = profile(data["use_profile"], joint["name"], data["load"])
            if not saved:
                raise ValueError("该关节与负载暂无已回灌配置")
            params = saved["parameters"].copy()
            self.settings["profile_parameters"] = params.copy()
            self.delay = params.pop("delay_ms")/1000
            self.settings.update(model=saved["model"], delay_ms=self.delay*1000)
        super().__init__(self.inertia, self.settings["model"], self.center, gravity=gravity, **params)
        self.t = 0.
        self.samples = [[0., math.degrees(self.center), math.degrees(self.center), 0.]]
        self.state = "running"

    @property
    def running(self):
        return self.state == "running"

    def goal(self, t):
        if t < 0:
            return self.center
        t = math.floor(t * RATE + 1e-9) / RATE
        if self.wave == "step":
            x = 0 if t < .25 else (1 if t < self.duration/2 else -1)
        else:
            cycles = self.freq*t
            if self.wave == "chirp":
                cycles *= .2 + .4*t/self.duration
            x = math.sin(2*math.pi*cycles)
        return self.center + self.amp*x

    def advance(self, dt):
        drive = self.move(self.goal(self.t-self.delay), dt)
        self.t += dt
        if not self.lo <= self.q <= self.hi:
            self.q = min(self.hi, max(self.lo, self.q))
            self.v, self.state = 0., "limit"
        if self.running and self.t >= self.duration-1e-9:
            self.state = "done"
        if self.t+1e-9 >= len(self.samples)/RATE or not self.running:
            self.samples.append([self.t, math.degrees(self.goal(self.t)), math.degrees(self.q), float(drive)])


class Recording(Preview):
    """Run bounded segments only after manual hold and local operator approval."""
    source = "HARDWARE"

    def __init__(self, b, data):
        self.sid = data["id"]
        self.allow_head_lock = (JOINTS[self.sid]["name"] == "head_yaw")
        b.servos._check_mode(b, allow_head_lock=self.allow_head_lock)
        if data.get("safe") is not True:
            raise ValueError("请在现场核对支撑、净空和急停并勾选安全确认")
        auto_hold = bool(data.get("auto_hold", True))
        other_claimed = b.servos.claimed - {self.sid}
        if other_claimed:
            raise ValueError("存在其他已开启保持扭矩的舵机，请先关闭其他舵机扭矩")
        if not auto_hold and b.servos.claimed != {self.sid}:
            raise ValueError("请在孪生中仅开启所选舵机的保持扭矩")
        if data["wave"] not in ("step", "stair") or data["duration"] < 8:
            raise ValueError("请选择至少 8 秒的分段往返或阶梯")
        if not math.isfinite(float(data["current_ma"])) or float(data["current_ma"]) <= 0:
            raise ValueError("请填写现场确认的电流中止阈值 mA")
        f = b.servos.require(self.sid)
        if data.get("scale_verified") is not True or self.sid not in b.servos.cal:
            raise ValueError("先在孪生中完成标定，并现场核实角度比例和方向")
        if not auto_hold and (self.sid not in b.servos.claimed or not f.value(0x28)):
            raise ValueError("请在孪生现场操作界面确认该轴已处于受控保持状态")
        if data.get("use_profile") or data.get("confirmed_load") != data["load"]:
            raise ValueError("请核实所选舵机的实际装配")
        self.head_locked_at_start = bool(self.allow_head_lock and head_zero_lock_status(b)["locked"])
        super().__init__(b, data)
        self.pair = data.get("validation_wave")
        if self.pair is not None:
            if (self.pair not in ("step", "stair") or self.pair == self.wave
                    or self.duration > 15 or data.get("confirm_pair") is not True):
                raise ValueError("连续采集请确认两条不同轨迹，每包 8–15 秒")
            self.settings.update(validation_wave=self.pair, validation_run=uuid.uuid4().hex)
        self.cal = b.servos.cal[self.sid]
        self.samples = []
        self.center = math.radians(self.cal.angle(f.value(0x38)))
        speed = float(b.twin_cfg["pd_tuning"]["pose_max_speed_deg_s"])
        if 2*math.degrees(self.amp) > speed:
            raise ValueError(f"往返幅度最大 {speed/2:g}°")
        self.limit_ma = float(data["current_ma"])
        if f.value(0x2E) >= self.limit_ma:
            raise ValueError("电流已达中止阈值")
        for sign in (-1, 1):
            q = self.center + sign*self.amp
            if not self.lo <= q <= self.hi or not f.value(9) <= self.cal.ticks(math.degrees(q)) <= f.value(11):
                raise ValueError("往返轨迹超出限位")
        if auto_hold and (self.sid not in b.servos.claimed or not f.value(0x28)):
            b.servos.ensure_bam_hold(b, self.sid)
            f = b.servos.require(self.sid)
        self.settings.update(scale=self.cal.scale, anchor=self.cal.anchor_ticks,
                             offset=self.cal.offset_deg, runtime_ms=1000, center_deg=math.degrees(self.center),
                             head_locked=self.head_locked_at_start)
        for k in ("frequency", "delay_ms", "confirm", "safe", "scale_verified"):
            self.settings.pop(k, None)
        self.begin = self.heartbeat = time.monotonic()
        self.commands = []
        self.error = ""

    def finish(self, b):
        if b.servos.bam_record is self:
            b.servos.bam_record = None
            b.servos.release(self.sid)
            if self.sid in b.servos.unconfirmed:
                self.state, self.error = "fault", "失能未确认，请现场检查"

    def execute(self, b):
        waves = [self.wave, self.pair] if self.pair else [self.wave]
        plan = []
        for phase, wave in enumerate(waves):
            pattern = [1, -1, 1, -1] if wave == "step" else [.5, 1, -.5, -1]
            plan.extend((phase*self.duration+.5+i*(self.duration-2)/4, v)
                        for i,v in enumerate(pattern+[0]))
        try:
            while self.running:
                with b._mj_lock, b.servos._lock:
                    if not self.running:
                        break
                    b.servos._check_mode(b, allow_head_lock=self.allow_head_lock)
                    if self.head_locked_at_start and not head_zero_lock_status(b)["locked"]:
                        raise ValueError("head_pitch / head_roll 0° 锁定已失效")
                    f = b.servos.require(self.sid)
                    now = time.monotonic()
                    if (now-self.heartbeat > 1.2 or b.servos.claimed != {self.sid}
                            or f.value(0x2E) >= self.limit_ma or b.servos.cal.get(self.sid) != self.cal):
                        raise ValueError("连接、保持、标定或电流检查失败")
                    if now-self.begin >= self.duration*len(waves):
                        self.state = "done"
                        break
                    if plan and now-self.begin >= plan[0][0]:
                        due, fraction = plan.pop(0)
                        if now-self.begin-due > .25:
                            raise ValueError("下发超时")
                        angle = math.degrees(self.center + fraction*self.amp)
                        sent_at = b.servos._move(b, self.sid, angle, enable=False, max_drift_deg=2.0)
                        self.commands.append([sent_at - self.begin, self.cal.angle(self.cal.ticks(angle))])
                time.sleep(.025)
        except Exception as exc:
            self.error, self.state = str(exc), "fault"
        finally:
            with b.servos._lock:
                self.finish(b)

    def observe(self, servos, frame, timestamp):
        t = timestamp-self.begin
        if t < 0 or not self.running:
            return
        if (frame.status or self.sid in servos.alarms or not frame.value(0x28)
                or frame.value(0x2E) >= self.limit_ma or self.sid not in servos.claimed
                or servos.cal.get(self.sid) != self.cal):
            self.state, self.error = "fault", "反馈异常或达到电流阈值"
            return
        self.samples.append([t, self.cal.angle(frame.value(0x2A)), self.cal.angle(frame.value(0x38)),
                             frame.value(0x2E), frame.value(0x3E), frame.value(0x3F),
                             frame.value(0x38), frame.value(0x2A)])
