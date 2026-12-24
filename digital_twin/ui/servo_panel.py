"""Viser panel for independently addressed DSPower joints."""
from collections import deque
import math
import threading
import time

import numpy as np

from ..core.dspower import JOINTS, ds, registers
from ..core.state_bus import TwinMode

METRICS = {
    "位置与目标 · 计数": (0x38, 0x2A),
    "速度 · °/s": (0x3A,),
    "电流 · mA": (0x2E,),
    "电压 · V（估算）": (0x3E,),
    "温度 · ℃": (0x3F,),
    "堵转保护 · 0/1": (),
}


class ServoPanel:
    def __init__(self, gui, backend, mode_dd):
        self.backend = backend
        self.bridge = backend.servos
        self.last = 0.0
        with gui.add_folder("德晟舵机 · TTL", expand_by_default=False):
            self.summary = gui.add_markdown(f"`{ds.BUS['port']}` · 独立连接，先确认 TTL 档")
            self.toggle = gui.add_button("连接舵机", color="blue")

            @self.toggle.on_click
            def _(_):
                if self.bridge.connected:
                    self.disconnect()
                else:
                    self.connect()
                    if self.bridge.connected and backend.mode == TwinMode.IN_AIR:
                        mode_dd.value = TwinMode.SYNC_MIRROR.value

            if self.bridge.writable:
                gui.add_markdown("**本机实机控制** · 仅同步镜像模式。失能前支撑机构，运动前清空路径。")
            else:
                gui.add_markdown("当前仅监看 · 请检查是否为模拟硬件、网络监听或标定文件异常。")
            self.joints = [JointPanel(gui, backend, sid) for sid in JOINTS]
            with gui.add_folder("本次保护记录 · 最近 12 条", expand_by_default=False):
                self.events = gui.add_markdown("暂无记录")

    def disconnect(self):
        self.bridge.close()
        self.toggle.label = "连接舵机"
        for panel in self.joints:
            panel.reset()

    def connect(self):
        if self.backend.deploy_only:
            return
        try:
            self.bridge.connect()
            self.toggle.label = "断开舵机 · 释放已接管关节"
        except (OSError, ImportError) as error:
            self.bridge.message = f"连接失败 · {error}"

    def update(self, now):
        if now - self.last < 0.1:
            return
        self.last = now
        rows = []
        for panel in self.joints:
            rows.append(panel.update(now))
        self.summary.content = self.bridge.message + "\n\n" + "  \n".join(rows)
        self.events.content = "  \n".join(reversed(self.bridge.events.copy())) or "暂无记录"


class JointPanel:
    def __init__(self, gui, backend, sid):
        self.sid = sid
        self.backend = backend
        self.bridge = backend.servos
        self.j = JOINTS[sid]
        self.history = deque(maxlen=200)
        self._action_lock = threading.Lock()
        lo, hi = map(math.degrees, self.j["soft_limit_rad"])
        with gui.add_folder(f"ID {sid} · {self.j['name']}", expand_by_default=False):
            self.live = gui.add_markdown("等待串口数据")
            self.metric = gui.add_dropdown("曲线", options=tuple(METRICS))
            self.freeze = gui.add_checkbox("冻结曲线", False)
            self.plot = gui.add_uplot(
                data=tuple(np.zeros(1) for _ in range(3)),
                series=({"label": "秒"}, {"label": "实测", "stroke": "#0ea5e9", "width": 2},
                        {"label": "目标", "stroke": "#f59e0b", "dash": [5, 3]}),
                scales={"x": {"time": False}}, height=185, visible=False)
            self.slider = gui.add_slider("目标角度 (°)", min=math.ceil(lo * 10) / 10,
                                         max=math.floor(hi * 10) / 10, step=0.1, initial_value=0.0)
            self.note = gui.add_markdown("悬空模式拖动预览，实机拖动只改变待发目标。")

            @self.slider.on_update
            def _(_):
                with backend._mj_lock:
                    if backend.mode == TwinMode.IN_AIR and not backend.estop_active:
                        backend.set_manual_joint(self.j["mjcf_name"], math.radians(self.slider.value))

            if self.bridge.writable:
                self.confirm = gui.add_checkbox("已支撑机构，运动前已确认方向、比例与路径 · 单次操作", False)
                self.action(gui, "发送当前滑块目标", self.move, "blue")
                self.action(gui, "当前位置开启扭矩", lambda: self.torque(True), "orange")
                self.action(gui, "关闭本关节扭矩", lambda: self.torque(False), "red")
                with gui.add_folder("关节标定 · 关闭扭矩后摆位", expand_by_default=False):
                    self.mode = gui.add_dropdown("标定方式", options=("0 点标定", "偏置标定"))
                    self.offset = gui.add_number("当前位置对应的模型角度 (°)", initial_value=0.0,
                                                 step=0.1, disabled=True)

                    @self.mode.on_update
                    def _(_):
                        direct = self.mode.value == "0 点标定"
                        self.offset.disabled = direct
                        if direct:
                            self.offset.value = 0.0

                    gui.add_markdown("摆在 0° 时直接保存。偏置标定填当前带符号角度。开启扭矩前核实方向和角度比例。")
                    self.action(gui, "采集当前位置并保存", self.save)
            self.action(gui, "确认告警已排除", self.clear, confirm=False)
            with gui.add_folder("全部寄存器 · 原始字节与解码", expand_by_default=False):
                self.table = gui.add_markdown("等待回包")

    def reset(self):
        self.history.clear()
        self.plot.visible = False
        if self.bridge.writable:
            self.confirm.value = False

    def action(self, gui, label, callback, color="gray", confirm=True):
        button = gui.add_button(label, color=color)

        @button.on_click
        def _(_):
            if not self._action_lock.acquire(blocking=False):
                return
            try:
                if confirm:
                    if not self.confirm.value:
                        raise ValueError("请先勾选本关节的单次安全确认")
                    self.confirm.value = False
                self.note.content = callback()
            except (ValueError, OSError) as error:
                self.note.content = f"**操作中止** · {error}"
            finally:
                self._action_lock.release()

    def clear(self):
        self.bridge.clear(self.sid)
        return "已解除本地告警锁定，未开启扭矩"

    def step(self, delta_deg):
        with self._action_lock:
            if not self.bridge.writable or not self.confirm.value:
                raise ValueError("请在本机勾选对应舵机的单次安全确认")
            self.confirm.value = False
            f = self.bridge.require(self.sid)
            cal = self.bridge.cal.get(self.sid)
            if not cal:
                raise ValueError("请先完成零点或偏置标定")
            goal = cal.angle(f.value(0x38)) + delta_deg
            self.bridge.command(self.backend, self.sid, goal)
            self.slider.value = round(goal, 1)
            return f"{self.j['name']} 已发送 {goal:+.1f}°"

    def move(self):
        value = float(self.slider.value)
        self.bridge.command(self.backend, self.sid, value)
        return f"已发送 {value:+.1f}°，请看目标和实测曲线"

    def torque(self, enable):
        self.bridge.torque(self.backend, self.sid, enable)
        return "已发送扭矩指令，请核对反馈开关"

    def save(self):
        offset = 0.0 if self.mode.value == "0 点标定" else float(self.offset.value)
        lo, hi = self.backend.pace_cfg.by_mjcf[self.j["mjcf_name"]].xml_range_deg
        if not lo <= offset <= hi:
            raise ValueError(f"标定角应在模型范围 {lo:g}° 至 {hi:g}° 内")
        if self.mode.value == "偏置标定" and offset == 0:
            raise ValueError("请填写带符号的偏置角，或选择 0 点标定")
        cal = self.bridge.calibrate(self.sid, offset_deg=offset)
        return f"已保存 · {cal.anchor_ticks} 计数对应 {offset:+g}° · 零点约 {cal.ticks(0)} 计数"

    def update(self, now):
        f = self.bridge.frames[self.sid]
        alarm = self.bridge.alarms.get(self.sid)
        name = f"**{self.sid} · {self.j['name']}**"
        if not f.online:
            self.reset()
            self.table.content = "暂无有效数据"
            self.live.content = f.error or "反馈已过期"
            return f"{name} · 离线 · {alarm or self.live.content}"
        cal = self.bridge.cal.get(self.sid)
        pos = f.value(0x38)
        angle = (f"{cal.angle(pos):+.2f}° · 零点约 {cal.ticks(0)} · {cal.scale:+.5f} °/计数"
                 if cal else "未标定 · 同步镜像仅预览相对转动")
        state = ds.status_text(f.status)
        self.live.content = (
            f"**{state}** · {f.hz:.1f} Hz · {max(0, now-f.timestamp)*1000:.0f} ms 前  \n"
            f"实测 **{pos}** / 目标 {f.value(0x2A)} · {angle}  \n"
            f"{f.value(0x3A)} °/s · {f.value(0x2E)} mA · 约 {f.value(0x3E)/10:.1f} V · "
            f"{f.value(0x3F)} ℃ · 扭矩{'开' if f.value(0x28) else '关'}  \n"
            f"堵转保护{'触发' if f.status & 16 else '未触发'} · 保护时间 "
            + (f"{f.value(6)} s" if 6 in f.raw else "读取中")
            + (f"  \n**已锁定 · {alarm}**" if alarm else ""))
        lines = []
        for addr, _, label, unit in registers.FIELDS:
            data = f.raw.get(addr)
            value = f"`{data.hex(' ').upper()}` · {registers.decode(addr, data, unit)}" if data else "读取中"
            lines.append(f"**{addr:02X}** {label} · {value}")
        self.table.content = "  \n".join(lines)
        if not self.freeze.value and (not self.history or self.history[-1].timestamp < f.timestamp):
            self.history.append(f)
            if len(self.history) >= 2:
                fields = METRICS[self.metric.value]
                t = np.array([r.timestamp - self.history[-1].timestamp for r in self.history])
                y = np.array([r.value(fields[0]) if fields else (r.status >> 4) & 1
                              for r in self.history], dtype=float)
                if fields == (0x3E,):
                    y /= 10
                target = (np.array([r.value(0x2A) for r in self.history], dtype=float)
                          if len(fields) == 2 else np.full_like(y, np.nan))
                self.plot.data = (t, y, target)
                self.plot.visible = True
        return f"{name} · {pos} · {f.value(0x3F)} ℃ · {alarm or state}"
