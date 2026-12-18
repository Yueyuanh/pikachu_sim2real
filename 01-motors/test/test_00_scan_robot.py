#!/usr/bin/env python3
"""
Step 0（绝对安全，绝不使能）：整机 20 颗达妙电机双适配器 × 4 通道在线与失能检测脚本。

硬件拓扑（唯一真源见 configs/robot_topology.yaml）：
  - can_lower (Leg  · SN=B0CA927B448C54187977A7A4D8AA1E98):
      ch0 = 左腿 5 颗 (0x11~0x15 / 0xA1~0xA5)
      ch1 = 右腿 5 颗 (0x21~0x25 / 0xB1~0xB5)
  - can_upper (Arm+Head · SN=987313FA003F94271B301410CE4E9CE7):
      ch0 = 左臂 4 颗 (0x31~0x34 / 0xC1~0xC4)
      ch1 = 右臂 4 颗 (0x41~0x44 / 0xD1~0xD4) + 头部 2 颗 (0x51~0x52 / 0xE1~0xE2)

功能：
  1. 自动核对当前在线 USB2CANFD_D 设备与 /dev/dmcan_lower、/dev/dmcan_upper 的 udev 序列号映射；
  2. 默认对每颗目标电机先发失能帧 (0xFD，确保无力矩) 再批量刷新 (0xCC) 检测在线状态；
     加 --readonly 则连 0xFD 都不发，纯只读 0xCC 查询；
  3. 按 4 个通道分组打印每颗电机在线状态、角度(rad/deg)、温度、状态码与回包数，并给出分通道汇总；
  4. 可选 --check-regs 校验固件 CTRL_MODE / PMAX / VMAX / TMAX 是否符合 SSOT；
  5. 可选 --watch 持续刷新（手掰任意关节即可实时核对 ID 与接线）。

用法示例：
    python3 01-motors/test/test_00_scan_robot.py                   # 整机 20 颗失能+在线检测
    python3 01-motors/test/test_00_scan_robot.py --readonly        # 整机 20 颗纯只读在线检测
    python3 01-motors/test/test_00_scan_robot.py --check-regs      # 附带校验 PMAX/VMAX/TMAX
    python3 01-motors/test/test_00_scan_robot.py --bus lower       # 仅检测下半身双腿 10 颗
    python3 01-motors/test/test_00_scan_robot.py --bus upper       # 仅检测上半身臂+头 10 颗
    python3 01-motors/test/test_00_scan_robot.py --watch           # 持续刷新供手掰核对接线
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
import os
from pathlib import Path
import time

from _common import (
    DMCanFDAdapter,
    DMCanFDController,
    DM_Motor_Type,
    DM_variable,
    Motor,
    _load_ssot,
    enumerate_dmcan_devices,
    format_ctrl_mode,
    format_err,
    render_table,
)


@dataclass
class ScanMotor:
    bus_name: str
    bus_short: str
    channel: int
    limb_label: str
    joint_name: str
    model_name: str
    motor: Motor
    expected_pmax: float
    expected_vmax: float
    expected_tmax: float

    @property
    def id_pair(self) -> str:
        return f"0x{self.motor.SlaveID:02X}/0x{self.motor.MasterID:02X}"

    @property
    def port_tag(self) -> str:
        return f"{self.bus_short}/ch{self.channel}"


_LIMB_LABEL = {
    ("can_lower", 0): "左腿",
    ("can_lower", 1): "右腿",
    ("can_upper", 0): "左臂",
    ("can_upper", 1): "右臂+头",
}


def _read_udev_serial(symlink_path: str) -> tuple[str | None, str | None]:
    """Read real /dev/bus/usb node and USB serial behind a udev symlink."""
    p = Path(symlink_path)
    if not p.exists():
        return None, None
    real = os.path.realpath(symlink_path)
    # Map /dev/bus/usb/BBB/DDD -> /sys/bus/usb/devices/* matching busnum & devnum
    parts = Path(real).parts
    try:
        busnum = int(parts[-2])
        devnum = int(parts[-1])
    except (IndexError, ValueError):
        return real, None

    sys_usb = Path("/sys/bus/usb/devices")
    if sys_usb.is_dir():
        for dev_dir in sys_usb.iterdir():
            try:
                if not ((dev_dir / "busnum").is_file() and (dev_dir / "devnum").is_file()):
                    continue
                if (
                    int((dev_dir / "busnum").read_text().strip()) == busnum
                    and int((dev_dir / "devnum").read_text().strip()) == devnum
                ):
                    ser_file = dev_dir / "serial"
                    ser = ser_file.read_text().strip() if ser_file.is_file() else None
                    return real, ser
            except OSError:
                continue
    return real, None


def check_udev_and_devices(buses_cfg: dict) -> list[dict]:
    """Print online USB2CANFD_D adapters and validate udev symlink serial bindings."""
    devs = enumerate_dmcan_devices()
    print("=== [1/3] 在线 USB2CANFD_D 设备与 udev 绑定核对 ===")
    if not devs:
        print("  ❌ 未检测到任何在线达妙 USB2CANFD 设备！请检查 USB 线束与供电。")
        return []

    expected_by_sn = {
        str(buses_cfg["can_lower"].get("serial", "")).strip(): "can_lower (Leg: ch0左腿 / ch1右腿)",
        str(buses_cfg["can_upper"].get("serial", "")).strip(): "can_upper (Arm+Head: ch0左臂 / ch1右臂+头)",
    }
    rows = []
    for d in devs:
        sn = d["serial"] or "-"
        role = expected_by_sn.get(sn, "未在 robot_topology.yaml 登记")
        rows.append([
            str(d["index"]),
            d["type"],
            str(d["channels"]),
            sn,
            "可用" if d["access"] else f"无权限({d['usb_node']})",
            role,
        ])
    print(
        render_table(
            headers=["索引", "型号", "通道", "序列号", "USB权限", "SSOT 角色分配"],
            rows=rows,
            aligns=["right", "left", "right", "left", "left", "left"],
            group_seps={4},
        )
    )

    udev_mismatch = False
    for bus_name, sym in (("can_lower", "/dev/dmcan_lower"), ("can_upper", "/dev/dmcan_upper")):
        exp_sn = str(buses_cfg[bus_name].get("serial", "")).strip()
        real_node, actual_sn = _read_udev_serial(sym)
        if real_node is None:
            print(f"  ⚠️ udev 软链 {sym} 不存在（不影响按序列号打开，但建议安装 99-pikachu-usb.rules）")
        elif actual_sn == exp_sn:
            print(f"  ✅ udev {sym} -> {real_node} (SN={actual_sn}) 与 {bus_name} 一致")
        else:
            udev_mismatch = True
            print(
                f"  ⚠️ udev {sym} -> {real_node} 当前指向 SN={actual_sn or '未知'}，"
                f"但 SSOT {bus_name} 应为 SN={exp_sn}！"
            )
    if udev_mismatch:
        print(
            "  💡 修复系统 udev 软链（序列号已同步更新至 05-real-deploy/launch/99-pikachu-usb.rules）：\n"
            "     sudo cp 05-real-deploy/launch/99-pikachu-usb.rules /etc/udev/rules.d/\n"
            "     sudo udevadm control --reload-rules && sudo udevadm trigger"
        )
    return devs


def build_scan_motors(
    topo: dict,
    nom: dict,
    *,
    bus_filter: str = "all",
) -> dict[str, list[ScanMotor]]:
    """Build grouped motor scan list by bus ('can_lower' / 'can_upper')."""
    want_buses = (
        ["can_lower", "can_upper"]
        if bus_filter == "all"
        else [f"can_{bus_filter}"]
    )
    by_bus: dict[str, list[ScanMotor]] = {b: [] for b in want_buses}
    for j in topo["joints"]:
        act = j["actuator"]
        if act not in ("DM4310", "DM4310P", "DM3507"):
            continue
        bname = j["bus"]
        if bname not in by_bus:
            continue
        ch = int(j.get("channel", topo["buses"][bname].get("channel", 0)))
        lim = nom[act]["mit_limits"]
        mtype = getattr(DM_Motor_Type, act)
        sm = ScanMotor(
            bus_name=bname,
            bus_short="lower" if bname == "can_lower" else "upper",
            channel=ch,
            limb_label=_LIMB_LABEL.get((bname, ch), j.get("group", "-")),
            joint_name=j["name"],
            model_name=act,
            motor=Motor(mtype, int(j["tx_id"]), int(j["rx_id"])),
            expected_pmax=float(lim["p_max"]),
            expected_vmax=float(lim["v_max"]),
            expected_tmax=float(lim["t_max"]),
        )
        by_bus[bname].append(sm)
    return by_bus


def _open_bus_controller(
    bus_name: str,
    bus_cfg: dict,
    motors: list[ScanMotor],
    *,
    serial_override: str = "",
    canfd: bool = False,
    no_term: bool = False,
    settle_ms: int = 1200,
    unmatched_rx: dict[tuple[str, int, int], int] | None = None,
) -> DMCanFDController:
    channels = sorted({sm.channel for sm in motors})
    sn = serial_override.strip() or str(bus_cfg.get("serial", "")).strip()
    adapter = DMCanFDAdapter(
        channels=channels,
        serial=sn,
        canfd=canfd,
        brs=canfd,
        nominal_bitrate=int(bus_cfg.get("can_bitrate", 1_000_000)),
        data_bitrate=int(bus_cfg.get("data_bitrate", 5_000_000)),
        enable_termination=not no_term,
        low_latency=True,
        settle_ms=settle_ms,
    )
    adapter.open()
    expected_rx = {(sm.channel, sm.motor.MasterID) for sm in motors}
    bus_short = "lower" if bus_name == "can_lower" else "upper"

    def _on_rx(fr) -> None:
        if unmatched_rx is None:
            return
        if (fr.channel, fr.can_id) not in expected_rx:
            key = (bus_short, int(fr.channel), int(fr.can_id))
            unmatched_rx[key] = unmatched_rx.get(key, 0) + 1

    ctrl = DMCanFDController(adapter, on_rx=_on_rx)
    for sm in motors:
        ctrl.change_limit_param(
            sm.motor.MotorType, sm.expected_pmax, sm.expected_vmax, sm.expected_tmax
        )
        ctrl.addMotor(sm.motor, channel=sm.channel)
    return ctrl


def _probe_once(
    controllers: dict[str, DMCanFDController],
    by_bus: dict[str, list[ScanMotor]],
    *,
    send_disable: bool,
    rounds: int = 3,
    wait_ms: float = 8.0,
) -> None:
    """Optionally send 0xFD disable (zero torque) and refresh all motors via 0xCC."""
    if send_disable:
        for bname, ctrl in controllers.items():
            for sm in by_bus[bname]:
                ctrl.send_special(sm.motor, 0xFD, wait_s=0.0)
        time.sleep(0.015)
        for ctrl in controllers.values():
            ctrl.recv()

    for _ in range(max(1, rounds)):
        for bname, ctrl in controllers.items():
            ctrl.refresh_batch([sm.motor for sm in by_bus[bname]])
        time.sleep(wait_ms / 1000.0)
        for ctrl in controllers.values():
            ctrl.recv()


def _render_status_table(
    by_bus: dict[str, list[ScanMotor]],
    bus_errors: dict[str, str],
    reg_results: dict[str, str] | None = None,
) -> tuple[int, int, list[str]]:
    headers = ["通道", "部位", "TX/RX", "关节名", "型号", "在线", "q(rad)", "q(deg)", "MOS/线圈", "状态", "RX"]
    aligns = ["left", "left", "left", "left", "left", "center", "right", "right", "right", "left", "right"]
    seps = {5, 8}
    if reg_results is not None:
        headers.append("量程核对")
        aligns.append("left")
        seps.add(11)

    rows: list[list[str]] = []
    online_total = 0
    total_count = 0
    offline_list: list[str] = []
    per_ch_stat: dict[str, list[int]] = {}

    for bname, smlist in by_bus.items():
        err_msg = bus_errors.get(bname)
        for sm in smlist:
            total_count += 1
            ch_key = f"{sm.port_tag} ({sm.limb_label})"
            per_ch_stat.setdefault(ch_key, [0, 0])[1] += 1
            m = sm.motor
            is_online = (err_msg is None) and (m.rx_count > 0)
            if is_online:
                online_total += 1
                per_ch_stat[ch_key][0] += 1
                q_rad = m.getPosition()
                row = [
                    sm.port_tag,
                    sm.limb_label,
                    sm.id_pair,
                    sm.joint_name,
                    sm.model_name,
                    "✅在线",
                    f"{q_rad:+7.3f}",
                    f"{math.degrees(q_rad):+7.2f}°",
                    f"{m.getTempMos():2.0f}/{m.getTempRotor():2.0f}C",
                    format_err(m.getError(), m.SlaveID),
                    str(m.rx_count),
                ]
            else:
                reason = "总线失败" if err_msg else "❌离线"
                offline_list.append(f"{sm.port_tag} {sm.id_pair} {sm.joint_name}")
                row = [
                    sm.port_tag,
                    sm.limb_label,
                    sm.id_pair,
                    sm.joint_name,
                    sm.model_name,
                    reason,
                    "-",
                    "-",
                    "-",
                    "总线未开" if err_msg else "无回包",
                    "0",
                ]
            if reg_results is not None:
                row.append(reg_results.get(sm.joint_name, "-"))
            rows.append(row)

    print(render_table(headers=headers, rows=rows, aligns=aligns, group_seps=seps))
    summary_parts = [f"{k}: {ok}/{tot}" for k, (ok, tot) in per_ch_stat.items()]
    print("\n=== [3/3] 整机在线汇总 ===")
    print("  分通道统计: " + "  |  ".join(summary_parts))
    if online_total == total_count:
        print(f"  ✅ 整机全部在线：{online_total}/{total_count} 颗电机均正常应答（全程未使能，处于安全失能态）。")
    else:
        print(f"  ⚠️ 当前在线：{online_total}/{total_count}，离线/未应答 {len(offline_list)} 颗：")
        for item in offline_list:
            print(f"     - {item}")
    return online_total, total_count, offline_list


def _check_registers(
    controllers: dict[str, DMCanFDController],
    by_bus: dict[str, list[ScanMotor]],
) -> dict[str, str]:
    out: dict[str, str] = {}
    for bname, ctrl in controllers.items():
        for sm in by_bus[bname]:
            if sm.motor.rx_count == 0:
                out[sm.joint_name] = "-"
                continue
            mode = ctrl.read_motor_param(sm.motor, DM_variable.CTRL_MODE)
            pmax = ctrl.read_motor_param(sm.motor, DM_variable.PMAX)
            vmax = ctrl.read_motor_param(sm.motor, DM_variable.VMAX)
            tmax = ctrl.read_motor_param(sm.motor, DM_variable.TMAX)
            if pmax is None or vmax is None or tmax is None:
                out[sm.joint_name] = "读寄存器超时"
                continue
            ok = (
                abs(float(pmax) - sm.expected_pmax) < 0.05
                and abs(float(vmax) - sm.expected_vmax) < 0.2
                and abs(float(tmax) - sm.expected_tmax) < 0.2
            )
            mode_s = format_ctrl_mode(mode)
            if ok:
                out[sm.joint_name] = f"✅{mode_s}"
            else:
                out[sm.joint_name] = (
                    f"❌{float(pmax):.2f}/{float(vmax):.0f}/{float(tmax):.0f}"
                    f"(应{sm.expected_pmax:.2f}/{sm.expected_vmax:.0f}/{sm.expected_tmax:.0f})"
                )
    return out


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Pikachu V038 整机 20 颗达妙电机双适配器×4通道在线与失能检测（绝对不使能）"
    )
    p.add_argument(
        "--bus",
        choices=("all", "lower", "upper"),
        default="all",
        help="检测范围：all=整机20颗(默认), lower=双腿10颗, upper=双臂+头10颗",
    )
    p.add_argument(
        "--readonly",
        action="store_true",
        help="纯只读模式：仅发 0xCC 查询状态，不发送 0xFD 失能帧（默认会先发 0xFD 确保失能）",
    )
    p.add_argument(
        "--check-regs",
        action="store_true",
        help="额外读取每颗在线电机的 CTRL_MODE / PMAX / VMAX / TMAX 并核对是否符合 SSOT",
    )
    p.add_argument(
        "--watch",
        action="store_true",
        help="持续刷新打印（默认 2 Hz，可手掰任意关节核对接线和 ID，Ctrl+C 退出）",
    )
    p.add_argument("--rate", type=float, default=2.0, help="--watch 模式刷新频率 Hz (默认 2.0)")
    p.add_argument("--rounds", type=int, default=3, help="单次探测刷新轮数 (默认 3)")
    p.add_argument("--wait-ms", type=float, default=8.0, help="每轮等待回包毫秒数 (默认 8.0)")
    p.add_argument("--lower-sn", default="", help="临时覆盖 can_lower 序列号")
    p.add_argument("--upper-sn", default="", help="临时覆盖 can_upper 序列号")
    p.add_argument("--canfd", action="store_true", help="启用 CANFD 1M/5M (默认经典 CAN 1 Mbps)")
    p.add_argument("--no-term", action="store_true", help="关闭软件 120Ω 终端电阻")
    p.add_argument("--settle-ms", type=int, default=1200, help="切波特率重载等待 ms")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    topo, nom = _load_ssot()
    buses_cfg = topo["buses"]

    check_udev_and_devices(buses_cfg)

    by_bus = build_scan_motors(topo, nom, bus_filter=args.bus)
    controllers: dict[str, DMCanFDController] = {}
    bus_errors: dict[str, str] = {}
    unmatched_rx: dict[tuple[str, int, int], int] = {}

    print("\n=== [2/3] 打开总线并执行失能/在线探测（全程绝不使能电机） ===")
    sn_overrides = {"can_lower": args.lower_sn, "can_upper": args.upper_sn}
    for bname, smlist in by_bus.items():
        sn = sn_overrides[bname].strip() or str(buses_cfg[bname].get("serial", "")).strip()
        chs = sorted({sm.channel for sm in smlist})
        ch_str = ",".join(f"ch{c}" for c in chs)
        try:
            ctrl = _open_bus_controller(
                bname,
                buses_cfg[bname],
                smlist,
                serial_override=sn,
                canfd=args.canfd,
                no_term=args.no_term,
                settle_ms=args.settle_ms,
                unmatched_rx=unmatched_rx,
            )
            controllers[bname] = ctrl
            print(f"  ✅ {bname} (SN={sn}, {ch_str}, {len(smlist)} 颗电机) 打开成功")
        except Exception as exc:
            bus_errors[bname] = str(exc)
            print(f"  ❌ {bname} (SN={sn}, {ch_str}) 打开失败：{exc}")

    try:
        if not controllers:
            print("\n❌ 无可用总线适配器，退出。")
            return 2

        mode_str = "纯只读 (0xCC)" if args.readonly else "安全失能 (0xFD) + 状态查询 (0xCC)"
        print(f"  探测模式：{mode_str} | 轮数：{args.rounds}\n")
        _probe_once(
            controllers,
            by_bus,
            send_disable=not args.readonly,
            rounds=args.rounds,
            wait_ms=args.wait_ms,
        )

        reg_results = _check_registers(controllers, by_bus) if args.check_regs else None
        online, total, _ = _render_status_table(by_bus, bus_errors, reg_results=reg_results)
        if unmatched_rx:
            print("\n  💡 捕获到非预期通道/未登记 CAN_ID 回包（可能是通道插反或电机 MST_ID 未改）：")
            for (bshort, ch, cid), cnt in sorted(unmatched_rx.items()):
                print(f"     - {bshort}/ch{ch} 收到 CAN_ID=0x{cid:03X} ({cnt} 帧)")

        if args.watch:
            print("\n=== 进入手掰监控模式（全程无力矩失能，手掰关节即可核对角度变化，Ctrl+C 退出）===")
            period = 1.0 / max(args.rate, 0.5)
            t0 = time.monotonic()
            while True:
                t_loop = time.monotonic()
                _probe_once(controllers, by_bus, send_disable=False, rounds=1, wait_ms=args.wait_ms)
                print(f"\n[t = {time.monotonic() - t0:6.1f}s] 整机实时状态（无力矩）")
                _render_status_table(by_bus, bus_errors, reg_results=None)
                rem = period - (time.monotonic() - t_loop)
                if rem > 0:
                    time.sleep(rem)

        return 0 if (online == total and not bus_errors) else 1
    except KeyboardInterrupt:
        print("\n[INFO] 收到 Ctrl+C，退出在线检测。")
        return 0
    finally:
        for bname, ctrl in controllers.items():
            if not args.readonly:
                for sm in by_bus[bname]:
                    try:
                        ctrl.send_special(sm.motor, 0xFD, wait_s=0.0)
                    except Exception:
                        pass
            try:
                ctrl.close()
            except Exception:
                pass


if __name__ == "__main__":
    raise SystemExit(main())
