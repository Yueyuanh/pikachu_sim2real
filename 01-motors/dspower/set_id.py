import time

from ds_bus import packet, parser, run, servo_id, status_text


def verify(bus, sid):
    status, data = bus.query(sid, 0x05, 1)
    if status or data[0] != sid:
        raise OSError(f"ID {sid} 读回 {data[0]}，状态 {status_text(status)}")


def change(bus, args):
    verify(bus, args.old)
    try:
        bus.query(args.new)
    except TimeoutError:
        pass
    else:
        raise OSError(f"新 ID {args.new} 已被占用")
    print("即将单次写入，请勿拔线。若中断，请重新扫描。", flush=True)
    bus.send(packet(args.old, 3, 0x05, args.new))
    time.sleep(0.15)  # 等待保存，下一条请求前清除可能的写应答
    try:
        verify(bus, args.new)
        try:
            bus.query(args.old)
        except TimeoutError:
            print(f"已验证 ID {args.old} → {args.new}，旧 ID 无应答")
            return
        raise OSError("旧 ID 仍在线")
    except OSError as error:
        raise OSError(f"已发送写入，结果待确认，请重新扫描。{error}") from error


if __name__ == "__main__":
    p = parser("仅限总线上只接一颗舵机，默认离线预览", ids=False)
    p.add_argument("--old", type=servo_id, required=True)
    p.add_argument("--new", type=servo_id, required=True)
    p.add_argument("--apply", action="store_true", help="实际保存 ID")
    p.add_argument("--single-servo", action="store_true", help="确认仅连接一颗舵机")
    args = p.parse_args()
    if args.old == args.new:
        p.error("新旧 ID 相同")
    print(f"{args.port} {args.baud}  ID {args.old} → {args.new}  写帧",
          packet(args.old, 3, 0x05, args.new).hex(" ").upper())
    if args.apply:
        if not args.single_servo:
            p.error("请物理断开其余舵机后加 --single-servo")
        run(args, change)
    else:
        print("仅预览，未打开串口")
