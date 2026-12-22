"""仅供单颗、脱离机构的台架舵机测试。每次只发一条绝对位置指令。"""
from ds_bus import BUS, SERVOS, packet, parser, run


def main():
    p = parser(__doc__, ids=False)
    p.add_argument("--id", type=int, required=True, choices=sorted(SERVOS))
    p.add_argument("--target", type=int, required=True, choices=(2000, 2048),
                   help="绝对位置计数，两个值均在协议量程中部附近")
    p.add_argument("--send", action="store_true", help="现场确认后实际发送")
    p.add_argument("--unloaded", action="store_true", help="确认仅接单颗，已脱离机构，全行程无干涉")
    args = p.parse_args()
    if args.baud != BUS["baudrate"]:
        p.error("运动测试仅使用拓扑配置的波特率")
    runtime_ms = 3000
    frame = packet(args.id, 0x03, 0x2A, *args.target.to_bytes(2, "big"),
                   *runtime_ms.to_bytes(2, "big"))
    print(f"{args.port} ID {args.id} 绝对目标 {args.target} 请求时长 {runtime_ms} ms")
    print("待发帧", frame.hex(" ").upper(), flush=True)
    if not args.send:
        print("仅预览，未打开串口")
        return
    if not args.unloaded:
        p.error("仅限单颗空载、脱离机构、全行程无干涉，确认后加 --unloaded")
    run(args, lambda bus, _: bus.send(frame))
    print("串口已发送一帧，未读取反馈。请现场观察，舵机可能持续保持位置。")


if __name__ == "__main__":
    main()
