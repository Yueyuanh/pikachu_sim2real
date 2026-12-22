from pathlib import Path

from ds_bus import SERVOS, parser, run, status_text
from dump import dump


def scan(bus, args):
    print(f"串口 {args.port} → {Path(args.port).resolve()}，{args.baud} 8N1", flush=True)
    found = []
    errors = 0
    for sid in range(1, 251) if args.all else args.ids:
        try:
            status, _ = bus.query(sid)
        except TimeoutError:
            if not args.all:
                print(f"ID {sid} 无应答")
            continue
        except OSError as error:
            print(f"ID {sid} {error}")
            errors += 1
            continue
        found.append(sid)
        print(f"ID {sid} 配置名 {SERVOS.get(sid, '未分配')} 状态 {status_text(status)}", flush=True)
    print(f"在线 ID {found}，异常帧 {errors}")
    if not found:
        print("请先检查原装板开关是否在 TTL 档（485 档无法与此 TTL 舵机通信），再查供电、共地和信号线。")
        return 1
    read_failed = args.dump and dump(bus, found)
    missing = not args.all and len(found) != len(args.ids)
    return int(bool(errors or missing or read_failed))


if __name__ == "__main__":
    p = parser("只读 PING，默认查询拓扑中的 ID")
    p.add_argument("--dump", action="store_true", help="扫描后读取在线 ID 的全部可读字段")
    p.add_argument("--all", action="store_true", help="逐个查询 1~250，约 13 秒")
    raise SystemExit(run(p.parse_args(), scan))
