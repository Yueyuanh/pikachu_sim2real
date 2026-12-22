"""循环只读，按轮次打印关键数据。"""
import time

from ds_bus import parser, run, status_text
from dump import FIELDS, decode


def watch(bus, args):
    failed = False
    start = time.monotonic()
    for i in range(args.count):
        for sid in args.ids:
            values = []
            status = 0
            for addr, size, name, unit in FIELDS:
                if addr not in (0x28, 0x2A, 0x2E, 0x38, 0x3A, 0x3E, 0x3F):
                    continue
                try:
                    flags, data = bus.query(sid, addr, size)
                except OSError as error:
                    values.append(f"{name}读取失败 {error}")
                    failed = True
                    break
                status |= flags
                values.append(f"{name}={decode(addr, data, unit)}")
            else:
                values.append(f"状态={status_text(status)}")
            print(f"{time.monotonic() - start:.3f}s ID {sid}", *values, flush=True)
        if i + 1 < args.count:
            time.sleep(args.interval)
    return int(failed)


if __name__ == "__main__":
    p = parser("只读监测，Ctrl+C 停止")
    p.add_argument("--count", type=int, default=10)
    p.add_argument("--interval", type=float, default=0.5, help="轮间等待秒数")
    args = p.parse_args()
    if args.count < 1 or not 0 <= args.interval <= 3600:
        p.error("轮数至少 1，等待时间 0~3600 秒")
    raise SystemExit(run(args, watch))
