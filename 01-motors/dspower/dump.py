"""第四版协议第 9~12 页。逐项读，避免跨越未定义地址和只写的 0x3C。"""
from ds_bus import SERVOS, parser, run, status_text

from registers import FIELDS, decode


def dump(bus, ids):
    failed = False
    for sid in ids:
        print(f"ID {sid} 配置名 {SERVOS.get(sid, '未分配')}")
        count = 0
        for addr, size, name, unit in FIELDS:
            try:
                status, data = bus.query(sid, addr, size)
            except OSError as error:
                print(f"0x{addr:02X} {name} 读取失败 {error}")
                failed = True
                continue
            print(f"0x{addr:02X}  {data.hex(' ').upper():5}  {name}  "
                  f"{decode(addr, data, unit)}  状态 {status_text(status)}")
            count += 1
        print(f"读取成功 {count}/{len(FIELDS)}，跳过只写 0x3C")
    return int(failed)


if __name__ == "__main__":
    args = parser("读取全部可读字段").parse_args()
    raise SystemExit(run(args, lambda bus, opts: dump(bus, opts.ids)))
