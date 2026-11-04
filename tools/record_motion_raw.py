"""被动运动记录器：保存全部串口字节，不发命令、不重置输入、不换算或过滤数据。"""
import argparse
import json
import signal
import struct
import time
from pathlib import Path

MAGIC = b"MR01"
MAX_PAYLOAD = 48

# Jetson系统Python 3.6没有*_ns接口。旧系统以秒计时再转成ns整数，
# 这只统一存储单位，不代表具有纳秒测量精度。
def host_time_ns():
    return time.time_ns() if hasattr(time, "time_ns") else int(time.time() * 1000000000)


def host_monotonic_ns():
    return time.monotonic_ns() if hasattr(time, "monotonic_ns") else int(time.monotonic() * 1000000000)



def crc16(data):
    value = 0xFFFF
    for byte in data:
        value ^= byte << 8
        for _ in range(8):
            value = ((value << 1) ^ (0x1021 if value & 0x8000 else 0)) & 0xFFFF
    return value


class RawParser:
    """只用于统计传输健康度；校验失败和非二进制内容仍完整保存在raw.bin。"""
    def __init__(self):
        self.pending = bytearray()
        self.bad_crc = 0

    def feed(self, data):
        self.pending.extend(data)
        records = []
        while True:
            start = self.pending.find(MAGIC)
            if start < 0:
                self.pending[:] = self.pending[-3:]
                break
            if start:
                del self.pending[:start]
            if len(self.pending) < 20:
                break
            length = self.pending[5]
            if length > MAX_PAYLOAD or self.pending[6:8] != b"\0\0":
                del self.pending[0]
                continue
            total = 22 + length
            if len(self.pending) < total:
                break
            packet = bytes(self.pending[:total])
            if crc16(packet[:-2]) != int.from_bytes(packet[-2:], "little"):
                self.bad_crc += 1
                del self.pending[0]
                continue
            sequence, mcu_ms, dropped = struct.unpack_from("<III", packet, 8)
            records.append(dict(kind=packet[4], sequence=sequence, mcu_ms=mcu_ms,
                                dropped=dropped, payload_hex=packet[20:-2].hex()))
            del self.pending[:total]
        return records


def open_passive(serial_module, port, baud):
    # 打开前撤销DTR/RTS，防止某些USB转串口板触发复位。绝不调用write或清输入。
    link = serial_module.Serial(port=None, baudrate=baud, timeout=0.1, exclusive=True)
    link.dtr = False
    link.rts = False
    link.port = port
    link.open()
    return link


def save_chunk(raw, index, data, connection):
    offset = raw.tell()
    raw.write(data)  # 必须先落盘，再进行可选的帧统计。
    index.write(json.dumps(dict(offset=offset, size=len(data), connection=connection,
                               host_monotonic_ns=host_monotonic_ns(),
                               host_unix_ns=host_time_ns())) + "\n")


def main():
    import serial
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0")
    ap.add_argument("--baud", type=int, default=1000000)
    ap.add_argument("--output", default="/home/rylantu/vision/motion_raw")
    args = ap.parse_args()
    folder = Path(args.output) / (time.strftime("%Y%m%d-%H%M%S") + f"-{host_time_ns() % 1000000000:09d}")
    folder.mkdir(parents=True, exist_ok=False)
    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    metadata = dict(format="MR01", baud=args.baud, port=args.port, read_only=True,
                    started_unix_ns=host_time_ns(),
                    note="MCU时间是接收/观察时间；主机时间是读取时间，均不是驱动器采样时间。")
    source_config = Path(__file__).with_name("motion_raw_source_config.h")
    if source_config.exists():
        (folder / "source_robot_config.h").write_bytes(source_config.read_bytes())
    (folder / "metadata.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf8")
    parser = RawParser()
    total = frames = connection = 0
    last_report = time.monotonic()
    with (folder / "raw.bin").open("wb", buffering=0) as raw, \
         (folder / "chunks.jsonl").open("w", encoding="utf8", buffering=1) as index, \
         (folder / "events.jsonl").open("w", encoding="utf8", buffering=1) as events:
        def event(kind, **values):
            row = dict(event=kind, host_unix_ns=host_time_ns(), **values)
            line = json.dumps(row, ensure_ascii=False)
            events.write(line + "\n")
            print(line, flush=True)

        event("START", directory=str(folder), **metadata)
        while running:
            link = None
            try:
                link = open_passive(serial, args.port, args.baud)
                connection += 1
                # 不跨断线拼接协议帧；原文件仍保留断线两侧所有字节及连接编号。
                parser = RawParser()
                event("READY", connection=connection)
                while running:
                    data = link.read(4096)
                    if data:
                        save_chunk(raw, index, data, connection)
                        total += len(data)
                        rows = parser.feed(data)
                        frames += len(rows)
                        for row in rows:
                            if row["kind"] == 8:
                                event("MCU_START", **row)
                            # 每个有效帧更新计数，重启后的零值也要覆盖旧值。
                            metadata["last_mcu_dropped"] = row["dropped"]
                    if time.monotonic() - last_report >= 10:
                        event("HEALTH", bytes=total, frames=frames, bad_crc=parser.bad_crc,
                              mcu_dropped=metadata.get("last_mcu_dropped", 0))
                        last_report = time.monotonic()
            except (serial.SerialException, OSError) as exc:
                event("LINK_ERROR", error=str(exc), connection=connection)
            finally:
                if link is not None:
                    link.close()
            if running:
                time.sleep(1)
        event("CLOSED", bytes=total, frames=frames)


if __name__ == "__main__":
    main()
