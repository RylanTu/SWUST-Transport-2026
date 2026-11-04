"""被动记录光流原始帧，不写串口、不向执行机构发送命令。"""

import argparse, csv, datetime, json, struct, time
from pathlib import Path


def records(buffer):
    while len(buffer) >= 13:
        if buffer[:2] != b"\xa5\x5a":
            del buffer[0]
            continue
        p = bytes(buffer[:13])
        checksum = 0
        for b in p[:12]:
            checksum ^= b
        if checksum != p[12]:
            del buffer[0]
            continue
        del buffer[:13]
        yield struct.unpack("<IIBB", p[2:12])


class StreamEpoch:
    """区别正常uint32回绕与重启/重复/乱序，绝不把序号倒退计成数十亿丢字节。

    协议没有启动ID；序号与时间同时退回启动区间只能标记为疑似重启。
    原始传输文件保留全部字节，CSV用epoch隔离，不能跨边界拼传感器帧。
    """
    def __init__(self):
        self.last = None
        self.epoch = 0
        self.lost = 0

    def observe(self, sequence, millis):
        event, gap, decode = 'data', 0, True
        if self.last is not None:
            old_sequence, old_ms = self.last
            ds = (sequence-old_sequence) & 0xffffffff
            dt = (millis-old_ms) & 0xffffffff
            if ds == 0 and dt == 0:
                event, decode = 'duplicate', False
            elif dt >= 0x80000000 and sequence <= 64 and millis <= 2000:
                self.epoch += 1
                event = 'restart_candidate'
            elif ds == 0 or ds >= 0x80000000 or dt >= 0x80000000:
                event, decode = 'out_of_order', False
            else:
                gap = ds-1
                self.lost += gap
                if gap:
                    event = 'gap'
        if decode:
            self.last = (sequence, millis)
        return event, gap, decode


def main():
    import serial

    p = argparse.ArgumentParser()
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--baud", type=int, default=1000000)
    p.add_argument("--output", default="flow-raw-records")
    a = p.parse_args()
    folder = Path(a.output) / datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    folder.mkdir(parents=True)
    (folder / "metadata.json").write_text(
        json.dumps(
            dict(
                port=a.port,
                baud=a.baud,
                timestamp="MCU ms wraps uint32; host monotonic ns",
                raw_units="integral /10000 rad; dt microseconds",
                height_mm=None,
                displacement_note="raw recording performs no height scaling",
            ),
            indent=2,
        )
    )
    buf = bytearray()
    frame = bytearray()
    epochs = StreamEpoch()
    count = 0
    report = time.monotonic()
    print("Recording to", folder, flush=True)
    # 打开前禁用握手线，独占串口，避免与视觉/旧采集同时读取或触发复位。
    port = serial.Serial(port=None, baudrate=a.baud, timeout=0.1, exclusive=True)
    port.dtr = False
    port.rts = False
    port.port = a.port
    port.open()
    with port, (
        folder / "transport.bin"
    ).open("wb") as wire, (folder / "sensor.bin").open("wb") as raw, (
        folder / "bytes.csv"
    ).open(
        "w", newline=""
    ) as bf, (
        folder / "frames.csv"
    ).open(
        "w", newline=""
    ) as ff:
        bw = csv.writer(bf)
        fw = csv.writer(ff)
        bw.writerow(
            [
                "host_monotonic_ns",
                "sequence",
                "mcu_ms",
                "uart_status",
                "byte_hex",
                "lost_bytes_total",
                "epoch",
                "event",
            ]
        )
        fw.writerow(
            [
                "host_monotonic_ns",
                "last_sequence",
                "mcu_ms",
                "raw_hex",
                "xor_ok",
                "tail_ok",
                "raw_x",
                "raw_y",
                "dt_us",
                "reserved",
                "quality",
                "version",
                "epoch",
            ]
        )
        try:
            while True:
                chunk = port.read(8192)
                wire.write(chunk)
                buf.extend(chunk)
                for seq, ms, status, b in records(buf):
                    event, gap, decode = epochs.observe(seq, ms)
                    if gap or event == 'restart_candidate':
                        frame.clear()
                    count += 1
                    stamp = int(time.monotonic() * 1000000000)
                    raw.write(bytes([b]))
                    bw.writerow([stamp, seq, ms, status, format(b, "02X"), epochs.lost,
                                 epochs.epoch, event])
                    if not decode:
                        continue
                    frame.append(b)
                    while len(frame) >= 14:
                        if frame[:2] != b"\xfe\x0a":
                            del frame[0]
                            continue
                        q = bytes(frame[:14])
                        crc = 0
                        for v in q[2:12]:
                            crc ^= v
                        x, y, dt, res = struct.unpack("<hhHH", q[2:10])
                        ok = crc == q[12]
                        tail = q[13] == 0x55
                        fw.writerow(
                            [
                                stamp,
                                seq,
                                ms,
                                q.hex(),
                                int(ok),
                                int(tail),
                                x,
                                y,
                                dt,
                                res,
                                q[10],
                                q[11],
                                epochs.epoch,
                            ]
                        )
                        if ok and tail:
                            del frame[:14]
                        else:
                            del frame[0]
                if time.monotonic() - report >= 1:
                    for f in (wire, raw, bf, ff):
                        f.flush()
                    print("bytes=%d lost=%d epoch=%d" % (count, epochs.lost, epochs.epoch), flush=True)
                    report = time.monotonic()
        except KeyboardInterrupt:
            pass
    print("Saved", folder, flush=True)


if __name__ == "__main__":
    main()
