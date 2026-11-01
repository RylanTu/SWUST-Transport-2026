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


def main():
    import serial

    p = argparse.ArgumentParser()
    p.add_argument("--port", default="/dev/ttyUSB0")
    p.add_argument("--output", default="flow-raw-records")
    a = p.parse_args()
    folder = Path(a.output) / datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    folder.mkdir(parents=True)
    (folder / "metadata.json").write_text(
        json.dumps(
            dict(
                port=a.port,
                baud=921600,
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
    last = None
    lost = 0
    count = 0
    report = time.monotonic()
    print("Recording to", folder, flush=True)
    with serial.Serial(a.port, 921600, timeout=0.1) as port, (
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
            ]
        )
        try:
            while True:
                chunk = port.read(8192)
                wire.write(chunk)
                buf.extend(chunk)
                for seq, ms, status, b in records(buf):
                    gap = 0 if last is None else (seq - last - 1) & 0xFFFFFFFF
                    if gap:
                        lost += gap
                        frame.clear()
                    last = seq
                    count += 1
                    stamp = int(time.monotonic() * 1000000000)
                    raw.write(bytes([b]))
                    bw.writerow([stamp, seq, ms, status, format(b, "02X"), lost])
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
                            ]
                        )
                        if ok and tail:
                            del frame[:14]
                        else:
                            del frame[0]
                if time.monotonic() - report >= 1:
                    for f in (wire, raw, bf, ff):
                        f.flush()
                    print("bytes=%d lost=%d" % (count, lost), flush=True)
                    report = time.monotonic()
        except KeyboardInterrupt:
            pass
    print("Saved", folder, flush=True)


if __name__ == "__main__":
    main()
