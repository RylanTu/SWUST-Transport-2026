"""向独立主控标定固件发送显式命令；先停正式视觉并确认握手版本。X/Y表示PID第一、第二平移参数，不默认等同车身坐标轴。"""

import argparse
import time
import serial
from recognition import make_frame


def request(port, sequence, operation, value, timeout=30, on_command=None):
    if operation not in "QXYPROCSBFLDUTAEJKIHVfrNMZ" or abs(value) > 999:
        raise ValueError("Invalid command")
    prefix = f"{sequence:02d}"
    payload = f"{prefix}{operation}{value:+04d}"
    port.write(make_frame("G", payload))
    port.flush()
    buffer = bytearray()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        buffer.extend(port.read(64))
        while buffer:
            if buffer[0] != 255:
                command = buffer[0]
                del buffer[0]
                if on_command is not None and command in (
                    ord("7"),
                    ord("8"),
                    ord("9"),
                    ord("0"),
                ):
                    on_command(port, chr(command))
                continue
            if len(buffer) < 19:
                break
            frame = bytes(buffer[:19])
            checksum = 0
            for value_byte in frame[1:17]:
                checksum ^= value_byte
            if frame[18] != 254 or frame[17] != checksum:
                del buffer[0]
                continue
            del buffer[:19]
            if frame[1] != ord("G"):
                continue
            result = frame[2:17].split(b"\0", 1)[0].decode("ascii")
            if result.startswith(prefix):
                return result[2:]
    raise TimeoutError(
        "No matching acknowledgement; action completion is unknown. No automatic retry was sent."
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=list("QXYPROCSBFLDUTAIHV"))
    parser.add_argument("value", type=int, nargs="?", default=0)
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=9600)
    args = parser.parse_args()
    with serial.Serial(args.port, args.baud, timeout=0.1) as port:
        port.reset_input_buffer()
        status = request(port, 0, "Q", 0)
        if args.operation == "H" and status != "RAW GRAB V4":
            raise RuntimeError("PWM readback requires RAW GRAB V4 firmware")
        # V4保留V3全部动作和恢复指令；H为只读查询。
        if status == "RAW GRAB V4":
            status = "RAW GRAB V3"
        if status not in (
            "CAL READY",
            "CAL PUSH V2",
            "CAL PUSH V3",
            "CAL PUSH V4",
            "RAW GRAB V1",
            "RAW GRAB V2",
            "RAW GRAB V3",
        ):
            raise RuntimeError(
                "STM32 did not identify as calibration firmware: " + status
            )
        if args.operation in ("B", "F") and status not in (
            "CAL PUSH V2",
            "CAL PUSH V3",
            "CAL PUSH V4",
            "RAW GRAB V1",
            "RAW GRAB V2",
            "RAW GRAB V3",
        ):
            raise RuntimeError(
                "Push calibration requires the updated CAL PUSH V2 firmware"
            )
        if args.operation == "L" and status not in (
            "CAL PUSH V3",
            "CAL PUSH V4",
            "RAW GRAB V1",
            "RAW GRAB V2",
            "RAW GRAB V3",
        ):
            raise RuntimeError("Configurable push limits require CAL PUSH V3 firmware")
        if args.operation == "D" and status not in (
            "CAL PUSH V4",
            "RAW GRAB V1",
            "RAW GRAB V2",
            "RAW GRAB V3",
        ):
            raise RuntimeError("Independent lowering requires CAL PUSH V4 firmware")
        if args.operation in ("U", "T") and status not in (
            "RAW GRAB V1",
            "RAW GRAB V2",
            "RAW GRAB V3",
        ):
            raise RuntimeError("Fixed material-area debug firmware required")
        if args.operation in ("A", "I") and status != "RAW GRAB V3":
            raise RuntimeError("Alignment recovery requires RAW GRAB V3 firmware")
        print(request(port, 1, args.operation, args.value))


if __name__ == "__main__":
    main()
