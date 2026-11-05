"""离线解析MR01原始CAN日志；不连接设备、不发送命令。
转速单位必须由--protocol显式指定；未知时同时提供两种解释。
CAN接收时间不是驱动器采样时间，整数RPM反馈不能替代CPOS停稳验收。
"""
import argparse
import binascii
import json
import struct
from pathlib import Path

LENGTHS = {0x1F: 6, 0x21: 14, 0x23: 6, 0x35: 5, 0x3A: 3, 0x37: 7, 0x24: 4}

def decode_frames(data, protocol="unknown"):
    rows, pending = [], {}
    offset = 0
    while offset + 22 <= len(data):
        if data[offset:offset+4] != b"MR01":
            offset += 1
            continue
        length = data[offset+5]
        end = offset + 22 + length
        if length > 48 or end > len(data):
            offset += 1
            continue
        if binascii.crc_hqx(data[offset:end-2], 65535) != int.from_bytes(data[end-2:end], "little"):
            offset += 1
            continue
        kind = data[offset+4]
        seq, ms, dropped = struct.unpack_from("<III", data, offset+8)
        payload = data[offset+20:end-2]
        offset = end
        if kind != 1 or len(payload) != 16:
            continue
        can_id = struct.unpack_from("<I", payload)[0]
        address, part = can_id >> 8, can_id & 255
        dlc = payload[6]
        # STM32库扩展帧IDE=4，数据帧RTR=0。
        if payload[4] != 4 or payload[5] != 0 or not 1 <= address <= 4 or not 1 <= dlc <= 8:
            continue
        frame = payload[8:8+dlc]
        command = frame[0]
        if command not in LENGTHS and command != 0x42:
            continue
        row = dict(received_ms=ms, sequence=seq, dropped=dropped, address=address,
                   command=hex(command), part=part, raw=frame.hex())
        rows.append(row)  # 始终保留原帧，包括不支持/拒绝及配置分片。
        if command == 0x42:
            continue  # X与Emm布局不同，未核实版本前不猜配置字段。
        key = address, command
        if part == 0:
            pending[key] = (ms, dropped, 1, bytearray(frame))
        else:
            old = pending.get(key)
            if not old or part != old[2] or (ms-old[0]) % 2**32 > 250 or dropped != old[1]:
                pending.pop(key, None)
                continue
            pending[key] = old[0], old[1], part+1, old[3]+frame[1:]
        buf = pending[key][3]
        if len(buf) != LENGTHS[command] or buf[-1] != 0x6B:
            continue
        pending.pop(key)
        body = buf[1:-1]
        row["complete"] = True
        if command == 0x35 and body[0] <= 1:
            value = int.from_bytes(body[1:], "big") * (-1 if body[0] else 1)
            row["speed_raw"] = value
            if protocol == "unknown":
                row.update(Emm_rpm_if_confirmed=value, X_rpm_if_confirmed=value/10)
            else:
                row["rpm"] = value if protocol == "emm" else value/10
        elif command == 0x21:
            row["pid_raw_u32"] = [int.from_bytes(body[i:i+4], "big") for i in (0,4,8)]
        elif command == 0x1F:
            row.update(firmware_raw=int.from_bytes(body[:2], "big"), hardware_raw=body[2:].hex())
        elif command in (0x23, 0x24, 0x3A):
            row["value_raw"] = int.from_bytes(body, "big")
        elif command == 0x37 and body[0] <= 1:
            row["position_error_raw"] = int.from_bytes(body[1:], "big") * (-1 if body[0] else 1)
    return rows

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raw", type=Path)
    parser.add_argument("--protocol", choices=("unknown", "emm", "x"), default="unknown")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    rows = decode_frames(args.raw.read_bytes(), args.protocol)
    args.output.write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding="utf8")
    print(f"Decoded {len(rows)} read-only CAN frames; complete={sum(r.get('complete',False) for r in rows)}")
