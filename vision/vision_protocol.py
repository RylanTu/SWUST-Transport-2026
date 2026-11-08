"""主控固定帧回复与逐字节ASCII命令解析。"""

MSG_TASK = ord("Q")
MSG_POSITION = ord("P")
MSG_VERIFY = ord("V")
MSG_STATUS = ord("S")
MSG_ERROR = ord("E")


class VisionSerial:
    def __init__(self, serial_port):
        self.port = serial_port
        self.pending = ""
        self.discard_line = False

    def send(self, data, message_type=MSG_STATUS):
        payload = data.encode("ascii", errors="replace")[:15].ljust(15, b"\0")
        checksum = message_type
        for value in payload:
            checksum ^= value
        packet = bytes([255, message_type]) + payload + bytes([checksum, 254])
        self.port.write(packet)
        print("发送:", packet, flush=True)

    def receive(self):
        # 保留未收完整的维护行及相邻单字节命令。
        if self.port.in_waiting:
            self.pending += self.port.read(self.port.in_waiting).decode(
                "ascii", errors="ignore"
            )
        # 超长残行必须丢弃到换行，不能把后半段当作单字节运动/识别指令。
        if self.discard_line:
            if "\n" not in self.pending:
                self.pending = ""
                return None
            _, self.pending = self.pending.split("\n", 1)
            self.discard_line = False
        self.pending = self.pending.lstrip("\r\n ")
        if self.pending.startswith(("~", "&", "#")):
            if "\n" not in self.pending:
                if len(self.pending) > 4096:
                    self.pending = ""
                    self.discard_line = True
                return None
            command, self.pending = self.pending.split("\n", 1)
            if command.startswith("#D,"):
                # 连续遥测只处理最新完整帧，慢一次检测不能积压出一串过期动作。
                # 不跨结束报文或其他命令合并，保留会话边界顺序。
                session = command.split(",", 2)[1]
                while self.pending.startswith("#D," + session + ",") and "\n" in self.pending:
                    command, self.pending = self.pending.split("\n", 1)
            return command.strip()
        if not self.pending:
            return None
        if self.pending.startswith("e") and len(self.pending) < 3:
            return None
        length = 3 if self.pending.startswith("end") else 1
        command, self.pending = self.pending[:length], self.pending[length:]
        return command
