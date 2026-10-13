"""STM32 fixed response frames and incremental ASCII command input."""

MSG_TASK = ord('Q')
MSG_POSITION = ord('P')
MSG_VERIFY = ord('V')
MSG_STATUS = ord('S')
MSG_ERROR = ord('E')


class VisionSerial:
    def __init__(self, serial_port):
        self.port = serial_port
        self.pending = ''

    def send(self, data, message_type=MSG_STATUS):
        payload = data.encode('ascii', errors='replace')[:15].ljust(15, b'\0')
        checksum = message_type
        for value in payload:
            checksum ^= value
        packet = bytes([255, message_type]) + payload + bytes([checksum, 254])
        self.port.write(packet)
        print('发送:', packet, flush=True)

    def receive(self):
        # Partial maintenance lines and adjacent one-byte commands are retained.
        if self.port.in_waiting:
            self.pending += self.port.read(self.port.in_waiting).decode('ascii', errors='ignore')
        self.pending = self.pending.lstrip('\r\n ')
        if self.pending.startswith(('~','&')):
            if '\n' not in self.pending:
                if len(self.pending) > 32:
                    self.pending = ''
                return None
            command, self.pending = self.pending.split('\n', 1)
            return command.strip()
        if not self.pending:
            return None
        if self.pending.startswith('e') and len(self.pending) < 3:
            return None
        length = 3 if self.pending.startswith('end') else 1
        command, self.pending = self.pending[:length], self.pending[length:]
        return command
