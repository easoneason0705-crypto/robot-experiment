"""In-process serial transport for a motor-free arrive flight rehearsal."""

from struct import pack, unpack_from
from threading import Lock

from sdk.ReadDataParser import Header_Fh0cBase


class SimulatedSerial:
    def __init__(self, position):
        self.position = tuple(int(round(value)) for value in position)
        self.last_frame = None
        self.order_count = 0
        self.airborne = False
        self._lock = Lock()

    def write(self, data):
        with self._lock:
            if data == self.last_frame:
                return len(data)
            self.last_frame = data
            opcode, self.order_count = data[4:6]
            if opcode == 0x00:
                height, = unpack_from('<h', data, 6)
                x, y, z = self.position
                self.position = (x, y, z + height)
                self.airborne = True
            elif opcode == 0x09 and self.airborne:
                self.position = unpack_from('<hhh', data, 6)
            elif opcode == 0xFE:
                self.airborne = False
        return len(data)

    def read(self, size):
        with self._lock:
            # 4.2 V synthetic battery, XYZ signed centimetres, roll/pitch/yaw zero.
            raw = Header_Fh0cBase + pack('<3BHB4B6h3bB', 0, 42, 0, 0, 0,
                                        0, 0, 0, 0, 0, 0, 0, *self.position,
                                        0, 0, 0, self.order_count)
        return raw + bytes([sum(raw) & 255])

    def close(self):
        pass
