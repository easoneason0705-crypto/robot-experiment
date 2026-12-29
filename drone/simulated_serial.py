"""In-process serial transport for a motor-free arrive flight rehearsal."""

from struct import pack, unpack_from
from threading import Lock

import numpy as np

from sdk.ReadDataParser import Header_Fh0cBase


class SimulatedSerial:
    MOVE_DIRECTIONS = {
        1: (0, 1, 0), 2: (0, -1, 0),
        3: (-1, 0, 0), 4: (1, 0, 0),
        5: (0, 0, 1), 6: (0, 0, -1),
    }

    def __init__(self, position, *, movement_rotation=None):
        self.position = np.array(position, dtype=float)
        self.movement_rotation = np.eye(3) if movement_rotation is None else movement_rotation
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
                self.position += self.movement_rotation @ (0, 0, height)
                self.airborne = True
            elif opcode == 0x05 and self.airborne:
                direction, distance = unpack_from('<Bh', data, 6)
                vector = self.MOVE_DIRECTIONS.get(direction)
                if vector is not None:
                    self.position += (self.movement_rotation @ vector) * distance
            elif opcode == 0xFE:
                self.airborne = False
        return len(data)

    def read(self, size):
        with self._lock:
            # 4.2 V synthetic battery, XYZ signed centimetres, roll/pitch/yaw zero.
            position = tuple(round(value) for value in self.position)
            raw = Header_Fh0cBase + pack('<3BHB4B6h3bB', 0, 42, 0, 0, 0,
                                        0, 0, 0, 0, 0, 0, 0, *position,
                                        0, 0, 0, self.order_count)
        return raw + bytes([sum(raw) & 255])

    def close(self):
        pass
