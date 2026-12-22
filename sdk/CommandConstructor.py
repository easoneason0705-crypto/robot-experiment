"""构造实验 3-4 的单机下行命令帧。"""

from enum import Enum
from queue import Queue
from struct import pack
from threading import Lock

try:
    from .QueueSignal import QueueSignal
except ImportError:
    from QueueSignal import QueueSignal


class CmdType(Enum):
    MULTI_SETTINGS = 1
    SINGLE_SETTINGS = 2
    SINGLE_CONTROL = 3
    READ_SETTINGS = 4


class CommandConstructorCore:
    def __init__(self, q_write: Queue | None = None):
        self.q_write = q_write
        self.order_last = -1
        self._command_lock = Lock()

    def _order_count(self) -> int:
        self.order_last = (self.order_last + 1) % 127
        return self.order_last

    def _check_sum(self, header: bytearray, params: bytearray) -> bytearray:
        return bytearray([sum(header + params) & 0xFF])

    def sendCommand(self, data: bytearray) -> None:
        self.q_write.put((QueueSignal.CMD, bytearray(data)))

    def join_cmd(self, type: CmdType, params: bytes) -> bytearray:
        if type is not CmdType.SINGLE_CONTROL:
            raise NotImplementedError("实验手册只定义了单机控制的下行帧格式")
        if len(params) > 13:
            raise ValueError("单份命令最多 13 字节")

        header = bytearray(b"\xBB\x1D")
        order = params.ljust(13, b"\x00")
        data = bytearray(b"\xF3" + order + order + b"\x64\x00")
        return header + data + self._check_sum(header, data)

    def _send_control(self, cmd: int, params: bytes) -> None:
        with self._command_lock:
            order = pack("<BBB", 0, cmd, self._order_count()) + params
            self.sendCommand(self.join_cmd(CmdType.SINGLE_CONTROL, order))


class CommandConstructor(CommandConstructorCore):
    def led(self, mode: int, r: int, g: int, b: int) -> None:
        if not 0 <= mode <= 2:
            raise ValueError("灯光模式应为 0、1 或 2")
        self._send_control(0x0D, pack("<BBBB", mode, r, g, b))

    def takeoff(self, high: int) -> None:
        self._send_control(0x00, pack("<hBB", high, 50, 0))

    def land(self) -> None:
        self._send_control(0xFE, pack("<B", 0))

    def move(self, direction: int, distance: int) -> None:
        if not 1 <= direction <= 10:
            raise ValueError("移动方向应为 1–10")
        self._send_control(0x05, pack("<Bh", direction, distance))

    def up(self, distance: int) -> None:
        self.move(5, distance)

    def down(self, distance: int) -> None:
        self.move(6, distance)

    def forward(self, distance: int) -> None:
        self.move(1, distance)

    def back(self, distance: int) -> None:
        self.move(2, distance)

    def left(self, distance: int) -> None:
        self.move(3, distance)

    def right(self, distance: int) -> None:
        self.move(4, distance)

    def flip(self, direction: int, circle: int) -> None:
        if not 1 <= direction <= 4:
            raise ValueError("翻滚方向应为 1–4")
        if circle not in (1, 2):
            raise ValueError("翻滚圈数应为 1 或 2")
        self._send_control(0x0C, pack("<BB", direction, circle))

    def flip_forward(self, circle: int) -> None:
        self.flip(1, circle)

    def flip_back(self, circle: int) -> None:
        self.flip(2, circle)

    def flip_left(self, circle: int) -> None:
        self.flip(3, circle)

    def flip_right(self, circle: int) -> None:
        self.flip(4, circle)

    def arrive(self, x: int, y: int, z: int) -> None:
        self._send_control(0x09, pack("<hhh", x, y, z))

    def rotate(self, degree: int) -> None:
        self._send_control(0x0A, pack("<h", degree))

    def speed(self, speed: int) -> None:
        if not 0 <= speed <= 200:
            raise ValueError("飞行速度应为 0–200 cm/s")
        self._send_control(0x02, pack("<h", speed))

    def high(self, high: int) -> None:
        self._send_control(0x0B, pack("<h", high))

    def airplane_mode(self, mode: int) -> None:
        if not 1 <= mode <= 4:
            raise ValueError("飞行模式应为 1–4")
        self._send_control(0x01, pack("<B", mode))

    def hovering(self) -> None:
        self._send_control(0xFE, pack("<B", 4))

    def read_multi_setting(self) -> None:
        self.read_setting(0x02)

    def read_single_setting(self) -> None:
        self.read_setting(0x04)

    def read_hardware_setting(self) -> None:
        self.read_setting(0xA0)

    def read_setting(self, mode: int) -> None:
        self.join_cmd(CmdType.READ_SETTINGS, pack("<B", mode))

    def vision_mode(self, mode: int) -> None:
        if mode not in (2, 3):
            raise ValueError("mode illegal", mode)
        self._send_control(0x0E, pack("<B", mode))
