"""解析 Week10 使用的两种已验证 V6 上行报文。"""

from queue import Queue
from struct import Struct
from typing import Optional, Tuple
from dataclasses import dataclass, field
from threading import Lock
from time import monotonic

Header_Fh0cBase = b"\xAA\x1B\x01"
Header_Fh0cVision = b"\xAA\x0E\x0E"
_BASE = Struct("<3BHB4B6h3bB")
_VISION = Struct("<2BHBL2H")


@dataclass
class Fh0cBase:
    id: int
    vol: float  # V
    ssi: int
    state: int
    sys_flag: int
    obs_dist: Tuple[int, ...]  # 选配，不解释无效值
    imu: Tuple[float, ...]  # 横滚、俯仰、航向，度
    loc: Tuple[int, ...]  # X、Y、Z，cm
    loc_err: Tuple[int, ...]  # 原始值
    order_count: int
    received_at: float = field(default_factory=monotonic, compare=False, repr=False)


@dataclass
class Fh0cVision:
    id: int
    flag: int
    tag_id: int
    blob_count: int
    blob_area: int
    blob_width: int
    blob_height: int


class ReadDataParser:
    def __init__(self, q_read: Queue):
        self.q = q_read
        self.read_buffer = bytearray()
        self.m_fh0c_base: Optional[Fh0cBase] = None
        self.m_fh0c_vision: Optional[Fh0cVision] = None
        self.m_info_lock = Lock()

    def push(self, data: bytes):
        self.read_buffer.extend(data)
        self.try_parse()

    def try_parse(self):
        buffer = self.read_buffer
        while len(buffer) >= 2:
            if buffer[0] != 0xAA or not 1 <= buffer[1] <= 29:
                del buffer[0]
                continue
            size = buffer[1] + 3
            if len(buffer) < size:
                return
            frame = bytes(buffer[:size])
            if (sum(frame[:-1]) & 0xFF) != frame[-1]:
                del buffer[0]
                continue
            del buffer[:size]
            if frame[:3] == Header_Fh0cBase:
                self.fh0c_base(frame)
            elif frame[:3] == Header_Fh0cVision:
                self.fh0c_vision(frame)

    def fh0c_base(self, data: bytes):
        values = _BASE.unpack(data[3:-1])
        info = Fh0cBase(
            id=values[0],
            vol=values[1] / 10,
            ssi=values[2],
            state=values[3],
            sys_flag=values[4],
            obs_dist=values[5:9],
            imu=tuple(value / 10 for value in values[9:12]),
            loc=values[12:15],
            loc_err=values[15:18],
            order_count=values[18],
        )
        with self.m_info_lock:
            self.m_fh0c_base = info

    def fh0c_vision(self, data: bytes):
        info = Fh0cVision(*_VISION.unpack(data[3:-1]))
        with self.m_info_lock:
            self.m_fh0c_vision = info

    def get_fh0c_base(self) -> Optional[Fh0cBase]:
        with self.m_info_lock:
            return self.m_fh0c_base

    def get_vision(self) -> Optional[Fh0cVision]:
        with self.m_info_lock:
            return self.m_fh0c_vision
