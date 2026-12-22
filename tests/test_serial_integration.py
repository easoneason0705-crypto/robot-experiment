"""No hardware: real SDK threads/parser, with only serial transport replaced."""
import importlib
import struct
import sys
import time
import unittest
from queue import Queue
from types import SimpleNamespace
from unittest.mock import patch, MagicMock

from sdk.CommandConstructor import CommandConstructor
from sdk.SerialThread import SerialThread
from drone.controller import SerialDroneController


def frame(order_id, opcode, payload=b''):
    order = (bytes((0, opcode, order_id)) + payload).ljust(13, b'\0')
    raw = b'\xbb\x1d\xf3' + order + order + b'\x64\x00'
    return raw + bytes((sum(raw) & 255,))


class FakeSerial:
    def __init__(self, *args, **kwargs):
        self.written = []
        self.closed = False

    def write(self, data):
        self.written.append(bytes(data))
        return len(data)

    def read(self, size):
        return b''

    def close(self):
        self.closed = True


class SerialTests(unittest.TestCase):
    def test_full_frames_and_optional_queue(self):
        for constructor in (lambda q: CommandConstructor(q), lambda q: self.assigned_queue(q)):
            q = Queue()
            c = constructor(q)
            commands = [
                ('vision_mode', (3,), 14, b'\x03'),
                ('speed', (30,), 2, struct.pack('<h', 30)),
                ('takeoff', (80,), 0, struct.pack('<hBB', 80, 50, 0)),
                ('forward', (50,), 5, struct.pack('<Bh', 1, 50)),
                ('back', (50,), 5, struct.pack('<Bh', 2, 50)),
                ('left', (50,), 5, struct.pack('<Bh', 3, 50)),
                ('right', (50,), 5, struct.pack('<Bh', 4, 50)),
                ('land', (), 254, b'\0'),
            ]
            for i, (name, args, opcode, payload) in enumerate(commands):
                getattr(c, name)(*args)
                self.assertEqual(bytes(q.get_nowait()[1]), frame(i, opcode, payload))
            with self.assertRaises(ValueError):
                c.vision_mode(4)

    @staticmethod
    def assigned_queue(q):
        c = CommandConstructor()
        c.q_write = q
        return c

    def test_real_initialization_motion_and_vision(self):
        fake = FakeSerial()
        pause = SimpleNamespace(sleep=lambda _: time.sleep(.22))
        with patch('sdk.SerialThread.serial.Serial', return_value=fake), patch('drone.controller.time', pause):
            c = SerialDroneController(tag_map={7: 10})
            try:
                c.connect()
                self.assertIsInstance(c.st, SerialThread)
                self.assertIs(c.st.send().q_write, c.st.q_write)
                c.takeoff()
                c.move_grid(1)
                self.assertEqual(c.get_position(), (4, 'Trajectory'))
                # Real parser accepts a complete valid vision uplink.
                raw = b'\xaa\x0e\x0e' + struct.pack('<2BHBL2H', 0, 16, 7, 0, 0, 0, 0)
                c.st.thead_local_read.rdp.push(raw + bytes((sum(raw) & 255,)))
                self.assertEqual(c.get_position(), (10, 'AprilTag'))
                self.assertEqual(c.get_position(), (10, 'Trajectory'))
            finally:
                try:
                    c.land()
                finally:
                    st = c.st
                    c.shutdown()
            self.assertTrue(fake.closed)
            self.assertFalse(st.thead_local_write.t.is_alive())
            self.assertFalse(st.thead_local_read.t.is_alive())
            for expected in (
                frame(0, 14, b'\3'), frame(1, 2, struct.pack('<h', 30)),
                frame(2, 0, struct.pack('<hBB', 80, 50, 0)),
                frame(3, 5, struct.pack('<Bh', 1, 50)), frame(4, 254, b'\0'),
            ):
                self.assertIn(expected, fake.written)

    def test_cli_cleanup_on_exception_and_interrupt(self):
        from scripts.run_flight import main
        for error in (RuntimeError('test movement failure'), KeyboardInterrupt()):
            fake = FakeSerial()
            c = SerialDroneController()
            c.move_grid = MagicMock(side_effect=error)
            pause = SimpleNamespace(sleep=lambda _: time.sleep(.22))
            with patch('sdk.SerialThread.serial.Serial', return_value=fake), patch('drone.controller.time', pause), patch('drone.controller.SerialDroneController', return_value=c), patch('viz.realtime_viz.RealtimeViz'), patch.object(sys, 'argv', ['run_flight.py', '--backend', 'real', '--headless']):
                if isinstance(error, RuntimeError):
                    with self.assertRaises(RuntimeError):
                        main()
                else:
                    main()
            self.assertTrue(fake.closed)
            self.assertIn(frame(3, 254, b'\0'), fake.written)
            self.assertFalse(c.airborne)


if __name__ == '__main__':
    unittest.main()
