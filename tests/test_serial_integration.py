"""No hardware: real SDK threads/parser, with only serial transport replaced."""
import importlib
import struct
import sys
import time
import unittest
from queue import Queue
from types import SimpleNamespace
from unittest.mock import patch, MagicMock, call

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
                ('rotate', (-6,), 10, struct.pack('<h', -6)),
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

    @patch('drone.controller.time.sleep')
    def test_yaw_wraparound_direction_and_clamp(self, sleep):
        cases = ((358, 4, 1, -6), (4, 358, 1, 6), (358, 4, -1, 6),
                 (0, 90, 1, -25), (90, 0, 1, 25), (0, 5, 1, -5))
        for initial, current, sign, expected in cases:
            with self.subTest(initial=initial, current=current, sign=sign):
                sleep.reset_mock()
                c = SerialDroneController(yaw_correct=True, yaw_sign=sign)
                c.st = MagicMock()
                read_base = c.st.thead_local_read.rdp.get_fh0c_base
                read_base.side_effect = [
                    SimpleNamespace(imu=(0, 0, yaw)) for yaw in (initial, current, initial)
                ]
                order = MagicMock()
                order.attach_mock(sleep, 'sleep')
                order.attach_mock(read_base, 'read_base')
                order.attach_mock(c.st.send.return_value, 'command')
                with patch('builtins.print') as log:
                    c.takeoff()
                    self.assertEqual(c.initial_yaw, initial)
                    self.assertEqual(order.mock_calls, [
                        call.command.vision_mode(3), call.sleep(.5),
                        call.command.speed(30), call.sleep(.5), call.read_base(),
                        call.command.takeoff(80), call.sleep(5), call.read_base(),
                        call.command.rotate(expected), call.sleep(.8),
                    ])
                    order.reset_mock()
                    c.move_grid(1)
                self.assertEqual(order.mock_calls, [
                    call.command.forward(50), call.sleep(3), call.read_base(),
                ])
                self.assertIn(f'rotate({expected:+d}°)', log.call_args.args[0])

    @patch('drone.controller.time.sleep')
    def test_yaw_skips_disabled_missing_and_small_error(self, sleep):
        cases = ((False, 0, 90, 90), (True, None, None, 90), (True, 0, None, None),
                 (True, 0, float('nan'), float('nan')), (True, 0, 4.9, 4.9))
        for enabled, ground, hover, current in cases:
            with self.subTest(enabled=enabled, ground=ground, hover=hover, current=current):
                sleep.reset_mock()
                c = SerialDroneController(yaw_correct=enabled)
                c.st = MagicMock()
                c.st.thead_local_read.rdp.get_fh0c_base.side_effect = [
                    None if yaw is None else SimpleNamespace(imu=(0, 0, yaw))
                    for yaw in (ground, hover, current)
                ]
                c.takeoff()
                c.move_grid(1)
                c.st.send.return_value.rotate.assert_not_called()
                self.assertEqual(sleep.call_args_list[-1], call(3))

    @patch('drone.controller.time.sleep')
    def test_yaw_falls_back_to_hover_when_ground_yaw_is_unavailable(self, _sleep):
        for ground in (None, SimpleNamespace(imu=(0, 0, float('nan')))):
            with self.subTest(ground=ground):
                c = SerialDroneController(yaw_correct=True)
                c.st = MagicMock()
                hover = SimpleNamespace(imu=(0, 0, 24))
                c.st.thead_local_read.rdp.get_fh0c_base.side_effect = [ground, hover, hover]

                c.takeoff()

                self.assertEqual(c.initial_yaw, 24)
                c.st.send.return_value.rotate.assert_not_called()

    @patch('drone.controller.time.sleep')
    def test_per_axis_distances_and_partial_fallback(self, sleep):
        for step_x, step_y, expected_x, expected_y in ((42, 57, 42, 57), (42, None, 42, 51)):
            with self.subTest(step_x=step_x, step_y=step_y):
                c = SerialDroneController(step_cm=51, step_x_cm=step_x, step_y_cm=step_y)
                c.st = MagicMock()
                c.state = 5
                for action in (0, 1, 2, 3):
                    c.move_grid(action)
                self.assertEqual(c.st.send.return_value.mock_calls, [
                    call.left(expected_x), call.forward(expected_y), call.right(expected_x), call.back(expected_y),
                ])
                self.assertEqual(c.state, 5)

    def test_cli_passes_yaw_and_per_axis_options(self):
        from scripts.run_flight import main
        args = ['run_flight.py', '--backend', 'real', '--headless', '--step-x-cm', '42',
                '--step-y-cm', '57', '--yaw-correct', '--yaw-threshold', '6.5', '--yaw-sign', '-1']
        with patch('drone.controller.SerialDroneController') as controller, \
                patch('viz.realtime_viz.RealtimeViz'), patch.object(sys, 'argv', args):
            controller.return_value.get_position.return_value = (15, 'Trajectory')
            main()
        options = controller.call_args.kwargs
        self.assertEqual((options['step_x_cm'], options['step_y_cm']), (42, 57))
        self.assertEqual((options['yaw_correct'], options['yaw_threshold_deg'], options['yaw_sign']), (True, 6.5, -1))

    def test_real_initialization_motion_and_vision(self):
        fake = FakeSerial()
        pause = SimpleNamespace(sleep=lambda seconds: time.sleep(.22) if seconds > .08 else None)
        with patch('sdk.SerialThread.serial.Serial', return_value=fake), patch('drone.controller.time', pause):
            c = SerialDroneController(tag_map={7: 8})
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
                self.assertEqual(c.get_position(), (8, 'AprilTag'))
                self.assertEqual(c.get_position(), (8, 'Trajectory'))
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
