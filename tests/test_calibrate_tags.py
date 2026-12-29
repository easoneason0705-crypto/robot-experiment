import json
import tempfile
import unittest
from io import StringIO
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import call, patch

from drone.controller import SerialDroneController
from scripts import calibrate_tags


def frame(tag, flag=0x10):
    return SimpleNamespace(tag_id=tag, flag=flag)


def samples(tag):
    return [None, frame(tag), frame(tag), frame(tag)]


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.output = Path(folder.name) / 'tags.json'
        self.serial = self.enterContext(patch.object(calibrate_tags, 'SerialThread'))
        self.st = self.serial.return_value
        self.read = self.st.thead_local_read.rdp.get_vision
        self.sleep = self.enterContext(patch.object(calibrate_tags.time, 'sleep'))
        self.stdout = self.enterContext(patch('sys.stdout', new_callable=StringIO))

    def run_cli(self, answers, *args):
        with patch('builtins.input', side_effect=answers):
            calibrate_tags.main(['--output', str(self.output), *args])
        self.serial.assert_called_once_with('COM7')
        commands = [event for event in self.st.mock_calls
                    if event[0] != 'thead_local_read.rdp.get_vision']
        self.assertEqual(commands, [call.send(), call.send().vision_mode(3), call.shutdown()])

    def test_complete_map_loads_in_flight_controller(self):
        ids = [0] + list(range(110, 125))
        self.read.side_effect = [item for tag in ids for item in samples(tag)]
        self.run_cli([''] * 16)
        mapping = json.loads(self.output.read_text())
        self.assertEqual(mapping, {str(tag): state for state, tag in enumerate(ids)})
        controller = SerialDroneController(tag_map=mapping)
        controller.st = self.st
        route = [row * 4 + col for row in range(4)
                 for col in (range(4) if row % 2 == 0 else reversed(range(4)))]
        self.read.side_effect = [frame(ids[state]) for state in route]
        for state in route:
            self.assertEqual(controller.get_position(), (state, 'AprilTag'))

    def test_eight_by_eight_default_output(self):
        from contextlib import chdir
        self.read.side_effect = samples(99)
        with chdir(self.output.parent), patch('builtins.input', side_effect=['s'] * 63 + ['']):
            calibrate_tags.main(['--map-size', '8'])
            self.assertEqual(json.loads(Path('tags_8x8.json').read_text()), {'99': 63})
        self.assertFalse(self.output.exists())
        self.assertIn('state=63  r=7  c=7  角色=G', self.stdout.getvalue())
        self.st.shutdown.assert_called_once()

    def test_duplicate_retry_and_skip(self):
        self.read.side_effect = samples(42) + samples(42) + samples(7)
        self.run_cli(['', '', ''] + ['s'] * 14)
        self.assertIn('已绑定 state=0', self.stdout.getvalue())
        self.assertEqual(json.loads(self.output.read_text()), {'42': 0, '7': 1})

    def test_cached_invalid_and_changed_ids_do_not_count(self):
        cached = frame(1)
        self.read.side_effect = [cached] * 4 + [frame(1), frame(1), frame(1, 0),
                                                frame(1), frame(2), frame(2), frame(2)]
        self.assertEqual(calibrate_tags.stable_tag(self.st.thead_local_read.rdp), 2)
        self.assertEqual(self.read.call_count, 11)

    def test_timeout_then_quit_preserves_file(self):
        self.output.write_text('{}')
        self.read.return_value = frame(4)
        with patch.object(calibrate_tags.time, 'monotonic', side_effect=[0, 1, 2, 3, 4, 5]):
            self.run_cli(['', 'q'])
        self.assertIn('5 秒', self.stdout.getvalue())
        self.assertEqual(self.output.read_text(), '{}')

    def test_watch_interrupt_closes_port(self):
        self.read.side_effect = [None, frame(8, 0), frame(9, 0x11)]
        self.sleep.side_effect = [None, None, KeyboardInterrupt()]
        self.run_cli([], '--mode', 'watch')
        self.assertEqual(self.sleep.call_args_list, [call(1)] * 3)
        for text in ('vision=None', 'False tag_id=8', 'True tag_id=9'):
            self.assertIn(text, self.stdout.getvalue())
        self.assertFalse(self.output.exists())

    def test_input_interrupt_closes_port(self):
        self.run_cli([KeyboardInterrupt()])
        self.assertFalse(self.output.exists())
