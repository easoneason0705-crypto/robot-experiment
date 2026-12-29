import io
import json
from pathlib import Path
from queue import Queue
import struct
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from contextlib import redirect_stdout
from unittest.mock import Mock, call, patch

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from drone.controller import FlightAbort, SerialDroneController
from drone.location_calibration import LocationCalibration
from drone.simulated_serial import SimulatedSerial
from envs.frozen_lake_env import FrozenLakeEnv, WEIGHTED_CELL_COSTS
from scripts.calibrate_loc import main as calibrate, sample_position
from scripts.run_flight import main as fly
from sdk.CommandConstructor import CommandConstructor
from sdk.ReadDataParser import Header_Fh0cBase, ReadDataParser
from viz.realtime_viz import RealtimeViz


LOCAL = [(0, 0, 0), (150, 0, 0), (0, 150, 0)]
GLOBAL = [(10, -20, 5), (10, 130, 5), (-140, -20, 5)]


class LocationCalibrationTests(unittest.TestCase):
    def test_invertible_rigid_fit_and_file_round_trip(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'calibration.json'
            calibration = LocationCalibration.fit(LOCAL, GLOBAL)
            calibration.save(path)
            loaded = LocationCalibration.load(path)
            self.assertLess(loaded.max_error_cm, 1e-10)
            self.assertLess(loaded.orthogonality_error, 1e-10)
            self.assertAlmostEqual(np.linalg.det(loaded.rotation), 1)
            np.testing.assert_allclose(loaded.to_global((45, 60, 80)), (-50, 25, 85))
            np.testing.assert_allclose(loaded.to_local((-50, 25, 85)), (45, 60, 80))
            data = json.loads(path.read_text(encoding='utf-8'))
            data['rotation'][0][0] = 2
            path.write_text(json.dumps(data), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'not orthogonal'):
                LocationCalibration.load(path)

    def test_bad_reference_sets(self):
        cases = [
            (LOCAL[:2], GLOBAL, 'shape'),
            (LOCAL, [(0, 0, 0), (10, 0, 0), (20, 0, 0)], 'non-collinear'),
            ([(0, 0, 0), (100, 0, 0), (50, .1, 0)], GLOBAL, 'non-collinear'),
            (LOCAL, [(0, 0, 0), (300, 0, 0), (0, 300, 0)], 'residual'),
            (LOCAL, [(0, 0, 0), (40000, 0, 0), (0, 20, 0)], 'int16'),
            (LOCAL, [(0, 0, 0), (np.nan, 0, 0), (0, 20, 0)], 'finite'),
        ]
        for local, global_, message in cases:
            with self.subTest(global_=global_, local=local):
                with self.assertRaisesRegex(ValueError, message):
                    LocationCalibration.fit(local, global_)

    @patch('scripts.calibrate_loc.time.sleep')
    def test_capture_ignores_cached_samples_and_rejects_motion(self, _sleep):
        cached = SimpleNamespace(loc=(200, 200, 200))
        readings = [SimpleNamespace(loc=(10 + dx, 20, 0)) for dx in (0, 0, 0, 1, -1)]
        parser = Mock()
        parser.get_fh0c_base.side_effect = [cached, cached, readings[0], *readings]
        np.testing.assert_array_equal(sample_position(parser), (10, 20, 0))
        readings[-1].loc = (17, 20, 0)
        parser.get_fh0c_base.side_effect = [cached, *readings]
        with self.assertRaisesRegex(ValueError, 'moved'):
            sample_position(parser)


class ArriveTests(unittest.TestCase):
    def setUp(self):
        console = redirect_stdout(io.StringIO())
        self.addCleanup(console.__exit__, None, None, None)
        console.__enter__()
        self.now = 0.
        clock = SimpleNamespace(monotonic=lambda: self.now, sleep=self.advance)
        clock_patch = patch('drone.controller.time', clock)
        clock_patch.start()
        self.addCleanup(clock_patch.stop)
        self.calibration = LocationCalibration.fit(LOCAL, GLOBAL)
        self.controller = SerialDroneController(calibration=self.calibration, control_mode='arrive',
                                                step_x_cm=45, step_y_cm=60, min_battery_v=3.5)
        self.command = Mock()
        self.loc = (10, -20, 5)
        self.vol = 4.2
        self.parser = Mock()
        self.parser.get_fh0c_base.side_effect = self.frame
        self.controller.st = SimpleNamespace(thead_local_read=SimpleNamespace(rdp=self.parser),
                                             send=lambda: self.command)
        self.command.takeoff.side_effect = lambda height: self.update_location((10, -20, 5 + height))

    def advance(self, duration):
        self.now += duration

    def frame(self):
        return SimpleNamespace(loc=self.loc, vol=self.vol, received_at=self.now, imu=(0, 0, 0))

    def update_location(self, loc):
        self.loc = loc

    def test_sdk_arrive_and_base_fields_use_signed_cm_and_decivolts(self):
        queue = Queue()
        CommandConstructor(queue).arrive(-124, 380, 85)
        _, data = queue.get_nowait()
        self.assertEqual(data[4], 0x09)
        self.assertEqual(data[6:12], struct.pack('<hhh', -124, 380, 85))
        parser = ReadDataParser(Queue())
        raw = Header_Fh0cBase + struct.pack('<3BHB4B6h3bB', 0, 37, 0, 0, 0,
                                           0, 0, 0, 0, 0, 0, 0, -124, 380, 85, 0, 0, 0, 1)
        parser.push(raw + bytes([sum(raw) & 255]))
        decoded = parser.get_fh0c_base()
        self.assertEqual((decoded.loc, decoded.vol), ((-124, 380, 85), 3.7))

    def test_arrive_converges_and_commits_state_only_after_fresh_frames(self):
        self.controller.takeoff()
        issued = []

        def move(distance):
            issued.append(self.controller.state)
            self.update_location((10 - distance + 4, -20, 85))

        self.command.forward.side_effect = move
        self.controller.move_grid(1)
        self.command.forward.assert_called_once_with(60)
        self.command.arrive.assert_not_called()
        self.assertEqual(issued, [0])
        self.assertEqual(self.controller.get_position(), (4, 'Global XYZ'))
        self.command.reset_mock()
        self.controller.move_grid(0)
        self.assertEqual(self.command.mock_calls, [])

    def test_short_first_move_is_corrected_using_global_feedback(self):
        self.controller.takeoff()

        def forward(distance):
            self.assertEqual(self.controller.state, 0)
            travelled = distance - 9 if self.command.forward.call_count == 1 else distance
            self.update_location((self.loc[0] - travelled, -20, 85))

        self.command.forward.side_effect = forward
        self.controller.move_grid(1)
        self.assertEqual(self.command.forward.call_args_list, [call(60), call(10)])
        self.assertEqual(self.controller.state, 4)

    def test_correction_distance_respects_axis_limit_and_boundary_clearance(self):
        self.assertEqual(self.controller._arrive_move((0, 0, 80), (90, 0, 80)), ('right', 55))
        self.assertEqual(self.controller._arrive_move((0, 0, 80), (0, 120, 80)), ('forward', 70))
        # At 151 cm on the X axis there are only 6.5 cm before the boundary.
        self.assertIsNone(self.controller._arrive_move((151, 0, 80), (157, 0, 80)))
        self.assertEqual(self.controller._arrive_move((0, 0, 66), (0, 0, 90)), ('up', 16))

    def test_altitude_and_cross_axis_error_are_corrected_from_fresh_positions(self):
        self.controller.takeoff()
        self.command.right.side_effect = lambda distance: self.update_location((10, -20 + distance, 98))
        self.command.down.side_effect = lambda distance: self.update_location((self.loc[0] - 11, 25, 98 - distance))
        self.command.back.side_effect = lambda distance: self.update_location((self.loc[0] + distance, 25, 85))

        self.controller.move_grid(2)

        self.assertEqual(self.command.mock_calls[-3:], [call.right(45), call.down(13), call.back(11)])
        self.assertEqual(self.controller.state, 1)

    def test_optional_yaw_correction_runs_after_waypoint_confirmation(self):
        self.controller.takeoff()
        self.controller.yaw_correct = True

        def forward(distance):
            self.update_location((10 - distance, -20, 85))
            self.parser.get_fh0c_base.side_effect = lambda: SimpleNamespace(
                loc=self.loc, vol=self.vol, received_at=self.now, imu=(0, 0, 10)
            )

        def rotate(degrees):
            self.assertEqual(self.controller.state, 4)

        self.command.forward.side_effect = forward
        self.command.rotate.side_effect = rotate
        self.controller.move_grid(1)
        self.command.rotate.assert_called_once_with(-10)

    def test_takeoff_waits_for_new_frame_after_preflight_frame_expires(self):
        ground_frame = self.frame()
        ground_frame.received_at = 1.05 - self.controller.TELEMETRY_MAX_AGE
        self.parser.get_fh0c_base.side_effect = (
            lambda: ground_frame if self.now < 1.25 else self.frame()
        )

        def takeoff(height):
            self.advance(.1)
            self.update_location((10, -20, 5 + height))

        self.command.takeoff.side_effect = takeoff
        self.controller.takeoff()
        self.command.takeoff.assert_called_once_with(80)
        self.command.land.assert_not_called()
        self.assertTrue(self.controller.airborne)

    def test_arrival_recovers_after_four_second_telemetry_gap(self):
        self.controller.takeoff()
        self.controller.arrive_timeout_sec = 5.
        cached = self.frame()
        resumes_at = cached.received_at + 4.2

        def forward(distance):
            self.update_location((10 - distance, -20, 85))
            self.parser.get_fh0c_base.side_effect = (
                lambda: cached if self.now < resumes_at else self.frame()
            )

        self.command.forward.side_effect = forward

        self.controller.move_grid(1)

        self.assertGreaterEqual(self.now, resumes_at)
        self.assertEqual(self.controller.get_position(), (4, 'Global XYZ'))
        self.command.land.assert_not_called()

    def test_move_grid_waits_for_stale_telemetry_before_sending_command(self):
        self.controller.takeoff()
        cached = self.frame()
        self.advance(self.controller.TELEMETRY_MAX_AGE + .05)
        resumes_at = self.now + .15
        self.parser.get_fh0c_base.side_effect = (
            lambda: cached if self.now < resumes_at else self.frame()
        )

        def forward(distance):
            self.assertGreaterEqual(self.now, resumes_at)
            self.update_location((10 - distance, -20, 85))

        self.command.forward.side_effect = forward
        self.controller.move_grid(1)
        self.command.forward.assert_called_once_with(60)
        self.assertEqual(self.controller.state, 4)
        self.command.land.assert_not_called()

    def test_fresh_frame_at_delayed_final_poll_avoids_landing(self):
        self.controller.takeoff()
        cached = self.frame()
        telemetry_deadline = cached.received_at + 6.
        self.advance(5.95)
        self.parser.get_fh0c_base.side_effect = (
            lambda: cached if self.now < telemetry_deadline else self.frame()
        )

        # A sleep can overshoot on Windows while the serial reader publishes a new frame.
        with patch('drone.controller.time.sleep', side_effect=lambda delay: self.advance(delay + .02)):
            self.assertEqual(self.controller.get_position(), (0, 'Global XYZ'))

        self.assertGreater(self.now, telemetry_deadline)
        self.command.land.assert_not_called()

    def test_telemetry_outage_lands_at_end_of_six_second_window(self):
        self.controller.takeoff()
        cached = self.frame()
        self.parser.get_fh0c_base.side_effect = lambda: cached
        landing_times = []
        self.command.land.side_effect = lambda: landing_times.append(self.now)

        with self.assertRaisesRegex(FlightAbort, 'missing or stale base telemetry'):
            self.controller.move_grid(1)

        self.command.land.assert_called_once()
        self.assertFalse(self.controller.airborne)
        self.assertEqual(self.controller.state, 0)
        self.assertAlmostEqual(landing_times[0] - cached.received_at, 6.)

    def test_stale_frame_wait_does_not_extend_arrival_deadline(self):
        self.controller.takeoff()
        self.controller.arrive_timeout_sec = .32
        cached = self.frame()
        cached.received_at -= self.controller.TELEMETRY_MAX_AGE - .1
        self.parser.get_fh0c_base.side_effect = lambda: cached
        start = self.now
        landing_times = []
        self.command.land.side_effect = lambda: landing_times.append(self.now)

        with self.assertRaisesRegex(FlightAbort, 'arrival timeout'):
            self.controller.move_grid(1)

        self.command.land.assert_called_once()
        self.assertEqual(self.controller.state, 0)
        self.assertAlmostEqual(landing_times[0] - start, .32)

    def test_timeout_lands_and_does_not_claim_arrival(self):
        self.controller.takeoff()
        self.controller.arrive_timeout_sec = .55
        with self.assertRaisesRegex(FlightAbort, 'arrival timeout'):
            self.controller.move_grid(1)
        self.command.forward.assert_called_once_with(60)
        self.command.land.assert_called_once()
        self.assertFalse(self.controller.airborne)
        self.assertEqual(self.controller.state, 0)

    def test_one_cached_target_frame_does_not_confirm_arrival(self):
        self.controller.takeoff()
        self.controller.arrive_timeout_sec = 3.5
        before_move = self.frame()
        cached_target = None

        def read():
            nonlocal cached_target
            if not self.command.forward.called:
                return self.frame()
            if self.now < started + 2.8:
                return before_move
            if cached_target is None:
                cached_target = self.frame()
            return cached_target

        started = self.now
        self.command.forward.side_effect = lambda distance: self.update_location((10 - distance, -20, 85))
        self.parser.get_fh0c_base.side_effect = read
        with self.assertRaisesRegex(FlightAbort, 'arrival timeout'):
            self.controller.move_grid(1)
        self.assertEqual(self.controller.state, 0)
        self.command.land.assert_called_once()

    def test_correction_budget_lands_even_when_telemetry_stays_fresh(self):
        self.controller.takeoff()
        self.controller.arrive_timeout_sec = 30

        with self.assertRaisesRegex(FlightAbort, 'did not converge after 4 moves'):
            self.controller.move_grid(1)

        self.assertEqual(self.command.forward.call_args_list, [call(60)] * 4)
        self.command.land.assert_called_once()
        self.assertEqual(self.controller.state, 0)

    def test_drift_before_step_lands_without_issuing_a_move(self):
        self.controller.takeoff()
        self.update_location((-2, -20, 85))
        self.command.reset_mock()

        with self.assertRaisesRegex(FlightAbort, 'drifted from the last confirmed waypoint'):
            self.controller.move_grid(1)

        self.assertEqual(self.command.mock_calls, [call.land()])
        self.assertEqual(self.controller.state, 0)

    def test_out_of_bounds_reports_and_lands(self):
        self.controller.takeoff()
        self.command.forward.side_effect = lambda _: self.update_location((100, -20, 85))
        with self.assertRaisesRegex(FlightAbort, 'out of bounds'):
            self.controller.move_grid(1)
        self.command.land.assert_called_once()

    def test_invalid_target_range_and_tilt_rejected_before_connection(self):
        # Fit valid in-range references, while the takeoff Z would overflow the wire target.
        high = [(x, y, 32760) for x, y, _ in LOCAL]
        for coordinates, message in ((high, 'int16'), ([(x, -y, z) for x, y, z in LOCAL], 'tilted')):
            with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                SerialDroneController(calibration=LocationCalibration.fit(LOCAL, coordinates),
                                      control_mode='arrive', min_battery_v=3.5)

    def test_low_or_stale_preflight_inhibits_takeoff(self):
        for voltage in (3.4, 3.5):
            self.vol = voltage
            with self.assertRaisesRegex(FlightAbort, 'low battery'):
                self.controller.takeoff()
        self.vol = 4.2
        self.parser.get_fh0c_base.side_effect = None
        self.parser.get_fh0c_base.return_value = self.frame()
        self.advance(self.controller.TELEMETRY_MAX_AGE)
        with self.assertRaisesRegex(FlightAbort, 'stale'):
            self.controller.takeoff()
        self.command.takeoff.assert_not_called()
        self.command.land.assert_not_called()

    def test_preflight_position_mismatch_inhibits_takeoff(self):
        self.loc = (-20, -20, 5)
        with self.assertRaisesRegex(FlightAbort, 'calibrated ground start'):
            self.controller.takeoff()
        self.command.takeoff.assert_not_called()

    def test_low_battery_while_waiting_for_arrival_lands(self):
        self.controller.takeoff()
        self.command.forward.side_effect = lambda _: setattr(self, 'vol', 3.4)
        with self.assertRaisesRegex(FlightAbort, 'low battery'):
            self.controller.move_grid(1)
        self.command.land.assert_called_once()
        self.assertFalse(self.controller.airborne)
        self.assertIn('3.4 V', self.controller.abort_reason)

    def test_relative_settle_detects_battery_drop_when_configured(self):
        controller = SerialDroneController(min_battery_v=3.5)
        controller.st = self.controller.st
        controller.airborne = True
        self.command.forward.side_effect = lambda _: setattr(self, 'vol', 3.3)
        with self.assertRaisesRegex(FlightAbort, 'low battery'):
            controller.move_grid(1)
        self.command.land.assert_called_once()
        self.assertFalse(controller.airborne)


class WeightedFlightTests(unittest.TestCase):
    def test_simulated_serial_moves_along_rotated_axes_once_per_command(self):
        calibration = LocationCalibration.fit(LOCAL, GLOBAL)
        port = SimulatedSerial(calibration.translation, movement_rotation=calibration.rotation)
        queue = Queue()
        command = CommandConstructor(queue)
        parser = ReadDataParser(Queue())

        cases = (
            (command.takeoff, 80, (10, -20, 85)),
            (command.right, 45, (10, 25, 85)),
            (command.forward, 60, (-50, 25, 85)),
            (command.up, 10, (-50, 25, 95)),
            (command.down, 10, (-50, 25, 85)),
            (command.back, 60, (10, 25, 85)),
            (command.left, 45, (10, -20, 85)),
        )
        for move, distance, expected in cases:
            with self.subTest(move=move.__name__):
                move(distance)
                _, data = queue.get_nowait()
                port.write(data)
                port.write(data)
                parser.push(port.read(65535))
                self.assertEqual(parser.get_fh0c_base().loc, expected)

    def test_weighted_render_shows_total_and_color_matches_weight(self):
        viewer = RealtimeViz(headless=True, weighted_costs=WEIGHTED_CELL_COSTS)
        self.addCleanup(plt.close, viewer.fig)
        viewer.update([0, 4, 8, 9, 10, 14, 15], source='Global XYZ', status='goal')
        self.assertIn('GOAL', viewer.details.get_text())
        self.assertEqual(viewer.cost_details.get_text(), 'Cumulative cost: 0.14')
        legend = [label.get_text() for label in viewer.fig.legends[0].texts]
        self.assertIn('High 0.09', legend)
        self.assertNotEqual(viewer.ax.patches[6].get_facecolor(), viewer.ax.patches[4].get_facecolor())
        self.assertEqual([label.get_text() for label in viewer.ax.texts].count('0.09'), 2)
        env = FrozenLakeEnv('weighted', costs=WEIGHTED_CELL_COSTS)
        self.addCleanup(env.close)
        self.assertAlmostEqual(env.P[9][2][0][2], -.09)

    def test_calibrate_and_mock_weighted_arrive_full_serial_chain(self):
        with TemporaryDirectory() as temp:
            calibration = Path(temp) / 'location.json'
            args = ['--output', str(calibration)]
            for local, global_ in zip(LOCAL, GLOBAL):
                args.extend(['--local-point', *map(str, local), '--global-point', *map(str, global_)])
            with redirect_stdout(io.StringIO()):
                calibrate(args)
            for size, steps in ((4, 6), (8, 14)):
                with self.subTest(size=size), redirect_stdout(io.StringIO()) as stdout:
                    snapshot = Path(temp) / f'{size}x{size}_weighted.png'
                    result = fly(['--backend', 'mock', '--mode', 'weighted', '--control-mode', 'arrive',
                                  '--map-size', str(size), '--location-calibration', str(calibration),
                                  '--headless', '--save-gif', str(snapshot), '--settle-sec', '1',
                                  '--step-x-cm', '45', '--step-y-cm', '60', '--yaw-correct'])
                    self.assertEqual(result, 0, stdout.getvalue())
                    self.assertTrue(snapshot.is_file())
                    output = stdout.getvalue()
                    self.assertIn(f'Final state: {size**2 - 1} steps: {steps}', output)
                    self.assertIn(f'Cumulative cost: {steps / 100:.2f}', output)
                    self.assertIn('Source: Global XYZ | Status: GOAL', output)
                    self.assertIn('bb 1d f3 00 05', output)
                    self.assertNotIn('bb 1d f3 00 09', output)
                    self.assertNotIn('bb 1d f3 00 0a', output)
                    self.assertIn('bb 1d f3 00 fe', output)
