import io
import sys
import unittest
import warnings
from contextlib import redirect_stdout
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import numpy as np

from drone.controller import MockDroneController
from scripts.run_flight import main


class FlightTests(unittest.TestCase):
    def test_localization_is_read_once_after_each_move(self):
        class VisionDrone(MockDroneController):
            def __init__(self):
                super().__init__()
                self.moves = 0
                self.reads_at_stop = 0
                self.events = []

            def move_grid(self, action):
                self.moves += 1
                self.reads_at_stop = 0
                self.events.append('move')
                super().move_grid(action)

            def get_position(self):
                self.events.append('read')
                self.reads_at_stop += 1
                if self.moves == 0:
                    self.state = 1
                    return self.state, 'AprilTag'
                if self.moves == 1:
                    if self.reads_at_stop == 1:
                        return self.state, 'AprilTag'
                    self.state = 3
                return super().get_position()

        drone = VisionDrone()
        route = {1: 2, 2: 1, 3: 1, 6: 1, 10: 1, 14: 2}
        agent = SimpleNamespace(q=np.empty((16, 4)), choose_action=lambda state: route[state])
        viewer = MagicMock()
        paths = []
        viewer.update.side_effect = lambda path, *args, **kwargs: paths.append(tuple(path))
        output = io.StringIO()
        with patch('drone.controller.MockDroneController', return_value=drone), \
                patch('viz.realtime_viz.RealtimeViz', return_value=viewer), \
                patch.dict('scripts.train.CLASSES', {'q_learning': lambda: SimpleNamespace(load=lambda _: agent)}), \
                patch.object(sys, 'argv', ['run_flight.py', '--headless']), redirect_stdout(output):
            main()
        self.assertEqual(drone.events, ['read'] + ['move', 'read'] * 5)
        self.assertEqual(paths[0], (1,))
        self.assertEqual(paths[-1], (1, 2, 6, 10, 14, 15))
        self.assertIn('AprilTag hits: 1/5 (20.0%)', output.getvalue())

    def test_viz_separates_reverse_arrows_and_displays_slip(self):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.patches import FancyArrowPatch
        from viz.realtime_viz import RealtimeViz

        viewer = RealtimeViz(headless=True)
        self.addCleanup(plt.close, viewer.fig)
        with warnings.catch_warnings():
            warnings.filterwarnings('error', message='Glyph .* missing from font')
            viewer.update([0, 1, 0], 1, 0, 'AprilTag', slipped=True)
            self.assertTrue(viewer.slip.get_visible())
            self.assertIn('Pos: (0,0) [0] | Source: AprilTag', viewer.details.get_text())
            arrows = [patch for patch in viewer.ax.patches if isinstance(patch, FancyArrowPatch)]
            self.assertEqual([arrow.get_connectionstyle().rad for arrow in arrows], [.14, .14])
            self.assertFalse(np.allclose(arrows[0].get_path().vertices[:, 1], arrows[1].get_path().vertices[:, 1]))
            viewer.update([0, 0], 0, None, slipped=False)
            self.assertFalse(viewer.slip.get_visible())
            self.assertIn('Hold', viewer.title.get_text())


if __name__ == '__main__':
    unittest.main()
