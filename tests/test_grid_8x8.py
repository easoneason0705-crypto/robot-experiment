import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import numpy as np

from agents.value_iteration import ValueIteration
from drone.controller import MockDroneController, SerialDroneController
from envs.frozen_lake_env import BoundarySampler, FrozenLakeEnv, destination
from scripts.train import CLASSES, ROOT


class LargeGridTests(unittest.TestCase):
    def test_transition_table(self):
        holes = {19, 29, 35, 41, 42, 46, 49, 52, 54, 59}
        for mode in ('deterministic', 'stochastic', 'weighted'):
            env = FrozenLakeEnv(mode, grid_size=8)
            self.addCleanup(env.close)
            self.assertEqual(len(env.P), 64)
            self.assertEqual(env.goal, 63)
            for state, actions in env.P.items():
                for outcomes in actions.values():
                    self.assertAlmostEqual(sum(item[0] for item in outcomes), 1)
                    for _, following, _, done in outcomes:
                        self.assertEqual(done, following in holes or following == 63)
                        if state in holes or state == 63:
                            self.assertEqual(following, state)
        self.assertEqual(env.P[62][2], [(1., 63, .99, True)])
        with self.assertRaises(ValueError):
            FrozenLakeEnv('weighted', costs={59: .1}, grid_size=8)

    def test_boundaries_and_sampler(self):
        sampler = BoundarySampler(seed=42, grid_size=8)
        for state in range(64):
            row, col = divmod(state, 8)
            for action, delta in enumerate((-1, 8, 1, -8)):
                blocked = (col == 0, row == 7, col == 7, row == 0)[action]
                expected = state if blocked else state + delta
                self.assertEqual(destination(state, action, 8), expected)
                sampler.sync(state)
                self.assertEqual(sampler.sample(action, False), (None if blocked else action, expected))
                self.assertEqual(sampler.forward_steps, 7 - expected // 8)
                self.assertEqual(sampler.right_steps, 7 - expected % 8)
                sampler.sync(state)
                actual, following = sampler.sample(action, True, 'resample')
                self.assertNotEqual(following, state)
                self.assertEqual(following, destination(state, actual, 8))

    @patch('drone.controller.time.sleep')
    def test_serial_boundaries_and_tag_fix(self, _sleep):
        for invalid in (-1, 64):
            with self.assertRaises(ValueError):
                SerialDroneController(grid_size=8, tag_map={17: invalid})
        controller = SerialDroneController(grid_size=8, tag_map={'17': 55})
        controller.state = 54
        controller.st = MagicMock()
        controller.st.thead_local_read.rdp.get_vision.return_value = SimpleNamespace(flag=16, tag_id=17)
        self.assertEqual(controller.get_position(), (55, 'AprilTag'))
        controller.move_grid(1)
        controller.move_grid(1)
        controller.move_grid(2)
        self.assertEqual(controller.get_position(), (63, 'Trajectory'))
        controller.st.send.assert_called_once()
        controller.st.send.return_value.forward.assert_called_once_with(50)

    def test_saved_models_and_mock_flight(self):
        for mode in ('deterministic', 'stochastic', 'weighted'):
            for name, agent_class in CLASSES.items():
                agent = agent_class().load(ROOT / 'artifacts/models' / f'8x8_{mode}_{name}.npy')
                self.assertEqual(agent.q.shape, (64, 4))
                self.assertTrue(np.isfinite(agent.q).all())
                if mode == 'deterministic':
                    drone = MockDroneController(grid_size=8)
                    for _ in range(14):
                        drone.move_grid(agent.choose_action(drone.state))
                    self.assertEqual(drone.state, 63)

    def test_training_shapes(self):
        env = FrozenLakeEnv(grid_size=8)
        self.addCleanup(env.close)
        for agent_class in CLASSES.values():
            agent = agent_class(42)
            history = agent.train(env, 257)
            self.assertEqual(agent.q.shape, (64, 4))
            self.assertEqual(len(history), 0 if agent_class is ValueIteration else 257)
