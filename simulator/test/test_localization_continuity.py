import unittest
import numpy as np
from simulator.localization_body import continuous_pose


class ContinuityTest(unittest.TestCase):
    def test_normal_translation_and_turn(self):
        previous = np.eye(4); current = np.eye(4)
        current[0, 3] = .10
        a = .05
        current[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
        self.assertTrue(continuous_pose(previous, current, .1, 3., 2.))

    def test_jump_rotation_and_nonfinite_are_rejected(self):
        previous = np.eye(4); current = np.eye(4)
        current[0, 3] = 1.
        self.assertFalse(continuous_pose(previous, current, .1, 3., 2.))
        current = np.eye(4); current[:2, :2] = [[0., -1.], [1., 0.]]
        self.assertFalse(continuous_pose(previous, current, .1, 3., 2.))
        current[0, 3] = float('nan')
        self.assertFalse(continuous_pose(previous, current, .1, 3., 2.))
        self.assertFalse(continuous_pose(previous, previous, 0., 3., 2.))
