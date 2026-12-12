import unittest

import numpy as np

from rm27_asm2.flight_actuator_diagnostics import estimate_thrust


class FlightActuatorDiagnosticsTest(unittest.TestCase):
    def test_finite_window_restarts_from_trim_at_the_oldest_target(self):
        targets = np.array([2., 4., 8.]).reshape(3, 1, 1)
        trim = np.array([1.])
        for window, expected in (
            (None, [1.5, 2.75, 5.375]),
            (1, [1.5, 2.5, 4.5]),
            (2, [1.5, 2.75, 5.25]),
        ):
            with self.subTest(window=window):
                actual = estimate_thrust(targets, trim, 0.5, window)
                np.testing.assert_array_equal(actual[:, 0, 0], expected)

    def test_future_targets_do_not_change_earlier_estimates(self):
        targets = np.arange(1., 13.).reshape(3, 2, 2)
        changed = targets.copy()
        changed[-1] = 100.
        for window in (None, 1, 2, 4):
            with self.subTest(window=window):
                estimate = estimate_thrust(targets, np.zeros(2), 0.5, window)
                modified = estimate_thrust(changed, np.zeros(2), 0.5, window)
                np.testing.assert_array_equal(estimate[:-1], modified[:-1])
