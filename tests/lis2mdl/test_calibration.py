import importlib.util
from pathlib import Path
import unittest

import numpy as np

spec = importlib.util.spec_from_file_location(
    "calibrator", Path(__file__).resolve().parents[2] / "scripts/calibrate_magnetometer.py")
calibrator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(calibrator)


class CalibrationTests(unittest.TestCase):
    def test_known_cross_axis_distortion_and_offset(self):
        rng = np.random.default_rng(23)
        directions = rng.normal(size=(2400, 3))
        directions /= np.linalg.norm(directions, axis=1)[:, None]
        matrix = np.array([[1.3, 0.08, -0.04], [0.08, 0.9, 0.05], [-0.04, 0.05, 1.0]])
        matrix /= np.linalg.det(matrix)**(1/3)
        bias = np.array([-60.0, 65.0, -50.0])
        raw = (directions * 48) @ np.linalg.inv(matrix).T + bias
        raw += rng.normal(scale=0.08, size=raw.shape)
        result = calibrator.fit_calibration(raw)
        np.testing.assert_allclose(result["offset_microtesla"], bias, atol=0.05)
        np.testing.assert_allclose(result["correction_matrix"], matrix, atol=0.005)
        self.assertLess(result["validation_relative_rms"], 0.005)
        self.assertEqual(result["state"], "FITTED_NEEDS_TURN_TEST")
        corrected = (raw[-600:] - result["offset_microtesla"]) @ np.array(result["correction_matrix"]).T
        heading = np.arctan2(-corrected[:, 1], corrected[:, 0])
        expected = np.arctan2(-directions[-600:, 1], directions[-600:, 0])
        error = np.angle(np.exp(1j * (heading - expected)))
        horizontal = np.linalg.norm(directions[-600:, :2], axis=1)
        self.assertLess(np.sqrt(np.mean(error[horizontal > 0.5]**2)), np.deg2rad(0.5))

    def test_flat_rotation_rejected(self):
        angle = np.linspace(0, 10 * np.pi, 1200)
        raw = np.column_stack((40*np.cos(angle), 40*np.sin(angle), np.ones(len(angle))*20))
        with self.assertRaises((ValueError, np.linalg.LinAlgError)):
            calibrator.fit_calibration(raw)

    def test_stationary_recording_rejected(self):
        with self.assertRaises(ValueError):
            calibrator.fit_calibration(np.ones((1200, 3))*40)

    def test_changed_environment_rejected(self):
        rng = np.random.default_rng(33)
        raw = rng.normal(size=(1800, 3))
        raw = raw / np.linalg.norm(raw, axis=1)[:, None] * 45
        raw[-450:] += [25, 0, 0]
        with self.assertRaises(ValueError):
            calibrator.fit_calibration(raw)


if __name__ == "__main__":
    unittest.main()
