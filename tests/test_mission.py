import json
import tempfile
import unittest
from pathlib import Path
from mission import BOUNDS, MissionInputError, parse_config
from physics import RocketSimulation, SimulationModelError
from server import finite_telemetry

CONFIG = dict(launch_lat=0, launch_lon=0, payload_alt=400000,
              payload_lat=5, payload_lon=5, land_lat=10, land_lon=10)


class ContractTests(unittest.TestCase):
    def test_valid(self):
        self.assertEqual(parse_config(json.dumps(CONFIG)), CONFIG)

    def test_invalid(self):
        for value in (True, "1", None, float("nan"), float("inf"), 91, -91):
            with self.subTest(value=value), self.assertRaises(MissionInputError):
                parse_config(json.dumps(dict(CONFIG, launch_lat=value)))

    def test_bounds(self):
        for field, (low, high) in BOUNDS.items():
            for value in (low, high):
                parse_config(json.dumps(dict(CONFIG, **{field: value})))
            for value in (low - 1, high + 1):
                with self.assertRaises(MissionInputError):
                    parse_config(json.dumps(dict(CONFIG, **{field: value})))

    def test_shape_and_size(self):
        for raw in ("[]", "null", "{", "{}", " " * 4097,
                    json.dumps(dict(CONFIG, extra=1)),
                    json.dumps(CONFIG)[:-1] + ', "launch_lat": 0}'):
            with self.subTest(raw=raw[:40]), self.assertRaises(MissionInputError):
                parse_config(raw)

    def test_log_isolation_and_cleanup(self):
        with tempfile.TemporaryDirectory() as d:
            a = RocketSimulation(CONFIG, log_dir=d)
            b = RocketSimulation(CONFIG, log_dir=d)
            try:
                self.assertNotEqual(a.state_path, b.state_path)
                self.assertNotEqual(a.telemetry_path, b.telemetry_path)
                # Logging is a separate contract, not a physics-accuracy test.
                # Write synthetic display records without advancing the model.
                for i in range(5):
                    a.state_writer.writerow([i, "SYNTHETIC", *([0] * 11)])
                a.state_file.flush()
                self.assertEqual(len(Path(a.state_path).read_text().splitlines()), 6)
                self.assertEqual(len(Path(b.state_path).read_text().splitlines()), 1)
            finally:
                a.close()
                b.close()
                a.close()
            self.assertIsNone(a.state_file)
            self.assertIsNone(b.telemetry_file)

    def test_legacy_invalid_orientation_is_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            sim = RocketSimulation(CONFIG, log_dir=d)
            try:
                # Preserve the actual CI failure as an explicit model regression.
                # Do not silently coerce the frame, even on older SciPy.
                with self.assertRaisesRegex(SimulationModelError, "invalid orientation"):
                    sim.step()
                self.assertEqual(sim.t, 0.0)
            finally:
                sim.close()
            self.assertEqual(len(Path(sim.state_path).read_text().splitlines()), 1)
            self.assertIsNone(sim.state_file)

    def test_nonfinite_output(self):
        with self.assertRaises(ValueError):
            finite_telemetry(dict(time=0, lat=0, lon=0, alt=float("nan"),
                                  velocity=0, quaternion=[0, 0, 0, 1]))
