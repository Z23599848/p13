import csv
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np

import physics
import trajectory_metrics as tm
from test_mission import CONFIG

ROOT = Path(__file__).resolve().parents[1]


class PhysicsNumericalStabilityTests(unittest.TestCase):
    def test_safe_normalize_handles_zero_and_nonfinite_with_fallback(self):
        unit = physics.safe_normalize([3.0, 4.0, 0.0])
        np.testing.assert_allclose(unit, [0.6, 0.8, 0.0], atol=1e-12)

        fallback = [0.0, 2.0, 0.0]
        np.testing.assert_allclose(
            physics.safe_normalize([0.0, 0.0, 0.0], fallback=fallback),
            [0.0, 1.0, 0.0],
            atol=1e-12,
        )
        np.testing.assert_allclose(
            physics.safe_normalize([float("nan"), 0.0, 0.0], fallback=fallback),
            [0.0, 1.0, 0.0],
            atol=1e-12,
        )
        with self.assertRaises(physics.SimulationModelError):
            physics.safe_normalize([0.0, 0.0, 0.0])
        with self.assertRaises(physics.SimulationModelError):
            physics.safe_normalize([float("inf"), 1.0, 0.0])

    def test_normalize_quaternion_preserves_unit_norm_and_guards_zero(self):
        q = physics.normalize_quaternion([1.0, 2.0, 3.0, 4.0])
        self.assertAlmostEqual(float(np.linalg.norm(q)), 1.0, places=12)

        zero_q = physics.normalize_quaternion([0.0, 0.0, 0.0, 0.0])
        np.testing.assert_allclose(zero_q, [0.0, 0.0, 0.0, 1.0], atol=1e-12)

        tiny_q = physics.normalize_quaternion([1e-15, 0.0, 0.0, 0.0])
        np.testing.assert_allclose(tiny_q, [0.0, 0.0, 0.0, 1.0], atol=1e-12)

        for bad in ([float("nan"), 0.0, 0.0, 1.0], [float("inf"), 0.0, 0.0, 0.0], [1.0, 0.0, 0.0]):
            with self.subTest(bad=bad), self.assertRaises(physics.SimulationModelError):
                physics.normalize_quaternion(bad)

    def test_ecef_roundtrip_and_pole_arcsin_clamp(self):
        pos = physics.latlon_to_ecef(28.5721, -80.6480, 12_345.0)
        lat, lon, alt = physics.ecef_to_latlon(pos)
        self.assertAlmostEqual(lat, 28.5721, places=6)
        self.assertAlmostEqual(lon, -80.6480, places=6)
        self.assertAlmostEqual(alt, 12_345.0, places=3)

        # Slightly outside |z|/r == 1 from floating-point rounding must not yield NaN.
        r = physics.R_EARTH + 100.0
        lat_p, lon_p, alt_p = physics.ecef_to_latlon([0.0, 0.0, r])
        self.assertTrue(all(math.isfinite(x) for x in (lat_p, lon_p, alt_p)))
        self.assertAlmostEqual(lat_p, 90.0, places=9)

        self.assertEqual(physics.ecef_to_latlon([0.0, 0.0, 0.0]), (0.0, 0.0, 0.0))

        with self.assertRaises(physics.SimulationModelError):
            physics.ecef_to_latlon([float("nan"), 0.0, physics.R_EARTH])
        with self.assertRaises(physics.SimulationModelError):
            physics.get_gravity([0.0, float("inf"), 0.0])
        with self.assertRaises(ValueError):
            physics.latlon_to_ecef(float("nan"), 0.0, 0.0)

    def test_latlon_to_ecef_clamps_negative_radius(self):
        pos = physics.latlon_to_ecef(0.0, 0.0, -physics.R_EARTH - 500.0)
        np.testing.assert_allclose(pos, [0.0, 0.0, 0.0], atol=1e-12)

    def test_interpolate_ground_impact_clamps_radius_and_interpolates_crossing(self):
        surf_r = physics.R_EARTH + physics.length / 2.0
        prev_pos = np.array([surf_r + 10.0, 0.0, 0.0])
        prev_vel = np.array([-40.0, 5.0, 0.0])
        curr_pos = np.array([surf_r - 30.0, 4.0, 0.0])
        curr_vel = np.array([-44.0, 5.0, 0.0])

        t_hit, pos_hit, vel_hit, alt_hit = physics.interpolate_ground_impact(
            prev_pos, prev_vel, curr_pos, curr_vel, t_prev=10.0, step_dt=0.5, surface_radius=surf_r
        )
        self.assertAlmostEqual(t_hit, 10.125, places=3)
        self.assertAlmostEqual(float(np.linalg.norm(pos_hit)), surf_r, places=6)
        self.assertAlmostEqual(alt_hit, physics.length / 2.0, places=6)
        self.assertAlmostEqual(float(vel_hit[0]), -41.0, places=2)
        self.assertAlmostEqual(float(vel_hit[1]), 5.0, places=6)

        # Already below surface without crossing: still clamped strictly to surface radius.
        _, clamped, _, _ = physics.interpolate_ground_impact(
            np.array([surf_r - 5.0, 0.0, 0.0]),
            prev_vel,
            np.array([0.0, 0.0, 0.0]),
            curr_vel,
            t_prev=2.0,
            step_dt=0.05,
            surface_radius=surf_r,
        )
        self.assertAlmostEqual(float(np.linalg.norm(clamped)), surf_r, places=6)

    def test_step_with_right_handed_frame_propagates_finitely_and_clamps_impact(self):
        with tempfile.TemporaryDirectory() as d:
            sim = physics.RocketSimulation(CONFIG, log_dir=d)
            try:
                # Provide a valid right-handed SO(3) frame explicitly to exercise step()
                # without modifying the intentional MODEL-01 regression in __init__.
                up = sim.body_y_world
                east = np.array([0.0, 1.0, 0.0])
                north = np.cross(east, up)
                sim.R_world_body = np.column_stack((east, up, north))
                self.assertGreater(float(np.linalg.det(sim.R_world_body)), 0.0)

                tel = sim.step()
                self.assertAlmostEqual(float(np.linalg.norm(tel["quaternion"])), 1.0, places=10)
                self.assertTrue(all(math.isfinite(tel[k]) for k in ("time", "lat", "lon", "alt", "velocity")))

                # Inject a downward dive below the surface to verify post-integration clamp.
                sim.t = 5.0
                sim.current_phase = physics.Phase.COAST_DOWN
                sim.pos = sim.body_y_world * (physics.R_EARTH + physics.length / 2.0 + 1.0)
                sim.vel = -sim.body_y_world * 200.0
                sim.mass = physics.DRY_MASS
                end_tel = sim.step()
                self.assertEqual(end_tel["phase"], "LANDED")
                self.assertGreaterEqual(end_tel["alt"], physics.length / 2.0 - 1e-6)
                self.assertEqual(end_tel["velocity"], 0.0)
            finally:
                sim.close()

    def test_step_rejects_zero_position_radius_and_nonfinite_state(self):
        with tempfile.TemporaryDirectory() as d:
            sim = physics.RocketSimulation(CONFIG, log_dir=d)
            try:
                up = sim.body_y_world
                east = np.array([0.0, 1.0, 0.0])
                north = np.cross(east, up)
                sim.R_world_body = np.column_stack((east, up, north))
                sim.pos = np.zeros(3)
                with self.assertRaises(physics.SimulationModelError):
                    sim.step()
            finally:
                sim.close()


class TrajectoryMetricsTests(unittest.TestCase):
    def _make_vacuum_orbit_samples(self, n=120, dt=1.0):
        """Construct an exact circular orbit at 200 km altitude for energy conservation testing."""
        alt = 200_000.0
        r = tm.R_EARTH + alt
        v_circ = math.sqrt(tm.MU_EARTH / r)
        omega = v_circ / r
        samples = []
        for i in range(n):
            t = i * dt
            theta = omega * t
            lat = 0.0
            lon = math.degrees(theta)
            vx = -v_circ * math.sin(theta)
            vy = v_circ * math.cos(theta)
            samples.append(
                tm.FlightSample(
                    time=t,
                    phase="COAST_TO_DEPLOY",
                    lat=lat,
                    lon=lon,
                    alt=alt,
                    vel_x=vx,
                    vel_y=vy,
                    vel_z=0.0,
                    vel_mag=v_circ,
                    mass=25_600.0,
                    thrust=0.0,
                    throttle=0.0,
                )
            )
        return samples

    def test_energy_conservation_exact_on_circular_vacuum_coast(self):
        samples = self._make_vacuum_orbit_samples()
        report = tm.analyze_trajectory(samples, vacuum_altitude_m=80_000.0)
        self.assertIsNotNone(report.energy_conservation)
        ec = report.energy_conservation
        self.assertEqual(ec.sample_count, len(samples))
        self.assertAlmostEqual(ec.max_abs_error_j_kg, 0.0, places=6)
        self.assertAlmostEqual(ec.rms_error_j_kg, 0.0, places=6)
        self.assertAlmostEqual(ec.max_relative_error, 0.0, places=12)

    def test_apogee_max_q_delta_v_and_touchdown_errors(self):
        # Synthetic ascent -> vacuum coast -> landing with known analytic values.
        samples = [
            tm.FlightSample(0.0, "ASCENT", 0.0, 0.0, 0.0, 100.0, 0.0, 0.0, 100.0, mass=100_000.0, thrust=2_000_000.0, throttle=1.0),
            tm.FlightSample(10.0, "ASCENT", 0.0, 0.0, 5_000.0, 300.0, 0.0, 0.0, 300.0, mass=90_000.0, thrust=2_000_000.0, throttle=1.0),
            tm.FlightSample(20.0, "COAST_TO_DEPLOY", 0.0, 0.0, 120_000.0, 50.0, 0.0, 0.0, 50.0, mass=90_000.0, thrust=0.0, throttle=0.0),
            tm.FlightSample(30.0, "COAST_DOWN", 0.0, 0.0, 150_000.0, 0.0, 0.0, 0.0, 0.0, mass=90_000.0, thrust=0.0, throttle=0.0),
            # Touchdown at lat=0, lon=0 -> local up is +x.
            tm.FlightSample(40.0, "LANDED", 0.0, 0.0, 35.0, -3.0, 4.0, 0.0, 5.0, mass=85_000.0, thrust=0.0, throttle=0.0),
        ]
        report = tm.analyze_trajectory(
            samples,
            delta_v_budget_mps=1_000.0,
            target_vertical_velocity_mps=-1.0,
            target_lateral_velocity_mps=0.0,
            target_lat_deg=0.0,
            target_lon_deg=0.0,
        )
        self.assertEqual(report.apogee.altitude_m, 150_000.0)
        self.assertEqual(report.apogee.time_s, 30.0)

        expected_q_t10 = tm.dynamic_pressure(5_000.0, 300.0)
        self.assertEqual(report.max_q.time_s, 10.0)
        self.assertAlmostEqual(report.max_q.dynamic_pressure_pa, expected_q_t10, places=6)

        self.assertEqual(report.delta_v.source, "thrust_mass_integral")
        expected_dv = 0.5 * (2_000_000.0 / 100_000.0 + 2_000_000.0 / 90_000.0) * 10.0 + 0.5 * (2_000_000.0 / 90_000.0 + 0.0) * 10.0
        self.assertAlmostEqual(report.delta_v.total_delta_v_mps, expected_dv, places=6)
        self.assertAlmostEqual(report.delta_v.utilization_ratio, expected_dv / 1_000.0, places=9)

        self.assertAlmostEqual(report.touchdown.vertical_velocity_mps, -3.0, places=9)
        self.assertAlmostEqual(report.touchdown.lateral_velocity_mps, 4.0, places=9)
        self.assertAlmostEqual(report.touchdown.vertical_velocity_error_mps, 2.0, places=9)
        self.assertAlmostEqual(report.touchdown.lateral_velocity_error_mps, 4.0, places=9)
        self.assertAlmostEqual(report.touchdown.horizontal_position_error_m, 0.0, places=9)
        self.assertIsNotNone(report.energy_conservation)
        self.assertEqual(report.energy_conservation.sample_count, 2)

        # Determinism check
        self.assertEqual(report.to_dict(), tm.analyze_trajectory(
            list(reversed(samples)),
            delta_v_budget_mps=1_000.0,
            target_vertical_velocity_mps=-1.0,
            target_lateral_velocity_mps=0.0,
            target_lat_deg=0.0,
            target_lon_deg=0.0,
        ).to_dict())

    def test_load_real_logs_csv_and_skip_nonfinite_rows(self):
        state_csv = ROOT / "logs" / "flight_state_1773589518.csv"
        report = tm.analyze_csv(state_csv)
        self.assertGreater(report.sample_count, 1000)
        self.assertEqual(report.skipped_nonfinite_rows, 0)
        self.assertGreater(report.apogee.altitude_m, 30_000.0)
        self.assertGreater(report.max_q.dynamic_pressure_pa, 0.0)
        self.assertEqual(report.delta_v.source, "thrust_mass_integral")
        self.assertGreater(report.delta_v.total_delta_v_mps, 0.0)
        self.assertIsNotNone(report.delta_v.utilization_ratio)
        self.assertLess(report.touchdown.speed_mps, 2.0)

        # Verify legacy single-file format compatibility and non-finite skipping.
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "mission_test.csv"
            with p.open("w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["time", "phase", "lat", "lon", "alt", "vel_x", "vel_y", "vel_z", "vel_mag"])
                w.writerow([0.0, "ASCENT", 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, 0.0])
                w.writerow([0.1, "ASCENT", 0.0, 0.0, "nan", 1.0, 0.0, 0.0, 1.0])
                w.writerow([0.2, "LANDED", 0.0, 0.0, 35.0, 0.0, 0.0, 0.0, 0.0])
            legacy_report = tm.analyze_csv(p)
            self.assertEqual(legacy_report.sample_count, 2)
            self.assertEqual(legacy_report.skipped_nonfinite_rows, 1)
            self.assertEqual(legacy_report.delta_v.source, "velocity_change_proxy")

            with self.assertRaises(tm.TrajectoryDataError):
                tm.load_flight_state_csv(p, strict=True)


if __name__ == "__main__":
    unittest.main()
