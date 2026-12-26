import asyncio
import json
import math
import unittest
from unittest.mock import patch

from fastapi.testclient import TestClient

from mission import MissionInputError, parse_config
import server
from test_mission import CONFIG


class _NonFiniteStepSimulation:
    def __init__(self, config, log_dir):
        self.current_phase = 0
        self.closed = False

    def display_orientation(self):
        return None

    def step(self):
        return dict(
            time=0.05,
            lat=0.0,
            lon=0.0,
            alt=float("inf"),
            velocity=10.0,
            phase="ASCENT",
            quaternion=[0.0, 0.0, 0.0, 1.0],
        )

    def close(self):
        self.closed = True


class _BadQuaternionSimulation:
    instances = []

    def __init__(self, config, log_dir):
        self.current_phase = 0
        self.closed = False
        self.instances.append(self)

    def display_orientation(self):
        return None

    def step(self):
        return dict(
            time=0.05,
            lat=0.0,
            lon=0.0,
            alt=100.0,
            velocity=10.0,
            phase="ASCENT",
            quaternion=[0.0, 0.0, 0.0, 0.0],
        )

    def close(self):
        self.closed = True


class _SlowSimulation:
    instances = []

    def __init__(self, config, log_dir):
        self.current_phase = 0
        self.closed = False
        self.steps = 0
        self.instances.append(self)

    def display_orientation(self):
        return None

    def step(self):
        self.steps += 1
        return dict(
            time=self.steps * 0.05,
            lat=0.0,
            lon=0.0,
            alt=50.0 + self.steps,
            velocity=1.0,
            phase="ASCENT",
            quaternion=[0.0, 0.0, 0.0, 1.0],
        )

    def close(self):
        self.closed = True


class ServerProtocolGuardTests(unittest.TestCase):
    def setUp(self):
        self.client = TestClient(server.app)
        _BadQuaternionSimulation.instances.clear()
        _SlowSimulation.instances.clear()

    def test_mission_rejects_nonstandard_json_constants_and_bad_surrogates(self):
        for raw in (
            json.dumps(CONFIG).replace("400000", "NaN"),
            json.dumps(CONFIG).replace("400000", "Infinity"),
            json.dumps(CONFIG).replace("400000", "-Infinity"),
            '{"launch_lat": "\ud800"}',
        ):
            with self.subTest(raw=raw[:32]), self.assertRaises(MissionInputError):
                parse_config(raw)

    def test_finite_telemetry_guards_nonfinite_bool_and_non_unit_quaternion(self):
        valid = dict(
            time=1,
            lat=0.0,
            lon=0.0,
            alt=100.0,
            velocity=5.0,
            phase="ASCENT",
            quaternion=[0, 0, 0, 1],
        )
        sanitized = server.finite_telemetry(valid)
        self.assertIs(type(sanitized["time"]), float)
        self.assertEqual(sanitized["quaternion"], [0.0, 0.0, 0.0, 1.0])
        self.assertTrue(all(math.isfinite(sanitized[k]) for k in ("time", "lat", "lon", "alt", "velocity")))

        bad_cases = [
            "not-a-dict",
            dict(valid, alt=float("nan")),
            dict(valid, velocity=float("inf")),
            dict(valid, time=True),
            dict(valid, quaternion=[0.0, 0.0, 0.0, 0.0]),
            dict(valid, quaternion=[0.0, 0.0, 0.0, 2.0]),
            dict(valid, quaternion=[0.0, 0.0, 0.0, float("nan")]),
            dict(valid, quaternion=[0.0, 0.0, 0.0, True]),
            dict(valid, quaternion=[0.0, 0.0, 1.0]),
            dict(valid, phase=123),
        ]
        for payload in bad_cases:
            with self.subTest(payload=str(payload)[:60]), self.assertRaises(ValueError):
                server.finite_telemetry(payload)

    def test_bounded_telemetry_buffer_evicts_oldest_and_rejects_nonfinite(self):
        buf = server.BoundedTelemetryBuffer(maxlen=3)
        self.assertEqual(buf.maxlen, 3)
        for i in range(5):
            buf.append(
                dict(
                    time=float(i),
                    lat=0.0,
                    lon=0.0,
                    alt=100.0 + i,
                    velocity=1.0,
                    phase="ASCENT",
                    quaternion=[0.0, 0.0, 0.0, 1.0],
                )
            )
        self.assertEqual(len(buf), 3)
        self.assertEqual([f["time"] for f in buf.snapshot()], [2.0, 3.0, 4.0])

        with self.assertRaises(ValueError):
            buf.append(
                dict(
                    time=5.0,
                    lat=0.0,
                    lon=0.0,
                    alt=float("nan"),
                    velocity=1.0,
                    phase="ASCENT",
                    quaternion=[0.0, 0.0, 0.0, 1.0],
                )
            )
        self.assertEqual(len(buf), 3)
        buf.clear()
        self.assertEqual(len(buf), 0)

        with self.assertRaises(ValueError):
            server.BoundedTelemetryBuffer(maxlen=0)

    def test_websocket_rejects_nonfinite_and_zero_norm_quaternion_telemetry(self):
        for sim_cls in (_NonFiniteStepSimulation, _BadQuaternionSimulation):
            with patch.object(server, "RocketSimulation", sim_cls):
                with self.client.websocket_connect("/ws") as ws:
                    ws.send_text(json.dumps(CONFIG))
                    self.assertEqual(ws.receive_json()["status"], "running")
                    msg = ws.receive_json()
                    self.assertEqual(msg["status"], "error")
            self.assertEqual(server.active, 0)
        self.assertTrue(_BadQuaternionSimulation.instances[-1].closed)

    def test_websocket_unexpected_command_cancels_receiver_and_cleans_up(self):
        with patch.object(server, "RocketSimulation", _SlowSimulation):
            with self.client.websocket_connect("/ws") as ws:
                ws.send_text(json.dumps(CONFIG))
                self.assertEqual(ws.receive_json()["status"], "running")
                ws.send_text("unexpected")
                for _ in range(10):
                    msg = ws.receive_json()
                    if msg["type"] == "status":
                        self.assertEqual(msg["status"], "invalid")
                        break
                else:
                    self.fail("Expected invalid status for unknown command")
        self.assertTrue(_SlowSimulation.instances[-1].closed)
        self.assertEqual(server.active, 0)

    def test_websocket_task_cancellation_releases_active_slot_and_sim(self):
        class _FakeWebSocket:
            def __init__(self):
                self.headers = {}
                self.accepted = False
                self.closed = False
                self.sent = []
                self._first = True
                self.receive_cancelled = False

            async def accept(self):
                self.accepted = True

            async def receive_text(self):
                if self._first:
                    self._first = False
                    return json.dumps(CONFIG)
                try:
                    await asyncio.sleep(60)
                except asyncio.CancelledError:
                    self.receive_cancelled = True
                    raise

            async def send_json(self, data):
                self.sent.append(data)

            async def close(self, code=1000):
                self.closed = True

        async def run():
            ws = _FakeWebSocket()
            with patch.object(server, "RocketSimulation", _SlowSimulation):
                task = asyncio.create_task(server.websocket_endpoint(ws))
                await asyncio.sleep(0.08)
                task.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await task
            return ws

        ws = asyncio.run(run())
        self.assertTrue(ws.accepted)
        self.assertTrue(ws.closed)
        self.assertTrue(ws.receive_cancelled)
        self.assertTrue(_SlowSimulation.instances[-1].closed)
        self.assertEqual(server.active, 0)


if __name__ == "__main__":
    unittest.main()
