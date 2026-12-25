import json
import unittest
import tempfile
from pathlib import Path
from unittest.mock import patch
from fastapi.testclient import TestClient
import server
from test_mission import CONFIG


class FakeSimulation:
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
        return dict(time=self.steps * 0.05, lat=0, lon=0, alt=50,
                    velocity=0, phase="ASCENT", quaternion=[0, 0, 0, 1])

    def close(self):
        self.closed = True


class ServerTests(unittest.TestCase):
    def setUp(self):
        self.client = TestClient(server.app)
        FakeSimulation.instances.clear()

    def test_health_and_home(self):
        self.assertEqual(self.client.get("/health").json()["status"], "ok")
        self.assertEqual(self.client.get("/").status_code, 200)

    def test_read_only_archive_and_security_headers(self):
        health = self.client.get("/health")
        self.assertEqual(health.json()["model_validation"], "not_validated")
        self.assertEqual(health.headers["cache-control"], "no-store")
        page = self.client.get("/static/replay.html")
        self.assertEqual(page.status_code, 200)
        self.assertEqual(page.headers["x-content-type-options"], "nosniff")
        self.assertEqual(page.headers["referrer-policy"], "no-referrer")
        self.assertEqual(page.headers["x-frame-options"], "DENY")
        self.assertIn("connect-src 'none'", page.headers["content-security-policy"])
        self.assertIn("frame-ancestors 'none'", page.headers["content-security-policy"])
        self.assertIn("synthetic demo", page.text.lower())
        self.assertIn("Record inspector", page.text)
        self.assertIn("Light theme", page.text)
        for path in ("replay.js", "replay.css"):
            self.assertEqual(self.client.get("/static/" + path).status_code, 200)

    def test_invalid_input(self):
        with self.client.websocket_connect("/ws") as ws:
            ws.send_text("{}")
            self.assertEqual(ws.receive_json()["status"], "invalid")
        self.assertEqual(server.active, 0)

    def test_real_model_error_and_cleanup(self):
        original = server.RocketSimulation
        instances = []
        with tempfile.TemporaryDirectory() as d:
            def create(config, log_dir):
                sim = original(config, log_dir=d)
                instances.append(sim)
                return sim
            with patch.object(server, "RocketSimulation", create):
                with self.client.websocket_connect("/ws") as ws:
                    ws.send_text(json.dumps(CONFIG))
                    response = ws.receive_json()
                    self.assertEqual(response["status"], "error")
                    self.assertIn("invalid model orientation", response["message"])
            self.assertEqual(server.active, 0)
            self.assertEqual(len(instances), 1)
            self.assertIsNone(instances[0].state_file)
            self.assertIsNone(instances[0].telemetry_file)
            self.assertEqual(len(Path(instances[0].state_path).read_text().splitlines()), 1)

    def test_step_limit(self):
        with patch.object(server, "RocketSimulation", FakeSimulation), patch.object(server, "MAX_STEPS", 2):
            with self.client.websocket_connect("/ws") as ws:
                ws.send_text(json.dumps(CONFIG))
                self.assertEqual(ws.receive_json()["status"], "running")
                self.assertEqual(ws.receive_json()["type"], "telemetry")
                self.assertEqual(ws.receive_json()["status"], "limit")
        self.assertTrue(FakeSimulation.instances[-1].closed)
        self.assertEqual(server.active, 0)

    def test_cancel(self):
        with patch.object(server, "RocketSimulation", FakeSimulation):
            with self.client.websocket_connect("/ws") as ws:
                ws.send_text(json.dumps(CONFIG))
                self.assertEqual(ws.receive_json()["status"], "running")
                ws.send_text("stop")
                for _ in range(10):
                    data = ws.receive_json()
                    if data["type"] == "status":
                        self.assertEqual(data["status"], "cancelled")
                        break
                else:
                    self.fail("No cancellation status")
        self.assertTrue(FakeSimulation.instances[-1].closed)

    def test_disconnect_cleanup(self):
        with patch.object(server, "RocketSimulation", FakeSimulation):
            with self.client.websocket_connect("/ws") as ws:
                ws.send_text(json.dumps(CONFIG))
                self.assertEqual(ws.receive_json()["status"], "running")
        self.assertTrue(FakeSimulation.instances[-1].closed)
        self.assertEqual(server.active, 0)

    def test_foreign_origin(self):
        from starlette.websockets import WebSocketDisconnect
        with self.assertRaises(WebSocketDisconnect):
            with self.client.websocket_connect("/ws", headers={"origin": "https://example.com"}):
                pass

    def test_busy(self):
        with patch.object(server, "MAX_ACTIVE", 0):
            with self.client.websocket_connect("/ws") as ws:
                self.assertEqual(ws.receive_json()["status"], "busy")
