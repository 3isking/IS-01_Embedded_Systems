import http.client
import json
import socket
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "dashboard"))
from dashboard import Hub, ThreadingHTTPServer, _packet, _string, _take_packet, make_handler, message, mqtt_loop
from junction_test import COMMAND_TOPIC, TELEMETRY_TOPIC, JunctionTest


def telemetry(**overrides):
    return json.dumps(dict({"manual": [0xde, 0, 0], "t": 1000, "mode": 2, "stop": 0,
                            "line": {"st": 1}, "range": {"st": 1}, "odo": {"valid": 1}},
                           **overrides)).encode()


class JunctionDashboardTests(unittest.TestCase):
    def setUp(self):
        self.manual = JunctionTest()
        self.hub = Hub()
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(self.hub, self.manual))
        self.port = self.server.server_port
        self.worker = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.05})
        self.worker.start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.worker.join()

    def http(self, method, body=None, **headers):
        with_connection = http.client.HTTPConnection("127.0.0.1", self.port, timeout=2)
        try:
            with_connection.request(method, "/junction-test", body=body, headers=headers)
            r = with_connection.getresponse()
            return r.status, json.loads(r.read())
        finally:
            with_connection.close()

    def post(self, action, **overrides):
        headers = {"Origin": f"http://127.0.0.1:{self.port}", "X-Junction-Key": self.manual.key,
                   "Content-Type": "application/json"}
        headers.update(overrides)
        return self.http("POST", json.dumps({"action": action}), **headers)

    def test_authorization_and_readiness(self):
        self.assertEqual(self.http("GET"), (200, {"enabled": True, "key": self.manual.key}))
        self.assertEqual(self.http("GET", Host="other.test")[0], 403)
        self.assertEqual(self.post("LEFT", Origin="http://other.test")[0], 403)
        self.assertEqual(self.post("LEFT", **{"X-Junction-Key": "invalid"})[0], 403)
        self.assertEqual(self.post("SPIN")[0], 400)
        self.assertEqual(self.post(["LEFT"])[0], 400)
        self.assertEqual(self.post("LEFT")[0], 409)  # no broker
        self.hub.publish({"type": "broker", "state": "connected"})
        self.hub.publish(dict(message(TELEMETRY_TOPIC, telemetry()), retained=True))
        self.assertEqual(self.post("LEFT")[0], 409)  # retained is not live
        self.hub.publish(message(TELEMETRY_TOPIC, telemetry(mode=4)))
        self.assertEqual(self.post("LEFT")[0], 409)  # obstacle hold
        self.hub.publish(message(TELEMETRY_TOPIC, telemetry(manual=[0, 0, 0])))
        self.assertEqual(self.post("LEFT")[0], 409)  # locked firmware
        self.hub.publish(message(TELEMETRY_TOPIC, telemetry()))
        with self.hub.lock:
            self.hub.junction_rx -= 2
        self.assertEqual(self.post("LEFT")[0], 409)  # stale
        self.assertIsNone(self.manual.take())

    def test_live_publish(self):
        # Drive the real dashboard worker with a local broker fixture. Never
        # point an automated test at the robot or a shared broker.
        with socket.socket() as broker:
            broker.bind(("127.0.0.1", 0))
            broker.listen()
            broker.settimeout(2)
            args = SimpleNamespace(broker="127.0.0.1", port=broker.getsockname()[1],
                                   username="fixture", password="fixture", topic=["robot/#"])
            threading.Thread(target=mqtt_loop, args=(self.hub, args, self.manual), daemon=True).start()
            conn, _ = broker.accept()
            with conn:
                conn.settimeout(2)
                buffer = bytearray()

                def packet():
                    while (value := _take_packet(buffer)) is None:
                        chunk = conn.recv(4096)
                        self.assertTrue(chunk)
                        buffer.extend(chunk)
                    return value

                self.assertEqual(packet()[0], 1)  # CONNECT
                self.assertEqual(packet()[0], 8)  # SUBSCRIBE
                conn.sendall(b"\x20\x02\x00\x00" + _packet(0x30, _string(TELEMETRY_TOPIC) + telemetry()))
                deadline = time.monotonic() + 2
                while time.monotonic() < deadline:
                    with self.hub.lock:
                        if self.hub.junction_payload is not None:
                            break
                    time.sleep(0.01)
                code, receipt = self.post("RIGHT")
                self.assertEqual(code, 202, receipt)
                kind, flags, frame = packet()
                self.assertEqual((kind, flags), (3, 0))  # QoS 0, never retained
                self.assertEqual(receipt["session"], 0xde)
                self.assertEqual(frame, _string(COMMAND_TOPIC) + f"000000de000003e8{receipt['id']:08x}2".encode())


if __name__ == "__main__":
    unittest.main()
