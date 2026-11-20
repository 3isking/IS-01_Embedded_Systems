"""One-shot test instructions for the firmware's opt-in MQTT downlink."""
import json
import queue
import secrets
import time

TELEMETRY_TOPIC = "robot/IS01/telemetry"
COMMAND_TOPIC = "is01-test/IS01/junction"
ACTIONS = {"CLEAR": 0, "LEFT": 1, "RIGHT": 2, "AROUND": 3, "FORWARD": 4}
LIVE_MAX_S = 0.8   # Pico rejects requests > 1.5 s after the referenced sample
SEND_MAX_S = 0.4   # never retry across a reconnect


def uint32(value):
    return type(value) is int and 0 <= value <= 0xffffffff


class JunctionTest:
    def __init__(self):
        self.key = secrets.token_urlsafe(24)  # same-origin HTTP, not an MQTT credential
        self.outbox = queue.Queue(1)

    def queue_action(self, action, payload, age):
        if age > LIVE_MAX_S or payload is None:
            raise ValueError("Waiting for fresh robot telemetry")
        try:
            status = json.loads(payload)
            session, _, _ = status["manual"]
            stamp = status["t"]
            ready = (status["mode"] == 2 and status["stop"] == 0 and
                     status["line"]["st"] == 1 and status["range"]["st"] == 1 and
                     status["odo"]["valid"] == 1)
        except (KeyError, TypeError, ValueError):
            raise ValueError("Waiting for junction-test firmware status") from None
        if not uint32(session) or not session or not uint32(stamp):
            raise ValueError("Pico test downlink is not enabled or subscribed")
        if not ready:
            raise ValueError("Robot is not following a clear line")
        request_id = secrets.randbelow(0xffffffff) + 1
        body = f"{session:08x}{stamp:08x}{request_id:08x}{ACTIONS[action]}".encode("ascii")
        try:
            self.outbox.put_nowait((time.monotonic() + SEND_MAX_S, body))
        except queue.Full:
            raise ValueError("A request is already waiting to be sent") from None
        return {"id": request_id, "session": session}

    def take(self):
        try:
            deadline, body = self.outbox.get_nowait()
        except queue.Empty:
            return None
        return body if time.monotonic() < deadline else None

    def discard(self):
        self.take()
