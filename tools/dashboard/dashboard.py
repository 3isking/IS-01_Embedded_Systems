#!/usr/bin/env python3
"""IS-01 robot health dashboard.

Subscribes to the robot's MQTT topics on the laptop's Mosquitto broker and
serves a live web page. Python standard library only: nothing to install, and
it works on a network with no internet access.

    python tools/dashboard/dashboard.py            # broker on this laptop
    python tools/dashboard/dashboard.py --demo     # fake robot, no broker needed

Then open http://localhost:8080

A frontend only: it subscribes and displays, and never publishes anything, so
it cannot change what the robot does. Barcodes are decoded on the robot
(app_program/subsystem3/barcode_decode.h); the robot works without this page.
"""
import argparse
from collections import deque
import json
import math
import os
import queue
import random
import socket
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from barcode import PATTERNS, RunTracker
from barcode_adc import AdcTracker, stop_go_scan
from barcode_decoder import DecoderView
from route_cards import route_config

HERE = os.path.dirname(os.path.abspath(__file__))
REPLAY = 400            # recent messages replayed to a browser that connects late


def _robot(topic):
    """robot/IS01/barcode/adc -> robot/IS01"""
    return topic.rsplit("/barcode/", 1)[0]


class Hub:
    """Fans messages out to every connected browser (Server-Sent Events)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.clients = []
        self.recent = []
        self.last_status = None     # latest telemetry packet, always replayed
        self.adc, self.runs, self.decoders = {}, {}, {}
        self.last_barcodes = {}     # newest display message per barcode topic
        self.scan_packets = deque(maxlen=256)  # originals, before plotting/decimation; download only
        self.broker = {"type": "broker", "state": "connecting", "detail": ""}

    def _adc_message(self, robot, base):
        """The ADC trace with the robot's own bars drawn on it."""
        tracker, decoder = self.adc.get(robot), self.decoders.get(robot)
        snapshot = tracker.snapshot(decoder.bars if decoder else ())
        return dict(base, payload="", adc=snapshot)

    def _barcode(self, message):
        topic = message["topic"]
        robot = _robot(topic)
        if topic.endswith(("/barcode/adc", "/barcode/decoder")) and len(message["payload"]) <= 2048:
            self.scan_packets.append(message)  # both firmware packet types fit in 512 bytes
        try:
            packet = json.loads(message["payload"])
        except (ValueError, TypeError):
            packet = {}
        out = []
        if topic.endswith("/barcode/adc"):
            self.adc.setdefault(robot, AdcTracker()).feed(packet)
            out.append(self._adc_message(robot, message))
        elif topic.endswith("/barcode/raw"):
            out.append(dict(message, barcode=self.runs.setdefault(robot, RunTracker()).feed(packet)))
        else:   # /barcode/decoder
            view = self.decoders.setdefault(robot, DecoderView())
            out.append(dict(message, payload="", decoder=view.feed(packet, message["rx"])))
            adc_topic = robot + "/barcode/adc"
            if robot in self.adc and adc_topic in self.last_barcodes:
                out.append(self._adc_message(robot, self.last_barcodes[adc_topic]))
        for m in out:
            self.last_barcodes[m["topic"]] = m
        return out

    def publish(self, message):
        with self.lock:
            out = [message]
            if message["type"] == "broker":
                self.broker = message
            elif message.get("topic", "").endswith(("/barcode/raw", "/barcode/adc", "/barcode/decoder")):
                out = self._barcode(message)
            elif message.get("topic", "").endswith("/telemetry"):
                self.last_status = message
            else:
                self.recent.append(message)
                del self.recent[:-REPLAY]
            for m in out:
                for q in self.clients:
                    try:
                        q.put_nowait(m)
                    except queue.Full:
                        pass            # slow browser: drop, never block MQTT

    def attach(self):
        q = queue.Queue(maxsize=2000)
        with self.lock:
            q.put(self.broker)
            for m in self.recent:
                q.put(dict(m, replay=True))
            if self.last_status:
                q.put(dict(self.last_status, replay=True))
            for m in self.last_barcodes.values():
                q.put(dict(m, replay=True))
            self.clients.append(q)
        return q

    def detach(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)


def message(topic, payload):
    return {"type": "mqtt", "topic": topic, "rx": time.time(),
            "payload": payload.decode("utf-8", "replace")}


# ---------------------------------------------------------------- MQTT 3.1.1
# Subscribe only. No PUBLISH packet is ever built here.

def _string(text):
    data = text.encode()
    return struct.pack(">H", len(data)) + data


def _packet(first_byte, body):
    length, out = len(body), bytearray([first_byte])
    while True:
        digit, length = length % 128, length // 128
        out.append(digit | (0x80 if length else 0))
        if not length:
            return bytes(out) + body


def _take_packet(buffer):
    """Remove and return one whole (type, flags, body) from buffer, or None."""
    if len(buffer) < 2:
        return None
    length, shift, i = 0, 0, 1
    while True:
        if i >= len(buffer):
            return None
        byte = buffer[i]
        length |= (byte & 0x7F) << shift
        shift += 7
        i += 1
        if not byte & 0x80:
            break
        if shift > 21:
            raise ValueError("bad MQTT remaining length")
    if len(buffer) < i + length:
        return None
    first, body = buffer[0], bytes(buffer[i:i + length])
    del buffer[:i + length]
    return first >> 4, first & 0x0F, body


def mqtt_loop(hub, args):
    keepalive = 30
    while True:
        sock = None
        try:
            hub.publish({"type": "broker", "state": "connecting",
                         "detail": f"{args.broker}:{args.port}"})
            sock = socket.create_connection((args.broker, args.port), timeout=5)
            flags, body = 0x02, _string(f"is01-dashboard-{os.getpid()}")
            if args.username:
                flags |= 0x80
                body += _string(args.username)
                if args.password:
                    flags |= 0x40
                    body += _string(args.password)
            sock.sendall(_packet(0x10, _string("MQTT") + bytes([4, flags]) +
                                 struct.pack(">H", keepalive) + body))
            subscribe = struct.pack(">H", 1)
            for topic in args.topic:
                subscribe += _string(topic) + b"\x00"       # QoS 0
            sock.sendall(_packet(0x82, subscribe))
            sock.settimeout(1.0)
            buffer, last_ping, last_rx = bytearray(), time.time(), time.time()
            while True:
                try:
                    chunk = sock.recv(4096)
                    if not chunk:
                        raise ConnectionError("broker closed the connection")
                    buffer += chunk
                    last_rx = time.time()
                except socket.timeout:
                    pass
                while True:
                    packet = _take_packet(buffer)
                    if packet is None:
                        break
                    kind, pflags, data = packet
                    if kind == 2:                           # CONNACK
                        if data[1] != 0:
                            raise ConnectionError(f"broker refused (code {data[1]})")
                        hub.publish({"type": "broker", "state": "connected",
                                     "detail": f"{args.broker}:{args.port}"})
                    elif kind == 3:                         # PUBLISH
                        n = struct.unpack(">H", data[:2])[0]
                        topic = data[2:2 + n].decode("utf-8", "replace")
                        start = 2 + n + (2 if pflags & 0x06 else 0)
                        received = message(topic, data[start:])
                        if pflags & 1:
                            received["retained"] = True
                        hub.publish(received)
                now = time.time()
                if now - last_ping >= keepalive / 2:
                    sock.sendall(b"\xc0\x00")               # PINGREQ
                    last_ping = now
                if now - last_rx > keepalive * 2:
                    raise ConnectionError("broker silent")
        except (OSError, ValueError, IndexError, struct.error) as error:
            hub.publish({"type": "broker", "state": "down", "detail": str(error)})
            time.sleep(2)
        finally:
            if sock:
                try:
                    sock.close()
                except OSError:
                    pass


# ----------------------------------------------------------------- demo data

class DemoBarcode:
    """A pretend robot crossing capital letters (*A*, *B* backward, *C*, ...),
    blurred as on the robot (narrow bars only reach ~53% of black) and moving
    stop-go as it does at low duty. Each 200 ms tick gives one raw-ADC packet
    with encoder positions, the runs the firmware's 550/500 thresholds make
    from the same samples, and the decoder messages the robot would publish:
    this pretend robot knows where it laid each bar, so it reports those."""

    NARROW, WIDE, SIGMA = 38, 96, 26

    def __init__(self):
        self.rng = random.Random(1)
        self.levels, self.positions, self.letter, self.pos = [], [], 0, 0
        self.t = self.seq = self.run_seq = 0
        self.black, self.edge, self.runs = False, None, []
        self.pending_bars, self.pending_frames = [], []
        self.bar_seq = self.frame_seq = 0

    def _queue_letter(self):
        ch = "ABCDEFGHIJKLMNOPQRSTUVWXYZ"[self.letter % 26]
        bits = PATTERNS["*"] + [0] + PATTERNS[ch] + [0] + PATTERNS["*"]
        backward = self.letter % 2 == 1
        if backward:
            bits = bits[::-1]
        self.letter += 1
        levels, positions, edges = stop_go_scan(bits, self.rng, narrow=self.NARROW, wide=self.WIDE,
                                                sigma=self.SIGMA, quiet=800)
        start = self.pos
        self.levels += levels
        self.positions += [start + p for p in positions]
        self.pos = self.positions[-1] + 3
        phi = lambda z: 0.5 * (1 + math.erf(z / math.sqrt(2)))
        for a, b in edges:
            centre = (a + b) / 2
            peak = sum(phi((y - centre) / self.SIGMA) - phi((x - centre) / self.SIGMA) for x, y in edges)
            self.pending_bars.append((start + round(a), start + round(b), round(1000 * peak)))
        self.pending_frames.append({
            "char": ch, "dir": -1 if backward else 1, "fit": "peaks",
            "err": self.rng.randint(80, 140), "narrow16": 16 * self.NARROW, "wide16": 16 * self.WIDE,
            "start": start + round(edges[0][0]), "end": start + round(edges[-1][1]),
            "ready": start + round(edges[-1][1]) + 3 * self.NARROW})

    def _decoder_messages(self, reached):
        out = []
        while self.pending_bars and self.pending_bars[0][1] <= reached:
            ready = []
            while self.pending_bars and self.pending_bars[0][1] <= reached and len(ready) < 8:
                ready.append(list(self.pending_bars.pop(0)))
            msg = {"v": 1, "stream": 0, "seq": self.bar_seq, "lost": 0, "swing": 30, "bars": ready}
            self.bar_seq += len(ready)
            out.append(msg)
        if self.pending_frames and self.pending_frames[0]["ready"] <= reached:
            frame = self.pending_frames.pop(0)
            del frame["ready"]
            self.frame_seq += 1
            out.append({"v": 1, "stream": 0, "seq": self.bar_seq, "lost": 0, "swing": 30, "bars": [],
                        "frame": dict(frame, seq=self.frame_seq)})
        return [("/barcode/decoder", m) for m in out]

    def tick(self):
        while len(self.levels) < 50:
            self._queue_letter()
        moves = [0] + [b - a for a, b in zip(self.positions[:50], self.positions[1:50])]
        p0, reached = self.positions[0], self.positions[49]
        del self.positions[:50]
        raws, steps, first = [], [], None
        for level in self.levels[:50]:
            step = 80 + self.rng.randint(-3, 3)         # 4 ms in 50 us ticks
            self.t += step * 50
            steps.append(0 if first is None else step)
            first = self.t if first is None else first
            raw = min(4095, max(0, round(210 + 3090 * (level + self.rng.gauss(0, .015)))))
            raws.append(raw)
            norm = (raw - 210) * 1000 // 3090
            black = True if norm >= 550 else False if norm <= 500 else self.black
            if black != self.black:
                if self.edge is not None:               # first partial run discarded
                    self.runs.append((self.black, self.t - self.edge))
                self.edge, self.black = self.t, black
        del self.levels[:50]
        out = [("/barcode/adc", {"v": 2, "stream": 0, "seq": self.seq & 0xffffffff, "dropped": 0,
                                 "t_us": first & 0xffffffff, "tick_us": 50, "w": 210, "b": 3300,
                                 "p0": p0, "pv": 1,
                                 "raw": "".join(f"{v:03x}" for v in raws),
                                 "dt": "".join(f"{s:02x}" for s in steps),
                                 "dp": "".join(f"{m & 0xff:02x}" for m in moves)})]
        self.seq += 50
        while self.runs:
            batch, self.runs = self.runs[:12], self.runs[12:]
            out.append(("/barcode/raw", {
                "v": 1, "stream": 0, "seq": self.run_seq & 0xffffffff, "dropped": 0,
                "t_us": self.t & 0xffffffff, "us": [us for _, us in batch],
                "black": sum(1 << i for i, (b, _) in enumerate(batch) if b)}))
            self.run_seq += len(batch)
        return out + self._decoder_messages(reached)


def demo_loop(hub, base):
    """A pretend robot so the page can be checked without hardware."""
    hub.publish({"type": "broker", "state": "connected", "detail": "DEMO DATA - not the robot"})
    seq, boot, mm, glitch = 0, time.time(), 0, 0
    barcode = DemoBarcode()
    route_char = 0
    while True:
        t = int((time.time() - boot) * 1000)
        cycle = (t // 1000) % 40
        mode, rng_cm, rng_st, stop, duty = 2, 120, 1, 0, [16, 17]
        if 20 <= cycle < 23:
            mode, rng_cm, rng_st, duty = 4, 22, 2, [0, 0]
        elif 23 <= cycle < 30:
            mode, rng_cm, duty = 6, 80, [16, 16]
        elif 34 <= cycle < 36:
            mode, stop, duty = 5, 2, [0, 0]
        speed = 110 + random.randint(-8, 8) if duty[0] else 0
        mm += speed // 5
        for topic, packet in barcode.tick():
            hub.publish(message(base + topic, json.dumps(packet).encode()))
            if packet.get("frame"):
                route_char = ord(packet["frame"]["char"])
        status = {"seq": seq, "t": t, "mode": mode, "fault": stop, "stop": stop,
                  "line": {"st": 1, "err": int(300 * math.sin(t / 900)), "age": 2},
                  "range": {"cm": rng_cm + random.randint(-2, 2), "st": rng_st, "age": 40,
                            "width_cm": 15 if t >= 23000 else -1, "clipped": 0},
                  "duty": duty, "odo": {"valid": 0 if stop else 1, "mm": mm, "mm_s": speed},
                  "hump": {"st": 5 if t >= 15000 else 1, "flags": 13 if t >= 15000 else 9,
                           "pitch": int(40 * math.sin(t / 3000)), "h": 0,
                           "peak": 12 if t >= 15000 else 0, "max": 12 if t >= 15000 else 0},
                  "ctl": {"gap_max": 12, "miss": 0, "encoder_fb": 1}, "drop": 0,
                  "route": [route_char, 0, 0, 0]}
        hub.publish(message(base + "/telemetry", json.dumps(status).encode()))
        if seq % 5 == 0:
            glitch += random.random() < 0.3
            hub.publish(message(base + "/log", (
                f"ODO: left={mm * 14} right={mm * 14} distance={mm} mm speed={speed} mm/s "
                f"yaw=0 mdeg valid=1 invalid=0/0 glitch=0/{glitch}\n").encode()))
        if cycle == 20 and seq % 5 == 0:
            hub.publish(message(base + "/event", json.dumps(
                {"t": t, "src": "ultra", "evt": "side", "v": 1}).encode()))
            hub.publish(message(base + "/log",
                                b"DECISION: obstacle #1 -> LEFT (only side with room) | clear L 510 R 10 cm, need 25 | shift 18 cm\n"))
        if cycle == 34 and seq % 5 == 0:
            hub.publish(message(base + "/log",
                                b"MOTOR: encoder feedback stop reason=1 (1 invalid, 2 stall, 3 wrong direction)\n"))
        seq += 1
        time.sleep(0.2)


# ---------------------------------------------------------------------- HTTP
# GET only: the page, the route map (read from config/barcode_routes.def) and
# the event stream. No handler accepts POST, so nothing can reach the robot.

def make_handler(hub):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def json_response(self, status, data):
            payload = json.dumps(data).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(payload)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                with open(os.path.join(HERE, "index.html"), "rb") as f:
                    page = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(page)
            elif self.path == "/barcode-capture.json":
                with hub.lock:
                    packets = list(hub.scan_packets)
                self.json_response(200, {"version": 1, "packets": packets})
            elif self.path == "/barcode-routes":
                try:
                    data, status = route_config(), 200
                except (OSError, ValueError) as error:
                    data, status = {"error": str(error)}, 500
                self.json_response(status, data)
            elif self.path == "/events":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                q = hub.attach()
                try:
                    while True:
                        try:
                            data = "data: " + json.dumps(q.get(timeout=10)) + "\n\n"
                        except queue.Empty:
                            data = ": keepalive\n\n"
                        self.wfile.write(data.encode())
                        self.wfile.flush()
                except OSError:
                    pass
                finally:
                    hub.detach(q)
            else:
                self.send_error(404)
    return Handler


def main():
    p = argparse.ArgumentParser(description="IS-01 robot health dashboard (display only)")
    p.add_argument("--broker", default="127.0.0.1", help="Mosquitto host (default: this laptop)")
    p.add_argument("--port", type=int, default=1883)
    p.add_argument("--username")
    p.add_argument("--password", default=os.getenv("DASHBOARD_MQTT_PASSWORD"))
    p.add_argument("--topic", action="append",
                   help="topic filter to subscribe to (repeatable, default robot/#)")
    p.add_argument("--http-host", default="127.0.0.1",
                   help="0.0.0.0 lets other devices on the network open the page")
    p.add_argument("--http-port", type=int, default=8080)
    p.add_argument("--demo", action="store_true", help="fake robot data, no broker")
    args = p.parse_args()
    args.topic = args.topic or ["robot/#"]

    hub = Hub()
    worker = (lambda: demo_loop(hub, "robot/IS01")) if args.demo else (lambda: mqtt_loop(hub, args))
    threading.Thread(target=worker, daemon=True).start()
    server = ThreadingHTTPServer((args.http_host, args.http_port), make_handler(hub))
    server.daemon_threads = True
    source = "DEMO data" if args.demo else f"MQTT {args.broker}:{args.port} {args.topic}"
    print(f"Dashboard: http://localhost:{args.http_port}   ({source})   Ctrl+C to stop")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
