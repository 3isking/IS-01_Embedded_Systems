"""Host-only tests: python3 testing/integration/test_dashboard_decoder.py.

The dashboard is a display-only frontend: it shows what the robot decoded
(robot/IS01/barcode/decoder) and can send nothing to the robot. Its MQTT
client is run against a fake broker to prove it only connects, subscribes
and pings, and its web server is checked to accept no POST at all."""
import json
from pathlib import Path
import socket
import sys
import threading
import types
import unittest
import urllib.error
import urllib.request

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "dashboard"))
import dashboard
from barcode_decoder import DecoderView, parse
from dashboard import DemoBarcode, Hub, make_handler, message

TOPIC = "robot/IS01/barcode/decoder"
# Exactly what telemetry.c's format_barcode_decode_json emits (see
# test_telemetry_pipeline.c): every field at its widest, then the short forms.
WIDEST = ('{"v":1,"stream":4294967295,"seq":4294967295,"lost":4294967295,"swing":-32768,"bars":[' +
          ",".join(["[-2147483648,-2147483648,-32768]"] * 8) +
          '],"frame":{"seq":4294967295,"char":"R","dir":-1,"fit":"peaks","err":65535,'
          '"narrow16":-2147483648,"wide16":-2147483648,"start":-2147483648,"end":-2147483648}}')
BARS = '{"v":1,"stream":0,"seq":7,"lost":0,"swing":30,"bars":[[100,140,512]]}'
FRAME = ('{"v":1,"stream":0,"seq":8,"lost":0,"swing":30,"bars":[],"frame":{"seq":1,"char":"L",'
         '"dir":1,"fit":"edges","err":120,"narrow16":600,"wide16":1500,"start":10,"end":900}}')


def decoder_message(seq, bars, frame=None, stream=0):
    out = {"v": 1, "stream": stream, "seq": seq, "lost": 0, "swing": 30, "bars": bars}
    if frame:
        out["frame"] = frame
    return out


class DecoderViewTests(unittest.TestCase):
    def test_firmware_messages(self):
        self.assertEqual(len(WIDEST), 505)       # TELEM_BARCODE_DECODE_JSON_MAX is 512
        bars, frame = parse(json.loads(WIDEST))
        self.assertEqual((len(bars), frame["char"], frame["fit"]), (8, "R", "peaks"))
        view = DecoderView()
        result = view.feed(json.loads(BARS), now=100.0)
        self.assertEqual(result["bars"], [[round(40 * 34.1245), 512, 7]])
        self.assertEqual(result["frames"], [])
        result = view.feed(json.loads(FRAME), now=101.0)
        self.assertEqual(result["frames"], [{
            "char": "L", "direction": "forward", "fit": "edges", "error": 0.12,
            "narrow_mm": 1.28, "wide_mm": 3.2, "length_mm": 30.4, "rx": 101.0, "ago_s": 0.0}])
        self.assertIn("only displays", result["notice"])
        self.assertEqual(view.snapshot(now=104.5)["frames"][0]["ago_s"], 3.5)

    def test_advisory_guess_on_reported_17_bar_pass(self):
        # Actual bar telemetry from barcode-I-17bars-snapshot.json; no frame.
        bars = [[911,924,382],[958,999,850],[1035,1075,827],[1213,1224,177],
                [1298,1302,304],[1336,1341,329],[1369,1399,802],[1459,1464,202],
                [1495,1523,756],[1659,1665,246],[1700,1704,243],[1740,1769,779],
                [1800,1831,825],[1858,1863,363],[1910,1935,548],[1970,1987,478],
                [1995,2014,518]]
        view = DecoderView()
        for i in range(0, len(bars), 8):
            d = view.feed(decoder_message(i, bars[i:i+8]))
        self.assertEqual(d['frames'], [])
        self.assertIsNone(d['guess'])  # bars alone must never cause a dashboard read
        guess = {'char':'X', 'dir':1, 'runner':'Y', 'cost':236, 'delta':53}
        result = view.feed(dict(decoder_message(17, []), guess=guess))
        self.assertEqual(result['guess'], guess)
        self.assertEqual(result['frames'], [])
        self.assertIsNone(view.feed(decoder_message(17, bars[:1]))['guess'])

    def test_invalid_messages_are_ignored_not_trusted(self):
        view = DecoderView()
        view.feed(json.loads(FRAME), now=1.0)
        good = json.loads(BARS)
        frame = json.loads(FRAME)["frame"]
        bad = [None, [], {}, dict(good, v=2), dict(good, seq=-1), dict(good, swing=40000),
               dict(good, bars=[[1, 2]]), dict(good, bars=[[1, 2, 3]] * 9), dict(good, bars=[[1.5, 2, 3]]),
               dict(good, bars=[]), dict(good, frame=dict(frame, char="RR")),
               dict(good, frame=dict(frame, dir=0)), dict(good, frame=dict(frame, fit="guess")),
               dict(good, frame=dict(frame, err=-1)), dict(good, frame=dict(frame, start=2 ** 31))]
        for packet in bad:
            with self.subTest(packet=packet):
                result = view.feed(packet, now=2.0)
                self.assertIn("Ignored", result["notice"])
                self.assertEqual([f["char"] for f in result["frames"]], ["L"])
                self.assertEqual(result["bars"], [])

    def test_order_duplicates_gaps_and_reboots(self):
        view = DecoderView()
        view.feed(decoder_message(0, [[0, 30, 500], [60, 90, 900]]), now=1.0)
        result = view.feed(decoder_message(0, [[0, 30, 500], [60, 90, 900]]), now=1.1)
        self.assertEqual([b[2] for b in result["bars"]], [0, 1])          # duplicate delivery
        result = view.feed(decoder_message(5, [[200, 230, 500]], stream=137), now=1.2)
        self.assertIn("not received", result["notice"])
        self.assertEqual([b[2] for b in result["bars"]], [0, 1, 5])
        result = view.feed(decoder_message(0, [[10, 40, 600]]), now=1.3)    # robot rebooted
        self.assertEqual([b[2] for b in result["bars"]], [0])
        letters = "ABCDEFGHIJKLMNOP"
        for k, ch in enumerate(letters):
            f = {"seq": k, "char": ch, "dir": 1 if k % 2 == 0 else -1, "fit": "edges", "err": 100,
                 "narrow16": 600, "wide16": 1500, "start": 0, "end": 900}
            result = view.feed(decoder_message(1, [], f), now=2.0 + k)
        self.assertEqual([f["char"] for f in result["frames"]], list(reversed(letters))[:12])
        self.assertEqual(result["frames"][0]["direction"], "backward")

    def test_hub_draws_robot_bars_on_the_trace_and_replays(self):
        hub, demo = Hub(), DemoBarcode()
        live = hub.attach()
        live.get_nowait()    # broker state
        frames = []
        for _ in range(160):    # 32 s of demo data
            for topic, packet in demo.tick():
                hub.publish(message("robot/IS01" + topic, json.dumps(packet).encode()))
                if packet.get("frame"):
                    frames.append((packet["frame"]["char"], packet["frame"]["dir"]))
        self.assertGreaterEqual(len(frames), 4)
        self.assertEqual(frames[:4], [("A", 1), ("B", -1), ("C", 1), ("D", -1)])
        self.assertEqual(len(hub.recent), 0)    # barcode snapshots replay as the newest only
        adc = hub.last_barcodes["robot/IS01/barcode/adc"]["adc"]
        self.assertTrue(adc["positions"])
        self.assertGreaterEqual(len(adc["bars"]), 15)     # robot bars inside the 16 s trace
        decoded = hub.last_barcodes[TOPIC]["decoder"]
        self.assertEqual((decoded["frames"][0]["char"], decoded["frames"][0]["direction"]),
                         (frames[-1][0], "forward" if frames[-1][1] > 0 else "backward"))
        kinds = set()
        while not live.empty():
            m = live.get_nowait()
            kinds.add(next(k for k in ("adc", "barcode", "decoder", "payload") if k in m))
            self.assertLess(len(json.dumps(m)), 60_000)
        self.assertTrue({"adc", "barcode", "decoder"} <= kinds)
        late = hub.attach()
        late.get_nowait()
        replay = [late.get_nowait() for _ in range(late.qsize())]
        self.assertTrue(all(m["replay"] for m in replay))
        self.assertEqual({m["topic"].rsplit("/", 1)[1] for m in replay}, {"adc", "raw", "decoder"})
        hub.publish(message(TOPIC, b"not json"))     # kept, with a notice
        self.assertIn("Ignored", hub.last_barcodes[TOPIC]["decoder"]["notice"])
        kept = hub.last_barcodes[TOPIC]["decoder"]["frames"]
        self.assertEqual([(f["char"], f["rx"]) for f in kept], [(f["char"], f["rx"]) for f in decoded["frames"]])


class DisplayOnlyTests(unittest.TestCase):
    def test_web_server_accepts_no_commands(self):
        self.assertFalse(hasattr(make_handler(Hub()), "do_POST"))
        hub = Hub()
        server = dashboard.ThreadingHTTPServer(("127.0.0.1", 0), make_handler(hub))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        base = f"http://127.0.0.1:{server.server_address[1]}"
        try:
            for path in ("/junction-test", "/barcode-routes", "/"):
                request = urllib.request.Request(base + path, data=b'{"action":"LEFT"}', method="POST")
                with self.assertRaises(urllib.error.HTTPError) as error:
                    urllib.request.urlopen(request, timeout=5)
                self.assertEqual(error.exception.code, 501, path)
                error.exception.close()
            with self.assertRaises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(base + "/junction-test", timeout=5)
            self.assertEqual(error.exception.code, 404)
            error.exception.close()
            with urllib.request.urlopen(base + "/", timeout=5) as page:
                html = page.read().decode()
            self.assertNotIn("junction-test", html)
            self.assertNotRegex(html, r"(?i)manual")     # no leftover manual-control code
            self.assertNotIn('method: "POST"', html)
            self.assertIn("decoded on the robot", html)
            self.assertIn('href="/barcode-capture.json" download=', html)
            for _ in range(256):
                hub.publish(message(TOPIC, BARS.encode()))
            adc = message("robot/IS01/barcode/adc", b'{"v":2,"pv":1,"p0":42}')
            hub.publish(adc)
            hub.publish(message("robot/IS01/log", b"not a barcode packet"))
            with urllib.request.urlopen(base + "/barcode-capture.json", timeout=5) as capture:
                packets = json.load(capture)["packets"]
            self.assertEqual(len(packets), 256)
            self.assertEqual(packets[-2]["payload"], BARS)
            self.assertEqual(packets[-1], adc)
        finally:
            server.shutdown()
            server.server_close()

    def test_mqtt_client_only_subscribes(self):
        """A fake broker: CONNACK, SUBACK, then the robot's messages. Every
        packet the dashboard sends is recorded; none may be a PUBLISH."""
        listener = socket.create_server(("127.0.0.1", 0))
        sent, done = [], threading.Event()

        def broker():
            conn, _ = listener.accept()
            conn.settimeout(5)
            buffer = bytearray()

            def take(count):
                while len(buffer) < count:
                    buffer.extend(conn.recv(4096))
                out = bytes(buffer[:count])
                del buffer[:count]
                return out

            def packet():
                first = take(1)[0]
                length, shift = 0, 0
                while True:
                    byte = take(1)[0]
                    length |= (byte & 0x7f) << shift
                    shift += 7
                    if not byte & 0x80:
                        break
                return first, take(length)

            try:
                for _ in range(2):              # CONNECT, SUBSCRIBE
                    sent.append(packet())
                conn.sendall(b"\x20\x02\x00\x00")                 # CONNACK accepted
                conn.sendall(b"\x90\x03\x00\x01\x00")             # SUBACK
                payload = FRAME.encode()
                topic = TOPIC.encode()
                body = len(topic).to_bytes(2, "big") + topic + payload
                conn.sendall(dashboard._packet(0x30, body))       # robot -> dashboard
                conn.settimeout(1.5)
                try:
                    while True:
                        sent.append(packet())
                except (socket.timeout, OSError):
                    pass
            finally:
                done.set()
                conn.close()

        threading.Thread(target=broker, daemon=True).start()
        hub = Hub()
        args = types.SimpleNamespace(broker="127.0.0.1", port=listener.getsockname()[1],
                                     username=None, password=None, topic=["robot/#"])
        threading.Thread(target=dashboard.mqtt_loop, args=(hub, args), daemon=True).start()
        self.assertTrue(done.wait(10))
        listener.close()
        kinds = [first for first, _ in sent]
        self.assertEqual(kinds[:2], [0x10, 0x82])
        self.assertTrue(set(kinds) <= {0x10, 0x82, 0xc0}, [hex(k) for k in kinds])  # never 0x3X
        self.assertIn(b"robot/#", sent[1][1])
        for _ in range(50):
            if TOPIC in hub.last_barcodes:
                break
            threading.Event().wait(0.05)
        self.assertEqual(hub.last_barcodes[TOPIC]["decoder"]["frames"][0]["char"], "L")
        source = Path(dashboard.__file__).read_text()
        self.assertNotIn("do_POST", source)
        self.assertNotIn("_packet(0x3", source)      # no PUBLISH is ever built


if __name__ == "__main__":
    unittest.main()
