"""Replay continuous ADC segments independently (decoder telemetry may arrive much earlier)."""
import argparse
import json
from pathlib import Path
import subprocess

from dashboard.barcode_adc import parse


def segments(packets):
    samples, expected, last_t = [], None, None
    for packet in packets:
        if not packet['topic'].endswith('/barcode/adc'):
            continue
        p = json.loads(packet['payload'])
        raw, dt, dp = parse(p)
        key = (p['stream'], p['seq'], p['dropped'], p['w'], p['b'])
        t = p['t_us']
        if samples and (expected != key or not 0 < (t-last_t) % 2**32 <= 20000 or not p.get('pv')):
            yield cal, samples
            samples = []
        if not p.get('pv') or dp is None:
            expected = None
            continue
        pos = p['p0']
        cal = (p['w'], p['b'])
        for value, ticks, delta in zip(raw, dt, dp):
            t = (t + ticks*p['tick_us']) % 2**32
            pos += delta
            samples.append((t, pos, value))
        last_t, expected = t, (key[0], (key[1]+len(raw)) % 2**32, *key[2:])
    if samples:
        yield cal, samples


def raw_runs(samples, cal, lo, hi):
    # Independent raw hysteresis; no fitted edges, smoothing, or template. Positive polarity capture.
    white, black = cal
    bars, start = [], None
    for _, pos, raw in samples:
        if not lo <= pos <= hi:
            continue
        level = (raw-white)/(black-white)
        # In this capture raw peaks exceed 1.02 and the darkest gap dips to
        # 0.81. These levels are for independent inspection, NOT firmware.
        if start is None and level > .95:
            start = pos
        elif start is not None and level < .85:
            bars.append((start, pos))
            start = None
    return bars


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('capture', type=Path)
    ap.add_argument('replayer', help='compiled testing/integration/barcode_replay.c')
    ap.add_argument('--check-b', action='store_true', help='check the known B export, not an arbitrary capture')
    args = ap.parse_args()
    packets = json.loads(args.capture.read_text())['packets']
    sessions = list(segments(packets))
    for i, (cal, samples) in enumerate(sessions, 1):
        data = '%d %d\n' % cal + ''.join('%d %d %d\n' % row for row in samples)
        lines = subprocess.run([args.replayer], input=data, text=True, capture_output=True, check=True).stdout.splitlines()
        bars = [(int(a), int(b)) for line in lines if line.startswith('bar ') for _, a, b, _ in [line.split()]]
        frames = [line for line in lines if line.startswith('frame ')]
        guesses = [line for line in lines if line.startswith('guess ')]
        print(f'ADC segment {i}: {len(samples)} samples, {len(bars)} bars, frames: {frames}, guesses: {guesses}')
        if args.check_b:
            assert not frames
        if args.check_b and i == len(sessions):
            # Card position from final contiguous robot decoder reports (seq 2..17).
            card = [(a,b) for a,b in bars if 3300 < a < b < 6400]
            independent = raw_runs(samples, cal, 3200, 6500)
            print('Card edges (firmware replay):', card)
            print('Card edges (raw ADC hysteresis):', independent)
            reports = []
            for pkt in packets:
                if not pkt['topic'].endswith('/barcode/decoder'):
                    continue
                q = json.loads(pkt['payload'])
                if q['stream'] == 0:
                    reports.extend((q['seq']+j,a,b) for j,(a,b,_) in enumerate(q['bars']) if 3300 < a < b < 6400)
            assert [seq for seq,_,_ in reports] == list(range(2,18))
            assert len(card) == len(independent) == 16
            assert all(max(abs(a-c), abs(b-d)) <= 4 for (a,b),(_,c,d) in zip(card, reports))
            assert all(max(abs(a-c), abs(b-d)) < 40 for (a,b),(c,d) in zip(card, independent))
    if args.check_b:
        assert len(sessions) == 4


if __name__ == '__main__':
    main()
