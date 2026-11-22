# Brief: make the GP28 barcode decoder work for every letter at every card size

## Goal

The robot decodes Code 39 `*LETTER*` cards itself (`app_program/subsystem3/barcode_decode.h`).
`D` reads reliably. `P` (fixture `testing/integration/fixtures/p_card_gp28.inc` already exists) and now a **`B` card
printed at a different size** don't confirm.

**Don't tune for P, B or any one card size.** The decoder must work for **all 26 letters, both scan directions,
and any card size within a stated supported range** (narrow module and wide:narrow ratio). Every fix must be justified
in general terms (scale-relative, blur-relative, noise-relative) and proven on a test matrix, not on one recording.

## New evidence: the B card at a different size

The raw capture is saved in `testing/integration/fixtures/b_card_capture.json`: the dashboard's "Download recent scan data".
It holds 256 MQTT packets from **several sessions mixed together** (stream/seq restart), on topics
`robot/IS01/barcode/decoder` (bars found by the robot) and `robot/IS01/barcode/adc` (raw GP28 ADC at 250 Hz, with
`dp` = per-sample encoder-position change, `w`/`b` = calibration 210/3300).

The B pass is decoder `stream 0`, `seq 2..17`: **16 bars** between encoder positions 3413 and 6210
(1 unit = left+right count ≈ 34.1 µm, so about 95 mm). Bar widths, then space widths, in encoder units:

```
bars:   56 155 170 63 60 135 169 72 148 52 57 148 81 160 59 77
spaces:   42  60 128 148 49  57 150 53  51 50 53  62 50  52 130
```

- Widths are **cleanly two-valued**: narrow about 52–81 (≈ 1.9 mm), wide about 128–170 (≈ 5.1 mm), ratio about 2.7.
  So bar measurement itself looks healthy at this size.
- But the narrow/wide pattern is **not a valid Code 39 frame**. A `*X*` frame has 15 bars, 29 runs and 9 wide elements.
  This pass has **16 bars, 31 runs and 11 wide elements**. The best template match is `B` read backward, still with
  5 wrong elements, and no single dropped or merged bar fixes it.
- So the decoder can't (and must not) accept it. Before any tuning, the agent must find out **which** of these is true:
  1. The printed card isn't standard Code 39 `*B*` (different symbology or generator, extra character or check digit,
     or non-narrow inter-character gap). **Ask the user to confirm with a phone barcode scanner app what the card decodes as
     and in what symbology.**
  2. Segmentation is wrong: a split bar or a phantom bar inside a wide space. Check against the raw ADC in the same capture.
  3. The packets belong to two different passes. Check stream/seq/time continuity.

Earlier P pass (screenshot only): narrow white gaps in the dense part stayed at about 40–60 % black, so bars merged.
That's a **blur problem**, the opposite failure mode from B. A general fix has to handle both.

## Size-dependence audit (do this first)

The decoder already works in distance and fits the narrow width per frame, which is good. But some limits are
**absolute distances**, which quietly limit the card sizes that work. Check each one, and either derive it from the
measured narrow width or noise, or document the supported range and add a `_Static_assert` or test for it:

| Constant / logic | Absolute value today | Risk |
|---|---|---|
| `BARCODE_GRID_POS` (3 units ≈ 0.1 mm/cell) | fixed | very small modules approach cell size |
| 7-cell binomial smoothing in `bd_push` | ≈ 0.7 mm | blurs small modules more than large ones |
| `BARCODE_RING` (256 cells ≈ 26 mm) | fixed | a wide bar or quiet zone search on a large card can leave the ring → bar treated as tape |
| `BARCODE_FLAT_CELLS` (40 cells ≈ 4 mm) | fixed | last bar closing depends on card size |
| `BARCODE_DARK_GAP_DROP`, `BARCODE_VALLEY_MAX` | fixed % of span | how deep a gap must be to split depends on module vs IR spot size |
| `bd_fit_edges` / `bd_fit_peaks` width bounds (`16..4096` per 1/16 cell, ratio 1.7–4) | fixed | sets min/max narrow width and allowed ratio |
| `BARCODE_QUIET_NARROW` | already relative to narrow | keep |
| Synthetic tests: `scene(text, reverse, 38, 99, 1200)` in `test_barcode_decode.c` | **one size only** | tests prove nothing about other sizes |

## Tasks

1. **Explain the B capture.** Write a small host-side parser, a test helper or a Python script under `tools/` or
   `testing/`, that splits `b_card_capture.json` into continuous passes and reconstructs ADC + position. Replay each pass through
   `barcode_decode_sample()` like `test_recorded_d_card()` does. Report: bars found vs the user's confirmed card content,
   and whether the extra bar or wide elements exist in the raw ADC. If the card isn't valid Code 39 `*B*`, stop and
   tell the user to reprint it. **Don't make the decoder accept it.**
2. **Build a size-and-blur test matrix** in `testing/integration/test_barcode_decode.c`, reusing `scene()`, `drive()` and
   `expect()`. Cover:
   - all 26 letters × forward and backward;
   - narrow module from the smallest card you intend to support to the largest. Ask the user for the printed sizes; as a
     default, cover about 1.0–3.0 mm narrow, i.e. about 30–90 encoder units;
   - wide:narrow ratio 2.0–3.0;
   - IR spot blur from weak to strong, relative to module size (this is what made P's gaps stay dark);
   - noise, stop-go motion and small wheel rock (existing helpers);
   - negative cases at every size: blank paper, tape, partial frames, non-route patterns. **These must never decode.**
   Record the pass rate per cell of the matrix before changing anything. That's the baseline.
3. **Fix generally.** Use the audit above. Prefer making thresholds **relative to the measured narrow width, the local
   peak/valley span or the measured noise** over adding new fixed numbers. Change one thing at a time, re-run the whole
   matrix each time, and keep a comment with the reason for each change. Valid levers include the dark-gap split rule
   and the shorter filter at dark minima (for blur/merges), the flat-cell close rule, ring size versus the largest
   supported wide bar, and fit bounds versus the supported ratio range.
4. **Keep all recorded fixtures as regression tests:** `d_card_gp28.inc` (must still read `D`), `p_card_gp28.inc`, the thin-ink
   test, and the B passes. The B passes are a positive test only if the card is confirmed valid; otherwise they're a negative test.
5. **Run the full suites:**
   ```sh
   bash tools/test_barcode.sh
   bash tools/test_robot.sh
   ```
6. **State the supported envelope** (narrow-module range, ratio range, minimum quiet zone, maximum scan speed) in
   `docs/BARCODE_DEBUG.md`, with a short changelog of the constants changed and why. If some sizes can't be resolved
   optically (a gap dip within noise of the peaks), say so and give the minimum printable module instead of over-tuning.

## Constraints

- Integer arithmetic only in the decoder (2 ms line task), no `<string.h>`, and keep or extend the `_Static_assert`s.
- Never hard-code a letter, card size or recording-specific width. Never accept a frame that isn't an exact Code 39
  `*LETTER*` template. Stars, both-direction fits and quiet margins stay mandatory.
- Don't change GP26/GP27 steering. GP26 is physically on the robot's **right**; GP28 is barcode-only.
- In Bash, don't prefix commands with `cd <dir> &&`. Use relative paths from the repo root.
- Don't commit unless asked. The branch `Final-Integration-Push` has many uncommitted changes; don't discard them.

## Done when

- The matrix passes for all 26 letters, both directions, across the whole stated size, ratio and blur envelope, with
  zero false decodes in the negative cases.
- D, P and (if valid) B recordings decode correctly in host tests.
- On the robot: 5 passes in a row each for at least two different card sizes and several letters (D, P, B, A, X) confirm
  the right letter on the dashboard.
- `docs/BARCODE_DEBUG.md` documents the supported envelope and the changes.
