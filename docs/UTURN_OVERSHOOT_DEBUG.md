# Brief: U-turn spins past the return line (about 270°) and leaves along the wrong arm

Follow-up to `docs/UTURN_STUCK_DEBUG.md`. Already in the working tree (uncommitted): stage logging runs in every
build, and `ROBOT_UTURN_ALIGN_START_MDEG` is lowered from 145000 to 120000.
With those changes flashed, the U-turn now fails in a new way.

## What the robot does (two track videos, cross junction, U-turn = `ROUTE_AROUND`)

Video A:
- 0–5.3 s: follows the line fine and reaches the cross.
- About 5.8–7.3 s: fast counterclockwise pivot. **By about 7.3 s it already faces back down the return line (about 180°) but keeps turning.**
- 7.3–8.7 s: slower rotation, about another 90°, ending sideways (about 270°), facing along the cross's side arm.
- 9–13 s: roughly still, small movements.
- 13.6–15.5 s: moves off along the side arm and leaves the mat.

Video B: same pattern, except the robot sits at the junction for about 4 s (6–10 s) before pivoting.
It passes 180° at about 12.6 s, continues to about 270°, and is still turning or creeping when the clip ends.

## Most likely cause: turn odometry is uncalibrated, so the robot rotates about 1.4–1.5× the commanded angle

- `app_program/subsystem2/motor_config.h`: `MOTOR_TRACK_WIDTH_MM 100u`, `MOTOR_TURN_SCALE_PERMILLE 1000u`.
  This is the nominal, never-calibrated turn scale.
- The U-turn fast-pivots "to 120°" (`ROBOT_UTURN_ALIGN_START_MDEG`) **without listening to the IR**, then
  slow-sweeps up to "188°" (`ROBOT_UTURN_ALIGN_LIMIT_MDEG`), stopping when `junction_return_line()` sees tape
  (`app_program/subsystem2/junction_route.h`, `junction_route_step()`, `ROUTE_TURN` → `ROUTE_ALIGN_UTURN`).
- In video A, the switch from fast to slow rotation happens at about 180° actual, and the robot ends at about 270°.
  That fits commanded 120° ≈ 175–180° actual, and commanded 188° ≈ 270° actual. **This ratio is estimated from video;
  measure it (Task 1).**
- Result: the return line passes under the sensors **during the fast pivot**, while the IR is ignored.
  `junction_return_line()` also only accepts a sighting made after `r->align_start`.
  The next tape the slow sweep meets is the **cross's other side arm at about 270°**. It's accepted as the "return line",
  so the route goes `SETTLE AFTER TURN` → `WIGGLE` → `DONE` and the robot follows the side arm off the mat
  (video A, 13.6 s onward). If the arm isn't reached before the encoder limit, the turn aborts and the robot sticks
  in `LINE WAIT` instead. Earlier, at 145°, this was the original "stuck" bug.
- Lowering the start angle to 120° didn't help, because 120° commanded is already about 180° actual.

Secondary, unexplained: video B's 4 s pause at the junction before pivoting. Possibly an ultrasonic
`BLOCKED`/`OBSTACLE HOLD` from the person filming, or a settle wait. Check the logs (Task 2).

## Tasks

1. **Measure the real turn ratio.** Set `ROBOT_MOTION_TEST 1` in `app_program/robot_config.h`, which runs the
   GP20-armed validation in `docs/POWERED_MOTION_TEST.md`, including a nominal 90° in-place left turn. Do it on the
   **track mat**, since the surface affects slip. Measure the actual angle over at least 3 runs.
   Set `MOTOR_TURN_SCALE_PERMILLE = round(1000 × commanded / actual)`; for example, 90° commanded and 130° actual gives 692.
   Repeat until a commanded 90° is within ±5°. Restore `ROBOT_MOTION_TEST 0` afterwards.
   Note: this scale also changes the left/right junction turns and the obstacle-bypass pivots, so retest those too.
2. **Reproduce with logs.** In the dashboard serial log, filter `JUNCTION` and record the full stage sequence for
   several U-turns. Expected after the fix: `DETECTED: ENTER` → `SETTLE BEFORE TURN` → `TURNING` →
   `SCAN FOR EXIT TAPE` → `SETTLE AFTER TURN` → `FIND LINE: WIGGLE …` → `DONE`, with the robot facing the return line.
   Also check the events and range state during any pause before the turn (video B).
3. **Retune the U-turn window once the turn is calibrated.** On a **cross** the IR meets three tapes during a U-turn:
   side arm at about 90°, return line at about 180°, other side arm at about 270°. The slow sweep must start **after**
   the 90° arm and **before** the return line, and must stop before the 270° arm. Suggested starting point:
   `ROBOT_UTURN_ALIGN_START_MDEG` about 130000 and `ROBOT_UTURN_ALIGN_LIMIT_MDEG` about 200000 (still < 270000 per the
   `_Static_assert`). Also account for coasting after the 24 % fast pivot: the duty drops to 16 % without braking.
4. **Recommended robustness fix (ask the user before implementing):** don't rely on encoder angle alone to tell
   the tapes apart. For example, count IR tape crossings during the whole pivot (fast phase included) and accept the
   return line as the second crossing on a cross junction. Or record a sighting during the fast phase and stop the
   sweep immediately if one already happened after about 135°. Keep `_Static_assert`s and timeouts valid.
5. **Host tests:** add cases to `testing/integration/test_junction_route.c` for (a) the return line passing during
   the fast pivot, which must not accept the 270° arm, and (b) the normal path after calibration. Run the existing junction and
   robot-control tests.

## Constraints and gotchas

- **IR sensor sides:** GP26 is physically on the robot's **right** (`ROBOT_STEER_DIRECTION` = -1). In
  `robot_line_classify_mask`, index 0 / bit 1 = GP26 (physically right) and bit 2 = GP27 (physically left).
  On the counterclockwise U-turn pivot, the physically-left sensor (GP27, `black_mask == 2`) reaches the tape first.
  Use `ROBOT_IR_LEFT_BIT` and the related macros; never hard-code GP26 as left. Some comments in `junction_route.h` may describe the
  sides the other way round, so check before trusting them.
- Keep all safety interlocks: fresh `CLEAR` required to move, obstacle hold, fault latch, stale-sensor rules.
- `ROUTE_ABORTED` still latches until a reboot. Changing that is a design decision; ask first.
- In Bash, don't prefix commands with `cd <dir> &&`. Use relative paths from the repo root.
- Don't commit unless asked. The branch is `Final-Integration-Push`, and it has many uncommitted changes, so don't discard them.

## Done when

- A commanded 90° motion-test turn measures 90° ± 5° on the mat.
- Five U-turns in a row at the cross end facing back down the return line, resume line following, and never
  leave along a side arm or stick in `LINE WAIT`.
- Left and right junction turns still work after the calibration change.
- Host tests pass, including the new cases.
